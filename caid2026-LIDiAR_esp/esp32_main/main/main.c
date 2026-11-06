#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "driver/gpio.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <uros_network_interfaces.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/int32_multi_array.h>

#include "config.h"
#include "motor_driver.h"
#include "encoder.h"
#include "ultrasonic.h"
#include "arm.h"
#include "safety.h"

static const char *TAG = "MAIN";

// Si algo de micro-ROS falla se loguea y se vuelve a intentar desde cero (ver
// uros_task). El texto de rcl_get_error_string() no se imprime: con el
// manejo de errores reducido de micro-ROS sale basura.
#define RCTRY(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
    ESP_LOGE(TAG, "Fallo %s:%d (%d)", __FILE__, __LINE__, (int)rc); \
    rcl_reset_error(); return false; } }

// Tiempo que se espera la respuesta del agente al crear cada entidad. El
// valor por defecto de micro-ROS es 1000 ms y en algunas sesiones el agente
// tarda 0.5-1 s por entidad: la creacion fallaba al azar (main.c:136).
#define UROS_CREATION_TIMEOUT_MS 5000

// ---------- micro-ROS ----------
static rcl_subscription_t sub_cmd_vel;
static rcl_subscription_t sub_arm;
static rcl_subscription_t sub_arm_enable;
static rcl_publisher_t    pub_ultra;
static rcl_publisher_t    pub_rpm;
static rcl_publisher_t    pub_arm_state;
static rcl_publisher_t    pub_ticks;

static geometry_msgs__msg__Twist        msg_cmd_vel;     // m/s, rad/s
static std_msgs__msg__Float32MultiArray msg_arm;         // [base, hombro, codo, pinza] grados
static std_msgs__msg__Bool              msg_arm_enable;  // false = servos sueltos
static std_msgs__msg__Float32MultiArray msg_arm_state;   // [base, hombro, codo, pinza] grados actuales
static std_msgs__msg__Float32MultiArray msg_ultra;       // [front, left, right] m (-1 = sin respuesta)
static std_msgs__msg__Float32MultiArray msg_rpm;         // [FL, FR, RL, RR] rpm
static std_msgs__msg__Int32MultiArray   msg_ticks;       // [FL, FR, RL, RR] pulsos acumulados

static float   arm_buf[4];
static float   arm_state_buf[4];
static float   ultra_buf[3];
static float   rpm_buf[ENC_COUNT];
static int32_t ticks_buf[ENC_COUNT];

static inline float cm_to_m(float cm)
{
    return cm < 0.0f ? -1.0f : cm / 100.0f;
}

static void cmd_vel_cb(const void *in)
{
    const geometry_msgs__msg__Twist *m = in;
    safety_feed_watchdog();
    motors_set_twist(safety_filter_linear(m->linear.x), m->angular.z);
}

static void arm_cb(const void *in)
{
    const std_msgs__msg__Float32MultiArray *m = in;
    if (m->data.size < 4) return;
    arm_set_joint(JOINT_BASE,     m->data.data[0]);
    arm_set_joint(JOINT_SHOULDER, m->data.data[1]);
    arm_set_joint(JOINT_ELBOW,    m->data.data[2]);
    arm_set_gripper_deg(m->data.data[3]);
    arm_enable(true);                       // cualquier comando activa los servos
}

static void arm_enable_cb(const void *in)
{
    const std_msgs__msg__Bool *m = in;
    arm_enable(m->data);
}

static void timer_cb(rcl_timer_t *t, int64_t last)
{
    (void)last;
    if (!t) return;

    ultra_buf[0] = cm_to_m(ultrasonic_get_cm(US_FRONT));
    ultra_buf[1] = cm_to_m(ultrasonic_get_cm(US_LEFT));
    ultra_buf[2] = cm_to_m(ultrasonic_get_cm(US_RIGHT));
    rcl_publish(&pub_ultra, &msg_ultra, NULL);

    for (int i = 0; i < ENC_COUNT; i++) rpm_buf[i] = encoder_get_rpm((enc_id_t)i);
    rcl_publish(&pub_rpm, &msg_rpm, NULL);

    encoder_get_all_ticks(ticks_buf);
    rcl_publish(&pub_ticks, &msg_ticks, NULL);

    arm_get_state(arm_state_buf);
    rcl_publish(&pub_arm_state, &msg_arm_state, NULL);
}

static void set_array(std_msgs__msg__Float32MultiArray *m, float *buf, size_t cap, size_t size)
{
    m->data.data     = buf;
    m->data.capacity = cap;
    m->data.size     = size;
}

// ---------- conexion con el agente ----------
// Maquina de estados (patron de reconexion de micro-ROS): espera al agente,
// crea las entidades, y si el agente se cae (o se reinicia, o la creacion
// falla) destruye todo y vuelve a esperar. Antes, cualquier fallo terminaba
// la tarea y la placa quedaba sin ROS hasta un reset manual.
static rcl_allocator_t    alloc;
static rcl_init_options_t init_opts;
static rclc_support_t     support;
static rcl_node_t         node;
static rcl_timer_t        timer;
static rclc_executor_t    exec;

static bool create_entities(void)
{
    node = rcl_get_zero_initialized_node();
    sub_cmd_vel = rcl_get_zero_initialized_subscription();
    sub_arm = rcl_get_zero_initialized_subscription();
    sub_arm_enable = rcl_get_zero_initialized_subscription();
    pub_ultra = rcl_get_zero_initialized_publisher();
    pub_rpm = rcl_get_zero_initialized_publisher();
    pub_ticks = rcl_get_zero_initialized_publisher();
    pub_arm_state = rcl_get_zero_initialized_publisher();
    timer = rcl_get_zero_initialized_timer();
    exec = rclc_executor_get_zero_initialized_executor();

    RCTRY(rclc_support_init_with_options(&support, 0, NULL, &init_opts, &alloc));
    rmw_uros_set_context_entity_creation_session_timeout(
        rcl_context_get_rmw_context(&support.context), UROS_CREATION_TIMEOUT_MS);

    RCTRY(rclc_node_init_default(&node, "esp32_main", "", &support));

    // Entradas
    RCTRY(rclc_subscription_init_default(&sub_cmd_vel, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    RCTRY(rclc_subscription_init_default(&sub_arm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "arm/command"));
    RCTRY(rclc_subscription_init_default(&sub_arm_enable, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "arm/enable"));

    // Salidas
    RCTRY(rclc_publisher_init_default(&pub_ultra, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "ultrasonic"));
    RCTRY(rclc_publisher_init_default(&pub_rpm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_rpm"));
    RCTRY(rclc_publisher_init_default(&pub_ticks, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "wheel_ticks"));
    RCTRY(rclc_publisher_init_default(&pub_arm_state, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "arm/state"));

    set_array(&msg_arm,       arm_buf,       4,         0);
    set_array(&msg_arm_state, arm_state_buf, 4,         4);
    set_array(&msg_ultra,     ultra_buf,     3,         3);
    set_array(&msg_rpm,       rpm_buf,       ENC_COUNT, ENC_COUNT);
    msg_ticks.data.data     = ticks_buf;
    msg_ticks.data.capacity = ENC_COUNT;
    msg_ticks.data.size     = ENC_COUNT;

    RCTRY(rclc_timer_init_default2(&timer, &support, RCL_MS_TO_NS(100), timer_cb, true));

    RCTRY(rclc_executor_init(&exec, &support.context, 4, &alloc));
    RCTRY(rclc_executor_add_subscription(&exec, &sub_cmd_vel, &msg_cmd_vel,
                                         cmd_vel_cb, ON_NEW_DATA));
    RCTRY(rclc_executor_add_subscription(&exec, &sub_arm, &msg_arm,
                                         arm_cb, ON_NEW_DATA));
    RCTRY(rclc_executor_add_subscription(&exec, &sub_arm_enable, &msg_arm_enable,
                                         arm_enable_cb, ON_NEW_DATA));
    RCTRY(rclc_executor_add_timer(&exec, &timer));
    return true;
}

// Destruye lo que se haya llegado a crear. Con el agente caido no tiene
// sentido esperar su respuesta: timeout de destruccion 0. Los fini sobre
// entidades que no llegaron a crearse devuelven error y se ignoran.
static void destroy_entities(void)
{
    rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
    if (ctx) {
        rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
    }
    (void)rclc_executor_fini(&exec);
    (void)rcl_timer_fini(&timer);
    (void)rcl_publisher_fini(&pub_ultra, &node);
    (void)rcl_publisher_fini(&pub_rpm, &node);
    (void)rcl_publisher_fini(&pub_ticks, &node);
    (void)rcl_publisher_fini(&pub_arm_state, &node);
    (void)rcl_subscription_fini(&sub_cmd_vel, &node);
    (void)rcl_subscription_fini(&sub_arm, &node);
    (void)rcl_subscription_fini(&sub_arm_enable, &node);
    (void)rcl_node_fini(&node);
    (void)rclc_support_fini(&support);
    rcl_reset_error();
}

typedef enum { UROS_WAITING, UROS_AVAILABLE, UROS_CONNECTED, UROS_LOST } uros_state_t;

static void uros_task(void *arg)
{
    alloc = rcl_get_default_allocator();
    init_opts = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&init_opts, alloc) != RCL_RET_OK ||
        rcl_init_options_set_domain_id(&init_opts, CAID_ROS_DOMAIN_ID) != RCL_RET_OK) {
        ESP_LOGE(TAG, "No se pudieron crear las opciones de micro-ROS");
        vTaskDelete(NULL);
    }
    rmw_init_options_t *rmw_opts = rcl_init_options_get_rmw_init_options(&init_opts);
    if (rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP,
                                         CONFIG_MICRO_ROS_AGENT_PORT, rmw_opts) != RMW_RET_OK) {
        ESP_LOGE(TAG, "IP/puerto del agente invalidos");
        vTaskDelete(NULL);
    }

    uros_state_t state = UROS_WAITING;
    int64_t t_check = 0;
    while (1) {
        int64_t now = esp_timer_get_time() / 1000;
        switch (state) {
        case UROS_WAITING:
            if (now - t_check >= 500) {
                t_check = now;
                if (rmw_uros_ping_agent_options(200, 1, rmw_opts) == RMW_RET_OK) {
                    state = UROS_AVAILABLE;
                } else {
                    ESP_LOGW(TAG, "Esperando micro-ROS agent en %s:%s...",
                             CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
                }
            }
            break;
        case UROS_AVAILABLE:
            if (create_entities()) {
                ESP_LOGI(TAG, "micro-ROS listo (domain %d)", CAID_ROS_DOMAIN_ID);
                state = UROS_CONNECTED;
                t_check = now;
            } else {
                ESP_LOGW(TAG, "No se pudieron crear las entidades: reintento");
                destroy_entities();
                state = UROS_WAITING;
            }
            break;
        case UROS_CONNECTED:
            // cada 1 s se verifica que el agente siga vivo
            if (now - t_check >= 1000) {
                t_check = now;
                if (rmw_uros_ping_agent(200, 3) != RMW_RET_OK) {
                    state = UROS_LOST;
                    break;
                }
            }
            rclc_executor_spin_some(&exec, RCL_MS_TO_NS(10));
            break;
        case UROS_LOST:
            ESP_LOGW(TAG, "Se perdio el agente: reconectando");
            motors_set_twist(0.0f, 0.0f);   // sin ROS no hay quien comande: frenar
            destroy_entities();
            state = UROS_WAITING;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "CAID 2026 LIDiAR - esp32_main");

    // Servicio de ISR compartido por encoders y ultrasonicos (instalar una sola vez)
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    motors_init();
    encoders_init();
    ultrasonics_start();
    arm_init();      // servos sueltos hasta el primer /arm/command
    safety_init();   // prioridad 10, independiente de micro-ROS

    ESP_ERROR_CHECK(uros_network_interface_initialize());
    esp_wifi_set_ps(WIFI_PS_NONE);   // sin ahorro de energia: menos latencia en micro-ROS
    

    xTaskCreate(uros_task, "uros", 16000, NULL, 5, NULL);
}