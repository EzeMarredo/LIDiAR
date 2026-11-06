#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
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

<<<<<<< Updated upstream
#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
=======
// 1: mueve los servos solo, sin WiFi ni micro-ROS (diagnostico de hardware)
#define ARM_SELFTEST 0

#define PING_PERIOD_MS   1000   // cada cuanto se verifica que el agente siga vivo
#define PING_TIMEOUT_MS  200
#define PING_ATTEMPTS    3      // fallos seguidos antes de considerar el enlace caido
#define RSSI_PERIOD_MS   5000   // log de la intensidad de la senal WiFi

// Corta la creacion de entidades si algo falla (sin matar la tarea)
#define RCCHECK_RET(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
>>>>>>> Stashed changes
    ESP_LOGE(TAG, "Fallo %s:%d (%d): %s", __FILE__, __LINE__, (int)rc, \
             rcl_get_error_string().str); \
    rcl_reset_error(); return false; } }

// ---------- micro-ROS ----------
<<<<<<< Updated upstream
=======
// Todo en BEST EFFORT: con WiFi con perdidas, RELIABLE frena todo el canal hasta
// reenviar el paquete perdido. Los datos se mandan de forma continua, asi que perder
// uno no importa. En la PC, los suscriptores de estos topicos tienen que ser best
// effort (qos_profile_sensor_data).
typedef enum {
    WAITING_AGENT,          // buscando al agente
    AGENT_AVAILABLE,        // respondio: crear nodo, topics, timer
    AGENT_CONNECTED,        // funcionando
    AGENT_DISCONNECTED,     // se corto: borrar todo y volver a buscar
} uros_state_t;

static rcl_allocator_t     alloc;
static rcl_init_options_t  init_opts;
static rmw_init_options_t *rmw_opts;
static rclc_support_t      support;
static bool                support_ok = false;
static rcl_node_t          node;
static rcl_timer_t         timer;
static rclc_executor_t     exec;

>>>>>>> Stashed changes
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

static inline int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

// ---------- callbacks ----------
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

// 10 Hz: ultrasonicos y ticks (navegacion los necesita). 5 Hz: rpm y estado del brazo.
static void timer_cb(rcl_timer_t *t, int64_t last)
{
    (void)last;
    if (!t) return;
    static uint32_t n = 0;
    n++;

    ultra_buf[0] = cm_to_m(ultrasonic_get_cm(US_FRONT));
    ultra_buf[1] = cm_to_m(ultrasonic_get_cm(US_LEFT));
    ultra_buf[2] = cm_to_m(ultrasonic_get_cm(US_RIGHT));
    rcl_publish(&pub_ultra, &msg_ultra, NULL);

    encoder_get_all_ticks(ticks_buf);
    rcl_publish(&pub_ticks, &msg_ticks, NULL);

    if (n % 2 == 0) {
        for (int i = 0; i < ENC_COUNT; i++) rpm_buf[i] = encoder_get_rpm((enc_id_t)i);
        rcl_publish(&pub_rpm, &msg_rpm, NULL);
    } else {
        arm_get_state(arm_state_buf);
        rcl_publish(&pub_arm_state, &msg_arm_state, NULL);
    }
}

static void set_array(std_msgs__msg__Float32MultiArray *m, float *buf, size_t cap, size_t size)
{
    m->data.data     = buf;
    m->data.capacity = cap;
    m->data.size     = size;
}

// ---------- ciclo de vida de micro-ROS ----------
static bool uros_options_init(void)
{
    alloc = rcl_get_default_allocator();
    init_opts = rcl_get_zero_initialized_init_options();
    RCCHECK_RET(rcl_init_options_init(&init_opts, alloc));
    RCCHECK_RET(rcl_init_options_set_domain_id(&init_opts, CAID_ROS_DOMAIN_ID));
    rmw_opts = rcl_init_options_get_rmw_init_options(&init_opts);
    RCCHECK_RET(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP,
                                                 CONFIG_MICRO_ROS_AGENT_PORT, rmw_opts));
    return true;
}

static bool create_entities(void)
{
    // handles en cero: si algo falla a mitad de camino, destroy_entities no rompe nada
    node          = rcl_get_zero_initialized_node();
    timer         = rcl_get_zero_initialized_timer();
    exec          = rclc_executor_get_zero_initialized_executor();
    sub_cmd_vel   = rcl_get_zero_initialized_subscription();
    sub_arm       = rcl_get_zero_initialized_subscription();
    sub_arm_enable = rcl_get_zero_initialized_subscription();
    pub_ultra     = rcl_get_zero_initialized_publisher();
    pub_rpm       = rcl_get_zero_initialized_publisher();
    pub_arm_state = rcl_get_zero_initialized_publisher();
    pub_ticks     = rcl_get_zero_initialized_publisher();

    RCCHECK_RET(rclc_support_init_with_options(&support, 0, NULL, &init_opts, &alloc));
    support_ok = true;
    RCCHECK_RET(rclc_node_init_default(&node, "esp32_main", "", &support));

<<<<<<< Updated upstream
    // Entradas
    RCCHECK(rclc_subscription_init_default(&sub_cmd_vel, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    RCCHECK(rclc_subscription_init_default(&sub_arm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "arm/command"));
    RCCHECK(rclc_subscription_init_default(&sub_arm_enable, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "arm/enable"));

    // Salidas
    RCCHECK(rclc_publisher_init_default(&pub_ultra, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "ultrasonic"));
    RCCHECK(rclc_publisher_init_default(&pub_rpm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_rpm"));
    RCCHECK(rclc_publisher_init_default(&pub_ticks, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "wheel_ticks"));
    RCCHECK(rclc_publisher_init_default(&pub_arm_state, &node,
=======
    // Entradas (best effort)
    RCCHECK_RET(rclc_subscription_init_best_effort(&sub_cmd_vel, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    RCCHECK_RET(rclc_subscription_init_best_effort(&sub_arm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "arm/command"));
    RCCHECK_RET(rclc_subscription_init_best_effort(&sub_arm_enable, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "arm/enable"));

    // Salidas (best effort)
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_ultra, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "ultrasonic"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_rpm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_rpm"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_ticks, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "wheel_ticks"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_arm_state, &node,
>>>>>>> Stashed changes
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "arm/state"));

    set_array(&msg_arm,       arm_buf,       4,         0);
    set_array(&msg_arm_state, arm_state_buf, 4,         4);
    set_array(&msg_ultra,     ultra_buf,     3,         3);
    set_array(&msg_rpm,       rpm_buf,       ENC_COUNT, ENC_COUNT);
    msg_ticks.data.data     = ticks_buf;
    msg_ticks.data.capacity = ENC_COUNT;
    msg_ticks.data.size     = ENC_COUNT;

    RCCHECK_RET(rclc_timer_init_default2(&timer, &support, RCL_MS_TO_NS(100), timer_cb, true));

    RCCHECK_RET(rclc_executor_init(&exec, &support.context, 4, &alloc));
    RCCHECK_RET(rclc_executor_add_subscription(&exec, &sub_cmd_vel, &msg_cmd_vel,
                                               cmd_vel_cb, ON_NEW_DATA));
    RCCHECK_RET(rclc_executor_add_subscription(&exec, &sub_arm, &msg_arm,
                                               arm_cb, ON_NEW_DATA));
    RCCHECK_RET(rclc_executor_add_subscription(&exec, &sub_arm_enable, &msg_arm_enable,
                                               arm_enable_cb, ON_NEW_DATA));
    RCCHECK_RET(rclc_executor_add_timer(&exec, &timer));
    return true;
}

static void destroy_entities(void)
{
    if (!support_ok) return;
    // sin esperar al agente (que justamente no responde) al borrar
    rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);

    (void)rcl_publisher_fini(&pub_ultra, &node);
    (void)rcl_publisher_fini(&pub_rpm, &node);
    (void)rcl_publisher_fini(&pub_ticks, &node);
    (void)rcl_publisher_fini(&pub_arm_state, &node);
    (void)rcl_subscription_fini(&sub_cmd_vel, &node);
    (void)rcl_subscription_fini(&sub_arm, &node);
    (void)rcl_subscription_fini(&sub_arm_enable, &node);
    (void)rcl_timer_fini(&timer);
    (void)rclc_executor_fini(&exec);
    (void)rcl_node_fini(&node);
    (void)rclc_support_fini(&support);
    support_ok = false;
}

static void log_rssi(void)
{
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        ESP_LOGI(TAG, "WiFi RSSI %d dBm (canal %d)%s", ap.rssi, ap.primary,
                 ap.rssi < -75 ? "  <- senal debil" : "");
    } else {
        ESP_LOGW(TAG, "WiFi desconectado");
    }
}

static void uros_task(void *arg)
{
    if (!uros_options_init()) {
        ESP_LOGE(TAG, "No se pudieron crear las opciones de micro-ROS");
        vTaskDelete(NULL);
    }

    uros_state_t state = WAITING_AGENT;
    int64_t last_ping = 0, last_rssi = 0;

<<<<<<< Updated upstream
    ESP_LOGI(TAG, "micro-ROS listo (domain %d)", CAID_ROS_DOMAIN_ID);
=======
>>>>>>> Stashed changes
    while (1) {
        switch (state) {
        case WAITING_AGENT:
            if (rmw_uros_ping_agent_options(PING_TIMEOUT_MS, 1, rmw_opts) == RMW_RET_OK) {
                state = AGENT_AVAILABLE;
            } else {
                ESP_LOGW(TAG, "Esperando micro-ROS agent en %s:%s...",
                         CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            break;

        case AGENT_AVAILABLE:
            if (create_entities()) {
                ESP_LOGI(TAG, "micro-ROS conectado (domain %d, best effort)", CAID_ROS_DOMAIN_ID);
                state = AGENT_CONNECTED;
                last_ping = now_ms();
            } else {
                destroy_entities();
                state = WAITING_AGENT;
            }
            break;

        case AGENT_CONNECTED:
            if (now_ms() - last_ping >= PING_PERIOD_MS) {
                last_ping = now_ms();
                if (rmw_uros_ping_agent(PING_TIMEOUT_MS, PING_ATTEMPTS) != RMW_RET_OK) {
                    ESP_LOGW(TAG, "Se perdio el agente: reconectando...");
                    state = AGENT_DISCONNECTED;
                    break;
                }
            }
            rclc_executor_spin_some(&exec, RCL_MS_TO_NS(10));
            break;

        case AGENT_DISCONNECTED:
            motors_set_twist(0.0f, 0.0f);       // por las dudas (el watchdog tambien frena)
            destroy_entities();
            state = WAITING_AGENT;
            break;
        }

        if (now_ms() - last_rssi >= RSSI_PERIOD_MS) {
            last_rssi = now_ms();
            log_rssi();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

<<<<<<< Updated upstream
=======
// El componente de micro-ROS reintenta el WiFi un numero limitado de veces:
// este handler reintenta siempre.
static void wifi_retry_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi caido: reintentando");
        esp_wifi_connect();
    }
}

#if ARM_SELFTEST
static void arm_selftest_task(void *arg)
{
    // Movimientos chicos alrededor de 90 para no forzar contra los topes
    static const float seq[][4] = {
        {90, 90, 90, 90},
        {70, 90, 90, 90}, {110, 90, 90, 90}, {90, 90, 90, 90},   // base
        {90, 85, 90, 90}, {90, 95, 90, 90},  {90, 90, 90, 90},   // hombro
        {90, 90, 80, 90}, {90, 90, 100, 90}, {90, 90, 90, 90},   // codo
        {90, 90, 90, 40}, {90, 90, 90, 90},                      // pinza
    };
    arm_enable(true);
    while (1) {
        for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
            ESP_LOGI(TAG, "selftest: base=%.0f hombro=%.0f codo=%.0f pinza=%.0f",
                     seq[i][0], seq[i][1], seq[i][2], seq[i][3]);
            arm_set_joint(JOINT_BASE,     seq[i][0]);
            arm_set_joint(JOINT_SHOULDER, seq[i][1]);
            arm_set_joint(JOINT_ELBOW,    seq[i][2]);
            arm_set_gripper_deg(seq[i][3]);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
}
#endif

>>>>>>> Stashed changes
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
<<<<<<< Updated upstream
    
=======
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                               &wifi_retry_handler, NULL));
>>>>>>> Stashed changes

    xTaskCreate(uros_task, "uros", 16000, NULL, 5, NULL);
}