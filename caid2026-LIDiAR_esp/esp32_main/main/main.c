#include <math.h>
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
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/int32_multi_array.h>

#include "config.h"
#include "motor_driver.h"
#include "encoder.h"
#include "ultrasonic.h"
#include "arm.h"
#include "imu.h"
#include "safety.h"
#include "motion.h"

static const char *TAG = "MAIN";

// 1: mueve los servos solo, sin WiFi ni micro-ROS (diagnostico de hardware)
#define ARM_SELFTEST 0

// El ping bloquea el executor mientras espera: con 200 ms x 3 intentos, cada vez que
// se perdia una respuesta los datos se cortaban ~0.45 s (en la grabacion del 30/11,
// cada ~1.2 s): sin /cmd_vel el watchdog frenaba y la navegacion se pausaba.
// Ahora: un intento corto por segundo y se da por caido tras varios fallos seguidos.
#define PING_PERIOD_MS   1000   // cada cuanto se verifica que el agente siga vivo
#define PING_TIMEOUT_MS  100
#define PING_FAILS_MAX   4      // fallos seguidos antes de considerar el enlace caido
#define RSSI_PERIOD_MS   5000   // log de la intensidad de la senal WiFi
#define TIMER_MS         50     // 20 Hz: IMU cada ciclo; ultrasonicos y ticks cada 2; rpm y brazo cada 4

// Corta la creacion de entidades si algo falla (sin matar la tarea)
#define RCCHECK_RET(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
    ESP_LOGE(TAG, "Fallo %s:%d (%d): %s", __FILE__, __LINE__, (int)rc, \
             rcl_get_error_string().str); \
    rcl_reset_error(); return false; } }

// ---------- micro-ROS ----------
// Todo en BEST EFFORT: con WiFi con perdidas, RELIABLE frena todo el canal hasta
// reenviar el paquete perdido. En la PC, los suscriptores de estos topicos tienen
// que ser best effort (qos_profile_sensor_data).
// Son 6 publishers y 4 suscripciones: app-colcon.meta (en esta carpeta) sube los
// limites de micro-ROS (RMW_UXRCE_MAX_PUBLISHERS 6, RMW_UXRCE_MAX_SUBSCRIPTIONS 5).
typedef enum {
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED,
} uros_state_t;

static rcl_allocator_t     alloc;
static rcl_init_options_t  init_opts;
static rmw_init_options_t *rmw_opts;
static rclc_support_t      support;
static bool                support_ok = false;
static rcl_node_t          node;
static rcl_timer_t         timer;
static rclc_executor_t     exec;

static rcl_subscription_t sub_cmd_vel;
static rcl_subscription_t sub_arm;
static rcl_subscription_t sub_arm_enable;
static rcl_subscription_t sub_motion;
static rcl_publisher_t    pub_ultra;
static rcl_publisher_t    pub_rpm;
static rcl_publisher_t    pub_ticks;
static rcl_publisher_t    pub_arm_state;
static rcl_publisher_t    pub_imu;
static rcl_publisher_t    pub_motion;

static geometry_msgs__msg__Twist        msg_cmd_vel;     // m/s, rad/s
static std_msgs__msg__Float32MultiArray msg_arm;         // [base, hombro, codo, pinza] grados
static std_msgs__msg__Bool              msg_arm_enable;  // false = servos sueltos
static std_msgs__msg__Float32MultiArray msg_arm_state;   // [base, hombro, codo, pinza] grados actuales
static std_msgs__msg__Float32MultiArray msg_ultra;       // [front, left, right] m (-1 = sin respuesta)
static std_msgs__msg__Float32MultiArray msg_rpm;         // [FL, FR, RL, RR] rpm
static std_msgs__msg__Int32MultiArray   msg_ticks;       // [FL, FR, RL, RR] pulsos acumulados
static sensor_msgs__msg__Imu            msg_imu;         // rumbo (yaw), giroscopo y acelerometro
static std_msgs__msg__Float32MultiArray msg_motion_cmd;  // orden de movimiento (ver motion.h)
static std_msgs__msg__Float32MultiArray msg_motion_state;

static float   arm_buf[4];
static float   arm_state_buf[4];
static float   ultra_buf[3];
static float   rpm_buf[ENC_COUNT];
static int32_t ticks_buf[ENC_COUNT];
static char    imu_frame[] = IMU_FRAME_ID;
static float   motion_cmd_buf[MOTION_CMD_MAX];
static float   motion_state_buf[MOTION_STATE_LEN];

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
    motion_set_twist(m->linear.x, m->angular.z);    // lazo abierto (teleop)
}

static void motion_cb(const void *in)
{
    const std_msgs__msg__Float32MultiArray *m = in;
    motion_command(m->data.data, m->data.size);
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

static void publish_imu(void)
{
    imu_data_t d;
    if (!imu_get(&d)) return;               // sin IMU: no se publica

    int64_t ns = rmw_uros_epoch_nanos();    // hora sincronizada con el agente
    msg_imu.header.stamp.sec     = (int32_t)(ns / 1000000000LL);
    msg_imu.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);

    msg_imu.orientation.x = 0.0;            // solo rumbo (yaw): roll y pitch no se estiman
    msg_imu.orientation.y = 0.0;
    msg_imu.orientation.z = sinf(d.yaw * 0.5f);
    msg_imu.orientation.w = cosf(d.yaw * 0.5f);
    msg_imu.angular_velocity.x = d.gx;
    msg_imu.angular_velocity.y = d.gy;
    msg_imu.angular_velocity.z = d.gz;
    msg_imu.linear_acceleration.x = d.ax;
    msg_imu.linear_acceleration.y = d.ay;
    msg_imu.linear_acceleration.z = d.az;
    rcl_publish(&pub_imu, &msg_imu, NULL);
}

static void timer_cb(rcl_timer_t *t, int64_t last)
{
    (void)last;
    if (!t) return;
    static uint32_t n = 0;
    n++;

    publish_imu();                                          // 20 Hz
    msg_motion_state.data.size = motion_get_state(motion_state_buf, MOTION_STATE_LEN);
    rcl_publish(&pub_motion, &msg_motion_state, NULL);      // 20 Hz

    if (n % 2 == 0) {                                       // 10 Hz
        ultra_buf[0] = cm_to_m(ultrasonic_get_cm(US_FRONT));
        ultra_buf[1] = cm_to_m(ultrasonic_get_cm(US_LEFT));
        ultra_buf[2] = cm_to_m(ultrasonic_get_cm(US_RIGHT));
        rcl_publish(&pub_ultra, &msg_ultra, NULL);

        encoder_get_all_ticks(ticks_buf);
        rcl_publish(&pub_ticks, &msg_ticks, NULL);
    } else if (n % 4 == 1) {                                // 5 Hz
        arm_get_state(arm_state_buf);
        rcl_publish(&pub_arm_state, &msg_arm_state, NULL);
    } else {                                                // 5 Hz
        for (int i = 0; i < ENC_COUNT; i++) rpm_buf[i] = encoder_get_rpm((enc_id_t)i);
        rcl_publish(&pub_rpm, &msg_rpm, NULL);
    }
}

static void set_array(std_msgs__msg__Float32MultiArray *m, float *buf, size_t cap, size_t size)
{
    m->data.data     = buf;
    m->data.capacity = cap;
    m->data.size     = size;
}

static void imu_msg_init(void)
{
    memset(&msg_imu, 0, sizeof(msg_imu));
    msg_imu.header.frame_id.data     = imu_frame;
    msg_imu.header.frame_id.size     = strlen(imu_frame);
    msg_imu.header.frame_id.capacity = sizeof(imu_frame);
    // Covarianzas (diagonal): roll y pitch desconocidos, yaw integrado
    msg_imu.orientation_covariance[0]         = 1e6;
    msg_imu.orientation_covariance[4]         = 1e6;
    msg_imu.orientation_covariance[8]         = 0.01;
    msg_imu.angular_velocity_covariance[0]    = 1e-4;
    msg_imu.angular_velocity_covariance[4]    = 1e-4;
    msg_imu.angular_velocity_covariance[8]    = 1e-4;
    msg_imu.linear_acceleration_covariance[0] = 0.04;
    msg_imu.linear_acceleration_covariance[4] = 0.04;
    msg_imu.linear_acceleration_covariance[8] = 0.04;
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
    node           = rcl_get_zero_initialized_node();
    timer          = rcl_get_zero_initialized_timer();
    exec           = rclc_executor_get_zero_initialized_executor();
    sub_cmd_vel    = rcl_get_zero_initialized_subscription();
    sub_arm        = rcl_get_zero_initialized_subscription();
    sub_arm_enable = rcl_get_zero_initialized_subscription();
    sub_motion     = rcl_get_zero_initialized_subscription();
    pub_ultra      = rcl_get_zero_initialized_publisher();
    pub_rpm        = rcl_get_zero_initialized_publisher();
    pub_ticks      = rcl_get_zero_initialized_publisher();
    pub_arm_state  = rcl_get_zero_initialized_publisher();
    pub_imu        = rcl_get_zero_initialized_publisher();
    pub_motion     = rcl_get_zero_initialized_publisher();

    RCCHECK_RET(rclc_support_init_with_options(&support, 0, NULL, &init_opts, &alloc));
    support_ok = true;
    RCCHECK_RET(rclc_node_init_default(&node, "esp32_main", "", &support));

    // Entradas (best effort)
    RCCHECK_RET(rclc_subscription_init_best_effort(&sub_cmd_vel, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    RCCHECK_RET(rclc_subscription_init_best_effort(&sub_arm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "arm/command"));
    RCCHECK_RET(rclc_subscription_init_best_effort(&sub_arm_enable, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "arm/enable"));
    RCCHECK_RET(rclc_subscription_init_best_effort(&sub_motion, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "motion/cmd"));

    // Salidas (best effort)
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_ultra, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "ultrasonic"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_rpm, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_rpm"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_ticks, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "wheel_ticks"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_arm_state, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "arm/state"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_imu, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu"));
    RCCHECK_RET(rclc_publisher_init_best_effort(&pub_motion, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "motion/state"));

    set_array(&msg_arm,       arm_buf,       4,         0);
    set_array(&msg_arm_state, arm_state_buf, 4,         4);
    set_array(&msg_ultra,     ultra_buf,     3,         3);
    set_array(&msg_rpm,       rpm_buf,       ENC_COUNT, ENC_COUNT);
    set_array(&msg_motion_cmd,   motion_cmd_buf,   MOTION_CMD_MAX,   0);
    set_array(&msg_motion_state, motion_state_buf, MOTION_STATE_LEN, MOTION_STATE_LEN);
    msg_ticks.data.data     = ticks_buf;
    msg_ticks.data.capacity = ENC_COUNT;
    msg_ticks.data.size     = ENC_COUNT;
    imu_msg_init();

    RCCHECK_RET(rclc_timer_init_default2(&timer, &support, RCL_MS_TO_NS(TIMER_MS), timer_cb, true));

    RCCHECK_RET(rclc_executor_init(&exec, &support.context, 5, &alloc));
    RCCHECK_RET(rclc_executor_add_subscription(&exec, &sub_cmd_vel, &msg_cmd_vel,
                                               cmd_vel_cb, ON_NEW_DATA));
    RCCHECK_RET(rclc_executor_add_subscription(&exec, &sub_arm, &msg_arm,
                                               arm_cb, ON_NEW_DATA));
    RCCHECK_RET(rclc_executor_add_subscription(&exec, &sub_arm_enable, &msg_arm_enable,
                                               arm_enable_cb, ON_NEW_DATA));
    RCCHECK_RET(rclc_executor_add_subscription(&exec, &sub_motion, &msg_motion_cmd,
                                               motion_cb, ON_NEW_DATA));
    RCCHECK_RET(rclc_executor_add_timer(&exec, &timer));

    // Hora del agente para los timestamps de /imu (si falla, se publica igual)
    if (rmw_uros_sync_session(1000) != RMW_RET_OK) {
        ESP_LOGW(TAG, "No se pudo sincronizar el reloj con el agente");
    }
    return true;
}

static void destroy_entities(void)
{
    if (!support_ok) return;
    rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);

    (void)rcl_publisher_fini(&pub_ultra, &node);
    (void)rcl_publisher_fini(&pub_rpm, &node);
    (void)rcl_publisher_fini(&pub_ticks, &node);
    (void)rcl_publisher_fini(&pub_arm_state, &node);
    (void)rcl_publisher_fini(&pub_imu, &node);
    (void)rcl_publisher_fini(&pub_motion, &node);
    (void)rcl_subscription_fini(&sub_cmd_vel, &node);
    (void)rcl_subscription_fini(&sub_arm, &node);
    (void)rcl_subscription_fini(&sub_arm_enable, &node);
    (void)rcl_subscription_fini(&sub_motion, &node);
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
    int ping_fails = 0;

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
                ping_fails = 0;
            } else {
                destroy_entities();
                state = WAITING_AGENT;
            }
            break;

        case AGENT_CONNECTED:
            if (now_ms() - last_ping >= PING_PERIOD_MS) {
                last_ping = now_ms();
                if (rmw_uros_ping_agent(PING_TIMEOUT_MS, 1) == RMW_RET_OK) {
                    ping_fails = 0;
                } else if (++ping_fails >= PING_FAILS_MAX) {
                    ESP_LOGW(TAG, "Se perdio el agente: reconectando...");
                    state = AGENT_DISCONNECTED;
                    break;
                }
            }
            rclc_executor_spin_some(&exec, RCL_MS_TO_NS(10));
            break;

        case AGENT_DISCONNECTED:
            motion_stop();                      // por las dudas (el watchdog tambien frena)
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
            arm_set_joint(JOINT_BASE,     seq[i][0]);
            arm_set_joint(JOINT_SHOULDER, seq[i][1]);
            arm_set_joint(JOINT_ELBOW,    seq[i][2]);
            arm_set_gripper_deg(seq[i][3]);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
}
#endif

void app_main(void)
{
    ESP_LOGI(TAG, "CAID 2026 LIDiAR - esp32_main");

    // Servicio de ISR compartido por encoders y ultrasonicos (instalar una sola vez)
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    motors_init();
    encoders_init();
    ultrasonics_start();
    arm_init();      // servos sueltos hasta el primer /arm/command
    imu_init();      // calibra el giroscopo al arrancar: robot QUIETO el primer segundo

#if ARM_SELFTEST
    xTaskCreate(arm_selftest_task, "arm_test", 3072, NULL, 3, NULL);
    return;          // no arranca WiFi ni micro-ROS
#endif

    motion_init();   // unica tarea que maneja los motores (prioridad 10, sin micro-ROS)
    safety_init();

    ESP_ERROR_CHECK(uros_network_interface_initialize());
    esp_wifi_set_ps(WIFI_PS_NONE);   // sin ahorro de energia: menos latencia en micro-ROS
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                               &wifi_retry_handler, NULL));

    xTaskCreate(uros_task, "uros", 16000, NULL, 5, NULL);
}