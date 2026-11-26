#include <math.h>
#include "imu.h"
#include "config.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// MPU6050 (y compatibles: MPU6500/9250, ICM-20689) por I2C.
// Tarea a 100 Hz: lee acelerometro y giroscopo, resta el bias del giroscopo
// (calibrado al arrancar con el robot quieto) e integra el rumbo (yaw).
// Si la IMU no responde, la tarea reintenta sola cada 1 s.

#define I2C_PORT          I2C_NUM_0
#define IMU_PERIOD_MS     10

#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define GYRO_LSB_PER_DPS  65.5f       // rango +-500 deg/s
#define ACC_LSB_PER_G     16384.0f    // rango +-2 g
#define GRAVITY           9.80665f
#define DEG2RAD           0.017453293f

static const char *TAG = "imu";

static portMUX_TYPE   s_mux = portMUX_INITIALIZER_UNLOCKED;
static imu_data_t     s_data;
static volatile bool  s_ok = false;
static bool           s_driver = false;
static float          s_bias[3];
static float          s_yaw = 0.0f;

static inline float wrap_pi(float a)
{
    while (a > (float)M_PI)  a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

// Destraba el bus: si la ESP32 se reinicia a mitad de una transaccion, la IMU
// puede quedar sosteniendo SDA en 0.
static void bus_clear(void)
{
    gpio_config_t c = {
        .pin_bit_mask = (1ULL << IMU_SCL_PIN) | (1ULL << IMU_SDA_PIN),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
    gpio_set_level(IMU_SDA_PIN, 1);
    gpio_set_level(IMU_SCL_PIN, 1);
    esp_rom_delay_us(10);
    for (int i = 0; i < 9; i++) {                    // 9 pulsos de reloj
        gpio_set_level(IMU_SCL_PIN, 0); esp_rom_delay_us(10);
        gpio_set_level(IMU_SCL_PIN, 1); esp_rom_delay_us(10);
    }
    gpio_set_level(IMU_SDA_PIN, 0); esp_rom_delay_us(10);   // STOP: SDA 0 -> 1 con SCL en 1
    gpio_set_level(IMU_SCL_PIN, 1); esp_rom_delay_us(10);
    gpio_set_level(IMU_SDA_PIN, 1); esp_rom_delay_us(10);
}

static bool i2c_open(void)
{
    if (s_driver) {
        i2c_driver_delete(I2C_PORT);
        s_driver = false;
    }
    bus_clear();
    i2c_config_t cfg = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = IMU_SDA_PIN,
        .scl_io_num       = IMU_SCL_PIN,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = IMU_I2C_HZ,
    };
    if (i2c_param_config(I2C_PORT, &cfg) != ESP_OK) return false;
    if (i2c_driver_install(I2C_PORT, I2C_MODE_MASTER, 0, 0, 0) != ESP_OK) return false;
    s_driver = true;
    return true;
}

static esp_err_t wr(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c_master_write_to_device(I2C_PORT, IMU_I2C_ADDR, b, 2, pdMS_TO_TICKS(20));
}

static esp_err_t rd(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_write_read_device(I2C_PORT, IMU_I2C_ADDR, &reg, 1, buf, n,
                                        pdMS_TO_TICKS(20));
}

static bool mpu_init(void)
{
    uint8_t who = 0;
    if (rd(REG_WHO_AM_I, &who, 1) != ESP_OK) {
        ESP_LOGE(TAG, "no responde en 0x%02X (revisar SDA=%d SCL=%d y alimentacion)",
                 IMU_I2C_ADDR, IMU_SDA_PIN, IMU_SCL_PIN);
        return false;
    }
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X", who);

    if (wr(REG_PWR_MGMT_1, 0x80) != ESP_OK) return false;     // reset
    vTaskDelay(pdMS_TO_TICKS(100));
    if (wr(REG_PWR_MGMT_1, 0x01) != ESP_OK) return false;     // despierta, reloj del giroscopo
    vTaskDelay(pdMS_TO_TICKS(10));
    if (wr(REG_CONFIG, 0x03) != ESP_OK) return false;         // filtro digital 44 Hz
    if (wr(REG_SMPLRT_DIV, 9) != ESP_OK) return false;        // 1 kHz / (1 + 9) = 100 Hz
    if (wr(REG_GYRO_CONFIG, 0x08) != ESP_OK) return false;    // +-500 deg/s
    if (wr(REG_ACCEL_CONFIG, 0x00) != ESP_OK) return false;   // +-2 g
    return true;
}

static bool read_raw(float acc[3], float gyr_dps[3])
{
    uint8_t b[14];
    if (rd(REG_ACCEL_XOUT_H, b, sizeof(b)) != ESP_OK) return false;
    for (int i = 0; i < 3; i++) {
        int16_t a = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
        int16_t g = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
        acc[i]     = a / ACC_LSB_PER_G * GRAVITY;
        gyr_dps[i] = g / GYRO_LSB_PER_DPS;
    }
    return true;
}

// Promedio del giroscopo con el robot quieto = bias a restar
static bool calibrate(void)
{
    float sum[3] = { 0 };
    int n = 0;
    for (int i = 0; i < IMU_CALIB_SAMPLES; i++) {
        float a[3], g[3];
        if (read_raw(a, g)) {
            for (int k = 0; k < 3; k++) sum[k] += g[k];
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (n < IMU_CALIB_SAMPLES / 2) return false;
    for (int k = 0; k < 3; k++) s_bias[k] = sum[k] / n;
    ESP_LOGI(TAG, "bias giroscopo [deg/s]: x=%.2f y=%.2f z=%.2f", s_bias[0], s_bias[1], s_bias[2]);
    return true;
}

static void imu_task(void *arg)
{
    int64_t last_t = 0, last_try = -2000000;
    int fails = 0;

    while (1) {
        int64_t now = esp_timer_get_time();

        if (!s_ok) {
            if (now - last_try > 1000000) {             // reintento cada 1 s
                last_try = now;
                if (i2c_open() && mpu_init() && calibrate()) {
                    s_ok = true;
                    fails = 0;
                    last_t = esp_timer_get_time();
                    ESP_LOGI(TAG, "IMU lista");
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        float a[3], g[3];
        if (!read_raw(a, g)) {
            if (++fails > 20) {                          // ~0.2 s sin respuesta
                s_ok = false;
                ESP_LOGW(TAG, "IMU perdida: reintentando");
            }
            vTaskDelay(pdMS_TO_TICKS(IMU_PERIOD_MS));
            continue;
        }
        fails = 0;

        now = esp_timer_get_time();
        float dt = (now - last_t) / 1e6f;
        last_t = now;
        if (dt > 0.1f) dt = 0.1f;

        float gx = g[0] - s_bias[0];
        float gy = g[1] - s_bias[1];
        float gz = (g[2] - s_bias[2]) * IMU_YAW_SIGN;
        float gz_int = fabsf(gz) < IMU_DEADBAND_DPS ? 0.0f : gz;   // quieto: no deriva

        portENTER_CRITICAL(&s_mux);
        s_yaw = wrap_pi(s_yaw + gz_int * DEG2RAD * dt);
        s_data.ax = a[0];
        s_data.ay = a[1];
        s_data.az = a[2];
        s_data.gx = gx * DEG2RAD;
        s_data.gy = gy * DEG2RAD;
        s_data.gz = gz * DEG2RAD;
        s_data.yaw = s_yaw;
        portEXIT_CRITICAL(&s_mux);

        vTaskDelay(pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}

void imu_init(void)
{
    xTaskCreate(imu_task, "imu", 3072, NULL, 5, NULL);
}

bool imu_get(imu_data_t *out)
{
    if (!s_ok) return false;
    portENTER_CRITICAL(&s_mux);
    *out = s_data;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

void imu_reset_yaw(void)
{
    portENTER_CRITICAL(&s_mux);
    s_yaw = 0.0f;
    portEXIT_CRITICAL(&s_mux);
}