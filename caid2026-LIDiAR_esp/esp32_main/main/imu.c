#include "imu.h"
#include "imu_filter.h"
#include "config.h"

#include <math.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "imu";

// ---------- registros del MPU6050 ----------
#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_GYRO_ZOUT_H  0x47
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

// ±500 °/s: un giro en el lugar llega a ~200 °/s, con ±250 podria saturar.
// Sensibilidad 65.5 LSB por °/s (hoja de datos, tabla 6.1).
#define GYRO_FS_SEL        0x08
#define GYRO_LSB_PER_DPS   65.5f
#define DEG2RAD            0.017453293f

#define STILL_AFTER_US     300000      // 0.3 s sin comando de movimiento = quieto
#define RETRY_PERIOD_US    1000000
#define MAX_READ_ERRORS    10
#define I2C_TIMEOUT_MS     20

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool s_dev_ok;

static portMUX_TYPE   s_lock = portMUX_INITIALIZER_UNLOCKED;
static imu_filter_t   s_filt;
static imu_status_t   s_status = IMU_ABSENT;
static volatile int64_t s_last_motion_us;

// ---------- I2C ----------
static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *out, size_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, out, n, I2C_TIMEOUT_MS);
}

static bool mpu_setup(void)
{
    if (s_dev) {
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    // direccion 0x68 (AD0 a GND, lo normal en el GY-521) o 0x69 (AD0 a VCC)
    uint16_t addr = 0;
    if (i2c_master_probe(s_bus, 0x68, I2C_TIMEOUT_MS) == ESP_OK) {
        addr = 0x68;
    } else if (i2c_master_probe(s_bus, 0x69, I2C_TIMEOUT_MS) == ESP_OK) {
        addr = 0x69;
    } else {
        return false;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = IMU_I2C_HZ,
    };
    if (i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev) != ESP_OK) return false;

    uint8_t who = 0;
    if (reg_read(REG_WHO_AM_I, &who, 1) != ESP_OK) return false;
    // 0x68 = MPU6050 original. Los clones devuelven otros valores (0x70, 0x72, 0x98...)
    // con el mismo mapa de registros del giroscopo: se acepta y se avisa.
    if (who != 0x68) {
        ESP_LOGW(TAG, "WHO_AM_I = 0x%02X (esperado 0x68): probablemente un clon, sigo", who);
    }

    // reset, despues reloj = PLL del giroscopo X (mas estable que el oscilador interno)
    if (reg_write(REG_PWR_MGMT_1, 0x80) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(100));
    if (reg_write(REG_PWR_MGMT_1, 0x01) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(10));
    // filtro pasa bajos digital: 44 Hz (DLPF_CFG = 3), con 4.8 ms de retardo.
    // Saca la vibracion de los motores sin agregar un retardo que moleste al control.
    if (reg_write(REG_CONFIG, 0x03) != ESP_OK) return false;
    // muestreo interno 1 kHz / (1 + 4) = 200 Hz
    if (reg_write(REG_SMPLRT_DIV, 4) != ESP_OK) return false;
    if (reg_write(REG_GYRO_CONFIG, GYRO_FS_SEL) != ESP_OK) return false;

    ESP_LOGI(TAG, "MPU6050 en 0x%02X (SDA=%d SCL=%d, %d kHz): calibrando, NO mover el robot",
             addr, IMU_SDA_PIN, IMU_SCL_PIN, IMU_I2C_HZ / 1000);
    return true;
}

static esp_err_t read_gz(float *gz_rad_s)
{
    uint8_t b[2];
    esp_err_t err = reg_read(REG_GYRO_ZOUT_H, b, 2);
    if (err != ESP_OK) return err;
    int16_t raw = (int16_t)((b[0] << 8) | b[1]);
    *gz_rad_s = IMU_YAW_SIGN * ((float)raw / GYRO_LSB_PER_DPS) * DEG2RAD;
    return ESP_OK;
}

// ---------- tarea ----------
static void imu_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    int64_t t_prev = esp_timer_get_time();
    int64_t last_retry = 0, last_log = 0;
    int errors = 0;
    bool cal_reported = false;

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
        int64_t now = esp_timer_get_time();

        if (!s_dev_ok) {
            if (now - last_retry >= RETRY_PERIOD_US) {
                last_retry = now;
                s_dev_ok = mpu_setup();
                if (s_dev_ok) {
                    portENTER_CRITICAL(&s_lock);
                    float yaw = s_filt.yaw;             // un reinicio no pierde el rumbo
                    imu_filter_reset(&s_filt);
                    s_filt.yaw = yaw;
                    s_status = IMU_CALIBRATING;
                    portEXIT_CRITICAL(&s_lock);
                    cal_reported = false;
                    errors = 0;
                    t_prev = esp_timer_get_time();
                }
            }
            continue;
        }

        float gz;
        if (read_gz(&gz) != ESP_OK) {
            if (++errors >= MAX_READ_ERRORS) {
                ESP_LOGE(TAG, "El MPU6050 dejo de responder (cables SDA/SCL, 3.3 V, GND)");
                s_dev_ok = false;
                portENTER_CRITICAL(&s_lock);
                s_status = IMU_ABSENT;
                portEXIT_CRITICAL(&s_lock);
            }
            continue;
        }
        errors = 0;

        float dt = (float)(now - t_prev) * 1e-6f;
        t_prev = now;
        bool still = (now - s_last_motion_us) > STILL_AFTER_US;

        portENTER_CRITICAL(&s_lock);
        imu_filter_step(&s_filt, gz, dt, still);
        if (s_filt.calibrated) s_status = IMU_OK;
        imu_filter_t f = s_filt;
        portEXIT_CRITICAL(&s_lock);

        if (f.calibrated && !cal_reported) {
            cal_reported = true;
            ESP_LOGI(TAG, "Calibrado: sesgo %.2f °/s%s", f.bias / DEG2RAD,
                     f.cal_forced ? " (el robot se movio durante la calibracion: reiniciar quieto)" : "");
        }
#if IMU_DEBUG
        if (f.calibrated && now - last_log >= 1000000) {
            last_log = now;
            ESP_LOGI(TAG, "yaw %7.1f°  giro %6.1f °/s  sesgo %5.2f °/s%s",
                     f.yaw / DEG2RAD, f.rate / DEG2RAD, f.bias / DEG2RAD, still ? "  (quieto)" : "");
        }
#else
        (void)last_log;
#endif
    }
}

// ---------- API ----------
bool imu_init(void)
{
    imu_filter_reset(&s_filt);
    s_last_motion_us = 0;

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = I2C_NUM_0,
        .sda_io_num        = IMU_SDA_PIN,
        .scl_io_num        = IMU_SCL_PIN,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        // las internas (~45 kΩ) son de respaldo: el GY-521 ya trae pull-ups de 4.7 kΩ
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    s_dev_ok = mpu_setup();
    s_status = s_dev_ok ? IMU_CALIBRATING : IMU_ABSENT;
    if (!s_dev_ok) {
        ESP_LOGE(TAG, "MPU6050 no responde en SDA=%d SCL=%d: reintento cada 1 s",
                 IMU_SDA_PIN, IMU_SCL_PIN);
    }
    // 4096: los ESP_LOG con floats usan bastante pila (ver safety.c)
    xTaskCreate(imu_task, "imu", 4096, NULL, 8, NULL);
    return s_dev_ok;
}

void imu_get(float *yaw_rad, float *rate_rad_s, imu_status_t *status)
{
    portENTER_CRITICAL(&s_lock);
    *yaw_rad    = s_filt.yaw;
    *rate_rad_s = s_filt.rate;
    *status     = s_status;
    portEXIT_CRITICAL(&s_lock);
}

void imu_notify_cmd(float v, float w)
{
    if (fabsf(v) > 1e-3f || fabsf(w) > 1e-3f) {
        s_last_motion_us = esp_timer_get_time();
    }
}
