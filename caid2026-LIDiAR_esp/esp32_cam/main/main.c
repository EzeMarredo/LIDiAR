/*
 * CAID 2026 - ESP32-CAM (AI-Thinker): stream MJPEG por WiFi + servo de la camara
 *
 *   Puerto 80 (control, siempre disponible):
 *     http://<IP>/                         -> pagina con links
 *     http://<IP>/capture                  -> un solo JPEG
 *     http://<IP>/control?var=servo&val=90 -> mueve el servo de la camara (0..180)
 *     http://<IP>/control?var=vflip&val=1  -> ajustes del sensor (los usa camera_node)
 *     http://<IP>/status                   -> estado en JSON
 *   Puerto 81 (video):
 *     http://<IP>:81/stream                -> stream MJPEG (el que consume el nodo ROS 2)
 *
 * El stream va en otro servidor: mientras alguien lo mira, el puerto 80 sigue
 * atendiendo el servo y los ajustes.
 *
 * Servo: GPIO4 -> R2 -> NPN Q1 -> colector con pull-up a 5V -> senal del servo.
 * El transistor INVIERTE la senal, por eso el PWM sale invertido.
 * OJO: en la AI-Thinker el GPIO4 tambien maneja el LED flash; con el PWM invertido
 * queda prendido ~92% del tiempo. Desoldar el LED flash o su resistencia.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "driver/ledc.h"

// ======================= CONFIG =======================
#define WIFI_SSID     "Ingenieria"
#define WIFI_PASSWORD "!fund4cion."

// Servo de la camara
#define SERVO_GPIO      4
#define SERVO_INVERT    1                   // Q1 invierte la senal
#define SERVO_MODE      LEDC_LOW_SPEED_MODE
#define SERVO_TIMER     LEDC_TIMER_1        // el TIMER_0 / CHANNEL_0 los usa la camara (XCLK)
#define SERVO_CHANNEL   LEDC_CHANNEL_1
#define SERVO_FREQ_HZ   50
#define SERVO_RES_BITS  14
#define SERVO_MIN_US    500
#define SERVO_MAX_US    2500
#define SERVO_MIN_DEG   0
#define SERVO_MAX_DEG   180
#define SERVO_HOME_DEG  90
// ======================================================

static const char *TAG = "esp32cam";

// ---------- Pines AI-Thinker ESP32-CAM ----------
#define CAM_PIN_PWDN  32
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK  0
#define CAM_PIN_SIOD  26
#define CAM_PIN_SIOC  27
#define CAM_PIN_D7    35
#define CAM_PIN_D6    34
#define CAM_PIN_D5    39
#define CAM_PIN_D4    36
#define CAM_PIN_D3    21
#define CAM_PIN_D2    19
#define CAM_PIN_D1    18
#define CAM_PIN_D0    5
#define CAM_PIN_VSYNC 25
#define CAM_PIN_HREF  23
#define CAM_PIN_PCLK  22

// ---------- WiFi ----------
static EventGroupHandle_t s_wifi_events;
#define GOT_IP_BIT BIT0

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi desconectado, reintentando...");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "IP: " IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(s_wifi_events, GOT_IP_BIT);
    }
}

static void wifi_connect(void)
{
    s_wifi_events = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {0};
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, WIFI_PASSWORD, sizeof(wifi_config.sta.password) - 1);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE); // sin power save -> menor latencia

    ESP_LOGI(TAG, "Conectando a '%s'...", WIFI_SSID);
    xEventGroupWaitBits(s_wifi_events, GOT_IP_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
}

// ---------- Servo ----------
static int s_servo_deg = SERVO_HOME_DEG;

static void servo_set(int deg)
{
    if (deg < SERVO_MIN_DEG) deg = SERVO_MIN_DEG;
    if (deg > SERVO_MAX_DEG) deg = SERVO_MAX_DEG;
    uint32_t us = SERVO_MIN_US + (uint32_t)deg * (SERVO_MAX_US - SERVO_MIN_US) / 180;
    uint32_t period_us = 1000000 / SERVO_FREQ_HZ;
    uint32_t duty = us * ((1 << SERVO_RES_BITS) - 1) / period_us;
    ledc_set_duty(SERVO_MODE, SERVO_CHANNEL, duty);
    ledc_update_duty(SERVO_MODE, SERVO_CHANNEL);
    s_servo_deg = deg;
}

static void servo_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode      = SERVO_MODE,
        .duty_resolution = SERVO_RES_BITS,
        .timer_num       = SERVO_TIMER,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    ledc_channel_config_t ch = {
        .gpio_num   = SERVO_GPIO,
        .speed_mode = SERVO_MODE,
        .channel    = SERVO_CHANNEL,
        .timer_sel  = SERVO_TIMER,
        .intr_type  = LEDC_INTR_DISABLE,
        .duty       = 0,
        .hpoint     = 0,
        .flags.output_invert = SERVO_INVERT,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
    servo_set(SERVO_HOME_DEG);
    ESP_LOGI(TAG, "Servo en GPIO%d (invertido=%d), %d grados", SERVO_GPIO, SERVO_INVERT, SERVO_HOME_DEG);
}

// ---------- Camara ----------
static esp_err_t init_camera(void)
{
    camera_config_t config = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7,
        .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3,
        .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,
        .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,

        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_JPEG,
        .jpeg_quality = 12,
#if CONFIG_SPIRAM
        .frame_size = FRAMESIZE_VGA, // 640x480
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST, // siempre el frame mas nuevo
#else
        .frame_size = FRAMESIZE_QVGA, // 320x240
        .fb_count = 1,
        .fb_location = CAMERA_FB_IN_DRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
#endif
    };
    return esp_camera_init(&config);
}

// ---------- HTTP: stream (puerto 81) ----------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req)
{
    char part_buf[64];
    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) {
        return res;
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    int64_t t0 = esp_timer_get_time();
    uint32_t frames = 0;

    while (true) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "Fallo al capturar frame");
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, (unsigned)fb->len);
            res = httpd_resp_send_chunk(req, part_buf, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }
        esp_camera_fb_return(fb);

        if (res != ESP_OK) {
            break; // el cliente cerro la conexion
        }

        if (++frames % 60 == 0) {
            int64_t now = esp_timer_get_time();
            ESP_LOGI(TAG, "%.1f fps", 60.0 * 1e6 / (double)(now - t0));
            t0 = now;
        }
    }
    return res;
}

// ---------- HTTP: control (puerto 80) ----------
static esp_err_t capture_handler(httpd_req_t *req)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return res;
}

// Ajustes del sensor: mismos nombres que el ejemplo CameraWebServer de Espressif
static int apply_sensor(sensor_t *s, const char *var, int val)
{
    if (!strcmp(var, "framesize"))      return s->set_framesize(s, (framesize_t)val);
    if (!strcmp(var, "quality"))        return s->set_quality(s, val);
    if (!strcmp(var, "contrast"))       return s->set_contrast(s, val);
    if (!strcmp(var, "brightness"))     return s->set_brightness(s, val);
    if (!strcmp(var, "saturation"))     return s->set_saturation(s, val);
    if (!strcmp(var, "gainceiling"))    return s->set_gainceiling(s, (gainceiling_t)val);
    if (!strcmp(var, "colorbar"))       return s->set_colorbar(s, val);
    if (!strcmp(var, "awb"))            return s->set_whitebal(s, val);
    if (!strcmp(var, "agc"))            return s->set_gain_ctrl(s, val);
    if (!strcmp(var, "aec"))            return s->set_exposure_ctrl(s, val);
    if (!strcmp(var, "hmirror"))        return s->set_hmirror(s, val);
    if (!strcmp(var, "vflip"))          return s->set_vflip(s, val);
    if (!strcmp(var, "awb_gain"))       return s->set_awb_gain(s, val);
    if (!strcmp(var, "agc_gain"))       return s->set_agc_gain(s, val);
    if (!strcmp(var, "aec_value"))      return s->set_aec_value(s, val);
    if (!strcmp(var, "aec2"))           return s->set_aec2(s, val);
    if (!strcmp(var, "dcw"))            return s->set_dcw(s, val);
    if (!strcmp(var, "bpc"))            return s->set_bpc(s, val);
    if (!strcmp(var, "wpc"))            return s->set_wpc(s, val);
    if (!strcmp(var, "raw_gma"))        return s->set_raw_gma(s, val);
    if (!strcmp(var, "lenc"))           return s->set_lenc(s, val);
    if (!strcmp(var, "special_effect")) return s->set_special_effect(s, val);
    if (!strcmp(var, "wb_mode"))        return s->set_wb_mode(s, val);
    if (!strcmp(var, "ae_level"))       return s->set_ae_level(s, val);
    return -2;                            // variable desconocida
}

static esp_err_t control_handler(httpd_req_t *req)
{
    char query[96], var[32], val[16];
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
        httpd_query_key_value(query, "val", val, sizeof(val)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "faltan var y val");
        return ESP_FAIL;
    }
    int v = atoi(val);

    int res;
    if (!strcmp(var, "servo")) {
        servo_set(v);
        res = 0;
        ESP_LOGI(TAG, "servo -> %d", s_servo_deg);
    } else {
        sensor_t *s = esp_camera_sensor_get();
        if (!s) {
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }
        res = apply_sensor(s, var, v);
        if (res == 0) {
            ESP_LOGI(TAG, "%s -> %d", var, v);
        }
    }

    if (res == -2) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "variable desconocida");
        return ESP_FAIL;
    }
    if (res != 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t status_handler(httpd_req_t *req)
{
    char json[256];
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        snprintf(json, sizeof(json),
                 "{\"servo\":%d,\"framesize\":%u,\"quality\":%u,\"brightness\":%d,"
                 "\"contrast\":%d,\"saturation\":%d,\"awb\":%u,\"aec\":%u,\"agc\":%u,"
                 "\"hmirror\":%u,\"vflip\":%u}",
                 s_servo_deg, s->status.framesize, s->status.quality, s->status.brightness,
                 s->status.contrast, s->status.saturation, s->status.awb, s->status.aec,
                 s->status.agc, s->status.hmirror, s->status.vflip);
    } else {
        snprintf(json, sizeof(json), "{\"servo\":%d}", s_servo_deg);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t index_handler(httpd_req_t *req)
{
    static const char html[] =
        "<h2>CAID 2026 ESP32-CAM</h2>"
        "<p><a href=\"/capture\">/capture</a> (un frame)</p>"
        "<p>Stream: <b>http://&lt;IP&gt;:81/stream</b></p>"
        "<p><a href=\"/status\">/status</a></p>"
        "<p>Servo: <a href=\"/control?var=servo&val=0\">0</a> | "
        "<a href=\"/control?var=servo&val=90\">90</a> | "
        "<a href=\"/control?var=servo&val=180\">180</a></p>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, sizeof(html) - 1);
}

static void start_servers(void)
{
    // Puerto 80: control
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    cfg.ctrl_port = 32768;
    cfg.stack_size = 8192;
    cfg.lru_purge_enable = true;

    httpd_uri_t index_uri   = {.uri = "/",        .method = HTTP_GET, .handler = index_handler};
    httpd_uri_t capture_uri = {.uri = "/capture", .method = HTTP_GET, .handler = capture_handler};
    httpd_uri_t control_uri = {.uri = "/control", .method = HTTP_GET, .handler = control_handler};
    httpd_uri_t status_uri  = {.uri = "/status",  .method = HTTP_GET, .handler = status_handler};

    httpd_handle_t ctrl = NULL;
    if (httpd_start(&ctrl, &cfg) == ESP_OK) {
        httpd_register_uri_handler(ctrl, &index_uri);
        httpd_register_uri_handler(ctrl, &capture_uri);
        httpd_register_uri_handler(ctrl, &control_uri);
        httpd_register_uri_handler(ctrl, &status_uri);
        ESP_LOGI(TAG, "Control listo: http://<IP>/control?var=servo&val=90");
    } else {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor de control (puerto 80)");
    }

    // Puerto 81: stream (otro servidor, asi no bloquea el control)
    httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
    scfg.server_port = 81;
    scfg.ctrl_port = 32769;
    scfg.stack_size = 8192;
    scfg.lru_purge_enable = true;

    httpd_uri_t stream_uri = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler};

    httpd_handle_t stream = NULL;
    if (httpd_start(&stream, &scfg) == ESP_OK) {
        httpd_register_uri_handler(stream, &stream_uri);
        ESP_LOGI(TAG, "Stream listo: http://<IP>:81/stream");
    } else {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor de stream (puerto 81)");
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    esp_err_t err = init_camera();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Fallo init camara: %s", esp_err_to_name(err));
        return;
    }

    servo_init();          // despues de la camara: la camara ya tomo el LEDC TIMER_0 / CHANNEL_0
    wifi_connect();
    start_servers();
}