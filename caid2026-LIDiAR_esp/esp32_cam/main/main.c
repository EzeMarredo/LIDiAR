/*
 * CAID 2026 - ESP32-CAM (AI-Thinker): stream MJPEG por WiFi + servo de la camara
 *
 *   http://<IP>:81/stream -> stream MJPEG (el que consume el nodo ROS 2)
 *   http://<IP>/capture   -> un solo JPEG (para probar en el navegador)
 *   http://<IP>/control?var=<nombre>&val=<entero> -> cambia un ajuste del sensor
 *   http://<IP>/control?var=servo&val=<0..180>    -> mueve el servo de la camara
 *   http://<IP>/status    -> ajustes actuales en JSON
 *   http://<IP>/          -> pagina con links
 *
 * Por que DOS servidores: el handler de /stream es un bucle infinito y el
 * servidor HTTP de ESP-IDF atiende las peticiones de a una por tarea. Con un
 * solo servidor, mientras alguien mira el stream no se puede usar /control.
 * El stream va en el puerto 81 y lo demas en el 80 (igual que el ejemplo
 * CameraWebServer de Espressif).
 *
 * Servo: GPIO4 -> R2 (4K7) -> base del NPN Q1 -> colector con pull-up a 5 V
 * (PWMGiro, conector P1). El transistor INVIERTE la senal: el PWM sale invertido.
 * OJO: en la AI-Thinker el GPIO4 tambien maneja el LED flash, que con el PWM
 * invertido queda prendido casi todo el tiempo. Desoldar el LED o su resistencia.
 */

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
#include "lwip/ip4_addr.h"

// ======================= CONFIG =======================
// Red WiFi (y, opcionalmente, IP fija) para cada red: crear main/wifi_secrets.h con
//     #define WIFI_SSID         "MiRed"
//     #define WIFI_PASSWORD     "MiClave"
//   y, si se quiere IP fija en esa red:
//     #define CAM_USE_STATIC_IP 1
//     #define CAM_STATIC_IP     "172.16.0.245"
//     #define CAM_STATIC_GW     "172.16.0.1"
//     #define CAM_STATIC_MASK   "255.255.255.0"
// Ese archivo esta en .gitignore. Si no existe, se usa la red de la Fundacion con DHCP.
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif

#ifndef WIFI_SSID
#define WIFI_SSID     "Ingenieria"
#define WIFI_PASSWORD "!fund4cion."
#endif

// IP fija OPCIONAL: si wifi_secrets.h no la define, usa DHCP (la IP que le de la red)
#ifndef CAM_USE_STATIC_IP
#define CAM_USE_STATIC_IP 0
#endif
#ifndef CAM_STATIC_IP
#define CAM_STATIC_IP     "0.0.0.0"
#endif
#ifndef CAM_STATIC_GW
#define CAM_STATIC_GW     "0.0.0.0"
#endif
#ifndef CAM_STATIC_MASK
#define CAM_STATIC_MASK   "255.255.255.0"
#endif

// Orientacion de la imagen segun como quedo montada la camara.
// Verificar con una flecha: una flecha que apunta a la IZQUIERDA del robot
// tiene que verse apuntando a la izquierda en /capture.
#define CAM_VFLIP   0
#define CAM_HMIRROR 0

// Servo de la camara
#define SERVO_GPIO      4
#define SERVO_INVERT    1                   // el transistor Q1 invierte la senal
#define SERVO_MODE      LEDC_LOW_SPEED_MODE
#define SERVO_TIMER     LEDC_TIMER_1        // TIMER_0 / CHANNEL_0 los usa la camara (XCLK)
#define SERVO_CHANNEL   LEDC_CHANNEL_1
#define SERVO_FREQ_HZ   50
#define SERVO_RES_BITS  14
#define SERVO_MIN_US    500
#define SERVO_MAX_US    2500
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

// ---------- Servo ----------
static int s_servo_deg = SERVO_HOME_DEG;

static void servo_set(int deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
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
    ESP_LOGI(TAG, "Servo en GPIO%d (invertido=%d), %d grados", SERVO_GPIO, SERVO_INVERT,
             SERVO_HOME_DEG);
}

// ---------- WiFi ----------
static EventGroupHandle_t s_wifi_events;
#define GOT_IP_BIT     BIT0
#define CONNECTED_BIT  BIT1

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED)
    {
        xEventGroupSetBits(s_wifi_events, CONNECTED_BIT);
    }
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED)
    {
        xEventGroupClearBits(s_wifi_events, CONNECTED_BIT);
        ESP_LOGW(TAG, "WiFi desconectado, reintentando...");
        esp_wifi_connect(); // reintenta siempre
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
    {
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
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();

#if CAM_USE_STATIC_IP
    // IP fija: se apaga el DHCP y se carga la direccion a mano
    esp_netif_dhcpc_stop(netif);
    esp_netif_ip_info_t ip = {0};
    ip.ip.addr      = ipaddr_addr(CAM_STATIC_IP);
    ip.gw.addr      = ipaddr_addr(CAM_STATIC_GW);
    ip.netmask.addr = ipaddr_addr(CAM_STATIC_MASK);
    ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip));
    ESP_LOGI(TAG, "IP fija: %s", CAM_STATIC_IP);
#else
    (void)netif;
    ESP_LOGI(TAG, "IP por DHCP (la asigna la red)");
#endif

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
#if CAM_USE_STATIC_IP
    // con IP fija no hay evento GOT_IP: alcanza con estar asociado a la red
    xEventGroupWaitBits(s_wifi_events, CONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
    ESP_LOGI(TAG, "IP: %s (fija)", CAM_STATIC_IP);
#else
    xEventGroupWaitBits(s_wifi_events, GOT_IP_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
#endif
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
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK)
    {
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
    s->set_lenc(s, 1); // correccion de vineteado (bordes oscuros de la lente)
    // Exposicion y balance de blancos arrancan en AUTOMATICO. Se fijan desde
    // la PC con /control (el nodo caid_camera lo hace solo al arrancar, con
    // los valores del YAML), asi se calibran con la luz de la sede sin flashear.
    return ESP_OK;
}

// ---------- HTTP ----------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req)
{
    char part_buf[64];
    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK)
    {
        return res;
    }

    int64_t t0 = esp_timer_get_time();
    uint32_t frames = 0;

    while (true)
    {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb)
        {
            ESP_LOGE(TAG, "Fallo al capturar frame");
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK)
        {
            size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, (unsigned)fb->len);
            res = httpd_resp_send_chunk(req, part_buf, hlen);
        }
        if (res == ESP_OK)
        {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }
        esp_camera_fb_return(fb);

        if (res != ESP_OK)
        {
            break; // el cliente cerro la conexion
        }

        if (++frames % 60 == 0)
        {
            int64_t now = esp_timer_get_time();
            ESP_LOGI(TAG, "%.1f fps", 60.0 * 1e6 / (double)(now - t0));
            t0 = now;
        }
    }
    return res;
}

static esp_err_t capture_handler(httpd_req_t *req)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb)
    {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return res;
}

// Aplica un ajuste del sensor. Devuelve 0 si salio bien, -1 si el sensor lo
// rechazo, -2 si el nombre no existe.
static int apply_setting(sensor_t *s, const char *var, int val)
{
    if (!strcmp(var, "quality")) return s->set_quality(s, val);           // 4-63, menor = mejor
    if (!strcmp(var, "brightness")) return s->set_brightness(s, val);     // -2..2
    if (!strcmp(var, "contrast")) return s->set_contrast(s, val);         // -2..2
    if (!strcmp(var, "saturation")) return s->set_saturation(s, val);     // -2..2
    if (!strcmp(var, "awb")) return s->set_whitebal(s, val);              // balance de blancos auto 0/1
    if (!strcmp(var, "awb_gain")) return s->set_awb_gain(s, val);         // 0/1
    if (!strcmp(var, "wb_mode")) return s->set_wb_mode(s, val);           // 0 auto,1 sol,2 nublado,3 oficina,4 casa
    if (!strcmp(var, "aec")) return s->set_exposure_ctrl(s, val);         // exposicion auto 0/1
    if (!strcmp(var, "aec2")) return s->set_aec2(s, val);                 // AEC por DSP 0/1
    if (!strcmp(var, "ae_level")) return s->set_ae_level(s, val);         // -2..2
    if (!strcmp(var, "aec_value")) return s->set_aec_value(s, val);       // 0..1200, exposicion manual
    if (!strcmp(var, "agc")) return s->set_gain_ctrl(s, val);             // ganancia auto 0/1
    if (!strcmp(var, "agc_gain")) return s->set_agc_gain(s, val);         // 0..30, ganancia manual
    if (!strcmp(var, "gainceiling")) return s->set_gainceiling(s, (gainceiling_t)val); // 0..6
    if (!strcmp(var, "hmirror")) return s->set_hmirror(s, val);
    if (!strcmp(var, "vflip")) return s->set_vflip(s, val);
    if (!strcmp(var, "lenc")) return s->set_lenc(s, val);
    if (!strcmp(var, "bpc")) return s->set_bpc(s, val);
    if (!strcmp(var, "wpc")) return s->set_wpc(s, val);
    if (!strcmp(var, "raw_gma")) return s->set_raw_gma(s, val);
    if (!strcmp(var, "dcw")) return s->set_dcw(s, val);
    return -2;
}

static esp_err_t control_handler(httpd_req_t *req)
{
    char query[128], var[32], val_str[16];
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
        httpd_query_key_value(query, "val", val_str, sizeof(val_str)) != ESP_OK)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "uso: /control?var=<nombre>&val=<entero>");
        return ESP_FAIL;
    }
    int val = atoi(val_str);

    // el servo no es un ajuste del sensor: se atiende aparte
    if (!strcmp(var, "servo"))
    {
        servo_set(val);
        ESP_LOGI(TAG, "control: servo = %d", s_servo_deg);
        return httpd_resp_sendstr(req, "ok");
    }

    int r = apply_setting(esp_camera_sensor_get(), var, val);
    if (r == -2)
    {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "ajuste desconocido");
        return ESP_FAIL;
    }
    if (r != 0)
    {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "control: %s = %d", var, val);
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t status_handler(httpd_req_t *req)
{
    sensor_t *s = esp_camera_sensor_get();
    camera_status_t *st = &s->status;
    char json[560];
    int n = snprintf(json, sizeof(json),
                     "{\"servo\":%d,"
                     "\"quality\":%u,\"brightness\":%d,\"contrast\":%d,\"saturation\":%d,"
                     "\"awb\":%u,\"awb_gain\":%u,\"wb_mode\":%u,\"aec\":%u,\"aec2\":%u,"
                     "\"ae_level\":%d,\"aec_value\":%u,\"agc\":%u,\"agc_gain\":%u,"
                     "\"gainceiling\":%u,\"hmirror\":%u,\"vflip\":%u,\"lenc\":%u,"
                     "\"bpc\":%u,\"wpc\":%u,\"raw_gma\":%u,\"dcw\":%u}",
                     s_servo_deg,
                     st->quality, st->brightness, st->contrast, st->saturation,
                     st->awb, st->awb_gain, st->wb_mode, st->aec, st->aec2,
                     st->ae_level, st->aec_value, st->agc, st->agc_gain,
                     st->gainceiling, st->hmirror, st->vflip, st->lenc,
                     st->bpc, st->wpc, st->raw_gma, st->dcw);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, n);
}

static esp_err_t index_handler(httpd_req_t *req)
{
    static const char html[] =
        "<h2>CAID 2026 ESP32-CAM</h2>"
        "<p><a href=\"/capture\">/capture</a> (un frame)</p>"
        "<p>Stream MJPEG: puerto 81, ruta /stream</p>"
        "<p><a href=\"/status\">/status</a> (ajustes actuales)</p>"
        "<p>/control?var=awb&amp;val=0 (cambiar un ajuste)</p>"
        "<p>Servo: <a href=\"/control?var=servo&amp;val=0\">0</a> | "
        "<a href=\"/control?var=servo&amp;val=90\">90</a> | "
        "<a href=\"/control?var=servo&amp;val=180\">180</a></p>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, sizeof(html) - 1);
}

static void start_server(void)
{
    // Servidor 1 (puerto 80): pagina, captura, control y estado
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.lru_purge_enable = true;
    // Cada servidor reserva sockets de lwIP; con los dos servidores en 7 (el
    // valor por defecto) se pasa del limite y aparece "error in accept (23)".
    config.max_open_sockets = 4;

    httpd_uri_t index_uri = {.uri = "/", .method = HTTP_GET, .handler = index_handler};
    httpd_uri_t capture_uri = {.uri = "/capture", .method = HTTP_GET, .handler = capture_handler};
    httpd_uri_t control_uri = {.uri = "/control", .method = HTTP_GET, .handler = control_handler};
    httpd_uri_t status_uri = {.uri = "/status", .method = HTTP_GET, .handler = status_handler};
    httpd_uri_t stream_uri = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler};

    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK)
    {
        httpd_register_uri_handler(server, &index_uri);
        httpd_register_uri_handler(server, &capture_uri);
        httpd_register_uri_handler(server, &control_uri);
        httpd_register_uri_handler(server, &status_uri);
    }
    else
    {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor HTTP (80)");
    }

    // Servidor 2 (puerto 81): solo el stream, para que no bloquee al primero
    config.server_port = 81;
    config.ctrl_port += 1; // cada servidor necesita su propio puerto de control interno
    // El handler del stream es un bucle: atiende UN cliente a la vez. Mas
    // conexiones solo ocuparian sockets esperando.
    config.max_open_sockets = 2;
    httpd_handle_t stream_server = NULL;
    if (httpd_start(&stream_server, &config) == ESP_OK)
    {
        httpd_register_uri_handler(stream_server, &stream_uri);
        ESP_LOGI(TAG, "Listo: http://<IP>:81/stream  |  control en http://<IP>/control");
    }
    else
    {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor del stream (81)");
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    esp_err_t err = init_camera();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Fallo init camara: %s", esp_err_to_name(err));
        return;
    }

    servo_init();   // despues de la camara: ella ya tomo el LEDC TIMER_0 / CHANNEL_0
    wifi_connect();
    start_server();
}