/*
 * CAID 2026 - ESP32-CAM (AI-Thinker): stream MJPEG por WiFi + servo de la camara
 *
 *   http://<IP>:81/stream -> stream MJPEG (el que consume el nodo ROS 2)
 *   http://<IP>/capture   -> un solo JPEG (para probar en el navegador)
 *   http://<IP>/control?var=<nombre>&val=<entero> -> cambia un ajuste del sensor
 *   http://<IP>/control?var=servo&val=<0..180> -> gira la camara (izquierda-derecha);
 *                            va con rampa a SERVO_SPEED_DPS (la PC estima el angulo)
 *   http://<IP>/status    -> ajustes actuales en JSON (incluye servo y servo_target)
 *   /control?var=wb_r|wb_g|wb_b&val=<0..4095> -> balance de blancos con
 *                            ganancias fijas (1024 = x1.0), solo OV3660/OV5640
 *   http://<IP>/          -> pagina con links
 *
 * Por que DOS servidores: el handler de /stream es un bucle infinito y el
 * servidor HTTP de ESP-IDF atiende las peticiones de a una por tarea. Con un
 * solo servidor, mientras alguien mira el stream no se puede usar /control.
 * El stream va en el puerto 81 y lo demas en el 80 (igual que el ejemplo
 * CameraWebServer de Espressif).
 *
 * Servo: GPIO13 directo a la senal del servo (sin transistor: PWM sin invertir).
 * Esta debajo de la camara: al girar no se cruza en la imagen. (En la AI-Thinker el
 * GPIO13 es del lector de tarjeta SD, que no se usa.)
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
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "mdns.h"

// ======================= CONFIG =======================
// Red WiFi: main/wifi_secrets.h (esta en .gitignore, las claves no van a git):
//     #define WIFI_SSID     "MiRed"
//     #define WIFI_PASSWORD "MiClave"
//     #define CAM_HOSTNAME  "lidiar-cam"   // opcional: nombre mDNS (<nombre>.local)
//     #define CAM_STATIC_IP "192.168.1.60" // opcional: IP fija ("" = DHCP)
//     #define CAM_GATEWAY   "192.168.1.1"
//     #define CAM_NETMASK   "255.255.255.0"
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#error "Falta main/wifi_secrets.h con WIFI_SSID y WIFI_PASSWORD (ver comentario arriba)"
#endif

// Nombre en la red por mDNS: la PC encuentra la camara como <CAM_HOSTNAME>.local
// sin importar que IP le de el DHCP del router (casa, Fundacion, competencia).
#ifndef CAM_HOSTNAME
#define CAM_HOSTNAME "lidiar-cam"
#endif

// IP fija (opcional, en wifi_secrets.h). "" = DHCP.
#ifndef CAM_STATIC_IP
#define CAM_STATIC_IP ""
#endif
#ifndef CAM_GATEWAY
#define CAM_GATEWAY "192.168.1.1"
#endif
#ifndef CAM_NETMASK
#define CAM_NETMASK "255.255.255.0"
#endif

// Orientacion de la imagen segun como quedo montada la camara.
// Verificar con una flecha: una flecha que apunta a la IZQUIERDA del robot
// tiene que verse apuntando a la izquierda en /capture.
#define CAM_VFLIP   0
#define CAM_HMIRROR 0

// Servo de la camara (gira izquierda-derecha)
#define SERVO_GPIO       13
#define SERVO_INVERT     0                   // directo (1 si pasa por un transistor inversor)
#define SERVO_MODE       LEDC_LOW_SPEED_MODE
#define SERVO_TIMER      LEDC_TIMER_1        // TIMER_0 / CHANNEL_0 los usa la camara (XCLK)
#define SERVO_CHANNEL    LEDC_CHANNEL_1
#define SERVO_FREQ_HZ    50
#define SERVO_RES_BITS   14
#define SERVO_MIN_US     500
#define SERVO_MAX_US     2500
#define SERVO_HOME_DEG   140                 // camara mirando al frente (en el panel: 50)
// Rampa: la camara gira a esta velocidad (no al maximo del servo). Asi la imagen no
// sale movida y la PC sabe en que angulo esta (caid_camera: pan.speed_dps, igual).
#define SERVO_SPEED_DPS  180
#define SERVO_STEP_MS    20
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
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED)
    {
        // reason 15 (4WAY_HANDSHAKE_TIMEOUT) o 204 (HANDSHAKE_TIMEOUT) suele ser clave
        // distinta a la del router; 200/201 (beacon / AP no encontrado), senal o alimentacion
        wifi_event_sta_disconnected_t *d = (wifi_event_sta_disconnected_t *)data;
        ESP_LOGW(TAG, "WiFi desconectado (reason %d, rssi %d), reintentando...",
                 d->reason, d->rssi);
        esp_wifi_connect(); // reintenta siempre
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        wifi_ap_record_t ap;
        int rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
        ESP_LOGI(TAG, "IP: " IPSTR "  (RSSI %d dBm, canal %d)", IP2STR(&e->ip_info.ip), rssi,
                 rssi ? ap.primary : 0);
        xEventGroupSetBits(s_wifi_events, GOT_IP_BIT);
    }
}

// ---------- mDNS ----------
// Responde a las consultas multicast "quien es <CAM_HOSTNAME>.local?" con la IP
// actual. En la PC lo resuelve avahi (Ubuntu lo trae instalado), asi que
// camera_node puede usar http://lidiar-cam.local:81/stream en cualquier red.
// Limite: algunas redes bloquean el multicast entre clientes; ahi se vuelve a
// poner la IP (la imprime este log) en caid_params.yaml.
static void start_mdns(void)
{
    esp_err_t err = mdns_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "mDNS no inicio: %s (usar la IP)", esp_err_to_name(err));
        return;
    }
    mdns_hostname_set(CAM_HOSTNAME);
    mdns_instance_name_set("LIDiAR ESP32-CAM");
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    ESP_LOGI(TAG, "mDNS: %s.local", CAM_HOSTNAME);
}

static void wifi_connect(void)
{
    s_wifi_events = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta = esp_netif_create_default_wifi_sta();
    // IP fija si wifi_secrets.h define CAM_STATIC_IP (red LIDIAR: 192.168.1.60, fuera
    // del rango DHCP 100-199): la PC la encuentra siempre en la misma IP aunque mDNS no
    // resuelva. Con CAM_STATIC_IP "" o sin definir, el router le da una por DHCP.
    if (strlen(CAM_STATIC_IP) > 0)
    {
        esp_netif_ip_info_t ip = {0};
        ip.ip.addr      = esp_ip4addr_aton(CAM_STATIC_IP);
        ip.gw.addr      = esp_ip4addr_aton(CAM_GATEWAY);
        ip.netmask.addr = esp_ip4addr_aton(CAM_NETMASK);
        esp_netif_dhcpc_stop(sta);
        ESP_ERROR_CHECK(esp_netif_set_ip_info(sta, &ip));
        ESP_LOGI(TAG, "IP fija %s (gateway %s)", CAM_STATIC_IP, CAM_GATEWAY);
    }
    start_mdns();   // antes de conectar: se activa solo cuando la interfaz obtiene IP

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {0};
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, WIFI_PASSWORD, sizeof(wifi_config.sta.password) - 1);
    // En una red con varios access points del mismo nombre (facultad, sede), el
    // escaneo por defecto (FAST_SCAN) se conecta al PRIMERO que encuentra, que
    // puede ser uno lejano. Escaneando todos los canales y ordenando por senal
    // elige el de mayor RSSI.
    wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE); // sin power save -> menor latencia
    // 11 dBm (unidades de 0.25 dBm), igual que la ESP principal: a potencia maxima
    // el pico de corriente de la ESP32-CAM hacia fallar el handshake WPA2 (reason 15)
    esp_wifi_set_max_tx_power(44);

    ESP_LOGI(TAG, "Conectando a '%s'...", WIFI_SSID);
    xEventGroupWaitBits(s_wifi_events, GOT_IP_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
}

// ---------- Servo ----------
static portMUX_TYPE s_servo_mux = portMUX_INITIALIZER_UNLOCKED;
static float s_servo_deg = SERVO_HOME_DEG;      // angulo actual (rampa)
static int   s_servo_target = SERVO_HOME_DEG;

static void servo_write(float deg)
{
    uint32_t us = SERVO_MIN_US + (uint32_t)(deg * (SERVO_MAX_US - SERVO_MIN_US) / 180.0f);
    uint32_t period_us = 1000000 / SERVO_FREQ_HZ;
    uint32_t duty = (uint32_t)((uint64_t)us * ((1 << SERVO_RES_BITS) - 1) / period_us);
    ledc_set_duty(SERVO_MODE, SERVO_CHANNEL, duty);
    ledc_update_duty(SERVO_MODE, SERVO_CHANNEL);
}

static void servo_set_target(int deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    portENTER_CRITICAL(&s_servo_mux);
    s_servo_target = deg;
    portEXIT_CRITICAL(&s_servo_mux);
}

static void servo_task(void *arg)
{
    const float step = SERVO_SPEED_DPS * SERVO_STEP_MS / 1000.0f;
    float last = -1.0f;
    while (1) {
        portENTER_CRITICAL(&s_servo_mux);
        float d = (float)s_servo_target - s_servo_deg;
        s_servo_deg += d > step ? step : (d < -step ? -step : d);
        float now = s_servo_deg;
        portEXIT_CRITICAL(&s_servo_mux);
        if (now != last) {
            servo_write(now);
            last = now;
        }
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));
    }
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
    servo_write(SERVO_HOME_DEG);
    xTaskCreate(servo_task, "servo", 2048, NULL, 4, NULL);
    ESP_LOGI(TAG, "Servo en GPIO%d (invertido=%d), %d grados, rampa %d deg/s", SERVO_GPIO,
             SERVO_INVERT, SERVO_HOME_DEG, SERVO_SPEED_DPS);
}

// ---------- Camara ----------
static esp_err_t init_camera(void)
{
    // El driver arma la interrupcion de VSYNC (cam_init) ANTES de crear la cola
    // de eventos que usa esa interrupcion (cam_config). Un flanco de VSYNC en ese
    // intervalo termina en "assert failed: xQueueGenericSendFromISR (pxQueue)" y
    // la placa se reinicia en bucle. Pasa cuando el sensor sigue sacando cuadros
    // de antes del reinicio: un reset del ESP32 no le corta la alimentacion a la
    // camara. Con PWDN en alto el sensor se detiene y VSYNC queda quieta; el
    // probe del driver (despues de cam_init) lo vuelve a encender.
    gpio_reset_pin(CAM_PIN_PWDN);
    gpio_set_direction(CAM_PIN_PWDN, GPIO_MODE_OUTPUT);
    gpio_set_level(CAM_PIN_PWDN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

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
        // Por defecto el buffer de un JPEG es ancho*alto/5 = 60 KB. Una escena con
        // mucho detalle o mucho ruido (ganancia alta) comprime peor, no entra, y
        // el driver tira el cuadro ("cam_hal: FB-OVF") -> caen los fps. Hay 4 MB
        // de PSRAM: 128 KB por buffer sobra.
        .jpeg_buffer_size = 128 * 1024,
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
    ESP_LOGI(TAG, "Sensor PID 0x%04x", s->id.PID); // 0x3660 = OV3660, 0x26 = OV2640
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

// ---------- Balance de blancos con ganancias fijas ----------
// El AWB automatico estima la luz con los pixeles "casi blancos" de la escena:
// con una hoja blanca en cuadro acierta, sin nada blanco se equivoca y la imagen
// cambia de color segun lo que mire. Los modos fijos (wb_mode 1-4) cargan
// ganancias genericas de Omnivision, que no son las de este modulo (lente y
// filtro IR) ni las de esta luz. Con wb_r/wb_g/wb_b se cargan las ganancias
// medidas con una hoja blanca (wb_tool.py) y quedan fijas.
// Registros del OV3660 (mismo mapa que el OV5640): 0x3400/0x3402/0x3404 =
// ganancia R/G/B de 12 bits (0x400 = x1.0); 0x3406 bit0 = 1 -> el sensor usa
// estas ganancias en vez de las del AWB. 'awb' (ISP) tiene que quedar en 1:
// es el bloque que aplica las ganancias.
#define WB_REG_MANUAL 0x3406
#define WB_REG_R      0x3400
#define WB_REG_G      0x3402
#define WB_REG_B      0x3404

static bool wb_regs_ok(sensor_t *s)
{
    return s->id.PID == OV3660_PID || s->id.PID == OV5640_PID;
}

static int set_wb_gain(sensor_t *s, int reg, int val)
{
    if (!wb_regs_ok(s) || val < 0 || val > 0xFFF)
    {
        return -1;
    }
    if (s->set_reg(s, WB_REG_MANUAL, 0x01, 1) != 0)
    {
        return -1;
    }
    return s->set_reg(s, reg, 0xFFF, val) == 0 ? 0 : -1;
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
    if (!strcmp(var, "wb_r")) return set_wb_gain(s, WB_REG_R, val);       // 0..4095, 1024 = x1.0
    if (!strcmp(var, "wb_g")) return set_wb_gain(s, WB_REG_G, val);
    if (!strcmp(var, "wb_b")) return set_wb_gain(s, WB_REG_B, val);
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
    if (!strcmp(var, "servo"))                  // no es un ajuste del sensor
    {
        servo_set_target(val);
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
    char json[700];
    wifi_ap_record_t ap;
    int rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
    // ganancias de balance en los registros (-1 si el sensor no es OV3660/OV5640)
    int wb_manual = -1, wb_r = -1, wb_g = -1, wb_b = -1;
    if (wb_regs_ok(s))
    {
        wb_manual = s->get_reg(s, WB_REG_MANUAL, 0x01);
        wb_r = s->get_reg(s, WB_REG_R, 0xFFF);
        wb_g = s->get_reg(s, WB_REG_G, 0xFFF);
        wb_b = s->get_reg(s, WB_REG_B, 0xFFF);
    }
    int n = snprintf(json, sizeof(json),
                     "{\"quality\":%u,\"brightness\":%d,\"contrast\":%d,\"saturation\":%d,"
                     "\"awb\":%u,\"awb_gain\":%u,\"wb_mode\":%u,\"aec\":%u,\"aec2\":%u,"
                     "\"ae_level\":%d,\"aec_value\":%u,\"agc\":%u,\"agc_gain\":%u,"
                     "\"gainceiling\":%u,\"hmirror\":%u,\"vflip\":%u,\"lenc\":%u,"
                     "\"bpc\":%u,\"wpc\":%u,\"raw_gma\":%u,\"dcw\":%u,"
                     "\"wb_manual\":%d,\"wb_r\":%d,\"wb_g\":%d,\"wb_b\":%d,\"rssi\":%d,"
                     "\"servo\":%d,\"servo_target\":%d}",
                     st->quality, st->brightness, st->contrast, st->saturation,
                     st->awb, st->awb_gain, st->wb_mode, st->aec, st->aec2,
                     st->ae_level, st->aec_value, st->agc, st->agc_gain,
                     st->gainceiling, st->hmirror, st->vflip, st->lenc,
                     st->bpc, st->wpc, st->raw_gma, st->dcw,
                     wb_manual, wb_r, wb_g, wb_b, rssi,
                     (int)(s_servo_deg + 0.5f), s_servo_target);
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
        ESP_LOGI(TAG, "Listo: http://%s.local:81/stream  (o http://<IP>:81/stream)  |  control en :80/control", CAM_HOSTNAME);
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
