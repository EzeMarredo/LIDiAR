#include <math.h>
#include <stdbool.h>
#include "ultrasonic.h"
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_err.h"
#include "esp_log.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"

// TRIG compartido (G4): cada pulso dispara LOS TRES sensores a la vez, asi que se
// miden los tres en el mismo ciclo (no hay forma de dispararlos por separado).
//
// Ciclo:
//   1. esperar a que ningun ECHO siga en alto (un HC-SR04 sin eco lo deja en alto
//      ~38 ms o mas; si se dispara antes, el sensor ignora el pulso y se mide basura)
//   2. pulso de TRIG
//   3. esperar US_CYCLE_MS y leer el ancho del eco de cada sensor
//
// La ISR lee el NIVEL del pin (registro directo, seguro en IRAM) para saber si
// es subida o bajada: un flanco de ruido no desfasa las mediciones siguientes.
// Si un pin cambia demasiadas veces en un ciclo (ECHO flotando, sensor ausente o
// mal alimentado) la medicion se descarta.

#ifndef US_CYCLE_MS
#define US_CYCLE_MS     60       // >= 38 ms (eco "sin objeto" del HC-SR04)
#endif
#ifndef US_MIN_CM
#define US_MIN_CM       2.0f     // el HC-SR04 no mide menos: un pulso mas corto es ruido
#endif
#ifndef US_JUMP_CM
#define US_JUMP_CM      8.0f
#endif
#ifndef US_CONFIRM_CM
#define US_CONFIRM_CM   4.0f
#endif
#define US_MAX_HOLDS    3        // saltos sin confirmar seguidos: se acepta el ultimo igual

#define US_DEBUG        1        // 1: imprime los anchos crudos de eco 1 vez por segundo
#define MAX_SAMPLES     9
#define ECHO_MAX_US     30000    // eco mas largo que esto = nada adelante
#define BUSY_WAIT_MS    100      // espera maxima a que los ECHO bajen antes de disparar
#define MAX_EDGES       2        // una medicion valida tiene 1 subida + 1 bajada

static const char *TAG = "ultrasonic";

static const gpio_num_t s_echo[US_COUNT] = { US_FRONT_ECHO, US_LEFT_ECHO, US_RIGHT_ECHO };

static volatile int64_t  s_rise_us[US_COUNT];
static volatile uint32_t s_width_us[US_COUNT];
static volatile bool     s_done[US_COUNT];
static volatile uint8_t  s_edges[US_COUNT];
static volatile float    s_dist[US_COUNT] = { -1.0f, -1.0f, -1.0f };
static volatile int64_t  s_stamp_us = 0;     // fin del ultimo ciclo de medicion
static volatile uint32_t s_cycles = 0;       // ciclos de medicion terminados

// ---------- filtro de saltos (eco cruzado entre sensores, ecos sueltos) ----------
// Con el TRIG compartido los tres sensores emiten a la vez y uno puede recibir el
// eco de otro: en la pista el derecho alternaba entre su pared (1.24 m) y lo que
// media el izquierdo (0.67 m), y la mediana de 3 no lo saca (alterna ella tambien).
// Una lectura que salta mas de US_JUMP_CM respecto de la ultima aceptada queda
// "pendiente": vale recien si la siguiente cae a menos de US_CONFIRM_CM de ella
// (un cambio real, como una abertura, se repite; un eco cruzado alterna). Retrasa
// los cambios reales un ciclo (~65 ms). Un salto que ademas coincide con lo que
// midio OTRO sensor en el mismo disparo (la firma del eco cruzado) necesita dos
// confirmaciones. Si salta US_MAX_HOLDS veces seguidas sin confirmarse (girando
// rapido, todo cambia), se acepta igual para no quedar viejo.
#define US_XTALK_CM     3.0f     // "coincide con otro sensor"

typedef struct {
    float last;      // ultima aceptada [cm], < 0 = ninguna
    float pending;   // salto esperando confirmacion [cm], < 0 = ninguno
    int   confirms;  // lecturas que lo confirmaron
    int   need;      // confirmaciones necesarias (1, o 2 si parece eco cruzado)
    int   holds;     // lecturas rechazadas seguidas
} jump_filter_t;

static void jump_reset(jump_filter_t *f, float cm)
{
    f->last = cm;
    f->pending = -1.0f;
    f->confirms = f->holds = 0;
}

// devuelve true si la lectura cm se acepta; xtalk: coincide con otro sensor
static bool jump_accept(jump_filter_t *f, float cm, bool xtalk)
{
    if (f->last < 0.0f || fabsf(cm - f->last) <= US_JUMP_CM) {
        jump_reset(f, cm);
        return true;
    }
    if (++f->holds > US_MAX_HOLDS) {
        jump_reset(f, cm);
        return true;
    }
    if (f->pending >= 0.0f && fabsf(cm - f->pending) <= US_CONFIRM_CM) {
        if (++f->confirms >= f->need) {
            jump_reset(f, cm);
            return true;
        }
    } else {
        f->confirms = 0;
        f->need = xtalk ? 2 : 1;
    }
    f->pending = cm;
    return false;
}

static inline int read_level(gpio_num_t pin)
{
    return pin < 32 ? (REG_READ(GPIO_IN_REG) >> pin) & 1
                    : (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1;
}

static void IRAM_ATTR echo_isr(void *arg)
{
    uintptr_t i = (uintptr_t)arg;
    int64_t t = esp_timer_get_time();

    if (s_edges[i] < 255) s_edges[i]++;
    if (read_level(s_echo[i])) {
        s_rise_us[i] = t;                                   // subida: empieza el eco
    } else if (s_rise_us[i] > 0 && !s_done[i]) {
        s_width_us[i] = (uint32_t)(t - s_rise_us[i]);       // bajada: termina el eco
        s_done[i] = true;
    }
}

static float median(float *buf, size_t n)
{
    for (size_t i = 1; i < n; i++) {   // insertion sort
        float x = buf[i];
        size_t j = i;
        while (j > 0 && buf[j - 1] > x) { buf[j] = buf[j - 1]; j--; }
        buf[j] = x;
    }
    return buf[n / 2];
}

static bool any_echo_high(void)
{
    for (int i = 0; i < US_COUNT; i++)
        if (gpio_get_level(s_echo[i])) return true;
    return false;
}

static void us_task(void *arg)
{
    size_t samples = US_SAMPLES < 1 ? 1 : (US_SAMPLES > MAX_SAMPLES ? MAX_SAMPLES : US_SAMPLES);
    float  hist[US_COUNT][MAX_SAMPLES];
    bool   valid[US_COUNT][MAX_SAMPLES] = { 0 };
    size_t k = 0;
    int64_t last_log = 0;
    jump_filter_t jf[US_COUNT];
    for (int i = 0; i < US_COUNT; i++) {
        jump_reset(&jf[i], -1.0f);
        jf[i].need = 1;
    }

    while (1) {
        // 1. no disparar mientras algun sensor siga con el eco anterior
        for (int waited = 0; waited < BUSY_WAIT_MS && any_echo_high(); waited += 5)
            vTaskDelay(pdMS_TO_TICKS(5));

        for (int i = 0; i < US_COUNT; i++) {
            s_rise_us[i] = 0;
            s_width_us[i] = 0;
            s_done[i] = false;
            s_edges[i] = 0;
        }

        // 2. pulso de TRIG (dispara los tres)
        gpio_set_level(US_TRIG_PIN, 1);
        esp_rom_delay_us(10);
        gpio_set_level(US_TRIG_PIN, 0);

        // 3. tiempo para que vuelvan los ecos
        vTaskDelay(pdMS_TO_TICKS(US_CYCLE_MS));

        uint32_t raw[US_COUNT];
        for (int i = 0; i < US_COUNT; i++) {
            raw[i] = 0;
            if (s_edges[i] > MAX_EDGES) {
                valid[i][k] = false;                         // ruido: pin flotando o sensor mal
                raw[i] = 999999;
            } else if (s_done[i]) {
                uint32_t w = s_width_us[i];
                raw[i] = w;
                float cm = (float)w / 58.0f;                 // 58 us/cm ida y vuelta
                if (w >= ECHO_MAX_US) {
                    hist[i][k] = (float)US_MAX_CM;           // eco larguisimo: nada adelante
                    valid[i][k] = true;
                } else if (cm < US_MIN_CM) {
                    valid[i][k] = false;                     // pulso demasiado corto: ruido
                } else {
                    hist[i][k] = cm > US_MAX_CM ? (float)US_MAX_CM : cm;
                    valid[i][k] = true;
                }
            } else if (s_rise_us[i] > 0) {
                hist[i][k] = (float)US_MAX_CM;               // subio y no bajo: nada adelante
                valid[i][k] = true;
                raw[i] = ECHO_MAX_US;
            } else {
                valid[i][k] = false;                         // ni subio: sensor sin respuesta
            }
        }

        // filtro de saltos: necesita las lecturas de los tres sensores de este disparo
        float cyc[US_COUNT];
        for (int i = 0; i < US_COUNT; i++) cyc[i] = valid[i][k] ? hist[i][k] : -1.0f;
        for (int i = 0; i < US_COUNT; i++) {
            if (valid[i][k]) {
                bool xtalk = false;
                for (int j = 0; j < US_COUNT; j++) {
                    // coincide con otro sensor que no esta saltando: eco cruzado probable
                    if (j != i && cyc[j] >= 0.0f && fabsf(cyc[i] - cyc[j]) < US_XTALK_CM
                            && (jf[j].last < 0.0f || fabsf(cyc[j] - jf[j].last) <= US_JUMP_CM))
                        xtalk = true;
                }
                if (!jump_accept(&jf[i], hist[i][k], xtalk)) {
                    hist[i][k] = jf[i].last;                 // salto sin confirmar: se
                }                                            // repite la ultima aceptada
            }

            float buf[MAX_SAMPLES];
            size_t n = 0;
            for (size_t j = 0; j < samples; j++)
                if (valid[i][j]) buf[n++] = hist[i][j];
            s_dist[i] = n ? median(buf, n) : -1.0f;
        }
        k = (k + 1) % samples;
        s_stamp_us = esp_timer_get_time();
        s_cycles++;

#if US_DEBUG
        int64_t now = esp_timer_get_time();
        if (now - last_log > 1000000) {
            last_log = now;
            ESP_LOGI(TAG, "eco crudo [us] F=%lu L=%lu R=%lu | cm F=%.1f L=%.1f R=%.1f",
                     (unsigned long)raw[US_FRONT], (unsigned long)raw[US_LEFT],
                     (unsigned long)raw[US_RIGHT],
                     s_dist[US_FRONT], s_dist[US_LEFT], s_dist[US_RIGHT]);
        }
#endif
    }
}

void ultrasonics_start(void)
{
    gpio_config_t io_trig = {
        .pin_bit_mask = 1ULL << US_TRIG_PIN,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_trig));
    gpio_set_level(US_TRIG_PIN, 0);

    // gpio_install_isr_service() se llama una sola vez en app_main()
    for (uintptr_t i = 0; i < US_COUNT; i++) {
        gpio_num_t pin = s_echo[i];
        gpio_config_t io_echo = {
            .pin_bit_mask = 1ULL << pin,
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            // G32 y G33 tienen pull-down interno: si no hay sensor, el pin queda en 0.
            // G34-G39 no tienen: ahi un pin sin sensor flota (lo detecta MAX_EDGES).
            .pull_down_en = pin < 34 ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_ANYEDGE,
        };
        ESP_ERROR_CHECK(gpio_config(&io_echo));
        ESP_ERROR_CHECK(gpio_isr_handler_add(pin, echo_isr, (void *)i));
    }

    // 4096: el log de depuracion imprime floats (vprintf con %f usa mucha pila)
    xTaskCreate(us_task, "ultrasonic", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "TRIG=%d (compartido) ECHO F=%d L=%d R=%d, ciclo %d ms",
             US_TRIG_PIN, US_FRONT_ECHO, US_LEFT_ECHO, US_RIGHT_ECHO, US_CYCLE_MS);
}

float ultrasonic_get_cm(us_id_t id)
{
    if (id >= US_COUNT) return -1.0f;
    return s_dist[id];
}

uint32_t ultrasonic_cycles(void)
{
    return s_cycles;
}

uint32_t ultrasonic_age_ms(void)
{
    int64_t t = s_stamp_us;
    if (t == 0) return UINT32_MAX;
    return (uint32_t)((esp_timer_get_time() - t) / 1000);
}