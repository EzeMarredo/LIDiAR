#include "esp_log.h"

#include "motors.h"
#include "ultrasonic.h"
#include "arm.h"
#include "safety.h"
#include "microros_app.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "CAID 2026 LIDiAR - esp32_main");
    motors_init();
    ultrasonic_init();
    arm_init();
    safety_init();
    microros_app_init();
}
