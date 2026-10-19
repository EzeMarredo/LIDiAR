#include "esp_log.h"

#include "camera.h"
#include "stream_server.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "CAID 2026 LIDiAR - esp32_cam");
    camera_init();
    stream_server_init();
}
