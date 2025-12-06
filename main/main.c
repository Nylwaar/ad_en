#include <stdio.h>
#include "FreeRTOSConfig.h"
#include "esp_private/usb_console.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "nvs_flash.h"
#include "econsole.h"
#include "ad.h"



static const char *TAG = "AD";



void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());

nvs_handle_t handle;
esp_err_t ret = nvs_open("ad_params", NVS_READWRITE, &handle);
if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Cannot open NVS namespace ad_params: %s", esp_err_to_name(ret));
} else {
    ESP_LOGI(TAG, "NVS ad_params opened successfully");
}



    configASSERT(con_init());
   configASSERT(ad_init());
    
    }