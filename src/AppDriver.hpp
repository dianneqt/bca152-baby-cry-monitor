#pragma once

#include "esp_err.h"
#include "nvs_flash.h"

extern "C"
{
#include "app_wifi.h"
}

namespace app
{
class AppDriver
{
public:
    void init()
    {
        esp_err_t err = nvs_flash_init();
        if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
            err == ESP_ERR_NVS_NEW_VERSION_FOUND)
        {
            ESP_ERROR_CHECK(nvs_flash_erase());
            err = nvs_flash_init();
        }
        ESP_ERROR_CHECK(err);
        app_wifi_init();
    }

    // call after esp_rmaker_start(); prints the provisioning QR code
    void start()
    {
        ESP_ERROR_CHECK(app_wifi_start(POP_TYPE_RANDOM));
    }
};
} // namespace app