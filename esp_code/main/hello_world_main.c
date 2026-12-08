/*
 * SPDX-FileCopyrightText: 2010-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "test.h"
#include "system.h"

void app_main(void)
{
    esp_err_t ret = system_init();

    if (ret != ESP_OK) {
        ESP_LOGE("MAIN", "System initialization failed");
        return;
    }
  
// =====================================================
    xTaskCreatePinnedToCore(key_task, "key_task", 4096, NULL, 5, NULL, 0 );
    xTaskCreatePinnedToCore(pick_task, "pick_task", 4096, NULL, 4, NULL, 0 );
    xTaskCreatePinnedToCore(manip_control_task, "manip_control_task", 4096, NULL, 3, NULL, 0 );
    xTaskCreatePinnedToCore(send_data_task, "send_data_task", 4096, NULL, 1, NULL, 0 );
    
    while(1)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
    