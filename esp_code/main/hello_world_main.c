/*
 * SPDX-FileCopyrightText: 2010-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "stdint.h"

#include "manip.h"
#include "test.h"

void app_main(void)
{
//   system_init();

    theta_map_angle();
// =====================================================

    // xTaskCreatePinnedToCore(key_task, "key_task", 4096, NULL, 5, NULL, 0 );
    // xTaskCreatePinnedToCore(manip_control_task, "manip_control_task", 4096, NULL, 3, NULL, 0 );
    // xTaskCreatePinnedToCore(send_data_task, "send_data_task", 4096, NULL, 1, NULL, 0 );

    
}
    