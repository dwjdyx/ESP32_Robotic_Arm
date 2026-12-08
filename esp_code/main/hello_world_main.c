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
  system_init();
    // float target_angle[JOINT_MAX_NUM] = {0,0,0,0,0,0};
    
    // // theta_map_angle();
    
    // if(manip_control(&manipulator))
    // {
    //     theta_to_angle(manipulator.cur_joint_theta,target_angle);
    // }else{
    //     ESP_LOGW("MANIP", "目标位置无效，取消本次动作\n");
    // }
    // for(joint_id_t i = JOINT_1; i<JOINT_MAX_NUM; i++)
    // {
    //     ESP_LOGI("main","J%d=%0.2f\n",i,target_angle[i]);
    // }
    // manip_IKtest(242.9,131.8,-70);
    // manip_FKtest(26.0f,-33.0f,-32.0f,-142.0f);
// =====================================================
    xTaskCreatePinnedToCore(key_task, "key_task", 4096, NULL, 5, NULL, 0 );
    xTaskCreatePinnedToCore(pick_task, "pick_task", 4096, NULL, 4, NULL, 0 );
    xTaskCreatePinnedToCore(oled_task, "oled_task", 4096, NULL, 1, NULL, 0 );
    xTaskCreatePinnedToCore(manip_control_task, "manip_control_task", 4096, NULL, 3, NULL, 0 );
    xTaskCreatePinnedToCore(send_data_task, "send_data_task", 4096, NULL, 1, NULL, 0 );
    
    while(1)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
    