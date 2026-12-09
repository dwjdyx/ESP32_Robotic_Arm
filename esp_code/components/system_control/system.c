#include "system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "driver/uart.h"
#include "nvs_flash.h"
#include "string.h"
#include "stdint.h"

#include "myuart.h"
#include "websocket.h"
#include "ble.h"
#include "manip.h"
#include "button.h"

static bool arm_initialized = false;                // 机械臂初始化标志
static bool target_valid = false;                   // 目标位置有效标志
static float gripper_angle = GRIPPER_OPEN_ANGLE;    // 夹爪初始角度

// 舵机对应控制板通道
static const uint8_t servo_channel[JOINT_MAX_NUM]=
{
    0x00,
    0x01,
    0x03,
    0x0C,
    0x0E,
    0x0D
};

// 声明句柄
SemaphoreHandle_t xRunBinary = NULL;        // 启动标志位
SemaphoreHandle_t xMoveDone = NULL;         // 舵机运动完成标志位
QueueHandle_t xPosQueue = NULL;             // 位置队列
QueueHandle_t xMoveQueue = NULL;            // 运动队列
QueueHandle_t xAngleQueue = NULL;           // 舵机角度队列

// 释放 RTOS 资源
static void rtos_resource_deinit(void)
{
    if (xAngleQueue != NULL) {
        vQueueDelete(xAngleQueue);
        xAngleQueue = NULL;
    }

    if (xMoveQueue != NULL) {
        vQueueDelete(xMoveQueue);
        xMoveQueue = NULL;
    }

    if (xPosQueue != NULL) {
        vQueueDelete(xPosQueue);
        xPosQueue = NULL;
    }

    if (xRunBinary != NULL) {
        vSemaphoreDelete(xRunBinary);
        xRunBinary = NULL;
    }

    if (xMoveDone != NULL) {
        vSemaphoreDelete(xMoveDone);
        xMoveDone = NULL;
    }
}

// 包装数据
void txdata_package(float *s_angle, uint8_t* tx_buf)
{
    uint16_t pos;

    for(joint_id_t index = JOINT_1; index<JOINT_MAX_NUM; index++)
    {
        pos = servo_pos_get(s_angle[index]);
        uint8_t base_idx = (index * 3);
        *(tx_buf + base_idx) = servo_channel[index];
        *(tx_buf + base_idx + 1) = pos & 0xFF;
        *(tx_buf + base_idx + 2) = (pos >> 8) & 0xFF;
    }
}
// 角度初始化
void angle_init(void)
{
    float initial_angle[JOINT_MAX_NUM] = 
    {
        g_servo_angle[JOINT_1].initial_angle, 
        g_servo_angle[JOINT_2].initial_angle,
        g_servo_angle[JOINT_3].initial_angle, 
        g_servo_angle[JOINT_4].initial_angle, 
        g_servo_angle[JOINT_5].initial_angle, 
        g_servo_angle[JOINT_6].initial_angle
    };

    manipulator.run_time = INIT_MOVE_TIME;

    xQueueSend(xAngleQueue, initial_angle, portMAX_DELAY);
}

// 初始化流程
esp_err_t system_init(void)
{
    esp_err_t err;

    ws_log("正在创建 RTOS 资源");

    xRunBinary = xSemaphoreCreateBinary();
    xMoveDone = xSemaphoreCreateBinary();
    xPosQueue = xQueueCreate(1, sizeof(pos_t));
    xMoveQueue = xQueueCreate(1, sizeof(pos_t));
    xAngleQueue = xQueueCreate(1, sizeof(float) * JOINT_MAX_NUM);

    if (xAngleQueue == NULL || xPosQueue == NULL ||
        xRunBinary == NULL || xMoveDone == NULL ||
        xMoveQueue == NULL) {
        ESP_LOGE("INIT", "RTOS resource creation failed");
        
        err = ESP_ERR_NO_MEM;
        goto INIT_FAIL;
    }

    ws_log("RTOS 资源创建成功");
    ws_log("正在初始化 NVS");

    esp_err_t ret = nvs_flash_init();

    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {

        ESP_LOGE("INIT", "NVS 分区需要擦除，正在重新初始化");

        ret = nvs_flash_erase();
        if (ret != ESP_OK) {
            err = ret;
            goto INIT_FAIL;
        }
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        ESP_LOGE("INIT", "NVS 初始化失败");
        err = ret;
        goto INIT_FAIL;
    }
    ws_log("NVS 初始化成功");
    
    ESP_ERROR_CHECK(websocket_server_init());
    ws_log("WebSocket 初始化成功");

    button_init();
    ws_log("按键初始化成功");

    myuart_init();
    ws_log("UART 初始化成功");

    ble_init(xPosQueue);
    ws_log("BLE 初始化成功");

    ws_log("系统初始化完成");

    return ESP_OK;

INIT_FAIL:
    /* 释放已经创建的 RTOS 资源 */
    rtos_resource_deinit();

    ESP_LOGE("INIT", "System initialization failed: %s",
             esp_err_to_name(err));

    return err;
}

// 按键控制任务启动
void key_task(void *arg)
{
    uint8_t last_key = UNPRESSED;
    uint8_t now_key = UNPRESSED;
    while(1)
    {
        now_key = get_button_state(KEY_PIN);
        if(now_key != last_key)
        {
            vTaskDelay(pdMS_TO_TICKS(20)); //消抖
            now_key = get_button_state(KEY_PIN);
            if(now_key != last_key)
            {
                if(now_key == PRESSED) //检测到按下
                {
                    xSemaphoreGive(xRunBinary); // 发事件通知
                }
                last_key = now_key;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// 抓取流程任务函数
void pick_task(void *arg)
{
    pos_t target_pos = {0.0f, 0.0f, 0.0f};
    pos_t initial_pos = {204.66f, 54.84f, 77.29f}; // 初始位置
    while(1)
    {
        // 等待任务开始
        if(xSemaphoreTake(xRunBinary, portMAX_DELAY) == pdPASS)
        {
            gripper_angle = GRIPPER_OPEN_ANGLE; // 重置夹爪角度为初始值
            manipulator.run_time = INIT_MOVE_TIME; // 重置运行时间为初始值
            
            // 第一次按键：回到机械臂初始姿态
            if (!arm_initialized)
            {
                angle_init();

                // 等待初始姿态运动完成
                xSemaphoreTake(xMoveDone, portMAX_DELAY);

                arm_initialized = true;

                ws_log("机械臂初始化姿态完成");
                continue;
            }
            // 第一次抓取前等待蓝牙坐标
            if (!target_valid)
            {
                xQueueReceive(xPosQueue, &target_pos, portMAX_DELAY);
                ws_log("接收到最终目标位置: x=%.2f, y=%.2f, z=%.2f",
                        target_pos.x, target_pos.y, target_pos.z);
                target_valid = true;
            }

            pos_t move_pos[ACTION_GROUP] =                          // 定义动作序列
            {
                {target_pos.x, target_pos.y, target_pos.z + 50.0f}, // 上方位置
                {target_pos.x, target_pos.y, target_pos.z},          // 目标位置
                {target_pos.x, target_pos.y, target_pos.z},         // 夹爪移动，目标位置不变
                {initial_pos.x, initial_pos.y, initial_pos.z}       // 回到初始位置
            };
            for(int i = 0; i < ACTION_GROUP; i++)
            {
                ws_log("发送目标位置%d: x=%.2f, y=%.2f, z=%.2f",
                        i, move_pos[i].x, move_pos[i].y, move_pos[i].z);
                        
                if(i == 2) // 夹爪动作
                {
                    // 发送夹爪动作指令
                    float claw_angle[JOINT_MAX_NUM] = {0};

                    // 当前关节角度转换为舵机角度
                    theta_to_angle(manipulator.cur_joint_theta, claw_angle);
                    manipulator.run_time = GRIPPER_MOVE_TIME; // 设置夹爪闭合时间
                    // 设置夹爪闭合角度
                    gripper_angle = GRIPPER_CLOSE_ANGLE;
                    claw_angle[JOINT_6] = gripper_angle;

                    // 发送舵机角度
                    if(xQueueSend(xAngleQueue, claw_angle, portMAX_DELAY) == pdPASS)
                    {
                        ws_log("夹爪闭合指令发送成功");
                    }
                }
                else
                {
                    xQueueSend(xMoveQueue, &move_pos[i], portMAX_DELAY);
                }

                // 等待本次舵机运动完成
                xSemaphoreTake(xMoveDone, portMAX_DELAY);
            }
            ws_log("动作序列完成，等待下一次任务");
        }
    }
}

void manip_control_task(void *arg)
{
    uint8_t count = 0;
    pos_t target;
    float target_angle[JOINT_MAX_NUM] = {0};
    while (1)
    {
        // 阻塞等待目标坐标
        if (xQueueReceive(xMoveQueue, &target, portMAX_DELAY) == pdPASS)
        {
            count++;
            ws_log("%d:接收到目标位置: x=%.2f, y=%.2f, z=%.2f",
                    count, target.x, target.y, target.z);
            manipulator.target_pos = target;
            if(manip_control(&manipulator))
            {
                theta_to_angle(manipulator.cur_joint_theta,target_angle);
                // JOINT_6 不参与运动学计算，直接使用夹爪当前角度
                target_angle[JOINT_6] = gripper_angle;

                if(xQueueSend(xAngleQueue, target_angle, pdMS_TO_TICKS(1)) == pdPASS)
                {
                    ws_log("%d:servo_target_angle 发送成功\n", count);
                }else ws_log("%d:servo_target_angle 发送失败\n", count);
            }else{
                ws_log("%d:目标位置无效，取消本次动作\n", count);
            }
        }
    }
}

// 机械臂控制任务函数
void send_data_task(void *arg)
{
    uint8_t count = 0;
    uint8_t LobotTxBuf[DATA_LENGTH];

    LobotTxBuf[0] = LobotTxBuf[1] = 0x55;
    LobotTxBuf[2] = JOINT_MAX_NUM * 3 + 5;
    LobotTxBuf[3] = RUN_CMD;
    LobotTxBuf[4] = JOINT_MAX_NUM;

    float local_angle[JOINT_MAX_NUM];

    while (1)
    {
        if (xQueueReceive(xAngleQueue, local_angle, portMAX_DELAY) == pdPASS)
        {
            count++;
            ws_log("%d:local_angle 接收成功", count);

            uint16_t time = manipulator.run_time;   // 运行时间

            LobotTxBuf[5] = time & 0xFF;
            LobotTxBuf[6] = (time >> 8) & 0xFF;

            txdata_package(local_angle, &LobotTxBuf[7]);
            uart_senddata(LobotTxBuf);
            // 更新网页显示实际发送的目标角度和运行时间
            ws_set_servo_angles(local_angle, time);

            ws_log("%d:舵机控制指令发送成功", count);

            // 等待舵机预计运行时间
            vTaskDelay(pdMS_TO_TICKS(time));

            ws_log("%d:舵机预计运行时间结束", count);

            // 通知上一个动作完成
            xSemaphoreGive(xMoveDone);
        }
    }
}
 