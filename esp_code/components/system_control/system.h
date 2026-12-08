#ifndef _SYSTEM_H_
#define _SYSTEM_H_

#include "esp_err.h"

#define  RUN_CMD            0x03    //发送数据指令

#define  ACTION_GROUP        4
#define  GRIPPER_MOVE_TIME  1000.0f     // 夹爪闭合时间
#define  INIT_MOVE_TIME     2500.0f     // 机械臂初始姿态运动时间

esp_err_t system_init(void);

void pick_task(void *arg);
void key_task(void *arg);
void manip_control_task(void *arg);
void send_data_task(void *arg);

#endif
