#include "manip_config.h"

const servo_angle_t g_servo_angle[JOINT_MAX_NUM] = 
{
    [JOINT_1] = {
        .initial_angle = 120.0f,
        .angle_max = 265.0f,
        .angle_min = 5.0f
    },
    [JOINT_2] = {
        .initial_angle = 141.0f,
        .angle_max = 221.0f,
        .angle_min = 61.0f
    },
    [JOINT_3] = {
        .initial_angle = 180.0f,
        .angle_max = 225.0f,
        .angle_min = 45.0f
    },
    [JOINT_4] = {
        .initial_angle = 200.0f,
        .angle_max = 251.0f,
        .angle_min = 10.0f
    },
    [JOINT_5] = {
        .initial_angle = 135.0f,
        .angle_max = 255.0f,
        .angle_min = 15.0f
    },
    [JOINT_6] = {
        .initial_angle = GRIPPER_OPEN_ANGLE,
        .angle_max = 255.0f,
        .angle_min = 15.0f
    },

};

manip_t manipulator = {
    .target_pos = {204.66f, 54.84f, 77.29f},
    
    .last_joint_theta= {15.0f, -90.0f, -47.0f, 
                        -159.0f, -90.0f, 0.0f},
    .cur_joint_theta = {15.0f, -90.0f, -47.0f, 
                        -159.0f, -90.0f, 0.0f},
    .run_time = 3000.0f
};

//映射表，根据实际情况修改offset和dir
const joint_config_t joint_config[JOINT_MAX_NUM] =
{
    [JOINT_1] = {
        .offset = 135.0f,
        .dir = -1.0f
    },

    [JOINT_2] = {
        .offset = 231.0f,
        .dir = 1.0f
    },

    [JOINT_3] = {
        .offset = 133.0f,
        .dir = -1.0f
    },

    [JOINT_4] = {
        .offset = 41.0f,
        .dir = -1.0f
    },

   [JOINT_5] = {
       .offset = 225.0f,
       .dir = 1.0f
   },

   [JOINT_6] = {
        .offset = 135.0f,
        .dir = 1.0f
   }
};
