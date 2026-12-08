#include "manip_config.h"

const servo_angle_t g_servo_angle[JOINT_MAX_NUM] = 
{
    [JOINT_1] = {
        .initial_angle = 135.0f,
        .angle_max = 255.0f,
        .angle_min = 15.0f
    },
    [JOINT_2] = {
        .initial_angle = 141.0f,
        .angle_max = 221.0f,
        .angle_min = 50.0f
    },
    [JOINT_3] = {
        .initial_angle = 133.0f,
        .angle_max = 230.0f,
        .angle_min = 40.0f
    },
    [JOINT_4] = {
        .initial_angle = 131.0f,
        .angle_max = 255.0f,
        .angle_min = 15.0f
    },
    [JOINT_5] = {
        .initial_angle = 135.0f,
        .angle_max = 255.0f,
        .angle_min = 15.0f
    },
    [JOINT_6] = {
        .initial_angle = 135.0f,
        .angle_max = 255.0f,
        .angle_min = 15.0f
    },

};

manip_t manipulator = {
    .target_pos = {91.25f, 91.25f, 292.5f},
    
    .last_joint_theta= {0.0f, -90.0f, 0.0f, 
                        -90.0f, -90.0f, 0.0f},
    .cur_joint_theta = {0.0f, -90.0f, 0.0f, 
                        -90.0f, -90.0f, 0.0f},
    .run_time = 3500.0f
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
