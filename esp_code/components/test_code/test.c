#include "test.h"
#include "manip.h"
#include "manip_config.h"
#include "stdio.h"
#include "esp_log.h"

// ==================== 运动学测试 ==========================
//测试运动学函数   正向测试
void manip_FKtest(float joint1,float joint2, float joint3, float joint4)
{
    float input_angle [JOINT_5] = {joint1,joint2,joint3,joint4};
    float rad_angle[JOINT_5];
    for(int i = 0; i < JOINT_5; i++)
    {
        rad_angle[i] = input_angle[i] * DEG_TO_RAD;
    }
 
    pos_t pos;
    float output_angle[JOINT_MAX_NUM];
    uint16_t runtime = 0.0f;

    manip_FK(&pos,rad_angle);
    if(manipulate(&pos,manipulator.last_joint_theta,output_angle,&runtime))
    {
        printf("FK Test  angle-pos-angle\n");
        printf("input_angle: %.2f %.2f %.2f %.2f\n", input_angle[JOINT_1], input_angle[JOINT_2],
            input_angle[JOINT_3],input_angle[JOINT_4]);

        printf("pos: %.2f %.2f %.2f\n", pos.x,pos.y,pos.z);

        printf("output_angle: %.2f %.2f %.2f %.2f\n", output_angle[JOINT_1],output_angle[JOINT_2],
            output_angle[JOINT_3],output_angle[JOINT_4]);

    }else  ESP_LOGW("IK", "目标点超出工作空间，拒绝执行！");

    printf("\n");
}
//逆向测试
void manip_IKtest(float x0, float y0, float z0)
{
    pos_t input_pos = {
        .x = x0,
        .y = y0,
        .z = z0
    };

    pos_t output_pos;
    float angle[JOINT_MAX_NUM];
    uint16_t runtime = 0.0f;

    if(manipulate(&input_pos,manipulator.last_joint_theta,angle,&runtime))
    {
        float rad_angle[JOINT_MAX_NUM];
        for(int i = 0; i < JOINT_MAX_NUM; i++)
        {
            rad_angle[i] = angle[i] * DEG_TO_RAD;
        }
        manip_FK(&output_pos,rad_angle);

        printf("IK Test pos-angle-pos\n");
        printf("input_pos: %.2f %.2f %.2f\n", input_pos.x,input_pos.y,input_pos.z);
        printf("output_pos: %.2f %.2f %.2f\n", output_pos.x,output_pos.y,output_pos.z);

        printf("angle: %.2f %.2f %.2f %.2f\n", angle[JOINT_1],angle[JOINT_2],angle[JOINT_3],angle[JOINT_4]);
        printf("\n");
    }
    else ESP_LOGW("IK", "目标点超出工作空间，拒绝执行！");
}

// ==================== theta映射angle====================
void theta_map_angle(void)
{
    // float b = (L2 + L3 + d5 + d6) + 10.25;
    // float c = (L2 + L3 + d5 + d6) - 10.25;
    // float v = (L2 + L3 + d5 + d6) * cos(PI/4);
    // float u = v + 10.25;
    // float l = v - 10.25;
    // float p = u*cos(PI/4);
    // float q = l*cos(PI/4);
    // float m = b * cos(PI/4);
    // float n = c * cos(PI/4);

    // float a = (L3 + d5 + d6) * cosf(PI/4);
    // float b = a + 10.25f;
    // float c = a - 10.25f;
    // float d = a + L2;
    // float e = b * cosf(PI/4);
    // float f = c * cosf(PI/4);
    // float g = (L3 + d5 + d6) + 10.25;
    // float h = g - 10.25 * 2;
    // float I = g * cosf(PI/4);
    // float J = h * cosf(PI/4);

    // float q = (d5 + d6) * cos(PI/4);
    // float s = (q + 10.25) * cos(PI/4);
    // float l = (d5+d6+10.25) * cos(PI/4);
    // float m = (q - 10.25) * cos(PI/4);
    // float n = (d5 +d6 - 10.25) * cos(PI/4);
// ================== 验证FKIK ======================
    // manip_IKtest(u,0.0f,v);
    // manip_IKtest(b,0.0f,0.0f);
    // manip_IKtest(-l,0.0f,v);
    // manip_IKtest(-c,0.0f,0.0f);
    // manip_IKtest(7.25f,7.25f,342.0f);
    // manip_IKtest(p,p,v);
    // manip_IKtest(-q,-q,v);

    // manip_IKtest(b,0,d);
    // manip_IKtest(g,0,L2);
    // manip_IKtest(-c,0,d);
    // manip_IKtest(-h,0,L2);
    // manip_IKtest(e,e,d);
    // manip_IKtest(I,I,L2);
    // manip_IKtest(-f,-f,d);
    // manip_IKtest(-J,-J,L2);

    // manip_IKtest(q+10.25,0,q+L2+L3);
    // manip_IKtest(d5+d6+10.25,0,L2+L3);
    // manip_IKtest(-q+10.25,0,q+L2+L3);
    manip_IKtest(91.25,91.25,292.5);
    // manip_IKtest(l,l,L2+L3);
    // manip_IKtest(-m,-m,q+L2+L3);
    // manip_IKtest(-n,-n,L2+L3);

    // manip_FKtest(0.0,-90.0,0.0,-135.0);
    // manip_FKtest(0.0,-90.0,0.0,-180.0);
    // manip_FKtest(0.0,-90.0,0.0,-45.0);
    manip_FKtest(45.0,-90.0,0.0,-135.0);
    manip_FKtest(45.0,-36.51,62.54,-114.53);
    // manip_FKtest(45.0,-90.0,0.0,-180.0);
    // manip_FKtest(45.0,-90.0,0.0,-45.0);
    // manip_FKtest(45.0,-90.0,0.0,0.0);
    // manip_FKtest(0.0,-90.0,-90.0,-90.0);
    // manip_FKtest(0.0,-90.0,45.0,-90.0);
    // manip_FKtest(0.0,-90.0,90.0,-90.0);
    // manip_FKtest(45.0,-90.0,-45.0,-90.0);
    // manip_FKtest(45.0,-90.0,-90.0,-90.0);
    // manip_FKtest(45.0,-90.0,45.0,-90.0);
}
