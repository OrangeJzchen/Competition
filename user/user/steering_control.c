#include "steering_control.h"
#include "servo.h"
#include "uart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// 当前舵机角度
static float current_steering_angle = 90.0f;  // 初始正直

// 舵机控制初始化
void Steering_Init(void)
{
    Servo_Init();
    Servo_SetAngle(current_steering_angle);
}

// 设置舵机目标角度
void Steering_SetTargetAngle(float angle)
{
    // 限制角度范围 0-180
    if (angle < 0.0f) angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;

    current_steering_angle = angle;
    Servo_SetAngle(current_steering_angle);
}

// 获取当前舵机角度
float Steering_GetCurrentAngle(void)
{
    return current_steering_angle;
}

// 处理来自树莓派的舵机指令
// 支持格式: "steering,<angle>\r\n"  例如: "steering,90\r\n"
void Steering_ProcessCommand(void)
{
    if (Serial_RxFlag == 1)
    {
        Serial_RxFlag = 0;

        // 使用 strtok 解析指令
        char *Tag = strtok(Serial_RxPacket, ",");

        if (Tag != NULL && strcmp(Tag, "steering") == 0)
        {
            char *AngleStr = strtok(NULL, "\r\n");
            if (AngleStr != NULL)
            {
                float angle = atof(AngleStr);
                Steering_SetTargetAngle(angle);

                // 反馈舵机当前角度到树莓派
                printf("steering,%.1f\r\n", current_steering_angle);
            }
        }
    }
}
