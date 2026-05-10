#include "stm32f10x.h"
#include "Delay.h"
#include "Encoder.h"    
#include "uart.h"      
#include "control.h"    
#include "motor.h" 
#include <string.h>  
#include <stdlib.h>  
#include <servo.h>
#include <voice.h>


//int16_t LH;
//int16_t LV;
//int16_t RH;
//int16_t RV;

// ===== 主函数 =====
int main(void)
{
    Serial_Init();		  // 串口
    ENCODER_Init();       // 编码器（TIM3和TIM4）
	MOTOR_Init();  		  // 电机
	TIM1_Init();          // 10ms定时器
	Servo_Init();		  // 舵机
	Voice_Init();		  // 语音播报
	RGB_Init();			  // 串口输出指示灯
	Servo_SetAngle(90);
    while(1)
    {
//		printf("%.2f,%.2f\r\n", ENCODER_SpeedL(), ENCODER_SpeedR());
//		Delay(2);

		
		// ① 收到树莓派新指令
        if (cmd_rx_flag == 1)
        {
			GPIO_ResetBits(GPIOC, GPIO_Pin_10);
            cmd_rx_flag = 0;   // 先清标志

            // 更新舵机角度
            Servo_SetAngle(cmd_steering);

            // 更新速度目标（PID 在 TIM1 中断里会自动跟进）
            Speed_Goal_L = cmd_vL;
            Speed_Goal_R = cmd_vR;
        }

        // ② 发送里程计（100ms一次，由标志位触发）
        if (odom_tx_flag == 1)
        {
            odom_tx_flag = 0;
            Send_Odometry();
		}
		
		
	
	
	
	
	
	
		
//		if(Serial_RxFlag == 1)
//		{
//			// strtok strcmp atoi atof 
//			char *Tag = strtok(Serial_RxPacket, ",");
//			
//			// 按键数据包
//			if(strcmp(Tag, "key") == 0)
//			{
//				char *Name = strtok(NULL, ",");
//				char *Action = strtok(NULL, ",");
//				
//				if(strcmp(Name, "1") == 0 && strcmp(Action, "up") == 0)
//				{
//					
//					printf("key,1,up\r\n");
//				}
//				else if(strcmp(Name, "2") == 0 && strcmp(Action, "down") == 0)
//				{
//					printf("key,2,down\r\n");
//				}
//			}	
//			
//			// 摇杆数据包
//			else if(strcmp(Tag, "joystick") == 0)
//			{
//				LH = atoi(strtok(NULL, ","));	// 左摇杆横向值
//				LV = atoi(strtok(NULL, ","));	// 左摇杆纵向值
//				RH = atoi(strtok(NULL, ","));
//				RV = atoi(strtok(NULL, ","));
//				
//				Speed_Goal_L = LV + RH;
//				Speed_Goal_R = LV - RH;
//				
//				printf("joystick,%d,%d,%d,%d\r\n", LH, LV, RH, RV);
//			}				
//		
//			Serial_RxFlag = 0;
//		}
    }
		
}

