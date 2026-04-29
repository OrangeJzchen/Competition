#include "control.h"
#include "motor.h"
#include "Encoder.h"
#include <math.h>
 

#define MAX_INTEGRAL 750
#define MAX_OUTPUT   999


int16_t Speed_Control(ParaPID_t* tempPara, float current_speed, float target_speed) {
    float error = target_speed - current_speed;
    
    float P_out = tempPara->Kp * error;
    
    tempPara->integral += error;

    if (tempPara->integral > MAX_INTEGRAL) {
        tempPara->integral = MAX_INTEGRAL;
    } else if (tempPara->integral < -MAX_INTEGRAL) {
        tempPara->integral = -MAX_INTEGRAL;
    }
    float I_out = tempPara->Ki * tempPara->integral;
    

    float D_out = tempPara->Kd * (error - tempPara->last_error);
    tempPara->last_error = error;

    float output = P_out + I_out + D_out;

    int16_t final_output = (int16_t)output;
    if (final_output > MAX_OUTPUT) {
        final_output = MAX_OUTPUT;
    } else if (final_output < -MAX_OUTPUT) {
        final_output = -MAX_OUTPUT;
    }

    if ((target_speed > 0 && final_output < 0) || (target_speed < 0 && final_output > 0)) {
        final_output = 0.2f * target_speed;
    }
	if(tempPara != NULL){
	    tempPara->app_para(final_output);
	}
    return final_output;
}


