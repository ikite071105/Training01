#include "pid.h"

void PID_Init(PID_Handle *pid, float kp, float ki, float kd, 
              float out_min, float out_max) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    PID_Reset(pid);
}

void PID_Reset(PID_Handle *pid) {
    pid->integral = 0;
    pid->prev_error = 0;
    pid->prev_measurement = 0;
    pid->output = 0;
}

float PID_Calc(PID_Handle *pid, float target, float measurement) {
    float error = target - measurement;
    
    // 比例项
    float proportional = pid->Kp * error;
    
    // 积分项（带限幅，防止积分饱和）
    pid->integral += error;
    if (pid->integral > pid->out_max / pid->Ki) 
        pid->integral = pid->out_max / pid->Ki;
    if (pid->integral < pid->out_min / pid->Ki) 
        pid->integral = pid->out_min / pid->Ki;
    float integral = pid->Ki * pid->integral;
    
    // 微分项（用测量值变化，避免设定值突变冲击）
    float derivative = pid->Kd * (measurement - pid->prev_measurement);
    
    // 总输出
    float output = proportional + integral - derivative;
    
    // 输出限幅
    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;
    
    // 更新历史值
    pid->prev_error = error;
    pid->prev_measurement = measurement;
    pid->output = output;
    pid->target = target;
    
    return output;
}
