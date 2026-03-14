#ifndef _PID_H
#define _PID_H

typedef struct {
    float Kp, Ki, Kd;       // PID系数
    float integral;          // 积分累积
    float prev_error;        // 上一次误差
    float prev_measurement;  // 上一次测量值（用于微分）
    float out_max, out_min;  // 输出限幅
    float target;            // 目标值
    float output;            // 当前输出
} PID_Handle;

void PID_Init(PID_Handle *pid, float kp, float ki, float kd, 
              float out_min, float out_max);
float PID_Calc_Heat(PID_Handle *pid, float target, float measurement);
float PID_Calc_Cool(PID_Handle *pid, float target, float measurement);
void PID_Reset(PID_Handle *pid);

#endif
