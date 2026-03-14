#include "pid.h"
#include <math.h>

/**
 * PID 初始化函数
 * 初始化 PID 参数以及输出范围
 * 
 * pid      : PID结构体
 * kp,ki,kd : PID三个系数
 * out_min  : 输出最小值
 * out_max  : 输出最大值
 */
void PID_Init(PID_Handle *pid, float kp, float ki, float kd, 
              float out_min, float out_max) {

    pid->Kp = kp;      // 比例系数
    pid->Ki = ki;      // 积分系数
    pid->Kd = kd;      // 微分系数

    pid->out_min = out_min;  // 输出下限
    pid->out_max = out_max;  // 输出上限

    // 初始化PID内部变量
    PID_Reset(pid);
}


/**
 * PID状态清零
 * 用于系统重新启动或者重新开始控制时
 */
void PID_Reset(PID_Handle *pid) {

    pid->integral = 0;            // 积分项清零
    pid->prev_error = 0;          // 上一次误差
    pid->prev_measurement = 0;    // 上一次测量值
    pid->output = 0;              // 输出值
}


/**
 * 加热专用 PID
 * target: 目标温度
 * measurement: 当前温度
 * 输出：0~out_max 对应 PWM 占空比
 */
float PID_Calc_Heat(PID_Handle *pid, float target, float measurement)
{
    float error = target - measurement;  // 温度低于目标时输出正值

    // 温差增益
    float gain_scale = 1.0f;
    if(fabs(error) > 5.0f) gain_scale = 2.0f;
    if(fabs(error) > 10.0f) gain_scale = 3.0f;

    // P 项
    float proportional = pid->Kp * error * gain_scale;

    // I 项
    pid->integral += error;
    if(pid->Ki != 0) {
        if(pid->integral > pid->out_max / pid->Ki) pid->integral = pid->out_max / pid->Ki;
        if(pid->integral < pid->out_min / pid->Ki) pid->integral = pid->out_min / pid->Ki;
    }
    float integral = pid->Ki * pid->integral;

    // D 项
    float derivative = 0;
    if(fabs(error) < 10.0f)  // 温差大时忽略微分
        derivative = pid->Kd * (measurement - pid->prev_measurement);

    // PID 输出
    float output = proportional + integral - derivative;

    // 输出限幅
    if(output > pid->out_max) output = pid->out_max;
    if(output < pid->out_min) output = pid->out_min;

    // 保存状态
    pid->prev_error = error;
    pid->prev_measurement = measurement;
    pid->output = output;
    pid->target = target;

    return output;
}

/**
 * 制冷专用 PID
 * target: 目标温度
 * measurement: 当前温度
 * 输出：0~out_max 对应 PWM 占空比（温度高于目标才输出正值）
 */
float PID_Calc_Cool(PID_Handle *pid, float target, float measurement)
{
    float error = measurement - target;  // 温度高于目标时输出正值

    if(error < 0) error = 0;  // 温度低于目标不制冷

    // 温差增益
    float gain_scale = 1.0f;
    if(error > 5.0f) gain_scale = 2.0f;
    if(error > 10.0f) gain_scale = 3.0f;

    // P 项
    float proportional = pid->Kp * error * gain_scale;

    // I 项
    pid->integral += error;
    if(pid->Ki != 0) {
        if(pid->integral > pid->out_max / pid->Ki) pid->integral = pid->out_max / pid->Ki;
        if(pid->integral < pid->out_min / pid->Ki) pid->integral = pid->out_min / pid->Ki;
    }
    float integral = pid->Ki * pid->integral;

    // D 项
    float derivative = 0;
    if(error < 10.0f)  // 温差大时忽略微分
        derivative = pid->Kd * (measurement - pid->prev_measurement);

    // PID 输出
    float output = proportional + integral - derivative;

    // 输出限幅
    if(output > pid->out_max) output = pid->out_max;
    if(output < pid->out_min) output = pid->out_min;

    // 保存状态
    pid->prev_error = error;
    pid->prev_measurement = measurement;
    pid->output = output;
    pid->target = target;

    return output;
}