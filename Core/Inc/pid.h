#ifndef __PID_H
#define __PID_H
#include "main.h"
#include "usart.h"
#include <string.h>
enum PID_MODE
{
    PID_POSITION = 0,
    PID_DELTA
};
enum
{
  LLAST = 0,
  LAST,
  NOW,
  POSITION_PID,
  DELTA_PID,
};
typedef struct
{
    uint8_t mode;
    //PID 三参数
    float Kp;
    float Ki;
    float Kd;

    float max_out;  //最大输出
    float max_iout; //最大积分输出

    float ref;
    float fdb;
		float lastfdb;

    float out;
    float Pout;
    float Iout;
    float Dout;
    float Dbuf[3];  //微分项 0最新 1上一次 2上上次
    float error[3]; //误差项 0最新 1上一次 2上上次

} PidTypeDef;
extern PidTypeDef Chassis_Control_Pid[6];
extern PidTypeDef my_pid[4];
typedef struct pid_t
{
  float p;
  float i;
  float d;

  float set;
  float get;
  float err[3];

  float pout;
  float iout;
  float dout;
  float out;

  float input_max_err;    //input max err;
  float output_deadband;  //output deadband; 
  
  uint32_t pid_mode;
  uint32_t max_out;
  uint32_t integral_limit;

  void (*f_param_init)(struct pid_t *pid, 
                       uint32_t      pid_mode,
                       uint32_t      max_output,
                       uint32_t      inte_limit,
                       float         p,
                       float         i,
                       float         d);
  void (*f_pid_reset)(struct pid_t *pid, float p, float i, float d);
 
} pid_t;
void PID_struct_init(
    pid_t*   pid,
    uint32_t mode,
    uint32_t maxout,
    uint32_t intergral_limit,

    float kp,
    float ki,
    float kd);
extern void PID_Init(PidTypeDef *pid, uint8_t mode, const float PID[3], float max_out, float max_iout);
//extern float PID_Calc_1(PidTypeDef *pid, float fdb, float ref);
extern float PID_Calc_1(PidTypeDef *pid, int16_t fdb, int16_t ref);
extern void PID_clear(PidTypeDef *pid);
float pid_calc_2(pid_t *pid, float get, float set);
void abs_limit(float *a, float ABS_MAX);
#endif
