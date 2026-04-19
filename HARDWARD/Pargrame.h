#ifndef PARGRAME_H
#define PARGRAME_H
/****麦轮参数*****/
#define Mecanum_WheelRadius									7.6f//麦轮半径(单位cm)

#define Mecanum_rx											22.25f//底盘中心到轮子中心的距离的x轴分量(单位cm)
#define Mecanum_ry											22.0f//底盘中心到轮子中心的距离的y轴分量(单位cm)

/****速度参数*****/
//#define V_max               1.2f//底盘速度矢量和的最大值，单位是0.5m/s，，速度系数 vx:10 vy:5
#define V_max               1.5f //vx:4  vy:2(注意，不要长时间运动vy，容易超功率)
//#define V_max               1.f  //vx:14  vy:7
#define W_max               3.4f



/****以下参数目前不用****/
#define Mecanum_LeverSpeedMapRate							(1.2f/660.0f)//拨杆速度映射比例
#define Mecanum_GyroScopeAngularVelocity					5.0f//小陀螺角速度
#define Mecanum_NormalSpeedRate								1.5f//底盘正常速度和超功率速度的比值

#endif
