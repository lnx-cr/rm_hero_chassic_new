/**
 * @file drv_can.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief ����SCUT-Robotlab��д��CANͨ�ų�ʼ������������
 * @version 0.1
 * @date 2022-08-02
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

#ifndef DRV_CAN_H
#define DRV_CAN_H

/* Includes ------------------------------------------------------------------*/

#include "stm32f4xx_hal.h"

/* Exported macros -----------------------------------------------------------*/

// 滤波器编号
#define CAN_FILTER(x) ((x) << 3)

// 接收队列
#define CAN_FIFO_0 (0 << 2)
#define CAN_FIFO_1 (1 << 2)

//标准帧或扩展帧
#define CAN_STDID (0 << 1)
#define CAN_EXTID (1 << 1)

// 数据帧或遥控帧
#define CAN_DATA_TYPE (0 << 0)
#define CAN_REMOTE_TYPE (1 << 0)

/* Exported types ------------------------------------------------------------*/

/**
 * @brief CAN接收的信息结构体
 *
 */
typedef CAN_HandleTypeDef hcan_t;
typedef struct 
{
    CAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
}Struct_CAN_Rx_Buffer;

/**
 * @brief CAN通信接收回调函数数据类型
 *
 */
typedef void (*CAN_Call_Back)(Struct_CAN_Rx_Buffer *);

/**
 * @brief CAN通信处理结构体
 *
 */
typedef struct 
{
    CAN_HandleTypeDef *CAN_Handler;
    CAN_Call_Back Callback_Function;
}Struct_CAN_Manage_Object;

/* Exported variables ---------------------------------------------------------*/

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern char mit_flag,Stall_flag_head;


extern Struct_CAN_Manage_Object CAN1_Manage_Object;
extern Struct_CAN_Manage_Object CAN2_Manage_Object;

extern char flag_Yaw;
extern uint16_t mit_count;
/* Exported function declarations ---------------------------------------------*/

void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function);

void CAN_Filter_Mask_Config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask_ID);

uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length);

void TIM_CAN_PeriodElapsedCallback(void);
void CAN_Remote_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer);
void CAN2_Remote_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer);
extern int16_t Rx_ch0, Rx_ch2, Rx_ch3,Rx_roll,Rx_ch1;


#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
