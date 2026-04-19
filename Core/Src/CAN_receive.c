/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       can_receive.c/h
  * @brief      there is CAN interrupt function  to receive motor data,
  *             and CAN send function to send motor current to control motor.
  *             这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "CAN_receive.h"
#include "main.h"
#include "bsp_can.h"
#include "drv_can.h"
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

#define FEEDBACK_ID_BASE      0x205
#define CAN_CONTROL_ID_BASE   0x1ff
#define CAN_CONTROL_ID_EXTEND 0x2ff
#define MOTOR_MAX_NUM         7

moto_info_t motor_info[MOTOR_MAX_NUM];

uint16_t can_cnt;

//motor data read

/*motor data,  0:chassis motor1 3508;1:chassis motor3 3508;2:chassis motor3 3508;3:chassis motor4 3508;
4:yaw gimbal motor 6020;5:pitch gimbal motor 6020;6:trigger motor 2006;
鐢垫満鏁版嵁, 0:搴曠洏鐢垫満1 3508鐢垫満,  1:搴曠洏鐢垫満2 3508鐢垫満,2:搴曠洏鐢垫満3 3508鐢垫満,3:搴曠洏鐢垫満4 3508鐢垫満;
4:yaw浜戝彴鐢垫満 6020鐢垫満; 5:pitch浜戝彴鐢垫満 6020鐢垫満; 6:鎷ㄥ脊鐢垫満 2006鐢垫満*/
motor_measure_t motor_chassis[7];

static CAN_TxHeaderTypeDef  gimbal_tx_message;
static uint8_t              gimbal_can_send_data[8];
static CAN_TxHeaderTypeDef  chassis_tx_message;
static CAN_TxHeaderTypeDef  chassis_tx_message2;
static uint8_t              chassis_can_send_data[8];
static uint8_t              chassis_can_send_data_2[8];
int count;
extern int16_t av,ddc,c;


void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t shoot, int16_t rev)
{
    uint32_t send_mail_box;
    gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;
    gimbal_tx_message.IDE = CAN_ID_STD;
    gimbal_tx_message.RTR = CAN_RTR_DATA;
    gimbal_tx_message.DLC = 0x08;
    gimbal_can_send_data[0] = (yaw >> 8);
    gimbal_can_send_data[1] = yaw;
    gimbal_can_send_data[2] = (pitch >> 8);
    gimbal_can_send_data[3] = pitch;
    gimbal_can_send_data[4] = (shoot >> 8);
    gimbal_can_send_data[5] = shoot;
    gimbal_can_send_data[6] = (rev >> 8);
    gimbal_can_send_data[7] = rev;
    HAL_CAN_AddTxMessage(&GIMBAL_CAN, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}

void CAN_cmd_chassis_reset_ID(void)
{
    uint32_t send_mail_box;
    chassis_tx_message.StdId = 0x700;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = 0;
    chassis_can_send_data[1] = 0;
    chassis_can_send_data[2] = 0;
    chassis_can_send_data[3] = 0;
    chassis_can_send_data[4] = 0;
    chassis_can_send_data[5] = 0;
    chassis_can_send_data[6] = 0;
    chassis_can_send_data[7] = 0;

    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
    chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
		chassis_tx_message.ExtId = 0;
    chassis_tx_message.DLC = 0x08;
//		chassis_tx_message.TransmitGlobalTime = DISABLE;
    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;

    HAL_CAN_AddTxMessage(&hcan2, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}
void CAN_cmd_chassis_1(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box_2;
    chassis_tx_message2.StdId = 0x3FE;
    chassis_tx_message2.IDE = CAN_ID_STD;
    chassis_tx_message2.RTR = CAN_RTR_DATA;
		chassis_tx_message2.ExtId = 0;
    chassis_tx_message2.DLC = 0x08;
//		chassis_tx_message.TransmitGlobalTime = DISABLE;
    chassis_can_send_data_2[0] = motor1 ;
    chassis_can_send_data_2[1] = motor1>> 8;
    chassis_can_send_data_2[2] = motor2 ;
    chassis_can_send_data_2[3] = motor2>> 8;
    chassis_can_send_data_2[4] = motor3 ;
    chassis_can_send_data_2[5] = motor3>> 8;
    chassis_can_send_data_2[6] = motor4 ;
    chassis_can_send_data_2[7] = motor4>> 8;

    HAL_CAN_AddTxMessage(&hcan1, &chassis_tx_message2, chassis_can_send_data_2, &send_mail_box_2);
}
const motor_measure_t *get_gimbal_motor_bodan(void)
{
    return &motor_chassis[6];
}

const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
    return &motor_chassis[5];
}


//const motor_measure_t *get_trigger_motor_measure_point(void)
//{
//    return &motor_chassis[6];
//}

const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[(i & 0x03)];
}
