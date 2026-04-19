/**
 * @file drv_can.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的CAN通信初始化与配置流程
 * @version 0.1
 * @date 2022-08-02
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_can.h"
#include "main.h"
#include "CAN_receive.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Struct_CAN_Manage_Object CAN1_Manage_Object = {0};
Struct_CAN_Manage_Object CAN2_Manage_Object = {0};
// CAN通信发送缓冲区

char flag_Yaw=0,mit_flag=0,Stall_flag_head=0;
uint16_t mit_count=0;
union datafloat
{ 
	float data_f;
	char data_c[4];
}SCFsend,POWERFsend;

/* Private function declarations ---------------------------------------------*/

/* function prototypes -------------------------------------------------------*/

#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }

/**
 * @brief 初始化CAN总线
 *
 * @param hcan CAN编号
 * @param Callback_Function 处理回调函数
 */
void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function)
{
    HAL_CAN_Start(hcan);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);

    if (hcan->Instance == CAN1)
    {
			CAN1_Manage_Object.CAN_Handler = hcan;
			CAN1_Manage_Object.Callback_Function = Callback_Function;
			CAN_Filter_Mask_Config(hcan, CAN_FILTER(0) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
			CAN_Filter_Mask_Config(hcan, CAN_FILTER(1) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }
		else if (hcan->Instance == CAN2)
    {
        CAN2_Manage_Object.CAN_Handler = hcan;
        CAN2_Manage_Object.Callback_Function = Callback_Function;
				CAN_Filter_Mask_Config(hcan, CAN_FILTER(13) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
        CAN_Filter_Mask_Config(hcan, CAN_FILTER(14) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }
}

/**
 * @brief 配置CAN的过滤器
 *
 * @param hcan CAN编号
 * @param Object_Para 编号 | FIFOx | ID类型 | 帧类型
 * @param ID ID
 * @param Mask_ID 屏蔽位(0x3ff, 0x1fffffff)
 */
void CAN_Filter_Mask_Config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask_ID)
{
    CAN_FilterTypeDef can_filter_init_structure;

    assert_param(hcan != NULL);

    if ((Object_Para & 0x02))
    {
        //数据帧
        //掩码后ID的高16bit
        can_filter_init_structure.FilterIdHigh = ID << 3 << 16;
        //掩码后ID的低16bit
        can_filter_init_structure.FilterIdLow = ID << 3 | ((Object_Para & 0x03) << 1);
        // ID掩码值高16bit
        can_filter_init_structure.FilterMaskIdHigh = Mask_ID << 3 << 16;
        // ID掩码值低16bit
        can_filter_init_structure.FilterMaskIdLow = Mask_ID << 3 | ((Object_Para & 0x03) << 1);
    }
    else
    {
        //其他帧
        //掩码后ID的高16bit
        can_filter_init_structure.FilterIdHigh = ID << 5;
        //掩码后ID的低16bit
        can_filter_init_structure.FilterIdLow = ((Object_Para & 0x03) << 1);
        // ID掩码值高16bit
        can_filter_init_structure.FilterMaskIdHigh = Mask_ID << 5;
        // ID掩码值低16bit
        can_filter_init_structure.FilterMaskIdLow = ((Object_Para & 0x03) << 1);
    }
    //滤波器序号, 0-27, 共28个滤波器, 前14个在CAN1, 后14个在CAN2
    can_filter_init_structure.FilterBank = Object_Para >> 3;
    //滤波器绑定FIFO0
    can_filter_init_structure.FilterFIFOAssignment = (Object_Para >> 2) & 0x01;
    //使能滤波器
    can_filter_init_structure.FilterActivation = ENABLE;
    //滤波器模式，设置ID掩码模式
    can_filter_init_structure.FilterMode = CAN_FILTERMODE_IDMASK;
    // 32位滤波
    can_filter_init_structure.FilterScale = CAN_FILTERSCALE_32BIT;
    //从机模式选择开始单元
    can_filter_init_structure.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(hcan, &can_filter_init_structure);
}

/**
 * @brief 发送数据帧
 *
 * @param hcan CAN编号
 * @param ID ID
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return uint8_t 执行状态
 */
uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t used_mailbox;

    //检测传参是否正确
    assert_param(hcan != NULL);

    tx_header.StdId = ID;
    tx_header.ExtId = 0;
    tx_header.IDE = 0;
    tx_header.RTR = 0;
    tx_header.DLC = Length;

    return (HAL_CAN_AddTxMessage(hcan, &tx_header, Data, &used_mailbox));
}

/**
  * @brief          hal库CAN回调函数,接收电机数据
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
//    CAN_RxHeaderTypeDef rx_header;
		static Struct_CAN_Rx_Buffer can_rx_buffer;
    if(hcan->Instance == CAN2){
			HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0, &can_rx_buffer.Header, can_rx_buffer.Data);
			CAN2_Manage_Object.Callback_Function(&can_rx_buffer);
		}

    else if (hcan->Instance == CAN1)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0, &can_rx_buffer.Header, can_rx_buffer.Data);
        CAN1_Manage_Object.Callback_Function(&can_rx_buffer);
    }
}


/**
 * @brief HAL库CAN接收FIFO1中断
 *
 * @param hcan CAN编号
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    static Struct_CAN_Rx_Buffer can_rx_buffer;

    if (hcan->Instance == CAN1)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1, &can_rx_buffer.Header, can_rx_buffer.Data);
        CAN1_Manage_Object.Callback_Function(&can_rx_buffer);
    }
		else if (hcan->Instance == CAN2)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1, &can_rx_buffer.Header, can_rx_buffer.Data);
        CAN2_Manage_Object.Callback_Function(&can_rx_buffer);
    }
}
/**
 * @brief HAL库CAN接收FIFO1中断
 *
 * @param hcan CAN编号
 */


/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
int16_t Rx_ch0, Rx_ch2, Rx_ch3,Rx_roll,Rx_ch1,jiao__du;
uint8_t Rx_s1;
extern int16_t Rx_Encoder_Motor51,Rx_Omega_Motor51,Rx_Torque_Motor51,Rx_Temperature_Motor51;
void CAN_Remote_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    uint8_t *Rx_Data = Rx_Buffer->Data;
		char i;
    switch (Rx_Buffer->Header.StdId)
    {
		
				
			
			case(0x115):
			{
				flag_Yaw=1;
				jiao__du = (Rx_Data[0] << 8) | Rx_Data[1];
				Stall_flag_head=Rx_Data[3];
				break;
			}
				case (0x13):
			{
				dm_motor_fbdata(&motor[Motor1], Rx_Data);
				mit_flag=0;
				mit_count=0;
//				motor_chassis[6].last_ecd=motor_chassis[6].ecd;
//				motor_chassis[6].ecd= (Rx_Data[0] << 8) | Rx_Data[1];
//				motor_chassis[6].speed_rpm = ((Rx_Data[2] << 8) | Rx_Data[3]);
//				motor_chassis[6].given_current = (Rx_Data[4] << 8) | Rx_Data[5];
				break;
			}
        
			default:
        {
            break;
        }
		
		}
			
    
}
int16_t Rx_Omega_Motor51_try;
void CAN2_Remote_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
	uint8_t *Rx_Data = Rx_Buffer->Data;
	    switch (Rx_Buffer->Header.StdId)
    {
				case CAN_3508_M1_ID:
        case CAN_3508_M2_ID:
        case CAN_3508_M3_ID:
        case CAN_3508_M4_ID:
        {
            static uint8_t i = 0;
            //get motor id
            i = Rx_Buffer->Header.StdId - CAN_3508_M1_ID;
            get_motor_measure(&motor_chassis[i], Rx_Data);
            break;
        }
				case (0x205):
				{
					Rx_Encoder_Motor51 = (Rx_Data[0] << 8) | Rx_Data[1];
					Rx_Omega_Motor51 = (Rx_Data[2] << 8) | Rx_Data[3];
					Rx_Torque_Motor51 = (Rx_Data[4] << 8) | Rx_Data[5];
					Rx_Temperature_Motor51 = Rx_Data[6];
//					Rx_Omega_Motor51_try=Rx_Encoder_Motor51/200;
					break;
				}
        default:
        {
            break;
        }

    }
}