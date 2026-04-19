/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "CAN_receive.h"
#include "bsp_can.h"
#include "pid.h"
#include "ist8310driver.h"
#include "ist8310driver_middleware.h"
#include "pid6.h"
#include "drv_can.h"
#include "vofa_xieyi.h"
#include "arm_math.h" 
#include "Task_referee.h"
#include "Task_UI.h"
#include "referee.h"
#include "remote_task.h"
#include "Mecanum.h"
#include "chassic_feedforward.h"
#include "Pargrame.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
//char  W,S,A,D,CTRL,SHIFT,Q,E,R,F,G,Z,X,C,V,B;
typedef struct {
    uint16_t W : 1;  
    uint16_t S : 1;
    uint16_t A : 1;  
    uint16_t D : 1;
	  uint16_t CTRL : 1;  
    uint16_t SHIFT : 1;
	  uint16_t Q : 1;  
    uint16_t E : 1;
	  uint16_t R : 1;  
    uint16_t F : 1;
	  uint16_t G : 1;  
    uint16_t Z : 1;
	  uint16_t X : 1;  
    uint16_t C : 1;
	  uint16_t V : 1;  
    uint16_t B : 1;
} KeyState_t;
typedef struct {
    int sx ;  
    int sy ;
	  int16_t sx_f ;
	  int16_t sy_f ;

} shu;
shu shu1;
shu shu2;
shu shu3;
KeyState_t key;
KeyState_t key_s;
//_Static_assert(sizeof(KeyState_t) == 2, "KeyState_t size mismatch!");
const motor_measure_t *motor_data1;
const motor_measure_t *motor_data2;
const motor_measure_t *motor_data3;
const motor_measure_t *motor_data4;


void motor_chassis_init(void)
{
    for(int i=0;i<4;i++)
    {
        motor_chassis[i] = *get_chassis_motor_measure_point(i); 
    }
}
int16_t sudu[4];
int16_t sudu1,sudu2,sudu3,sudu4,mubiao1,mubiao2,mubiao3,mubiao4;
uint8_t Rx_data[18];
RC_Ctl_t RC_Ctl,RC_Ctl2;
RC_Ctl_t RC_Ctl,RC_Ctl3;
RC_Ctl_t RC_Ctl,RC_Ctlbodan;
RC_Ctl_t RC_Ctl,RC_Ctl4;
RC_Ctl_t RC_Ctl,RC_Ctl5;
RC_Ctl_t RC_Ctl,RC_Ctlmoca;
RC_Ctl_t RC_Ctl,RC_Ctlpitch;
RC_Ctl_t RC_Ctl,RC_Ctlxiao;
RC_Ctl_t RC_Ctl,dipan_RC_Ctl;
int cout;

fp32 mag[3];
char cout1;
char cout11;
char cout111;
float jiao_du;
fp32 mag[3];
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == IST8310_DRDY_Pin)
    {
        ist8310_read_mag(mag);
    }

}
BaseType_t xHigherPriorityTaskWoken = pdFALSE;
///////////////////////6020////
extern moto_info_t motor_info[MOTOR_MAX_NUM];
int16_t led_cnt;
pid_struct_t motor_pid[7];
float target_speed=0;
uint16_t pwm_pulse = 1080;  // default pwm pulse width:1080~1920

int a;
int b;
int bodan;
int asd;
int asd2;

pid_t pid3508v,pid3508pos;
const motor_measure_t *hahaha3508;
const motor_measure_t *motor6020;
int16_t iref_inner;
float pos_now,pos_temp,pos_set=0,vel_set=192;

float key1_value;
char bo;

float target_angle = 0.0f;
float yijie_sudo,last_yijie_sudo,s;
float aaa=0,y,yaok,mubiaoa=3300;

//float shu1=0,shu2=0,shu3=0;
float mu_sudo,mubiao_jiaodu;
int jiajia,jiajia2;
float last_jiao,xian_jiao,su;

int16_t av,ddc,c;

extern CAN_HandleTypeDef hcan1;
uint8_t CAN1__tx_data[8];
uint8_t CAN1__tx_data2[8];
int ccccc;

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId myTask02Handle;
osThreadId myTask03Handle;
osThreadId myTask04Handle;
osThreadId myTask05Handle;
osThreadId myTask06Handle;
osMessageQId myQueue01Handle;
osMessageQId myQueue02Handle;
osMessageQId myQueue03Handle;
osMessageQId myQueue04Handle;
osMessageQId myQueue05Handle;
osMessageQId myQueue06Handle;
osMessageQId myQueue07Handle;
osMessageQId myQueue08Handle;
osMessageQId myQueue09Handle;
osMessageQId myQueue10Handle;
osMessageQId myQueue11Handle;
osMessageQId myQueue12Handle;
osMessageQId myQueue13Handle;
osMessageQId myQueue14Handle;
osMessageQId myQueue15Handle;
osMessageQId myQueue16Handle;
osMessageQId myQueue17Handle;
osMessageQId myQueue18Handle;
osMessageQId myQueue19Handle;
osMessageQId myQueue20Handle;
osMessageQId myQueue21Handle;
osMessageQId myQueue22Handle;
osMessageQId myQueue23Handle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void StartTask02(void const * argument);
void StartTask03(void const * argument);
void StartTask04(void const * argument);
void StartTask05(void const * argument);
void StartTask06(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
int countt,flag;
int mmm;
ext_game_robot_state_t robot_state;
uint16_t data[10]={0};
void remote_send()
{
    CAN1__tx_data[0] = data[0]>> 8;  // ch0高字节
    CAN1__tx_data[1] = data[0];       // ch0低字节
    CAN1__tx_data[2] = data[1]>> 8;  // ch2高字节
    CAN1__tx_data[3] = data[1] ;      // ch2低字节
    CAN1__tx_data[4] = data[2]>> 8;  // ch3高字节
    CAN1__tx_data[5] = data[2]  ;     // ch3低字节
    CAN1__tx_data[6] = data[3] >> 8; // roll高字节
    CAN1__tx_data[7] = data[3]   ;   // roll低字节
    CAN_Send_Data(&hcan1, 0x114, CAN1__tx_data, 8); // 修改长度为8
}

uint8_t scale_joystick(uint16_t raw_value)
{
    // �޷�ȷ����������Ч��Χ
    if(raw_value < 364) raw_value = 364;
    if(raw_value > 1684) raw_value = 1684;
    
    // ����������ľ�ȷ���ż���
    uint32_t scaled = (uint32_t)(raw_value - 364) * 255;
    scaled += 660;  // ���Ӱ�����ֵ������������
    return (uint8_t)(scaled / 1320);
}
#define SCALE_FACTOR 16 // Q16 ��ʽ
#define ANGLE_MAX    360
#define OUTPUT_MAX   8191

int32_t angle_to_value_q16(int32_t angle_degrees) {
    // ȷ�������� [0, 360)
    angle_degrees = angle_degrees % ANGLE_MAX;
    if (angle_degrees < 0) angle_degrees += ANGLE_MAX;

    // ����ӳ��ֵ��Q16���ȣ�
    int64_t temp = (int64_t)angle_degrees * OUTPUT_MAX * (1 << SCALE_FACTOR);
    temp = temp / ANGLE_MAX;

    // �������벢������������
    return (temp + (1 << (SCALE_FACTOR - 1))) >> SCALE_FACTOR;
}
typedef struct {
    float qh ;  
    float zy ;
	  float yao_qh ;
   	float yao_zy ;

} LXH;
LXH lxh;
typedef struct {
    float shang_qh ;  
	  float xia_qh ;
	  float zhong_qh ;
	
    float shang_zy ;  
	  float xia_zy ; 
  	float zhong_zy ;
} SKJ;
SKJ skj;
typedef struct {
    float sudo_chengji ;  
	  float xiao_tuoluo ;
	  float flag0 ;
} LUH;
LUH luh;
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* definition and creation of myQueue01 */
  osMessageQDef(myQueue01, 16, uint16_t);
  myQueue01Handle = osMessageCreate(osMessageQ(myQueue01), NULL);

  /* definition and creation of myQueue02 */
  osMessageQDef(myQueue02, 16, uint16_t);
  myQueue02Handle = osMessageCreate(osMessageQ(myQueue02), NULL);

  /* definition and creation of myQueue03 */
  osMessageQDef(myQueue03, 16, uint16_t);
  myQueue03Handle = osMessageCreate(osMessageQ(myQueue03), NULL);

  /* definition and creation of myQueue04 */
  osMessageQDef(myQueue04, 16, uint16_t);
  myQueue04Handle = osMessageCreate(osMessageQ(myQueue04), NULL);

  /* definition and creation of myQueue05 */
  osMessageQDef(myQueue05, 16, uint16_t);
  myQueue05Handle = osMessageCreate(osMessageQ(myQueue05), NULL);

  /* definition and creation of myQueue06 */
  osMessageQDef(myQueue06, 16, uint16_t);
  myQueue06Handle = osMessageCreate(osMessageQ(myQueue06), NULL);

  /* definition and creation of myQueue07 */
  osMessageQDef(myQueue07, 16, uint16_t);
  myQueue07Handle = osMessageCreate(osMessageQ(myQueue07), NULL);

  /* definition and creation of myQueue08 */
  osMessageQDef(myQueue08, 16, uint16_t);
  myQueue08Handle = osMessageCreate(osMessageQ(myQueue08), NULL);

  /* definition and creation of myQueue09 */
  osMessageQDef(myQueue09, 16, uint16_t);
  myQueue09Handle = osMessageCreate(osMessageQ(myQueue09), NULL);

  /* definition and creation of myQueue10 */
  osMessageQDef(myQueue10, 16, uint16_t);
  myQueue10Handle = osMessageCreate(osMessageQ(myQueue10), NULL);

  /* definition and creation of myQueue11 */
  osMessageQDef(myQueue11, 16, uint16_t);
  myQueue11Handle = osMessageCreate(osMessageQ(myQueue11), NULL);

  /* definition and creation of myQueue12 */
  osMessageQDef(myQueue12, 16, uint16_t);
  myQueue12Handle = osMessageCreate(osMessageQ(myQueue12), NULL);

  /* definition and creation of myQueue13 */
  osMessageQDef(myQueue13, 16, uint16_t);
  myQueue13Handle = osMessageCreate(osMessageQ(myQueue13), NULL);

  /* definition and creation of myQueue14 */
  osMessageQDef(myQueue14, 16, uint16_t);
  myQueue14Handle = osMessageCreate(osMessageQ(myQueue14), NULL);

  /* definition and creation of myQueue15 */
  osMessageQDef(myQueue15, 16, uint16_t);
  myQueue15Handle = osMessageCreate(osMessageQ(myQueue15), NULL);

  /* definition and creation of myQueue16 */
  osMessageQDef(myQueue16, 16, uint16_t);
  myQueue16Handle = osMessageCreate(osMessageQ(myQueue16), NULL);

  /* definition and creation of myQueue17 */
  osMessageQDef(myQueue17, 16, uint16_t);
  myQueue17Handle = osMessageCreate(osMessageQ(myQueue17), NULL);

  /* definition and creation of myQueue18 */
  osMessageQDef(myQueue18, 16, uint16_t);
  myQueue18Handle = osMessageCreate(osMessageQ(myQueue18), NULL);

  /* definition and creation of myQueue19 */
  osMessageQDef(myQueue19, 16, uint16_t);
  myQueue19Handle = osMessageCreate(osMessageQ(myQueue19), NULL);

  /* definition and creation of myQueue20 */
  osMessageQDef(myQueue20, 16, uint16_t);
  myQueue20Handle = osMessageCreate(osMessageQ(myQueue20), NULL);

  /* definition and creation of myQueue21 */
  osMessageQDef(myQueue21, 16, uint16_t);
  myQueue21Handle = osMessageCreate(osMessageQ(myQueue21), NULL);

  /* definition and creation of myQueue22 */
  osMessageQDef(myQueue22, 16, uint16_t);
  myQueue22Handle = osMessageCreate(osMessageQ(myQueue22), NULL);

  /* definition and creation of myQueue23 */
  osMessageQDef(myQueue23, 16, uint16_t);
  myQueue23Handle = osMessageCreate(osMessageQ(myQueue23), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityHigh, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of myTask02 */
  osThreadDef(myTask02, StartTask02, osPriorityIdle, 0, 128);
  myTask02Handle = osThreadCreate(osThread(myTask02), NULL);

  /* definition and creation of myTask03 */
  osThreadDef(myTask03, StartTask03, osPriorityIdle, 0, 128);
  myTask03Handle = osThreadCreate(osThread(myTask03), NULL);

  /* definition and creation of myTask04 */
  osThreadDef(myTask04, StartTask04, osPriorityIdle, 0, 128);
  myTask04Handle = osThreadCreate(osThread(myTask04), NULL);

  /* definition and creation of myTask05 */
  osThreadDef(myTask05, StartTask05, osPriorityIdle, 0, 128);
  myTask05Handle = osThreadCreate(osThread(myTask05), NULL);

  /* definition and creation of myTask06 */
  osThreadDef(myTask06, StartTask06, osPriorityIdle, 0, 128);
  myTask06Handle = osThreadCreate(osThread(myTask06), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
int16_t Rx_Encoder_Motor51,Rx_Omega_Motor51,Rx_Torque_Motor51,Rx_Temperature_Motor51;
int moca_yaokong;
float sudu_6020,su2,mu=0,su2_ff;
int16_t sudo_60;
int sudo_60_output;
int zuo_y;
int di_chu;
uint8_t CAN1_0x1ff_Tx_Data[8];
extern int16_t jiao__du;
int32_t jiaodu2222;
int al;
int xian_jiao1;
int a6020_jjj=0,a6020_jjj2=0,ssss1=1,ssss2=1;
int yuntai_panduan;
int flag;
int zhengfu;
int fflag;
int shubiao_yuntai_flag_x,shubiao_yuntai_flag_y,zhi_y;
int16_t zhi_x;
int yyy222;
int dianliu_bodan;
char yaw_flag=2;
int flag_jieshou,flag_jieshou2;
int dipan_sui_shou,dipan_sui_shou2;
int16_t yao_Feedforward=7900,nowtime_Feedforward,i_max_try,sudo_60_try,su_try,feed_for_try,error_for_try,for_de,current_chassis[4];
float nowtime_Feedforward_try,x_real,y_real,w_real,w_last;
float pos_try;
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
	
//	can_filter_init();
	mu_sudo=0;
	
	pid_init(&motor_pid[2], 0.1f, 0.0015f, 0.12f, 0, 40);//yaw位置环
//	pid_init(&motor_pid[3], 600, 8, 0, 8000, 30000);
//	pid_init(&motor_pid[3], 730, 0.6, 0, 1000, 30000);
//	pid_init(&motor_pid[3], 900, 1.0, 0, 2500, 30000);//yaw速度环
	pid_init(&motor_pid[3], 1000, 0.3, 25, 1500, 30000);
	
//	pid_init(&motor_pid[2], 0.03, 0.00001, 0.5, 20000, 20000); //init pid parameter, kp=40, ki=3, kd=0, output limit = 30000
//	pid_init(&motor_pid[3], 200, 20, 0, 20000, 20000); //init pid parameter, kp=40, ki=3, kd=0, output limit = 30000
	//*********PID有问题，小陀螺时头会跟着偏底盘方向偏
	
	while(flag_Yaw!=1)
	{
		vTaskDelay(10);
	}
	mit_flag=1;
	dm_motor_init();
//	dm_motor_enable(&hcan1,&motor[Motor1]);
	while(mit_flag==1)
	{
		dm_motor_enable(&hcan1,&motor[Motor1]);
		vTaskDelay(10);
	}
	
	mu=angle_to_value_q16(jiao__du);
  /* Infinite loop */
  for(;;)
  {
//		al = jiao__du;
		jiaodu2222 = angle_to_value_q16(jiao__du);
		if( pdTRUE == xQueueReceive( myQueue17Handle,&shu2.sx,1)){
			zhi_x = shu2.sx;
			if((zhi_x<3)&&(zhi_x>-3))
			{
				zhi_x=0;
			}
		}else
		{
			CAN1_0x1ff_Tx_Data[0] = 0;
			CAN1_0x1ff_Tx_Data[1] = 0;
			CAN_Send_Data(&hcan2, 0x1ff, CAN1_0x1ff_Tx_Data, 2);
		}


		if( pdTRUE == xQueueReceive( myQueue11Handle,&dipan_RC_Ctl.rc.s2,1)){
			yuntai_panduan = dipan_RC_Ctl.rc.s2;
		}
		if(( pdTRUE == xQueueReceive( myQueue04Handle,&RC_Ctl4.rc.ch0,1))&&(yyy222==0))
		{ 
			 yaok = RC_Ctl4.rc.ch0;
		}
		if(yuntai_panduan==1)
		{
			yaok=1024+zhi_x*3.f;
		}

		flag = Rx_Encoder_Motor51;
		if(yaok!=0){
			mubiao_jiaodu=(1024-yaok)*0.02f;
			if(mubiao_jiaodu!=0)
			{
				yaw_flag=0;//yaw轴有新的目标点				
			}
			mu+=mubiao_jiaodu;
			if(mu>8192)
			{
				mu-=8192;
			}
			else if(mu<0)
			{
				mu+=8192;
			}
			
			if(mu - jiaodu2222 > 4096)    
			{
				jiaodu2222 += 8192;       
			}
			else if(mu - jiaodu2222 < -4096)
			{
				jiaodu2222 = jiaodu2222 - 8192;
			}else
			{
				
			}
			su2 =pid_calc(&motor_pid[2],mu,jiaodu2222);		
//			su2=(1024-yaok)*0.06f;
//			feed_for_try=motor_pid[5].err[0];
//			if(dipan_sui_shou2==2)
//			{
//				su2+=pid_calc(&motor_pid[5],6064,flag_jieshou2);
//			}
//			else if((ssss2==2)&&(dipan_sui_shou2!=2))
//			{
//				
//			}
			w_last=0.7f*w_last+0.3f*w_real;
//			su2+=w_last*9.549f;
			su2+=w_last*9.549f;
			pos_try=Rx_Encoder_Motor51/210.f;
//			su_try=flag_jieshou2;
			yijie_sudo=Rx_Omega_Motor51;
			last_yijie_sudo=0.7f*last_yijie_sudo+0.3f*Rx_Omega_Motor51;
			sudo_60= pid_calc(&motor_pid[3],su2,last_yijie_sudo);
//			sudo_60=0;
//			if((Rx_Encoder_Motor51<5000)&&(Rx_Encoder_Motor51>800))
//			{
//				nowtime_Feedforward=yao_Feedforward;
//			}
//			else if(Rx_Encoder_Motor51<800)
//			{
//				nowtime_Feedforward=yao_Feedforward*(1-(float)Rx_Encoder_Motor51/28666.7f);
//			}
//			else if(Rx_Encoder_Motor51>5000)
//			{
//				nowtime_Feedforward=yao_Feedforward*(1-(float)(8191-Rx_Encoder_Motor51)/119636.0f);
//			}
			if(Rx_Encoder_Motor51<1167)
			{
				nowtime_Feedforward=yao_Feedforward-300;
			}
			else if((1100<Rx_Encoder_Motor51)&&(Rx_Encoder_Motor51<2940))
			{
				nowtime_Feedforward=yao_Feedforward+2500;
			}
			else if((2940<Rx_Encoder_Motor51)&&(Rx_Encoder_Motor51<5670))
			{
				nowtime_Feedforward=yao_Feedforward+100;
			}
			else
			{
				nowtime_Feedforward=yao_Feedforward+1500;
			}
			
			nowtime_Feedforward_try=(float)nowtime_Feedforward/200;
			if(yijie_sudo>10)
			{
				sudo_60_output=sudo_60+nowtime_Feedforward;
			}
			else if (yijie_sudo<-10)
			{
				sudo_60_output=sudo_60-nowtime_Feedforward;
			}
			else
			{
				sudo_60_output=sudo_60+yijie_sudo*nowtime_Feedforward/10;
			}
//			sudo_60_output=nowtime_Feedforward;
//			error_for_try=nowtime_Feedforward;///我真的是艹了  如果会抖，快速上下抖，查看输出，有可能是电流变量超限幅了
//			sudo_60=nowtime_Feedforward;
			LIMIT_MIN_MAX(sudo_60_output,-29000,29000);
//			sudo_60_try=sudo_60/750;
			CAN1_0x1ff_Tx_Data[0] = (int16_t)sudo_60_output >> 8;
			CAN1_0x1ff_Tx_Data[1] = (int16_t)sudo_60_output;
			
			CAN_Send_Data(&hcan2, 0x1ff, CAN1_0x1ff_Tx_Data, 2);
		/* send motor control message through can bus*/	
	  	}
		else
		{
			CAN1_0x1ff_Tx_Data[0] = 0;
			CAN1_0x1ff_Tx_Data[1] = 0;
			CAN_Send_Data(&hcan2, 0x1ff, CAN1_0x1ff_Tx_Data, 2);
		}
			
		xQueueSend(myQueue13Handle,&zhengfu,portMAX_DELAY);
		xQueueSend(myQueue12Handle,&flag,portMAX_DELAY);
		xQueueSend(myQueue08Handle,&Rx_Encoder_Motor51,portMAX_DELAY);
		
		vTaskDelay(3);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/

int yao2,yao3;//遥控器通道输入，通常代表前后/左右移动指令（如ch2、ch3），用于底盘速度解算。
float sin_yaw,cos_yaw;//当前底盘朝向（yaw角）的正弦、余弦值，用于将遥控器输入从机器人坐标系转换到世界坐标系，实现“无头模式”或小陀螺运动。
float  xx,yy,Vx_h,Vy_h,Vx_c,Vy_c,Vw_c,Vw_c_try,wc_last;//经过坐标变换后的目标速度分量，xx/yy分别代表X、Y方向的速度分解，最终用于四轮速度分配。
float hudu,error_yaw;//记录底盘当前与初始角度的差值（弧度/编码器单位），用于小陀螺模式下的旋转补偿。
int CH0;//存储遥控器
float sigma;//用于归一化速度值,防止超功率
int vx_key,vy_key;
char chassis_flag,state_flag;
int zhengfu_shou,zhengfu_shou2;

int f,f2;
int xiao_tuo=0,dipan=0;//标志位，判断是小陀螺还是底盘随动
//ID1为右前，ID2为左后，ID3为左前,ID4为右后

/*
 *函数简介:麦轮逆运动解算
 *参数说明:x轴速度,单位m/s(以前为正)
 *参数说明:y轴速度,单位m/s(以左为正)
 *参数说明:z轴转速,单位rad/s(以逆时针为正)
 *返回类型:无
 *备注:速度转速转换系数:
 *	   w'=v/R (rad/s)=v/(2Π×R) (r/s)=60×v/(2Π×R) (r/min)=1/19 w
 *	   ⇒ w=19×60×v/(2Π×R/100)=19×60×100×v/(2Π×R)=18143.663512×v/R,R单位cm
 *备注:麦轮半径参数在上方宏定义Mecanum_WheelRadius修改,默认7cm,转换参数2591.95
 *备注:底盘中心到轮子中心的距离由上方宏定义x轴分量Mecanum_rx和y轴分量Mecanum_ry决定
 */
void Mecanum_InverseMotionControl(float v_x,float v_y,float w)
{
	//逆运动解算
//	mubiao[3]=(int16_t)((-v_x-v_y+w*(Mecanum_rx+Mecanum_ry)/100.0f)/Mecanum_WheelRadius*18143.663512f);//左前轮
//	mubiao[1]=(int16_t)((v_x-v_y+w*(Mecanum_rx+Mecanum_ry)/100.0f)/Mecanum_WheelRadius*18143.663512f);//右前轮
//	mubiao[0]=(int16_t)((-v_x+v_y+w*(Mecanum_rx+Mecanum_ry)/100.0f)/Mecanum_WheelRadius*18143.663512f);//左后轮
//	mubiao[2]=(int16_t)((v_x+v_y+w*(Mecanum_rx+Mecanum_ry)/100.0f)/Mecanum_WheelRadius*18143.663512f);//右后轮
	
	mubiao[3]=(int16_t)((-v_x-v_y+w*0.4425f)*2387.32415f);//左前轮
	mubiao[1]=(int16_t)((v_x-v_y+w*0.4425f)*2387.32415f);//右前轮
	mubiao[0]=(int16_t)((-v_x+v_y+w*0.4425f)*2387.32415f);//左后轮
	mubiao[2]=(int16_t)((v_x+v_y+w*0.4425f)*2387.32415f);//右后轮
	
//	Mecanum_ControlSpeed(LeftFrontSpeed,RightFrontSpeed,LeftRearSpeed,RightRearSpeed);//M3508速度控制
}

//底盘正解
void Mecanum_CorrentControl(int16_t sudo[4],float *vx,float *vy,float *w)
{
		*vx=(sudu[2]+sudu[1]-sudu[0]-sudu[3])/9549.2966f;
		*vy=(sudu[2]-sudu[1]+sudu[0]-sudu[3])/9549.2966f;
		*w=(sudu[2]+sudu[1]+sudu[0]+sudu[3])/4225.5637255f;
}
float ChassisPID[3]={20.f,0.38f,0.f};//7,0.1,5   10,2,5

static void chassis_Pid_Init()
{
	for(int i=0;i<4;i++)
	{
		PID_Init(&Chassis_Control_Pid[i],PID_POSITION,ChassisPID,15000,1000);
	}
}

void chassis_protect(char chassis_power,int16_t *chassis_out)
{
	float current_out=819.2f;//输出值与电流的比较值，当前为3508值（例3508的发送报文范围为-16384~18384，对应-20A~20A，819.2为两个值相除）
	float current_max=current_out*chassis_power/24.f,sum_current;
	sum_current=abs(chassis_out[0])+abs(chassis_out[1])+abs(chassis_out[2])+abs(chassis_out[3]);
	if(sum_current>current_max)
	{
		for(int i=0;i<4;i++)
		{
			chassis_out[i]=(int16_t)(chassis_out[i]*current_max/sum_current);
		}
	}
}
/* USER CODE END Header_StartTask02 */
void StartTask02(void const * argument)
{
  /* USER CODE BEGIN StartTask02 */
//	can_filter_init(); // 初始化CAN滤波器，确保只接收需要的CAN消息
	chassis_Pid_Init(); // 初始化底盘PID控制器参数
	motor_chassis_init(); // 初始化底盘电机测量结构体
	motor_data1=get_chassis_motor_measure_point(0);// 获取底盘1号电机测量指针，以此类推
	motor_data2=get_chassis_motor_measure_point(1);
	motor_data3=get_chassis_motor_measure_point(2);
	motor_data4=get_chassis_motor_measure_point(3);
	HAL_UART_Receive_DMA(&huart3,Rx_data,18);
	int o;//4,0,5,0,5000
//	pid_init(&motor_pid[4], 0.003,0.0000008,0, 0.05, 2); //init pid parameter, kp=40, ki=3, kd=0, output limit = 30000   3  0   10 初始化底盘相关的PID参数
	pid_init(&motor_pid[4], 0.003f,0.000002f,0.0015f, 0.02f, 3);//底盘跟随位置环
	skj.zhong_qh = 1024; // 设置中间点（前后）摇杆值
	skj.zhong_zy = 1024; // 设置中间点（左右）摇杆值
	skj.xia_qh = 364;    // 设置最小（前后）摇杆值
	skj.xia_zy = 364;    // 设置最小（左右）摇杆值
	skj.shang_qh = 1684; // 设置最大（前后）摇杆值
	skj.shang_zy = 1684; // 设置最大（左右）摇杆值

	char Step_progress_x=4,Step_progress_y=2;//键鼠模式下速度增加角.速度系数
	float Step_progress_w=0.025f;//角速度系数
	uint16_t SHIFT_flag=0;
	// 初始化按键状态
	key.A = 0;
	key.B = 0;
	key.C = 0;
	key.CTRL = 0;
	key.D = 0;
	key.E = 0;
	key.F = 0;
	key.G = 0;
	key.Q = 0;
	key.R = 0;
	key.S = 0;
	key.SHIFT = 0;
	key.V = 0;
	key.W = 0;
	key.X = 0;
	key.Z = 0;
	
	char tuoluo_flag=0;
  /* Infinite loop */
  for(;;)
  {
	//******* 键盘操作模式*********/
		// 1. 接收来自其他任务的消息队列数据，更新本地变量
		if(pdTRUE == xQueueReceive( myQueue13Handle,&zhengfu_shou,1))
		{
        	zhengfu_shou2 = zhengfu_shou; // 接收正负方向
		}
		if(pdTRUE == xQueueReceive( myQueue12Handle,&flag_jieshou,1)){
			if(flag_jieshou<1968)
			{
				flag_jieshou2=flag_jieshou+8192;
			}
			else
			{
				flag_jieshou2 = flag_jieshou; // 接收标志位
			}
		}
		if(pdTRUE == xQueueReceive( myQueue07Handle,&RC_Ctl5.rc.ch0,1)){
			CH0 = RC_Ctl5.rc.ch0; // 接收遥控器通道0
		}
		else 
		{
			CH0=0;
		}
		if(pdTRUE == xQueueReceive( myQueue10Handle,&dipan_sui_shou,1))
		{
			dipan_sui_shou2 = dipan_sui_shou; // 接收底盘随动标志
		}
		if( pdTRUE == xQueueReceive( myQueue08Handle,&a6020_jjj,1))
		{
			a6020_jjj2 = a6020_jjj; // 接收编码器值
		}
		if( pdTRUE == xQueueReceive( myQueue09Handle,&ssss1,1))
		{
			ssss2 = ssss1; // 接收状态
		}
		if( pdTRUE == xQueueReceive( myQueue01Handle,&RC_Ctl2.rc.ch2,1))
		{
			yao2 = RC_Ctl2.rc.ch2; // 接收遥控器通道2
		}
		if( pdTRUE == xQueueReceive( myQueue19Handle,&SHIFT_flag,1)){
			// if((dipan_sui_shou2==1)&&(ssss2==1))
			// {
			// 	if(SHIFT_flag==1)
			// 	{
			// 		ssss2=2;
			// 		dipan_sui_shou2=4;
			// 	}
			// 	else 
			// 	{
			// 		dipan_sui_shou2=2;
			// 	}
			// }
		}
		if( pdTRUE == xQueueReceive( myQueue02Handle,&RC_Ctl3.rc.ch3,1))
		{
			yao3 = RC_Ctl3.rc.ch3;
		}
		// 2. 处理按键消息，控制小陀螺/底盘运动
		if( pdTRUE == xQueueReceive( myQueue14Handle,&RC_Ctl2.flag.w,1))
		{
			key.W=RC_Ctl2.flag.w&0x01;
			key.S=RC_Ctl2.flag.w>>1&0x01;
			key.A=RC_Ctl2.flag.w>>2&0x01;
			key.D=RC_Ctl2.flag.w>>3&0x01;
		}
		// if((dipan_sui_shou2==1)&&(ssss2==1))
		// {
			
		

		//通过s1,s2进行判断
		if((ssss2==2)&&(dipan_sui_shou2==2))
		{
			Vx_h=(RC_Ctl3.rc.ch3-1024)*V_max/660.f;
			Vy_h=(RC_Ctl2.rc.ch2-1024)*V_max/660.f;
			if(tuoluo_flag==1)
			{
				chassis_flag=2;
				tuoluo_flag=2;
			}
			else if(tuoluo_flag==0)
			{
				chassis_flag=1;//底盘随动模式
			}
			else if(tuoluo_flag==2)
			{
				chassis_flag=2;//小陀螺刚结束时的缓冲
			}
			
		}
		else if((ssss2==2)&&(dipan_sui_shou2==3))
		{
			Vx_h=(RC_Ctl3.rc.ch3-1024)*V_max/660.f;
			Vy_h=(RC_Ctl2.rc.ch2-1024)*V_max/660.f;
			chassis_flag=2;//小陀螺
			tuoluo_flag=1;
		}
		else if((ssss2!=1)&&(dipan_sui_shou2==1))
		{
			Vy_c=0;
			Vx_c=0;
			Vw_c=0;
			chassis_flag=5;//失能模式（无pid）
		}
		else if((ssss2==3)&&(dipan_sui_shou2==2))
		{
			Vx_h=(RC_Ctl3.rc.ch3-1024)*V_max/660.f;
			Vy_h=(RC_Ctl2.rc.ch2-1024)*V_max/660.f;
			chassis_flag=1;//开摩擦轮时的底盘随动
		}
		else if((ssss2==3)&&(dipan_sui_shou2==3))
		{
			Vy_c=0;
			Vx_c=0;
			Vw_c=0;
			chassis_flag=3;//开摩擦轮时轮子不转(有pid)
		}
		else if((ssss2==1)&&(dipan_sui_shou2==1))
		{
			if(key.W==1){ vx_key+=Step_progress_x;}
			else
			{
				if(key.S==1)
				{ 
					vx_key-=Step_progress_x;}
					else{
						if(vx_key>0)
						{
							vx_key-=Step_progress_x/2;
						}
						else if(vx_key<0)
						{
							vx_key+=Step_progress_x/2;
						}
					}
			}
			LIMIT_MIN_MAX(vx_key,-660,660);
			if(key.A==1){
				 vy_key-=Step_progress_y;
			}else{
				if(key.D==1){ 
					vy_key+=Step_progress_y;
				}else{
					if(vy_key>0)
					{
						vy_key-=Step_progress_y/2;
					}
					else if(vy_key<0)
					{
						vy_key+=Step_progress_y/2;
					}
				}

			}
			LIMIT_MIN_MAX(vy_key,-660,660);
			sigma=sqrtf(vx_key*vx_key+vy_key*vy_key);
			if(sigma!=0)
			{
				if(sigma>660)
				{
					Vx_h=vx_key/sigma*V_max;
					Vy_h=vy_key/sigma*V_max;
				}
				else
				{
					Vx_h=vx_key/660.f*V_max;
					Vy_h=vy_key/660.f*V_max;
				}

				
			}
			else
			{
				Vx_h=0;
				Vy_h=0;
			}
			LIMIT_MIN_MAX(Vx_h,-V_max,V_max);
			LIMIT_MIN_MAX(Vy_h,-V_max,V_max);
			if(SHIFT_flag==1)
			{
				chassis_flag=2;//小陀螺
				tuoluo_flag=1;
				Vx_h/=1.8f;
				Vy_h/=1.8f;
			}
			else
			{
				if(tuoluo_flag==1)
				{
					chassis_flag=2;
					tuoluo_flag=2;
				}
				else if(tuoluo_flag==0)
				{
					chassis_flag=1;//底盘随动模式
				}
				else if(tuoluo_flag==2)
				{
					chassis_flag=2;//小陀螺刚结束时的缓冲
				}
			}
		}
		else
		{
			Vy_c=0;
			Vx_c=0;
			Vw_c=0;
			chassis_flag=3;//在有pid的情况下，所有速度为0
		}
        
		
//		sigma=sqrtf(Vx_h*Vx_h+Vy_h*Vy_h);//获取xy轴速度归一化系数
//		if(sigma!=0)//x,y轴速度归一化(正交合成速度不变为标准值)
//		{
//			Vx_h=Vx_h/sigma*V_max;
//			Vy_h=Vy_h/sigma*V_max;
//		}

		switch(chassis_flag)
		{
			case 1:
			{	
				Vx_c=Vx_h;
				Vy_c=Vy_h;
				Vw_c = pid_calc(&motor_pid[4],6064,flag_jieshou2);//6064为中值
				break;
			}
			case 2:
			{
				
				if(a6020_jjj2<6064)
				{
					hudu = 6064-a6020_jjj2;
				}else
				{
					hudu = 14256-a6020_jjj2;
				}
				sin_yaw = arm_sin_f32(2*PI*(hudu/8191.0f));  
				cos_yaw = arm_cos_f32(2*PI*(hudu/8191.0f));

				if(tuoluo_flag==1)
				{
//					if((abs(Vx_h)>0.05f)||(abs(Vy_h)>0.05f))
//					{
//						Vw_c-=Step_progress_w;
//						LIMIT_MIN_MAX(Vw_c,2,W_max);
//					}
//					else
//					{
//						if(((Vw_c-w_real)>0.5f)||(((Vw_c-w_real)<-0.5f)))
						
					Vw_c+=Step_progress_w;
						
					LIMIT_MIN_MAX(Vw_c,0,W_max);

//					}
					
				}
				else if(tuoluo_flag==2)
				{
					if(hudu<2500)
					{
						Vw_c=hudu*W_max/2500.f;//开始减速的编码器值，整体成系数
					}
					// LIMIT_MIN_MAX(Vw_c,0.4,3);
				}
				
				if(((Vw_c>=-0.6)&&(Vw_c<=0.6))&&(tuoluo_flag==2))//小陀螺切换为底盘随动的条件，若一瞬间超功率，可减小改速度值
				{
					tuoluo_flag=0;
				}
				
				Vy_c=Vx_h*sin_yaw+Vy_h*cos_yaw;
				Vx_c=Vx_h*cos_yaw-Vy_h*sin_yaw;
				

				// LIMIT_MIN_MAX(Vw_c,-3,3);
				// if(tuoluo_flag==0){tuoluo_flag=1;}//第一次进入小陀螺模式，标志位置1，记录初始角度f2
				
				break;
			}
			default:
			{
				Vy_c=0;
				Vx_c=0;
				// Vw_c=0;
				break;
			}

		}

		Mecanum_InverseMotionControl(Vx_c,Vy_c,Vw_c);
		
		sudu[0]=motor_data1->speed_rpm;//  更新当前轮子速度
		sudu[1]=motor_data2->speed_rpm;
		sudu[2]=motor_data3->speed_rpm;
		sudu[3]=motor_data4->speed_rpm;
		
		//所有轮子的目标值计算结束
		Mecanum_CorrentControl(sudu,&x_real,&y_real,&w_real);
		//  对四个轮子分别进行PID计算，输出到CAN
		for(o=0;o<4;o++){
			Chassis_Control_Pid[o].out=PID_Calc_1(&Chassis_Control_Pid[o],sudu[o],mubiao[o]);
			
			if(sudu[o]>500)
			{
				Chassis_Control_Pid[o].out+=Fri_comp[o];
			}
			else if (sudu[o]<-500)
			{
				Chassis_Control_Pid[o].out-=Fri_comp[o];
			}
			else
			{
				Chassis_Control_Pid[o].out=Chassis_Control_Pid[o].out+sudu[o]*Fri_comp[o]/500;
			}
			current_chassis[o]=Chassis_Control_Pid[o].out;
		}
		chassis_protect(100,&current_chassis[0]);
		if(chassis_flag==5)
		{
			CAN_cmd_chassis(0,0,0,0);
		}
		else
		{
			CAN_cmd_chassis(Chassis_Control_Pid[0].out,Chassis_Control_Pid[1].out,Chassis_Control_Pid[2].out,Chassis_Control_Pid[3].out);
//			CAN_cmd_chassis(current_chassis[0],current_chassis[1],current_chassis[2],current_chassis[3]);
		}
		
		
		vTaskDelay(3); // 延时3ms，任务调度
   }
			 
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the myTask03 thread.
* @param argument: Not used
* @retval None
*/
int fa,i;
uint16_t pitch_up_load;
int mo_Q,last_mo_Q,mo_Qs;
char safety_lock;
char flag_y,flag_y2,bodan_flag=0;
int16_t y_zhi,y_zhi2;
char yyy2=1;
uint16_t baohu2;
float y_coefficient=0;

/* USER CODE END Header_StartTask03 */
void StartTask03(void const * argument)
{
  /* USER CODE BEGIN StartTask03 */
	
  /* Infinite loop */
  for(;;)
  {
		if( pdTRUE == xQueueReceive( myQueue16Handle,&mo_Q,1)){
			mo_Qs = mo_Q;
			
		  if(mo_Qs==1){
				safety_lock=1;//作为键鼠的标志
			 	data[0]=10;
				baohu2=1;//允许拨盘
				
			}else if(mo_Qs == 2){
				safety_lock=1;
			 	data[0]=0;
				baohu2=2;//不允许拨盘
			}
		}//
		if( pdTRUE == xQueueReceive( myQueue05Handle,&RC_Ctlmoca.rc.s2,1))
		{
			moca_yaokong = RC_Ctlmoca.rc.s2;  
		}
		if(moca_yaokong!=1)
			{
				safety_lock=0;
				//作为不进入键鼠的标志
			}
		if( pdTRUE == xQueueReceive( myQueue21Handle,&y_zhi,1)){
			y_zhi2 = y_zhi;
			if((y_zhi2>3)||(y_zhi2<-3))
			{
				pitch_up_load=-y_zhi2*18.f+1024;
				LIMIT_MIN_MAX(pitch_up_load,364,1684);

			}else
			{
				pitch_up_load = 1024;
			}
		}
			
		if( pdTRUE == xQueueReceive( myQueue06Handle,&RC_Ctlpitch.rc.ch1,1))
		{
			if(RC_Ctlpitch.rc.ch1!=0)
			{
				if((moca_yaokong!=1)&&(moca_yaokong!=0)){
					pitch_up_load = RC_Ctlpitch.rc.ch1;
				}
				if(pitch_up_load!=0){
					data[1] = pitch_up_load;
				} 
			}
		}

      	if((moca_yaokong==3)&&(safety_lock==0)){//遥控器操作时判断摩擦轮
//				if(fa==1){
					data[0]=10;
					fa=0;
//			     }
			}else if((moca_yaokong!=3)&&(safety_lock==0)){
				fa=1;
				data[0]=0;
			}
			
			data[2]=bodan_flag;
			remote_send();
			
			xQueueSend(myQueue18Handle, &baohu2, 0);
			// baohu2 = 0;

			// xQueueSend(myQueue18Handle,&baohu2,portMAX_DELAY);
			// baohu2=0;
    vTaskDelay(3);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the myTask04 thread.
* @param argument: Not used
* @retval None
*/
BaseType_t fanhui;
BaseType_t fanhui2;
BaseType_t fanhui3;
BaseType_t fanhui4;
BaseType_t fanhui5;
BaseType_t fanhui6;
int yun;
int moca;
int pitch;
int zuo_zhuan;
int sss1;
int zuo_you;
int dipan_sui;
int dipan_sui_yun;
int keyboard=0;
char  W,S,A,D,CTRL,SHIFT,Q,E,R,F,G,Z,X,C,V,B;
int sx,sy,sdy,lhq;
void keyboard_control(void)
{
	keyboard=RC_Ctl.key.v;
	if(keyboard-32768>=0)
	{
		key.B=1;
		keyboard=keyboard-32768;
	}	
	if(keyboard-16384>=0)
	{
		key.V=1;
		keyboard=keyboard-16384;
	}	
	if(keyboard-8192>=0)
	{
		key.C=1;
		keyboard=keyboard-8192;
	}	
	if(keyboard-4096>=0)
	{
		key.X=1;
		keyboard=keyboard-4096;
	}
	if(keyboard-2048>=0)
	{
		key.Z=1;
		keyboard=keyboard-2048;
	}
	if(keyboard-1024>=0)
	{
		key.G=1;
		keyboard=keyboard-1024;
	}
	if(keyboard-512>=0)
	{
		key.F=1;
		keyboard=keyboard-512;
	}
	if(keyboard-256>=0)
	{
		key.R=1;
		keyboard=keyboard-256;
	}
	if(keyboard-128>=0)
	{
		key.E=1;
		keyboard=keyboard-128;
	}
	if(keyboard-64>=0)
	{
		key.Q=1;
		keyboard=keyboard-64;
	}
	if(keyboard-32>=0)
	{
		key.CTRL = 1;
		keyboard=keyboard-32;
	}
	if(keyboard-16>=0)
	{
		key.SHIFT=1;
		keyboard=keyboard-16;
	}
	if(keyboard-8>=0)
	{
		key.D=1;
		keyboard=keyboard-8;
	}
	if(keyboard-4>=0)
	{
		key.A=1;
		keyboard=keyboard-4;
	}
	if(keyboard-2>=0)
	{
		key.S=1;
		keyboard=keyboard-2;
	}
	if(keyboard-1>=0)
	{
		key.W=1;
		keyboard=keyboard-1;
	}
}
int moca_Q;
int zzz;
int chu_y;
uint16_t fangzhi;
uint16_t baohu,Gyroscope_flag=0;
/* USER CODE END Header_StartTask04 */
void StartTask04(void const * argument)
{
  /* USER CODE BEGIN StartTask04 */
	
  /* Infinite loop */
  for(;;)
  {
		RC_Ctl.rc.ch0 = (Rx_data[0]| (Rx_data[1] << 8)) & 0x07ff;          
		RC_Ctl.rc.ch1 = ((Rx_data[1] >> 3) | (Rx_data[2] << 5)) & 0x07ff;       
		RC_Ctl.rc.ch2 = ((Rx_data[2] >> 6) | (Rx_data[3] << 2) | (Rx_data[4] << 10)) & 0x07ff;          
		RC_Ctl.rc.ch3 = ((Rx_data[4] >> 1) | (Rx_data[5] << 7)) & 0x07ff;           
		RC_Ctl.rc.s1  = ((Rx_data[5] >> 4)& 0x000C) >> 2;                           
		RC_Ctl.rc.s2  = ((Rx_data[5] >> 4)& 0x0003);  
	
		RC_Ctl.rc.ch4 = Rx_data[16] | (Rx_data[17] << 8);
		RC_Ctl.mouse.x = Rx_data[6] | (Rx_data[7] << 8);                    //!< Mouse X axis        
		RC_Ctl.mouse.y = Rx_data[8] | (Rx_data[9] << 8);                    //!< Mouse Y axis      
		RC_Ctl.mouse.z = Rx_data[10] | (Rx_data[11] << 8);                  //!< Mouse Z axis         
		RC_Ctl.mouse.press_l = Rx_data[12];                                        //!< Mouse Left Is Press      
		RC_Ctl.mouse.press_r = Rx_data[13];                                        //!< Mouse Right Is Press 
		RC_Ctl.key.v = Rx_data[14] | (Rx_data[15] << 8);   			//!< KeyBoard value
		
		// RC_Ctl.flag.w=((RC_Ctl.key.v>>0)&0x0001);


		RC_Ctl.flag.w=RC_Ctl.key.v&0x000F;

		RC_Ctl.kb.bit.SHIFT=((RC_Ctl.key.v>>4)&0x0001);
		RC_Ctl.kb.bit.CTRL=((RC_Ctl.key.v>>5)&0x0001);
		RC_Ctl.kb.bit.Q=((RC_Ctl.key.v>>6)&0x0001);
		RC_Ctl.kb.bit.E=((RC_Ctl.key.v>>7)&0x0001);
//		lhq = RC_Ctl.mouse.press_l;
		
		shu1.sx = RC_Ctl.mouse.x;
		shu1.sy = RC_Ctl.mouse.y;
		
		if(shu1.sx<0){
		  	shu1.sx = -shu1.sx;
			shu1.sx_f = 2;
		}else{
			shu1.sx_f = 1;
		}
		if(shu1.sy<0){
		  shu1.sy = -shu1.sy;
			shu1.sy_f = 2;
		}else{
			shu1.sy_f = 1;
		}
		
		zzz = shu1.sy_f;
		chu_y = shu1.sy;
		if(RC_Ctl.kb.bit.CTRL==1)
		{
			Gyroscope_flag=0;
		}
		else if(RC_Ctl.kb.bit.SHIFT==1)
		{
			Gyroscope_flag=1;
		}
		
		if(RC_Ctl.kb.bit.Q==1){
		  moca_Q=1;
		}else if(RC_Ctl.kb.bit.E==1){
		  moca_Q=2;
		}
		if( pdTRUE == xQueueReceive( myQueue18Handle,&fangzhi,1)){
					baohu = fangzhi;
		}
		if(baohu!=1)
		{
			RC_Ctl.mouse.press_l=0;
		}
		sss1 = RC_Ctl.rc.s1;
		moca=RC_Ctl.rc.s2;
		bodan=RC_Ctl.rc.ch4;
		yun = RC_Ctl.rc.ch0;
		pitch = RC_Ctl.rc.ch1;
		a = RC_Ctl.rc.ch2;
		b = RC_Ctl.rc.ch3;
		zuo_you = yun;
		dipan_sui = moca;
		dipan_sui_yun = moca;
		
		xQueueSend(myQueue01Handle,&a,portMAX_DELAY);//底盘前后通道（遥控器 ch2），用于底盘运动解算。
		xQueueSend(myQueue02Handle,&b,portMAX_DELAY);//底盘左右通道（遥控器 ch3），用于底盘运动解算。
		xQueueSend(myQueue03Handle,&bodan,portMAX_DELAY);//拨弹通道（遥控器 ch4），用于拨弹机构控制。
		xQueueSend(myQueue04Handle,&yun,portMAX_DELAY);//云台 yaw 通道（遥控器 ch0），用于云台水平旋转控制。
		xQueueSend(myQueue05Handle,&moca,portMAX_DELAY);//摩擦轮通道（遥控器 s2），用于摩擦轮开关控制。
		xQueueSend(myQueue06Handle,&pitch,portMAX_DELAY);//云台 pitch 通道（遥控器 ch1），用于云台俯仰控制。
		xQueueSend(myQueue09Handle,&sss1,portMAX_DELAY);//遥控器 s1 档位，通常用于模式切换或特殊功能。
		xQueueSend(myQueue11Handle,&dipan_sui_yun,portMAX_DELAY);//底盘随动标志（冗余），同上。
		
		xQueueSend(myQueue07Handle,&zuo_you,portMAX_DELAY);//云台 yaw 通道（冗余），用于其他任务的云台控制。
		xQueueSend(myQueue10Handle,&dipan_sui,portMAX_DELAY);//底盘随动标志（遥控器 s2），用于判断底盘是否随动云台。
		
		xQueueSend(myQueue14Handle,&RC_Ctl.flag.w,portMAX_DELAY);//键盘状态结构体，包含所有按键的状态，用于键盘控制模式。
		xQueueSend(myQueue15Handle,&RC_Ctl.mouse.press_l,portMAX_DELAY);//鼠标左键状态，用于拨弹或射击等操作。
		xQueueSend(myQueue16Handle,&moca_Q,portMAX_DELAY);//摩擦轮 Q/E 按键状态，用于摩擦轮开关控制。
		xQueueSend(myQueue17Handle,&RC_Ctl.mouse.x,portMAX_DELAY);//鼠标 X 轴数据，用于云台或底盘的细微控制。
		xQueueSend(myQueue19Handle,&Gyroscope_flag,portMAX_DELAY);//SHIFT 键状态，用于控制小陀螺
//		xQueueSend(myQueue20Handle,&zzz,portMAX_DELAY);//鼠标 Y 轴方向标志（1/2），用于区分正负方向。
		xQueueSend(myQueue21Handle,&RC_Ctl.mouse.y,portMAX_DELAY);//鼠标 Y 轴数据，用于云台 pitch 或底盘的细微控制。
		

		
    vTaskDelay(2);
  }
  /* USER CODE END StartTask04 */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
* @brief Function implementing the myTask05 thread.
* @param argument: Not used
* @retval None
*/
// uint16_t fangzhi;
int shubiao_zuo,last_shubiao_zuo,sheji;

char fffff,start_flag=0,fashe_flag=0,Stall_count=0,Stall_flag=0,stop_flag=0,flag_cantx;
int last_key1_value;
int16_t speed_real,given_output,goal_speed,given_ref;
float advanced_ecd=1.256637f,ecd_real,goal_ecd,start_ecd=-11.736737f;
int given_send,given_send_try;
BaseType_t xResult;

/* USER CODE END Header_StartTask05 */
void StartTask05(void const * argument)
{
  /* USER CODE BEGIN StartTask05 */
//	hahaha3508 = get_gimbal_motor_bodan();
//	pid_init(&motor_pid[0], 65.f, 0.f, 0.f, 0, 7000);
	pid_init(&motor_pid[0], 0.5f, 0.0003f, 0.1f, 0.06f, 9); //init pid parameter, 速度环
	pid_init(&motor_pid[1], 10.f, 0, 0.f, 0, 15); //init pid parameter, 位置环 
//	pid_init(&motor_pid[1], 0.058f, 0, 0.008f, 0, 60);
	int bodan_renwu,error_ecd;
	char flag=0,count=0,count_given=0,Stall_count=0;
	
	goal_ecd=start_ecd;
	while(motor[Motor1].para.pos==0){
		vTaskDelay(2);
	}
	while((motor[Motor1].para.pos-goal_ecd)>0.4f){
			goal_ecd+=advanced_ecd;
			if(goal_ecd>12.5f)
			{
				goal_ecd-=advanced_ecd;
				break;
			}
		}
		
//		Stall_flag=1;
//		vTaskDelay(2100);
//	dm_motor_disable(&hcan1,&motor[Motor1]);
  /* Infinite loop */
  for(;;)
  {
		given_ref =motor_chassis[6].given_current*100.f;
		
		if( pdTRUE == xQueueReceive( myQueue15Handle,&shubiao_zuo,1)){
			if((shubiao_zuo==1)&&(bodan_flag==0))
			{
					bodan_flag=1;
			}
		}
		if( pdTRUE == xQueueReceive( myQueue03Handle,&RC_Ctlbodan.rc.ch4,1)){
			bodan_renwu=RC_Ctlbodan.rc.ch4;
			if(((bodan_renwu == 1024)&&(flag == 0))&&(bodan_flag==0)){//需要遥控器回中值停留一下后再进行下一步，保证每次只退弹一颗
				count++;																								//bodan_flag==0证明此时拨弹已经到达目标位置
				if(count>50)
				{
					flag=1;
					count=0;
				}
				
			}else if(bodan_renwu>1600){
			  if(flag==1){
					bodan_flag=1;
					flag=0;

				}
			}
			else if(((bodan_renwu<600)&&(bodan_renwu>0))&&(bodan_flag==0))
			{
				if(flag==1)
				{
					Stall_flag=1;
					flag=0;
					bodan_flag=1;
				}

			}
		}
		
		 
//		if(((Stall_flag_head==1)&&(Stall_flag==0))&&(shubiao_zuo==1))
//		{
//			Stall_count++;
//			if(Stall_count>20)
//			{
//				Stall_count=0;
//				Stall_flag=1;
//				bodan_flag=1;
//			}
//			
//		}
//		else
//		{
//			Stall_count=0;
//		}
		
		if((bodan_flag==1)&&(Stall_flag==0)){
			goal_ecd+=advanced_ecd;
			if(goal_ecd>motor[Motor1].tmp.PMAX)
			{
				goal_ecd-=25.f;
			}
//			goal_ecd=goal_ecd%8192;
			bodan_flag=2;			
		}
		else if(Stall_flag==1)
		{
			goal_ecd-=advanced_ecd;
			if(goal_ecd<(-motor[Motor1].tmp.PMAX))
			{
				goal_ecd+=25.f;
			}
			Stall_flag=2;
			bodan_flag=2;	
		}
		
		if(motor[Motor1].para.state==0)
		{
			mit_flag=1;
			flag_cantx=dm_motor_enable(&hcan1,&motor[Motor1]);
//			vTaskDelay(500);
//			mit_ctrl(&hcan1,&motor[Motor1],motor[Motor1].id,0.f,0.f,0.f,0.f,0.f);
//			vTaskDelay(1000);
//			while(mit_flag==1)vTaskDelay(1);
			goal_ecd=start_ecd;
			while((motor[Motor1].para.pos-goal_ecd)>0.4f){
			goal_ecd+=advanced_ecd;
				if(goal_ecd>12.5f)
				{
					goal_ecd-=advanced_ecd;
					break;
				}
			}
			ecd_real=motor[Motor1].para.pos;
//			stop_flag=2;
//			mit_count=0;
		}
		
		error_ecd=goal_ecd-motor[Motor1].para.pos;
		if(error_ecd<-12.5f)
		{
			ecd_real=motor[Motor1].para.pos-25.f;
		}
		else if(error_ecd>12.5f)
		{
			ecd_real=25.f-motor[Motor1].para.pos;
		}
		else
		{
			ecd_real=motor[Motor1].para.pos;
		}
//		if((goal_ecd-ecd_real)<-1000)
//		{CAN_cmd_chassis_1(0, 0, 0, 0);
//			
//		}
		goal_speed=pid_calc(&motor_pid[1],goal_ecd,ecd_real);
//		goal_speed=(bodan_renwu-1024)/36.f;
		speed_real=motor[Motor1].para.vel;
		motor[Motor1].ctrl.tor_set= pid_calc(&motor_pid[0],goal_speed,speed_real);
//		mit_flag=1;
		
		given_send=motor[Motor1].para.tor;
		
//		if(mit_count>100)
//		{
//			mit_ctrl(&hcan1,&motor[Motor1],motor[Motor1].id,0.f,0.f,0.f,0.f,0.f);
//		}
//		else if(motor[Motor1].para.state==1)
//		{
		dm_motor_ctrl_send(&hcan1,&motor[Motor1]);
//		}
//		
//		dm_motor_ctrl_send(&hcan1,&motor[Motor1]);
		
		if(((given_send<2)&&(given_send>-2))&&(bodan_flag==2))//判断是否达到目标位置，若不卡弹且不出弹，改given_send范围
		{
//			bodan_flag=0;
//			count_given=0;
//			Stall_flag=0;
			count_given++;
			if(count_given>40)
			{
				bodan_flag=0;
				count_given=0;
				Stall_flag=0;
			}
		}
//		mit_count++;
/////////////
//		else if(((speed_real<2)&&(speed_real>-2))&&(((given_send<2000)&&(given_send>-2000))))
//		{
//			Stall_count++;
//			if(Stall_count>40)
//			{
//				Stall_count=0;
////				Stall_flag=1;//表明已经堵转
//			}
//			
//		}
//		if(Stall_flag==1)
//		{
//			
//			Stall_flag=2;//表明已经改变目标值，执行退弹操作
//			if(goal_ecd<-motor[Motor1].tmp.PMAX)
//			{
//				goal_ecd+=25.f;
//			}
//		}
//		given_send_try=given_send/10000;
		vTaskDelay(3);
  }
  /* USER CODE END StartTask05 */
}

/* USER CODE BEGIN Header_StartTask06 */
/**
* @brief Function implementing the myTask06 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask06 */
void StartTask06(void const * argument)
{
  /* USER CODE BEGIN StartTask06 */
	referee_init();
  /* Infinite loop */
  for(;;)
  {
		UI_line(AddGrapic,0x06,940,495);
		referee_unpack_fifo_data();
    vTaskDelay(6);
  }
  /* USER CODE END StartTask06 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
