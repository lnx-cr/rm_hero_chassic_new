/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
#define REFEREE_UART huart6

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
typedef struct
{
    struct
    { 
        unsigned short ch0;
        unsigned short ch1;
        unsigned short ch2;
        unsigned short ch3;
        unsigned short ch4;
        unsigned char s1;
        unsigned char s2;
    }rc;
    
    struct 
    {
        int16_t x;
        int16_t y;
        int16_t z;
        unsigned char press_l;
        unsigned char press_r;
    }mouse;
   
    struct
    {
        unsigned short v;
    }key;
		union {
    uint16_t key_code;
    struct
    {
      uint16_t W ;
      uint16_t S ;
      uint16_t A ;
      uint16_t D ;
      uint16_t SHIFT ;
      uint16_t CTRL ;
      uint16_t Q ;
      uint16_t E ;
			uint16_t F ;
			uint16_t G ;
			uint16_t R ;
			uint16_t Z ;
			uint16_t X ;
			uint16_t C ;
			uint16_t V ;
	    uint16_t B ;
    } bit;
  } kb;
		struct
		{
			char a ;
			char s ;
			char w ;
			char d ;
		}flag;
}RC_Ctl_t;
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define IST8310_RST_Pin GPIO_PIN_6
#define IST8310_RST_GPIO_Port GPIOG
#define IST8310_DRDY_Pin GPIO_PIN_3
#define IST8310_DRDY_GPIO_Port GPIOG
#define IST8310_DRDY_EXTI_IRQn EXTI3_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
