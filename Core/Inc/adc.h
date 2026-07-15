/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include "tim.h"

/* USER CODE END Includes */

extern ADC_HandleTypeDef hadc1;

extern ADC_HandleTypeDef hadc2;

extern ADC_HandleTypeDef hadc3;

/* USER CODE BEGIN Private defines */

/* ------------ ADC Parameters ------------ */
#define SMPL_FRQ_ADC1				20000	 			/*Hz, sampling frequency of adc1*/
#define SMPL_FRQ_ADC2				2000				/*Hz, sampling frequency of adc2*/
#define SMPL_FRQ_ADC3				100				    /*Hz, sampling frequency of adc3*/
#define ADC1_FS						65535.0 //* 2
#define ADC2_FS						65535.0 //* 2
#define ADC3_FS						65535.0
#define ADC_BUF_LEN1 				3					/*ADC2 Number of regular channels*/
#define ADC_BUF_LEN2 				3					/*ADC2 Number of regular channels*/
#define ADC_BUF_LEN3 				9					/*ADC3 Number of regular channels*/
#define ADC2_SAMPLE_TIME			1000/SMPL_FRQ_ADC2	/*ms, adc sample time for various measurements*/
#define ADC3_SAMPLE_TIME			1000/SMPL_FRQ_ADC3	/*ms, adc sample time for various measurements*/
#define SAMPLE_NUM					1024
/* ------------ ADC Parameters ------------ */

typedef struct
{
	uint32_t tick;
	uint32_t value1;
	uint32_t value2;
	uint32_t value3;

}InjectedADCval_t;

extern uint16_t adc_buf2[ADC_BUF_LEN2];
extern uint16_t adc_buf3[ADC_BUF_LEN3];

/* USER CODE END Private defines */

void MX_ADC1_Init(void);
void MX_ADC2_Init(void);
void MX_ADC3_Init(void);

/* USER CODE BEGIN Prototypes */
HAL_StatusTypeDef ADC_Init();

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */

