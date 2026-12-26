/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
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
/* Includes ------------------------------------------------------------------*/
#include "tim.h"                                                /* Module interface */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

TIM_HandleTypeDef htim6;                                        /* TIM6 handle */

/* TIM6 init function */
void MX_TIM6_Init(void)                                         /* TIM6 configuration */
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};                  /* TRGO signal configuration */

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;                                        /* TIM6 peripheral */
  htim6.Init.Prescaler = 1699;                                  /* 170 MHz / 1700 = 100 kHz */
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;                  /* Up-counting */
  htim6.Init.Period = 499;                                      /* 100 kHz / 500 = 200 Hz */
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;  /* Preload disabled */
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)                      /* Applies the configuration */
  {
    Error_Handler();                                            /* Halts in case of error */
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;          /* TRGO at every update event */
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;  /* Master/slave mode disabled */
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)  /* Applies the TRGO configuration */
  {
    Error_Handler();                                            /* Halts in case of error */
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)    /* Timer hardware resources */
{

  if(tim_baseHandle->Instance==TIM6)                            /* Only for TIM6 */
  {
  /* USER CODE BEGIN TIM6_MspInit 0 */

  /* USER CODE END TIM6_MspInit 0 */
    /* TIM6 clock enable */
    __HAL_RCC_TIM6_CLK_ENABLE();                                /* Enables the TIM6 clock */
  /* USER CODE BEGIN TIM6_MspInit 1 */

  /* USER CODE END TIM6_MspInit 1 */
  }
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)  /* Releases the timer resources */
{

  if(tim_baseHandle->Instance==TIM6)                            /* Only for TIM6 */
  {
  /* USER CODE BEGIN TIM6_MspDeInit 0 */

  /* USER CODE END TIM6_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM6_CLK_DISABLE();                               /* Disables the TIM6 clock */
  /* USER CODE BEGIN TIM6_MspDeInit 1 */

  /* USER CODE END TIM6_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
