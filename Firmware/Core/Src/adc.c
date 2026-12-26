/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.c
  * @brief   This file provides code for the configuration
  *          of the ADC instances.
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
#include "adc.h"                                                /* Module interface */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

ADC_HandleTypeDef hadc1;                                        /* ADC1 handle */

/* ADC1 init function */
void MX_ADC1_Init(void)                                         /* ADC1 configuration */
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};                         /* Multi-ADC configuration */
  ADC_ChannelConfTypeDef sConfig = {0};                         /* Channel configuration */

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;                                        /* ADC1 peripheral */
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;             /* Clock: 170 MHz / 8 = 21.25 MHz */
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;                   /* Resolution: 12 bits (0..4095) */
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;                   /* Right-aligned data */
  hadc1.Init.GainCompensation = 0;                              /* No gain compensation */
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;                   /* Single channel: scan disabled */
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;                /* Interrupt at the end of each conversion */
  hadc1.Init.LowPowerAutoWait = DISABLE;                        /* Low-power wait disabled */
  hadc1.Init.ContinuousConvMode = DISABLE;                      /* Single conversion for each trigger */
  hadc1.Init.NbrOfConversion = 1;                               /* One conversion per sequence */
  hadc1.Init.DiscontinuousConvMode = DISABLE;                   /* Discontinuous mode disabled */
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;       /* Trigger: TIM6 TRGO */
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;  /* Start on the rising edge */
  hadc1.Init.DMAContinuousRequests = DISABLE;                   /* DMA not used by the ADC */
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;                /* New data overwrites the previous one */
  hadc1.Init.OversamplingMode = DISABLE;                        /* Oversampling disabled */
  if (HAL_ADC_Init(&hadc1) != HAL_OK)                           /* Applies the configuration */
  {
    Error_Handler();                                            /* Halts in case of error */
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;                        /* ADC1 independent from ADC2 */
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)  /* Applies the mode */
  {
    Error_Handler();                                            /* Halts in case of error */
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;                              /* Channel 1 (PA0): FSR */
  sConfig.Rank = ADC_REGULAR_RANK_1;                            /* First position in the sequence */
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;            /* Sampling time: 247.5 cycles = 11.6 us */
  sConfig.SingleDiff = ADC_SINGLE_ENDED;                        /* Measurement referred to ground */
  sConfig.OffsetNumber = ADC_OFFSET_NONE;                       /* No offset correction */
  sConfig.Offset = 0;                                           /* Zero offset value */
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)        /* Applies the channel configuration */
  {
    Error_Handler();                                            /* Halts in case of error */
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

void HAL_ADC_MspInit(ADC_HandleTypeDef* adcHandle)              /* ADC hardware resources */
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};                       /* Pin configuration */
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};                 /* Clock configuration */
  if(adcHandle->Instance==ADC1)                                 /* Only for ADC1 */
  {
  /* USER CODE BEGIN ADC1_MspInit 0 */

  /* USER CODE END ADC1_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC12;   /* ADC1 and ADC2 clock */
    PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;  /* Source: SYSCLK */
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)    /* Applies the configuration */
    {
      Error_Handler();                                          /* Halts in case of error */
    }

    /* ADC1 clock enable */
    __HAL_RCC_ADC12_CLK_ENABLE();                               /* Enables the ADC clock */

    __HAL_RCC_GPIOA_CLK_ENABLE();                               /* Enables the port A clock */
    /**ADC1 GPIO Configuration
    PA0     ------> ADC1_IN1
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0;                           /* PA0 pin */
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;                    /* Analog input */
    GPIO_InitStruct.Pull = GPIO_NOPULL;                         /* No internal resistor */
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);                     /* Applies the configuration */

    /* ADC1 interrupt Init */
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 0, 0);                    /* Highest priority (0) */
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);                            /* Enables the ADC interrupt */
  /* USER CODE BEGIN ADC1_MspInit 1 */

  /* USER CODE END ADC1_MspInit 1 */
  }
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef* adcHandle)            /* Releases the ADC resources */
{

  if(adcHandle->Instance==ADC1)                                 /* Only for ADC1 */
  {
  /* USER CODE BEGIN ADC1_MspDeInit 0 */

  /* USER CODE END ADC1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_ADC12_CLK_DISABLE();                              /* Disables the ADC clock */

    /**ADC1 GPIO Configuration
    PA0     ------> ADC1_IN1
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0);                         /* Resets PA0 */

    /* ADC1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(ADC1_2_IRQn);                           /* Disables the interrupt */
  /* USER CODE BEGIN ADC1_MspDeInit 1 */

  /* USER CODE END ADC1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
