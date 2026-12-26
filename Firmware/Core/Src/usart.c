/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h"                                              /* Module interface */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

UART_HandleTypeDef huart2;                                      /* USART2 handle */
DMA_HandleTypeDef hdma_usart2_tx;                               /* Transmission DMA handle */

/* USART2 init function */

void MX_USART2_UART_Init(void)                                  /* USART2 configuration */
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;                                     /* USART2 peripheral */
  huart2.Init.BaudRate = 115200;                                /* Speed: 115200 baud */
  huart2.Init.WordLength = UART_WORDLENGTH_8B;                  /* 8 data bits */
  huart2.Init.StopBits = UART_STOPBITS_1;                       /* 1 stop bit */
  huart2.Init.Parity = UART_PARITY_NONE;                        /* No parity */
  huart2.Init.Mode = UART_MODE_TX_RX;                           /* Transmission and reception */
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;                  /* No flow control */
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;              /* 16 samples per bit */
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;     /* Bit value taken from 3 samples */
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;             /* Undivided clock */
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;  /* No advanced feature */
  if (HAL_UART_Init(&huart2) != HAL_OK)                         /* Applies the configuration */
  {
    Error_Handler();                                            /* Halts in case of error */
  }
  /* Transmission FIFO threshold */
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();                                            /* Halts in case of error */
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)  /* Reception FIFO threshold */
  {
    Error_Handler();                                            /* Halts in case of error */
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)            /* FIFO disabled */
  {
    Error_Handler();                                            /* Halts in case of error */
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)           /* UART hardware resources */
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};                       /* Pin configuration */
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};                 /* Clock configuration */
  if(uartHandle->Instance==USART2)                              /* Only for USART2 */
  {
  /* USER CODE BEGIN USART2_MspInit 0 */

  /* USER CODE END USART2_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2;  /* USART2 clock */
    PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;  /* Source: PCLK1 (170 MHz) */
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)    /* Applies the configuration */
    {
      Error_Handler();                                          /* Halts in case of error */
    }

    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();                              /* Enables the USART2 clock */

    __HAL_RCC_GPIOA_CLK_ENABLE();                               /* Enables the port A clock */
    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3;                /* PA2 (TX) and PA3 (RX) */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;                     /* Push-pull alternate function */
    GPIO_InitStruct.Pull = GPIO_NOPULL;                         /* No internal resistor */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;                /* Low switching speed */
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;                /* Connects the pins to USART2 */
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);                     /* Applies the configuration */

    /* USART2 DMA Init */
    /* USART2_TX Init */
    hdma_usart2_tx.Instance = DMA1_Channel2;                    /* DMA1 channel 2 */
    hdma_usart2_tx.Init.Request = DMA_REQUEST_USART2_TX;        /* Request: USART2 transmission */
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;       /* From memory to peripheral */
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;           /* Fixed peripheral address */
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;               /* Incremented memory address */
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  /* Peripheral: 1 byte */
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;  /* Memory: 1 byte */
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;                      /* Single transfer */
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_HIGH;           /* High priority */
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)                /* Applies the configuration */
    {
      Error_Handler();                                          /* Halts in case of error */
    }

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart2_tx);            /* Links the DMA to the UART */

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);                    /* Highest priority (0) */
    HAL_NVIC_EnableIRQ(USART2_IRQn);                            /* Enables the USART2 interrupt */
  /* USER CODE BEGIN USART2_MspInit 1 */

  /* USER CODE END USART2_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)         /* Releases the UART resources */
{

  if(uartHandle->Instance==USART2)                              /* Only for USART2 */
  {
  /* USER CODE BEGIN USART2_MspDeInit 0 */

  /* USER CODE END USART2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE();                             /* Disables the USART2 clock */

    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2|GPIO_PIN_3);              /* Resets PA2 and PA3 */

    /* USART2 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmatx);                         /* Resets the DMA channel */

    /* USART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART2_IRQn);                           /* Disables the interrupt */
  /* USER CODE BEGIN USART2_MspDeInit 1 */

  /* USER CODE END USART2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
