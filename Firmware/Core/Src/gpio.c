/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"                                               /* Module interface */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)                                         /* Pin configuration */
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};                       /* Pin parameters */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();                                 /* Port C clock */
  __HAL_RCC_GPIOF_CLK_ENABLE();                                 /* Port F clock */
  __HAL_RCC_GPIOA_CLK_ENABLE();                                 /* Port A clock */
  __HAL_RCC_GPIOB_CLK_ENABLE();                                 /* Port B clock */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);         /* LED initially off */

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;                            /* PC13: B1 button */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;                       /* Digital input */
  GPIO_InitStruct.Pull = GPIO_NOPULL;                           /* Resistor already on the board */
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);                       /* Applies the configuration */

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;                             /* PA5: LD2 LED */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;                   /* Push-pull output */
  GPIO_InitStruct.Pull = GPIO_NOPULL;                           /* No internal resistor */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;                  /* Low switching speed */
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);                       /* Applies the configuration */

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
