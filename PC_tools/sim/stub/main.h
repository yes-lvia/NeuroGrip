/* Stub HAL minimale per la verifica su PC (non usare sul microcontrollore) */
#ifndef STUB_MAIN_H
#define STUB_MAIN_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { RESET = 0, SET = 1 } FlagStatus;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
typedef struct { int port; } GPIO_TypeDef;
typedef struct { int dummy; } I2C_HandleTypeDef;
extern GPIO_TypeDef stubGPIOA, stubGPIOC;
#define GPIOA (&stubGPIOA)
#define GPIOC (&stubGPIOC)
#define GPIO_PIN_0  0x0001U
#define GPIO_PIN_1  0x0002U
#define GPIO_PIN_2  0x0004U
#define GPIO_PIN_5  0x0020U
#define GPIO_PIN_13 0x2000U
#define I2C_FLAG_BUSY 1
#define I2C_MEMADD_SIZE_8BIT 1
#define __HAL_I2C_GET_FLAG(h, f) RESET
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState s);
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t addr, uint16_t mem, uint16_t msize,
                                    uint8_t *data, uint16_t len, uint32_t timeout);
#endif
