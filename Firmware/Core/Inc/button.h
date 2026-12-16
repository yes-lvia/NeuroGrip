#ifndef INC_BUTTON_H_
#define INC_BUTTON_H_

#include "main.h"

#define COUNT_LIMIT     4U

typedef struct
{
    GPIO_TypeDef  *GPIOx;
    uint16_t       GPIO_Pin;
    GPIO_PinState  temp_state;
    GPIO_PinState  stable_state;
    uint16_t       count;
} buttonDef;

void button_init(buttonDef *button, GPIO_TypeDef *port, uint16_t pin, GPIO_PinState init_state);
GPIO_PinState read_button(buttonDef *button);

#endif /* INC_BUTTON_H_ */
