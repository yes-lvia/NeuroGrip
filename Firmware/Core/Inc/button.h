/*
 * button.h
 *
 *  NeuroGrip - non-blocking debounce of a push button, read once per sample (5 ms).
 */

#ifndef INC_BUTTON_H_
#define INC_BUTTON_H_

#include "main.h"

#define COUNT_LIMIT     4U                                      /* Equal readings required (4 x 5 ms = 20 ms) */

typedef struct
{
    GPIO_TypeDef  *GPIOx;                                       /* GPIO port */
    uint16_t       GPIO_Pin;                                    /* GPIO pin */
    GPIO_PinState  temp_state;                                  /* Last level read */
    GPIO_PinState  stable_state;                                /* Level confirmed after debouncing */
    uint16_t       count;                                       /* Consecutive equal readings */
} buttonDef;

/* Initializes the handle */
void button_init(buttonDef *button, GPIO_TypeDef *port, uint16_t pin, GPIO_PinState init_state);
GPIO_PinState read_button(buttonDef *button);                   /* Returns the stable level */

#endif  /* INC_BUTTON_H_ */
