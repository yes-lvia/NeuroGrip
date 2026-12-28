/*
 * button.c
 *
 *  NeuroGrip - non-blocking debounce of a push button.
 */

#include "button.h"

/* Handle initialization */
void button_init(buttonDef *button, GPIO_TypeDef *port, uint16_t pin, GPIO_PinState init_state)
{
    button->GPIOx        = port;
    button->GPIO_Pin     = pin;
    button->temp_state   = init_state;
    button->stable_state = init_state;
    button->count        = 0;
}

/* The new level is accepted only after COUNT_LIMIT consecutive equal readings */
GPIO_PinState read_button(buttonDef *button)
{
    GPIO_PinState current = HAL_GPIO_ReadPin(button->GPIOx, button->GPIO_Pin);

    if (current == button->temp_state)
    {
        if (button->count < COUNT_LIMIT)
            button->count++;
        if (button->count >= COUNT_LIMIT)
            button->stable_state = current;
    }
    else                                                        /* Level changed (possible bounce) */
    {
        button->count = 0;
        button->temp_state = current;
    }
    return button->stable_state;
}
