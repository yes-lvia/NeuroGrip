#include "button.h"                                             /* Module interface */

/* Handle initialization */
void button_init(buttonDef *button, GPIO_TypeDef *port, uint16_t pin, GPIO_PinState init_state)
{
    button->GPIOx        = port;                                /* Stores the port */
    button->GPIO_Pin     = pin;                                 /* Stores the pin */
    button->temp_state   = init_state;                          /* Initial level read */
    button->stable_state = init_state;                          /* Initial confirmed level */
    button->count        = 0;                                   /* Clears the counter */
}

GPIO_PinState read_button(buttonDef *button)                    /* Reading with non-blocking debounce */
{
    GPIO_PinState current = HAL_GPIO_ReadPin(button->GPIOx, button->GPIO_Pin);  /* Current pin level */

    if (current == button->temp_state)                          /* Unchanged level */
    {
        if (button->count < COUNT_LIMIT)                        /* Limit not reached yet */
            button->count++;                                    /* Counts the equal reading */
        if (button->count >= COUNT_LIMIT)                       /* Stable level */
            button->stable_state = current;                     /* Confirms the new level */
    }
    else                                                        /* Level changed (possible bounce) */
    {
        button->count = 0;                                      /* Restarts the counter */
        button->temp_state = current;                           /* Stores the new level */
    }
    return button->stable_state;                                /* Returns the confirmed level */
}
