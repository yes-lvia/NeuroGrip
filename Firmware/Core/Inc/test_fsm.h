/*
 * test_fsm.h
 *
 *  NeuroGrip - visit sequence (state machine) controlled by the blue button B1:
 *   - short press: start / confirm / next page
 *   - long press (1.5 s): cancels everything and returns to the start screen
 *
 *   WELCOME -> [INSTR -> READY -> RUN -> RESULT] x 3 tests, right hand
 *           -> HAND_SWITCH
 *           -> [INSTR -> READY -> RUN -> RESULT] x 3 tests, left hand
 *           -> REPORT
 *   RUN -> FAULT if a sensor fails during the test; from FAULT the test is repeated.
 */

#ifndef INC_TEST_FSM_H_                                         /* Multiple inclusion guard */
#define INC_TEST_FSM_H_                                         /* Marks the file as already included */

#include <stdint.h>                                             /* Fixed-width integer types */

typedef enum                                                    /* Visit states */
{
    FSM_WELCOME = 0,                                            /* Start screen with date and time */
    FSM_INSTR,                                                  /* Test instructions */
    FSM_READY,                                                  /* 3 s countdown */
    FSM_RUN,                                                    /* Test in progress */
    FSM_RESULT,                                                 /* Test result */
    FSM_HAND_SWITCH,                                            /* Switch to the left hand */
    FSM_REPORT,                                                 /* Final report (2 pages) */
    FSM_FAULT                                                   /* Test cancelled because of a sensor fault */
} FSM_State_t;

void        FSM_Init(void);                                     /* Initializes button and visit */
void        FSM_Update(void);                                   /* To be called at every sample (5 ms): button, timing, states */
void        FSM_Draw(void);                                     /* Redraws the screen, if needed */
FSM_State_t FSM_GetState(void);                                 /* Returns the current state */

#endif                                                          /* INC_TEST_FSM_H_ */
