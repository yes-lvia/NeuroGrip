/*
 * test_fsm.c
 *
 *  NeuroGrip - visit sequence (state machine) controlled by the blue button B1.
 *
 *  All times are counted in 5 ms samples, so they derive from TIM6.
 */

#include <stdio.h>                                              /* printf */
#include "main.h"                                               /* HAL and GPIO functions */
#include "test_fsm.h"                                           /* Module interface */
#include "acq_sync.h"                                           /* Faults and expected contact */
#include "neurogrip_dsp.h"                                      /* Tests and biomarkers */
#include "oled_ui.h"                                            /* Display screens */
#include "visit_log.h"                                          /* Events with date and time */
#include "button.h"                                             /* Button with debounce */

/* Times in samples */
#define SAMPLES(ms)         ((ms) / NG_TS_MS)                   /* Conversion from ms to samples */
#define LONG_PRESS          SAMPLES(1500U)                      /* Long press: 1.5 s */
#define READY_TIME          SAMPLES(3000U)                      /* Countdown: 3 s */
#define SCREEN_REFRESH      SAMPLES(100U)                       /* Display refreshed at 10 Hz during the test */
#define ONE_SECOND          SAMPLES(1000U)                      /* Refresh every second */

#define MAX_ATTEMPTS        2U                                  /* Attempts for an invalid test */

typedef enum { BTN_NONE = 0, BTN_SHORT, BTN_LONG } BtnEvent_t;  /* Button events */

static FSM_State_t state;                                       /* Current state */
static uint32_t    ticks;                                       /* Samples elapsed in the current state */
static NG_Hand_t   hand;                                        /* Hand under test */
static NG_Test_t   test;                                        /* Current test */
static uint8_t     attempts;                                    /* Attempts of the current test */
static uint8_t     last_valid;                                  /* Result of the last test */
static uint8_t     report_page;                                 /* Report page (0 or 1) */
static uint8_t     redraw;                                      /* 1 = screen to be redrawn */
static uint16_t    fault_cause;                                 /* Fault that cancelled the test */
static const char *cue = "";                                    /* Cue shown during the test */
static DiagnosticReport_t report;                               /* Final report */

static buttonDef   button;                                      /* B1 button handle */
static uint32_t    press_time;                                  /* Press duration [samples] */


/* ---------------------------------------------------------------------------
 * Helper functions
 * ------------------------------------------------------------------------- */

/* Short press: detected on release. Long press: detected as soon as 1.5 s have elapsed. */
static BtnEvent_t button_event(void)                            /* Button event detection */
{
    BtnEvent_t event = BTN_NONE;                                /* No initial event */

    if (read_button(&button) == GPIO_PIN_SET)                   /* Button pressed */
    {
        press_time++;                                           /* Increments the duration */
        if (press_time == LONG_PRESS)                           /* 1.5 s reached */
            event = BTN_LONG;                                   /* Long press */
    }
    else                                                        /* Button released */
    {
        if ((press_time > 0U) && (press_time < LONG_PRESS))     /* Press shorter than 1.5 s */
            event = BTN_SHORT;                                  /* Short press */
        press_time = 0;                                         /* Clears the duration */
    }
    return event;                                               /* Returns the event */
}

static void enter(FSM_State_t new_state)                        /* Transition to a new state */
{
    state  = new_state;                                         /* Sets the state */
    ticks  = 0;                                                 /* Clears the time in the state */
    redraw = 1;                                                 /* Requests a screen redraw */
}

/* Restores the initial situation */
static void reset_visit(void)                                   /* Visit reset */
{
    DSP_Init();                                                 /* Clears results and filters */
    AcqSync_SetFsrContactExpected(0);                           /* Contact on the FSR not required */
    hand = HAND_RIGHT;                                          /* Starts from the right hand */
    test = TEST_REST;                                           /* Starts from test 1 */
    attempts = 0;                                               /* Clears the attempts */
    report_page = 0;                                            /* First report page */
    enter(FSM_WELCOME);                                         /* Back to the start screen */
}

static uint32_t test_duration(void)                             /* Duration of the current test */
{
    if (test == TEST_REST)                                      /* Test 1: rest */
        return DSP_REST_SAMPLES;                                /* 10 s */
    if (test == TEST_PINCH)                                     /* Test 2: pinch */
        return DSP_PINCH_SAMPLES;                               /* 10 s */
    return DSP_TAP_SAMPLES;                                     /* Test 3: 15 s */
}

static uint8_t test_valid(const HandMetrics_t *m)               /* Validity of the current test */
{
    if (test == TEST_REST)                                      /* Test 1: rest */
        return m->valid[BIO_TREMOR];                            /* Valid tremor */
    if (test == TEST_PINCH)                                     /* Test 2: pinch */
        return m->valid[BIO_INSTAB] && m->valid[BIO_RELEASE];   /* Valid instability and release */
    return m->valid[BIO_TAP_FREQ];                              /* Valid tapping frequency */
}

/* Test results over the UART (recorded by the PC) */
static void print_result(const HandMetrics_t *m)                /* Sends the result over the UART */
{
    /* Hand, test, validity */
    printf("# %s P%u valida=%u campioni_non_validi=%lu ", (hand == HAND_RIGHT) ? "DX" : "SX",
           (unsigned)test, (unsigned)last_valid, (unsigned long)DSP_GetInvalidSamples());  /* Invalid samples */

    if (test == TEST_REST)                                      /* Test 1: rest */
        printf("rilassata=%.0f%% tremore=%.4f g f=%.2f Hz\r\n", (double)m->relaxed_pct,  /* Relaxed time */
               (double)m->value[BIO_TREMOR], (double)m->tremor_freq_hz);  /* Tremor amplitude and frequency */
    else if (test == TEST_PINCH)                                /* Test 2: pinch */
        printf("forza=%.0f uS instab=%.2f%% rilascio=%.0f ms\r\n", (double)m->pinch_force_us,  /* Mean force */
               (double)m->value[BIO_INSTAB], (double)m->value[BIO_RELEASE]);  /* Instability and release time */
    else                                                        /* Test 3: tapping */
        /* Number of taps */
        printf("colpi=%u f=%.2f Hz calo_forza=%.1f%% calo_velocita=%.1f%%\r\n", (unsigned)m->tap_count,
               /* Frequency and decrements */
               (double)m->value[BIO_TAP_FREQ], (double)m->decr_force_pct, (double)m->decr_speed_pct);
}

/* Report over the UART: "value/alert" of right and left hand for each biomarker (-- if invalid) */
static void print_report(void)                                  /* Sends the report over the UART */
{
    /* Names in NG_Bio_t order */
    static const char *name[N_BIO] = { "tremore_g", "instab_pct", "rilascio_ms", "tapping_hz", "decremento_pct" };

    printf("# REPORT visita=%s\r\n", VisitLog_GetVisitId());    /* Visit identifier */
    for (uint8_t i = 0; i < N_BIO; i++)                         /* For each biomarker */
    {
        printf("# REPORT %s", name[i]);                         /* Biomarker name */
        for (uint8_t h = 0; h < 2U; h++)                        /* Right hand, then left hand */
        {
            if (report.hand[h].valid[i])                        /* Valid measurement */
                /* Value and alert */
                printf(" %.3f/%u", (double)report.hand[h].value[i], (unsigned)report.hand[h].alert[i]);
            else                                                /* Invalid measurement */
                printf(" --");                                  /* No value */
        }
        printf("\r\n");                                         /* End of the row */
    }
    printf("# REPORT asimmetria=%u\r\n", (unsigned)report.asymmetry);  /* Result of the right/left comparison */
}

/* Moves to the next test, to the left hand or to the report */
static void next_test(void)                                     /* Transition to the next test */
{
    attempts = 0;                                               /* Clears the attempts */

    if (test != TEST_TAPPING)                                   /* Tests remaining for this hand */
    {
        test = (test == TEST_REST) ? TEST_PINCH : TEST_TAPPING;  /* Selects the next test */
        enter(FSM_INSTR);                                       /* Shows the instructions */
    }
    else if (hand == HAND_RIGHT)                                /* Right hand completed */
    {
        hand = HAND_LEFT;                                       /* Moves to the left hand */
        test = TEST_REST;                                       /* Restarts from test 1 */
        enter(FSM_HAND_SWITCH);                                 /* Shows the hand switch */
    }
    else                                                        /* Visit completed */
    {
        DSP_BuildReport(&report);                               /* Computes the report */
        print_report();                                         /* Sends the report to the PC */
        VisitLog_Event("VISIT_END", -1, 0);                     /* Records the end of the visit */
        report_page = 0;                                        /* First report page */
        enter(FSM_REPORT);                                      /* Shows the report */
    }
}

/* Test in progress: patient cue, faults, end of the test */
static void run_test(void)                                      /* Management of the current test */
{
    uint32_t ms     = ticks * NG_TS_MS;                         /* Elapsed time [ms] */
    uint16_t faults = AcqSync_GetActiveFaults() & (FAULT_MASK_FSR | FAULT_MASK_IMU);  /* FSR and IMU faults */

    /* 1. Sensor fault: test cancelled */
    if (faults != FAULT_NONE)                                   /* At least one active fault */
    {
        DSP_AbortTest();                                        /* Stops the processing */
        AcqSync_SetFsrContactExpected(0);                       /* Contact on the FSR not required */
        fault_cause = faults;                                   /* Stores the cause */
        VisitLog_Event("TEST_ABORT", (int8_t)hand, (uint8_t)test);  /* Records the cancellation */
        enter(FSM_FAULT);                                       /* Shows the error */
        return;                                                 /* Ends the test management */
    }

    /* 2. Cue to be shown */
    if (test == TEST_REST)                                      /* Test 1: rest */
    {
        cue = "MANO FERMA";                                     /* Keep the hand still */
    }
    else if (test == TEST_PINCH)                                /* Test 2: pinch */
    {
        if (ms < PINCH_SQUEEZE_MS)                              /* First 2 s */
            cue = "PREPARATI";                                  /* Get ready */
        else if (ms < PINCH_RELEASE_MS)                         /* From 2 s to 7 s */
            cue = "STRINGI";                                    /* Squeeze and hold */
        else                                                    /* After 7 s */
            cue = "RILASCIA";                                   /* Open the hand */
        /* Contact expected only during the pinch */
        AcqSync_SetFsrContactExpected((ms >= PINCH_SQUEEZE_MS) && (ms < PINCH_RELEASE_MS));
    }
    else                                                        /* Test 3: tapping */
    {
        if (ms < 600U)                                          /* First 0.6 s */
            cue = "VIA!";                                       /* Start signal */
        else if (ms < TAP_STOP_MS)                              /* Up to 14.4 s */
            cue = "TAPPING";                                    /* Tapping in progress */
        else                                                    /* Last 0.6 s */
            cue = "STOP";                                       /* Stop signal */
    }

    if ((ticks % SCREEN_REFRESH) == 0U)                         /* Every 100 ms */
        redraw = 1;                                             /* Requests a display refresh */

    /* 3. End of the test: the biomarkers are ready */
    if (DSP_GetState() == DSP_DONE)                             /* Processing finished */
    {
        const HandMetrics_t *m = DSP_GetHandMetrics(hand);      /* Results of the hand under test */

        attempts++;                                             /* Counts the attempt */
        last_valid = test_valid(m);                             /* Checks the validity */
        VisitLog_Event("TEST_END", (int8_t)hand, (uint8_t)test);  /* Records the end of the test */
        print_result(m);                                        /* Sends the result to the PC */
        enter(FSM_RESULT);                                      /* Shows the result */
    }
}


/* ---------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */

void FSM_Init(void)                                             /* Module initialization */
{
    button_init(&button, GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* B1 on PC13, initially not pressed */
    reset_visit();                                              /* Sets the initial situation */
}

FSM_State_t FSM_GetState(void)                                  /* State getter */
{
    return state;                                               /* Returns the state */
}

void FSM_Update(void)                                           /* Update at every sample */
{
    BtnEvent_t event = button_event();                          /* Reads the button event */

    ticks++;                                                    /* Increments the time in the state */

    if (event == BTN_LONG)                                      /* Long press */
    {
        VisitLog_Event("RESET", -1, 0);                         /* Records the cancellation */
        reset_visit();                                          /* Resets the visit */
        return;                                                 /* Ends the update */
    }

    switch (state)                                              /* Action depending on the state */
    {
        case FSM_WELCOME:                                       /* Start screen */
            if ((ticks % ONE_SECOND) == 0U)                     /* Every second */
                redraw = 1;                                     /* Refreshes the clock */
            if (event == BTN_SHORT)                             /* Short press */
            {
                VisitLog_NewVisit();                            /* Creates the visit identifier */
                VisitLog_Event("VISIT_START", -1, 0);           /* Records the start of the visit */
                enter(FSM_INSTR);                               /* Shows the instructions */
            }
            break;                                              /* End of the state */

        case FSM_INSTR:                                         /* Instructions */
            if (event == BTN_SHORT)                             /* Short press */
                enter(FSM_READY);                               /* Starts the countdown */
            break;                                              /* End of the state */

        case FSM_READY:                                         /* Countdown */
            if ((ticks % ONE_SECOND) == 0U)                     /* Every second */
                redraw = 1;                                     /* Refreshes the countdown */
            if (ticks >= READY_TIME)                            /* 3 s elapsed */
            {
                /* Event sent before the start: the DS1307 reading does not fall within the test */
                VisitLog_Event("TEST_START", (int8_t)hand, (uint8_t)test);  /* Records the start of the test */
                DSP_StartTest(hand, test);                      /* Starts the processing */
                cue = "";                                       /* No initial cue */
                enter(FSM_RUN);                                 /* Moves to the running test */
            }
            break;                                              /* End of the state */

        case FSM_RUN:                                           /* Test in progress */
            run_test();                                         /* Handles cues, faults and end of the test */
            break;                                              /* End of the state */

        case FSM_RESULT:                                        /* Test result */
            if (event == BTN_SHORT)                             /* Short press */
            {
                if (last_valid || (attempts >= MAX_ATTEMPTS))   /* Valid test or no attempts left */
                    next_test();                                /* Moves to the next test */
                else                                            /* Invalid test */
                    enter(FSM_INSTR);                           /* Repeats the same test */
            }
            break;                                              /* End of the state */

        case FSM_HAND_SWITCH:                                   /* Hand switch */
            if (event == BTN_SHORT)                             /* Short press */
                enter(FSM_INSTR);                               /* Shows the instructions */
            break;                                              /* End of the state */

        case FSM_REPORT:                                        /* Final report */
            if (event == BTN_SHORT)                             /* Short press */
            {
                report_page = !report_page;                     /* Toggles between the 2 pages */
                redraw = 1;                                     /* Requests the page redraw */
            }
            break;                                              /* End of the state */

        case FSM_FAULT:                                         /* Sensor fault */
            if ((ticks % ONE_SECOND) == 0U)                     /* Every second */
                redraw = 1;                                     /* Shows when the fault is cleared */
            /* Short press and fault cleared */
            if ((event == BTN_SHORT) && (AcqSync_GetActiveFaults() == FAULT_NONE))
                enter(FSM_INSTR);                               /* Repeats the test */
            break;                                              /* End of the state */
    }
}

void FSM_Draw(void)                                             /* Screen drawing */
{
    if (!redraw)                                                /* No change to show */
        return;                                                 /* Returns without drawing */

    switch (state)                                              /* Screen depending on the state */
    {
        case FSM_WELCOME:                                       /* Start screen */
        {
            char now[VLOG_TIME_LEN];                            /* Date and time text */
            VisitLog_Now(now);                                  /* Reads the clock */
            UI_Welcome(now);                                    /* Draws the start screen */
            break;                                              /* End of the case */
        }
        case FSM_INSTR:                                         /* Instructions */
            UI_Instructions(hand, test);                        /* Draws the instructions */
            break;                                              /* End of the case */
        case FSM_READY:                                         /* Countdown */
            UI_Ready(hand, test, 3U - ticks / ONE_SECOND);      /* Draws the remaining seconds */
            break;                                              /* End of the case */
        case FSM_RUN:                                           /* Test in progress */
            /* Draws time, cue and signal */
            UI_Live(hand, test, ticks * NG_TS_MS, test_duration() * NG_TS_MS, cue);
            break;                                              /* End of the case */
        case FSM_RESULT:                                        /* Test result */
            /* Draws the results */
            UI_Result(hand, test, DSP_GetHandMetrics(hand), last_valid, attempts < MAX_ATTEMPTS);
            break;                                              /* End of the case */
        case FSM_HAND_SWITCH:                                   /* Hand switch */
            UI_HandSwitch();                                    /* Draws the notice */
            break;                                              /* End of the case */
        case FSM_REPORT:                                        /* Final report */
            if (report_page == 0U)                              /* First page */
                UI_ReportValues(&report);                       /* Draws the values */
            else                                                /* Second page */
                UI_ReportAlerts(&report);                       /* Draws the alerts */
            break;                                              /* End of the case */
        case FSM_FAULT:                                         /* Sensor fault */
            UI_Fault(fault_cause, AcqSync_GetActiveFaults());   /* Draws cause and current status */
            break;                                              /* End of the case */
    }

    OLED_StartFrame();                                          /* Starts sending to the display */
    redraw = 0;                                                 /* Screen up to date */
}
