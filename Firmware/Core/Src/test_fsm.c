/*
 * test_fsm.c
 *
 *  NeuroGrip - visit sequence (state machine) controlled by the blue button B1.
 *
 *  All times are counted in 5 ms samples, so they derive from TIM6.
 */

#include <stdio.h>
#include "main.h"
#include "test_fsm.h"
#include "acq_sync.h"
#include "neurogrip_dsp.h"
#include "oled_ui.h"
#include "visit_log.h"
#include "button.h"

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
static BtnEvent_t button_event(void)
{
    BtnEvent_t event = BTN_NONE;

    if (read_button(&button) == GPIO_PIN_SET)
    {
        press_time++;
        if (press_time == LONG_PRESS)
            event = BTN_LONG;
    }
    else
    {
        if ((press_time > 0U) && (press_time < LONG_PRESS))
            event = BTN_SHORT;
        press_time = 0;
    }
    return event;
}

/* Transition to a new state */
static void enter(FSM_State_t new_state)
{
    state  = new_state;
    ticks  = 0;
    redraw = 1;
}

/* Restores the initial situation */
static void reset_visit(void)
{
    DSP_Init();
    AcqSync_SetFsrContactExpected(0);
    hand = HAND_RIGHT;
    test = TEST_REST;
    attempts = 0;
    report_page = 0;
    enter(FSM_WELCOME);
}

/* Duration of the current test */
static uint32_t test_duration(void)
{
    if (test == TEST_REST)
        return DSP_REST_SAMPLES;
    if (test == TEST_PINCH)
        return DSP_PINCH_SAMPLES;
    return DSP_TAP_SAMPLES;                                     /* Test 3: 15 s */
}

/* Validity of the current test */
static uint8_t test_valid(const HandMetrics_t *m)
{
    if (test == TEST_REST)
        return m->valid[BIO_TREMOR];
    if (test == TEST_PINCH)
        return m->valid[BIO_INSTAB] && m->valid[BIO_RELEASE];
    return m->valid[BIO_TAP_FREQ];
}

/* Test results over the UART (recorded by the PC) */
static void print_result(const HandMetrics_t *m)
{
    printf("# %s T%u valid=%u invalid_samples=%lu ", (hand == HAND_RIGHT) ? "RH" : "LH",
           (unsigned)test, (unsigned)last_valid, (unsigned long)DSP_GetInvalidSamples());

    if (test == TEST_REST)
        printf("relaxed=%.0f%% tremor=%.4f g f=%.2f Hz\r\n", (double)m->relaxed_pct,
               (double)m->value[BIO_TREMOR], (double)m->tremor_freq_hz);
    else if (test == TEST_PINCH)
        printf("force=%.0f uS instab=%.2f%% release=%.0f ms\r\n", (double)m->pinch_force_us,
               (double)m->value[BIO_INSTAB], (double)m->value[BIO_RELEASE]);
    else                                                        /* Test 3: tapping */
        printf("taps=%u f=%.2f Hz force_decr=%.1f%% speed_decr=%.1f%%\r\n", (unsigned)m->tap_count,
               (double)m->value[BIO_TAP_FREQ], (double)m->decr_force_pct, (double)m->decr_speed_pct);
}

/* Report over the UART: "value/alert" of right and left hand for each biomarker (-- if invalid) */
static void print_report(void)
{
    /* Names in NG_Bio_t order */
    static const char *name[N_BIO] = { "tremor_g", "instab_pct", "release_ms", "tapping_hz", "decrement_pct" };

    printf("# REPORT visit=%s\r\n", VisitLog_GetVisitId());
    for (uint8_t i = 0; i < N_BIO; i++)
    {
        printf("# REPORT %s", name[i]);
        for (uint8_t h = 0; h < 2U; h++)
        {
            if (report.hand[h].valid[i])
                printf(" %.3f/%u", (double)report.hand[h].value[i], (unsigned)report.hand[h].alert[i]);
            else
                printf(" --");
        }
        printf("\r\n");
    }
    printf("# REPORT asymmetry=%u\r\n", (unsigned)report.asymmetry);
}

/* Moves to the next test, to the left hand or to the report */
static void next_test(void)
{
    attempts = 0;

    if (test != TEST_TAPPING)
    {
        test = (test == TEST_REST) ? TEST_PINCH : TEST_TAPPING;
        enter(FSM_INSTR);
    }
    else if (hand == HAND_RIGHT)
    {
        hand = HAND_LEFT;
        test = TEST_REST;
        enter(FSM_HAND_SWITCH);
    }
    else                                                        /* Visit completed */
    {
        DSP_BuildReport(&report);
        print_report();
        VisitLog_Event("VISIT_END", -1, 0);
        report_page = 0;
        enter(FSM_REPORT);
    }
}

/* Test in progress: patient cue, faults, end of the test */
static void run_test(void)
{
    uint32_t ms     = ticks * NG_TS_MS;
    uint16_t faults = AcqSync_GetActiveFaults();

    /* 1. Fault of a sensor used by the test: test cancelled. Test 2 only uses the FSR. */
    if (test == TEST_PINCH)
        faults &= FAULT_MASK_FSR;
    if (faults != FAULT_NONE)
    {
        DSP_AbortTest();
        AcqSync_SetFsrContactExpected(0);
        fault_cause = faults;
        VisitLog_Event("TEST_ABORT", (int8_t)hand, (uint8_t)test);
        enter(FSM_FAULT);
        return;
    }

    /* 2. Cue to be shown */
    if (test == TEST_REST)
    {
        cue = "HOLD STILL";                                     /* Hand at rest for the whole test */
    }
    else if (test == TEST_PINCH)
    {
        if (ms < PINCH_SQUEEZE_MS)
            cue = "GET READY";                                  /* First 2 s: finger on the FSR, no pressure */
        else if (ms < PINCH_RELEASE_MS)
            cue = "SQUEEZE";                                    /* From 2 s to 7 s: pinch and hold */
        else
            cue = "RELEASE";                                    /* From 7 s: open the hand */
        /* Contact expected only during the pinch */
        AcqSync_SetFsrContactExpected((ms >= PINCH_SQUEEZE_MS) && (ms < PINCH_RELEASE_MS));
    }
    else                                                        /* Test 3: tapping */
    {
        if (ms < 600U)
            cue = "GO!";                                        /* Start signal */
        else if (ms < TAP_STOP_MS)
            cue = "TAPPING";                                    /* Tapping in progress */
        else
            cue = "STOP";                                       /* Stop signal */
    }

    if ((ticks % SCREEN_REFRESH) == 0U)
        redraw = 1;

    /* 3. End of the test: the biomarkers are ready */
    if (DSP_GetState() == DSP_DONE)
    {
        const HandMetrics_t *m = DSP_GetHandMetrics(hand);

        attempts++;
        last_valid = test_valid(m);
        VisitLog_Event("TEST_END", (int8_t)hand, (uint8_t)test);
        print_result(m);
        enter(FSM_RESULT);
    }
}


/* ---------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */

void FSM_Init(void)
{
    button_init(&button, GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* B1 on PC13, initially not pressed */
    reset_visit();
}

FSM_State_t FSM_GetState(void)
{
    return state;
}

void FSM_Update(void)
{
    BtnEvent_t event = button_event();

    ticks++;

    if (event == BTN_LONG)
    {
        VisitLog_Event("RESET", -1, 0);
        reset_visit();
        return;
    }

    switch (state)
    {
        case FSM_WELCOME:
            if ((ticks % ONE_SECOND) == 0U)
                redraw = 1;                                     /* Refreshes the clock */
            if (event == BTN_SHORT)
            {
                VisitLog_NewVisit();
                VisitLog_Event("VISIT_START", -1, 0);
                enter(FSM_INSTR);
            }
            break;

        case FSM_INSTR:
            if (event == BTN_SHORT)
                enter(FSM_READY);
            break;

        case FSM_READY:
            if ((ticks % ONE_SECOND) == 0U)
                redraw = 1;                                     /* Refreshes the countdown */
            if (ticks >= READY_TIME)
            {
                /* Event sent before the start: the DS1307 reading does not fall within the test */
                VisitLog_Event("TEST_START", (int8_t)hand, (uint8_t)test);
                DSP_StartTest(hand, test);
                cue = "";
                enter(FSM_RUN);
            }
            break;

        case FSM_RUN:
            run_test();
            break;

        case FSM_RESULT:
            if (event == BTN_SHORT)
            {
                if (last_valid || (attempts >= MAX_ATTEMPTS))
                    next_test();
                else
                    enter(FSM_INSTR);                           /* Repeats the same test */
            }
            break;

        case FSM_HAND_SWITCH:
            if (event == BTN_SHORT)
                enter(FSM_INSTR);
            break;

        case FSM_REPORT:
            if (event == BTN_SHORT)
            {
                report_page = !report_page;
                redraw = 1;
            }
            break;

        case FSM_FAULT:
            if ((ticks % ONE_SECOND) == 0U)
                redraw = 1;                                     /* Shows when the fault is cleared */
            /* Short press and fault cleared */
            if ((event == BTN_SHORT) && (AcqSync_GetActiveFaults() == FAULT_NONE))
                enter(FSM_INSTR);
            break;
    }
}

void FSM_Draw(void)
{
    if (!redraw)
        return;

    switch (state)
    {
        case FSM_WELCOME:
        {
            char now[VLOG_TIME_LEN];
            VisitLog_Now(now);
            UI_Welcome(now);
            break;
        }
        case FSM_INSTR:
            UI_Instructions(hand, test);
            break;
        case FSM_READY:
            UI_Ready(hand, test, 3U - ticks / ONE_SECOND);
            break;
        case FSM_RUN:
            UI_Live(hand, test, ticks * NG_TS_MS, test_duration() * NG_TS_MS, cue);
            break;
        case FSM_RESULT:
            UI_Result(hand, test, DSP_GetHandMetrics(hand), last_valid, attempts < MAX_ATTEMPTS);
            break;
        case FSM_HAND_SWITCH:
            UI_HandSwitch();
            break;
        case FSM_REPORT:
            if (report_page == 0U)
                UI_ReportValues(&report);
            else
                UI_ReportAlerts(&report);
            break;
        case FSM_FAULT:
            UI_Fault(fault_cause, AcqSync_GetActiveFaults());
            break;
    }

    OLED_StartFrame();
    redraw = 0;
}
