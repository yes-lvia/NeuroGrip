/*
 * test_fsm.c
 *
 *  NeuroGrip - Fase 4
 *  Macchina a stati della visita, gestione del pulsante B1 e schermate OLED.
 *  Aggiornamento: LED di guida rimosso; le indicazioni al paziente sono solo sul display.
 *  Aggiornamento RTC: eventi con data e ora (visit_log), orologio nella schermata iniziale,
 *  terza pagina del report con i dati della visita.
 */

#include <stdio.h>
#include "main.h"
#include "test_fsm.h"
#include "acq_sync.h"
#include "oled_ui.h"
#include "visit_log.h"

/* ===========================================================================
 * Sequenza del protocollo
 * ========================================================================= */
typedef struct
{
    NG_Hand_t hand;
    NG_Test_t test;
} Step_t;

#define N_STEPS     6U
static const Step_t steps[N_STEPS] =
{
    { HAND_RIGHT, TEST_REST }, { HAND_RIGHT, TEST_PINCH }, { HAND_RIGHT, TEST_TAPPING },
    { HAND_LEFT,  TEST_REST }, { HAND_LEFT,  TEST_PINCH }, { HAND_LEFT,  TEST_TAPPING }
};

typedef enum { BTN_NONE = 0, BTN_SHORT, BTN_LONG } BtnEvent_t;

/* ===========================================================================
 * Stato
 * ========================================================================= */
static FSM_State_t state;
static uint32_t    ticks;          /* campioni trascorsi nello stato corrente */
static uint8_t     step;           /* indice in steps[]                       */
static uint8_t     attempts;       /* tentativi della prova corrente          */
static uint8_t     redraw;         /* 1 = schermata da ridisegnare            */
static uint8_t     report_page;
static uint8_t     last_valid;
static uint16_t    fault_snapshot;
static const char *cue;            /* indicazione mostrata durante la prova   */
static DiagnosticReport_t report;

/* Pulsante */
static uint8_t  btn_read_last = 0, btn_stable = 0, btn_cnt = 0, btn_long_sent = 0;
static uint32_t btn_press_ticks = 0;


/* ===========================================================================
 * Funzioni di supporto
 * ========================================================================= */

/* Antirimbalzo a campionamento (5 ms) e classificazione breve/lunga.
 * L'evento breve e' generato al rilascio; quello lungo appena si supera la soglia. */
static BtnEvent_t button_poll(void)
{
    uint8_t now = (HAL_GPIO_ReadPin(FSM_BUTTON_PORT, FSM_BUTTON_PIN) == GPIO_PIN_SET) ? 1U : 0U;
    BtnEvent_t ev = BTN_NONE;

    if (now == btn_read_last)
    {
        if (btn_cnt < BTN_STABLE_TICKS)
            btn_cnt++;
    }
    else
    {
        btn_cnt = 0;
        btn_read_last = now;
    }

    if ((btn_cnt == BTN_STABLE_TICKS) && (now != btn_stable))
    {
        btn_stable = now;
        if (!btn_stable)                            /* rilascio */
        {
            if (!btn_long_sent && (btn_press_ticks > 0U))
                ev = BTN_SHORT;
            btn_press_ticks = 0;
            btn_long_sent = 0;
        }
    }

    if (btn_stable)
    {
        btn_press_ticks++;
        if ((btn_press_ticks >= BTN_LONG_TICKS) && !btn_long_sent)
        {
            btn_long_sent = 1;
            ev = BTN_LONG;
        }
    }
    return ev;
}

static void enter(FSM_State_t s)
{
    state  = s;
    ticks  = 0;
    redraw = 1;
}

static uint32_t test_ticks(NG_Test_t t)
{
    switch (t)
    {
        case TEST_REST:  return DSP_REST_SAMPLES;
        case TEST_PINCH: return DSP_PINCH_SAMPLES;
        default:         return DSP_TAP_SAMPLES;
    }
}

static uint8_t test_valid(const HandMetrics_t *m, NG_Test_t t)
{
    switch (t)
    {
        case TEST_REST:  return m->rest_valid;
        case TEST_PINCH: return m->pinch_valid;
        default:         return m->tap_valid;
    }
}

static void print_result(NG_Hand_t h, NG_Test_t t, const HandMetrics_t *m)
{
    const char *hn = (h == HAND_RIGHT) ? "DX" : "SX";

    if (t == TEST_REST)
        printf("# %s P1 valida=%u rilassata=%.0f%% tremore=%.4f g f=%.2f Hz\r\n", hn, m->rest_valid,
               (double)(100.0f * m->rest_relaxed_frac), (double)m->tremor_rms_g, (double)m->tremor_freq_hz);
    else if (t == TEST_PINCH)
        printf("# %s P2 valida=%u picco=%.2f V mant=%.2f V instab=%.2f%% latenza=%.1f ms rilascio=%.1f ms\r\n",
               hn, m->pinch_valid, (double)m->pinch_peak_v, (double)m->pinch_hold_v, (double)m->instab_pct,
               (double)m->latency_ms, (double)m->release_ms);
    else
        printf("# %s P3 valida=%u colpi=%u f=%.2f Hz SE_amp=%.1f%% SE_vel=%.1f%% SE_freq=%.1f%%\r\n", hn,
               m->tap_valid, m->tap_count, (double)m->tap_freq_hz, (double)m->se_amp_pct,
               (double)m->se_vel_pct, (double)m->se_freq_pct);
}

static void print_report(const DiagnosticReport_t *r)
{
    printf("# REPORT visita=%s inizio=%s\r\n", VisitLog_GetVisitId(), VisitLog_GetVisitStart());
    printf("# REPORT AI tre=%.1f ins=%.1f lat=%.1f ril=%.1f tap=%.1f dSEa=%.1f dSEv=%.1f dSEf=%.1f\r\n",
           (double)r->ai_tremor_pct, (double)r->ai_instab_pct, (double)r->ai_latency_pct,
           (double)r->ai_release_pct, (double)r->ai_tap_freq_pct, (double)r->diff_se_amp_pp,
           (double)r->diff_se_vel_pp, (double)r->diff_se_freq_pp);
    printf("# REPORT alert=0x%04X score DX=%u SX=%u G=%u\r\n", r->alert_flags,
           r->hand[HAND_RIGHT].score, r->hand[HAND_LEFT].score, r->score_global);
}

static void reset_visit(void)
{
    DSP_AbortTest();
    DSP_Init(NULL);
    AcqSync_SetFsrContactExpected(0);
    step = 0;
    attempts = 0;
    report_page = 0;
    printf("# RESET visita\r\n");
    VisitLog_Event("RESET", -1, 0);
    enter(FSM_WELCOME);
}

/* Disegno della schermata dello stato corrente (solo framebuffer) */
static void draw(void)
{
    NG_Hand_t h = steps[step < N_STEPS ? step : 0].hand;
    NG_Test_t t = steps[step < N_STEPS ? step : 0].test;

    switch (state)
    {
        case FSM_WELCOME:
        {
            char now[VLOG_TIME_LEN];
            VisitLog_Now(now, sizeof(now));                 /* lettura RTC (~1 ms), fuori dalle prove */
            UI_Welcome(now, VisitLog_RtcOk());
            break;
        }
        case FSM_INSTR:       UI_Instructions(h, t);                                     break;
        case FSM_READY:       UI_Ready(h, t, (uint8_t)(3U - (ticks * NG_TS_MS) / 1000U)); break;
        case FSM_RUN:
            UI_Live(h, t, ticks * NG_TS_MS, test_ticks(t) * NG_TS_MS, cue,
                    DSP_GetOutputs()->fsr_lp, AcqSync_GetActiveFaults());
            break;
        case FSM_RESULT:
            UI_Result(h, t, DSP_GetHandMetrics(h), last_valid, (uint8_t)(attempts < MAX_ATTEMPTS));
            break;
        case FSM_HAND_SWITCH: UI_HandSwitch();                                           break;
        case FSM_REPORT:
            if (report_page < (REPORT_PAGES - 1U))
                UI_Report(report_page, &report);
            else
            {
                AcqSync_Stats_t s;
                AcqSync_GetStats(&s);
                UI_VisitInfo(VisitLog_GetVisitId(), VisitLog_GetVisitStart(),
                             s.missed_samples, s.dropped_packets, VisitLog_RtcOk());
            }
            break;
        case FSM_FAULT:
            UI_Fault(fault_snapshot & FSM_ABORT_FAULTS, AcqSync_GetActiveFaults() & FSM_ABORT_FAULTS);
            break;
        default: break;
    }
}

/* Avanzamento al passo successivo del protocollo */
static void next_step(void)
{
    attempts = 0;
    step++;

    if (step == 3U)
        enter(FSM_HAND_SWITCH);
    else if (step >= N_STEPS)
    {
        DSP_BuildReport(&report);
        print_report(&report);
        VisitLog_Event("VISIT_END", -1, 0);     /* il logger su PC chiude la registrazione */
        report_page = 0;
        enter(FSM_REPORT);
    }
    else
        enter(FSM_INSTR);
}


/* ===========================================================================
 * Prova in corso: indicazioni sul display, controllo dei guasti
 * ========================================================================= */
static void run_tick(NG_Hand_t h, NG_Test_t t)
{
    uint32_t ms     = ticks * NG_TS_MS;
    uint32_t total  = test_ticks(t) * NG_TS_MS;
    uint16_t faults = AcqSync_GetActiveFaults();

    /* 1. Guasto di un sensore: prova annullata */
    if (faults & FSM_ABORT_FAULTS)
    {
        DSP_AbortTest();
        AcqSync_SetFsrContactExpected(0);
        fault_snapshot = faults;
        printf("# FAULT 0x%04X: prova annullata\r\n", faults);
        VisitLog_Event("TEST_ABORT", (int8_t)h, (uint8_t)t);
        enter(FSM_FAULT);
        return;
    }

    /* 2. Indicazioni al paziente (mostrate sul display) */
    switch (t)
    {
        case TEST_REST:
            cue = "MANO FERMA";
            break;

        case TEST_PINCH:
            if (ms < PINCH_SQUEEZE_START_MS)
            {
                cue = "PREPARATI";
            }
            else if (ms < PINCH_RELEASE_MS)
            {
                /* Il controllo "FSR scollegato" e' attivo solo mentre si deve stringere:
                 * a riposo la lettura vicina a 0 e' fisiologica */
                if (ms == PINCH_SQUEEZE_START_MS)
                {
                    AcqSync_SetFsrContactExpected(1);
                    redraw = 1;                     /* indicazione aggiornata subito */
                }
                cue = "STRINGI";
            }
            else
            {
                if (ms == PINCH_RELEASE_MS)
                {
                    AcqSync_SetFsrContactExpected(0);
                    redraw = 1;
                }
                cue = "RILASCIA";
            }
            break;

        case TEST_TAPPING:
        default:
            if (ms < TAP_CUE_WINDOW_MS)
                cue = "VIA!";
            else if (ms + TAP_CUE_WINDOW_MS >= total)
                cue = "STOP";
            else
                cue = "TAPPING";
            break;
    }

    /* 3. Fine della prova: il DSP ha calcolato le metriche */
    if (DSP_GetState() == DSP_DONE)
    {
        const HandMetrics_t *m = DSP_GetHandMetrics(h);

        AcqSync_SetFsrContactExpected(0);
        attempts++;
        last_valid = test_valid(m, t);
        VisitLog_Event("TEST_END", (int8_t)h, (uint8_t)t);
        print_result(h, t, m);
        enter(FSM_RESULT);
    }
}


/* ===========================================================================
 * API
 * ========================================================================= */

void FSM_Init(void)
{
    DSP_Init(NULL);
    step = 0;
    attempts = 0;
    report_page = 0;
    cue = NULL;
    enter(FSM_WELCOME);
}

FSM_State_t FSM_GetState(void)
{
    return state;
}

void FSM_RequestRedraw(void)
{
    redraw = 1;
}

void FSM_Update(uint8_t may_draw)
{
    BtnEvent_t ev = button_poll();
    NG_Hand_t  h  = steps[step < N_STEPS ? step : 0].hand;
    NG_Test_t  t  = steps[step < N_STEPS ? step : 0].test;

    /* Pressione lunga: reset da qualsiasi stato */
    if (ev == BTN_LONG)
    {
        reset_visit();
        ev = BTN_NONE;
    }

    switch (state)
    {
        case FSM_WELCOME:
            if ((ticks % FSM_MS(1000)) == 0U)
                redraw = 1;                         /* aggiorna l'orologio una volta al secondo */
            if (ev == BTN_SHORT)
            {
                step = 0;
                attempts = 0;
                VisitLog_NewVisit();
                VisitLog_Event("VISIT_START", -1, 0);
                enter(FSM_INSTR);
            }
            break;

        case FSM_INSTR:
            if (ev == BTN_SHORT)
                enter(FSM_READY);
            break;

        case FSM_READY:
            if ((ticks % FSM_MS(1000)) == 0U)
                redraw = 1;                         /* aggiorna il numero del conto alla rovescia */
            if (ticks >= READY_TICKS)
            {
                /* Prova 3: controllo "FSR scollegato" attivo per tutta la durata */
                AcqSync_SetFsrContactExpected((t == TEST_TAPPING) ? 1U : 0U);
                VisitLog_Event("TEST_START", (int8_t)h, (uint8_t)t);   /* prima dell'avvio: la lettura RTC non cade nella prova */
                DSP_StartTest(h, t);
                cue = NULL;
                enter(FSM_RUN);
            }
            break;

        case FSM_RUN:
            run_tick(h, t);
            if ((state == FSM_RUN) && ((ticks % UI_REFRESH_TICKS) == 0U))
                redraw = 1;
            break;

        case FSM_RESULT:
            if (ev == BTN_SHORT)
            {
                if (last_valid || (attempts >= MAX_ATTEMPTS))
                    next_step();
                else
                    enter(FSM_INSTR);               /* ripetizione della stessa prova */
            }
            break;

        case FSM_HAND_SWITCH:
            if (ev == BTN_SHORT)
                enter(FSM_INSTR);
            break;

        case FSM_REPORT:
            if (ev == BTN_SHORT)
            {
                report_page = (uint8_t)((report_page + 1U) % REPORT_PAGES);
                redraw = 1;
            }
            break;

        case FSM_FAULT:
            if ((ticks % UI_REFRESH_TICKS) == 0U)
                redraw = 1;                         /* mostra quando il guasto rientra */
            if ((ev == BTN_SHORT) && ((AcqSync_GetActiveFaults() & FSM_ABORT_FAULTS) == 0U))
                enter(FSM_INSTR);
            break;

        default:
            enter(FSM_WELCOME);
            break;
    }

    /* Ridisegno solo a frame precedente concluso: il framebuffer non cambia durante l'invio */
    if (redraw && may_draw && !OLED_IsBusy())
    {
        draw();
        OLED_StartFrame();
        redraw = 0;
    }

    ticks++;
}
