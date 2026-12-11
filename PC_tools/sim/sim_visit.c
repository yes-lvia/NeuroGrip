/*
 * sim_visit.c - simulazione su PC di una visita completa (Fase 4)
 * Collega test_fsm.c, oled_ui.c, neurogrip_dsp.c, dsp_filters.c a stub della HAL.
 * Il "display" simulato interpreta i comandi di pagina/colonna del SSD1306 e salva
 * le schermate in formato PGM.
 *
 * Aggiornamento RTC: il DS1307 e' simulato (orologio che parte da SIM_START), il traffico
 * UART (eventi, risultati, CSV come in main.c) e' scritto in log_simulato.txt, elaborabile con
 *   python ../neurogrip_logger.py --elabora log_simulato.txt
 *
 * Da eseguire sul PC, FUORI dal progetto STM32CubeIDE (contiene un proprio main).
 * Compilazione (dalla cartella sim, con le cartelle Inc/Src del firmware):
 *   gcc -std=gnu11 -O1 -Istub -I<Core/Inc> sim_visit.c <Core/Src>/test_fsm.c <Core/Src>/oled_ui.c
 *       <Core/Src>/neurogrip_dsp.c <Core/Src>/dsp_filters.c <Core/Src>/visit_log.c -lm -o sim
 *   ./sim                    -> stampa i risultati e salva le schermate in screens (PGM)
 *   python make_sheet.py     -> schermate_oled.png
 * Nota: la cartella stub deve precedere Core/Inc nei percorsi (-Istub prima), perche'
 * sostituisce main.h, i2c.h e acq_sync.h del firmware.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "main.h"
#include "acq_sync.h"
#include "neurogrip_dsp.h"
#include "oled_ui.h"
#include "test_fsm.h"
#include "visit_log.h"
#include "ds1307.h"

#define PI 3.14159265f
GPIO_TypeDef stubGPIOA = {0}, stubGPIOC = {2};

/* ---- stato simulato ---- */
static uint8_t  btn = 0, guide = 0;
static uint16_t faults = 0;
static uint8_t  contact_expected = 0;
static uint8_t  gddram[8][128];
static int      cur_page = 0, cur_col = 0;
static uint32_t i2c_bytes = 0, max_xfer_bytes = 0;

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin) { (void)p; (void)pin; return btn ? GPIO_PIN_SET : GPIO_PIN_RESET; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState s) { if (p == GPIOC && pin == GPIO_PIN_2) guide = (uint8_t)s; }
uint16_t AcqSync_GetActiveFaults(void) { return faults; }
void AcqSync_GetStats(AcqSync_Stats_t *x) { memset(x, 0, sizeof *x); }

/* ---- tempo e DS1307 simulati ---- */
static uint32_t sim_tick = 0;                       /* campioni da 5 ms */
uint32_t HAL_GetTick(void) { return sim_tick * 5U; }
static long rtc_base_s = -1;                         /* secondi dall'inizio del giorno all'impostazione */
static uint32_t rtc_set_ms = 0;
static DS1307_DateTimeTypeDef rtc_date;
int8_t ds1307rtc_init(I2C_HandleTypeDef *h) { (void)h; return DS1307_OK; }
int8_t ds1307rtc_set_date_time(const DS1307_DateTimeTypeDef *d)
{
    rtc_date = *d; rtc_base_s = d->hours * 3600L + d->minutes * 60L + d->seconds; rtc_set_ms = HAL_GetTick();
    return DS1307_OK;
}
int8_t ds1307rtc_get_date_time(DS1307_DateTimeTypeDef *d)
{
    long s;
    if (rtc_base_s < 0) return DS1307_NOT_SET;      /* modulo nuovo: bit CH a 1 */
    s = rtc_base_s + (long)((HAL_GetTick() - rtc_set_ms) / 1000U);
    *d = rtc_date; d->hours = (uint8_t)(s / 3600); d->minutes = (uint8_t)(s / 60 % 60); d->seconds = (uint8_t)(s % 60);
    return DS1307_OK;
}
void AcqSync_SetFsrContactExpected(uint8_t e) { contact_expected = e; }

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t addr, uint16_t mem, uint16_t msize,
                                    uint8_t *d, uint16_t len, uint32_t timeout)
{
    (void)h; (void)msize; (void)timeout;
    if (addr != (0x3C << 1)) return HAL_ERROR;
    i2c_bytes += len + 2U;
    if (len + 2U > max_xfer_bytes) max_xfer_bytes = len + 2U;
    if (mem == 0x00)            /* comandi: solo quelli di indirizzamento in page mode */
    {
        for (int i = 0; i < len; i++)
        {
            if (len == 3)       /* sequenza di posizionamento inviata da send_page */
            {
                if (d[i] >= 0xB0 && d[i] <= 0xB7) cur_page = d[i] & 7;
                else if (d[i] <= 0x0F) cur_col = (cur_col & 0xF0) | d[i];
                else if (d[i] >= 0x10 && d[i] <= 0x1F) cur_col = (cur_col & 0x0F) | ((d[i] & 0x0F) << 4);
            }
        }
    }
    else if (mem == 0x40)
    {
        for (int i = 0; i < len; i++) { gddram[cur_page][cur_col & 127] = d[i]; cur_col++; }
    }
    return HAL_OK;
}

static void save_screen(const char *name)
{
    char fn[96]; snprintf(fn, sizeof fn, "screens/%s.pgm", name);
    FILE *f = fopen(fn, "wb"); fprintf(f, "P5 128 64 255\n");
    for (int y = 0; y < 64; y++) for (int x = 0; x < 128; x++)
        fputc((gddram[y >> 3][x] >> (y & 7)) & 1 ? 255 : 0, f);
    fclose(f);
}

/* ---- generatore di segnali sincronizzato con la prova in corso ---- */
static float noise(float a) { return a * (2.0f * (float)rand() / (float)RAND_MAX - 1.0f); }

static void make_packet(SensorPacket_t *p, uint32_t idx, NG_Hand_t h, NG_Test_t t, uint32_t run_tick, uint8_t running)
{
    float s = run_tick / 200.0f, fsr = 0.02f, g = 0.0f, trem = 0.0f;
    memset(p, 0, sizeof *p);
    if (running && t == TEST_REST)  trem = (h == HAND_RIGHT ? 0.05f : 0.004f) * sinf(2 * PI * 5.0f * s);
    if (running && t == TEST_PINCH)
    {
        float rel = (h == HAND_RIGHT) ? 0.25f : 0.6f;   /* reazione al LED: +0.3 s */
        if (s > 2.3f && s < 2.5f) fsr = 2.0f * (s - 2.3f) / 0.2f;
        else if (s >= 2.5f && s < 7.3f) fsr = 2.0f + 0.05f * sinf(2 * PI * 6 * s);
        else if (s >= 7.3f && s < 7.3f + rel) fsr = 2.0f * (1 - (s - 7.3f) / rel);
    }
    if (running && t == TEST_TAPPING)
    {
        float f = (h == HAND_RIGHT) ? 3.0f : 2.0f, sc = 1.0f - ((h == HAND_RIGHT) ? 0.0f : 0.5f) * s / 15.0f;
        float ph = fmodf(s, 1.0f / f);
        fsr = (ph < 0.1f) ? 2.0f * sc * 0.5f * (1 - cosf(2 * PI * ph / 0.1f)) : 0.0f;
        g = 100.0f * sc * sinf(2 * PI * f * s);
    }
    p->sample_index = idx; p->timestamp_ms = idx * 5;
    p->fsr_voltage = fsr + noise(0.002f);
    p->accel_g[2] = 1.0f + trem + noise(0.001f);
    p->gyro_dps[0] = g;
    p->fault_flags = faults;
}

int main(void)
{
    SensorPacket_t pkt;
    uint32_t tick = 0, run_start = 0, next_press = 400, release_at = 0;
    int report_shots = 0, ready_shots = 0;
    uint32_t state_start = 0;
    int shots = 0, in_run = 0, fault_done = 0, last_state = -1;
    uint32_t pages_in_tick_with_draw = 0;
    char name[64];
    const char *sname[] = {"welcome","instr","ready","run","result","handswitch","report","fault"};

    if (system("mkdir -p screens")) {}
    if (freopen("log_simulato.txt", "w", stdout) == NULL) return 1;   /* "UART" -> file */
    OLED_Init(NULL == NULL ? &(I2C_HandleTypeDef){0} : NULL);
    VisitLog_Init(&(I2C_HandleTypeDef){0});         /* RTC non impostato: evento BOOT senza ora */
    {   /* comandi inviati dal logger su PC */
        const char *cmd = "SETTIME 2026-12-11 10:15:00\nGETTIME\n";
        for (const char *c = cmd; *c; c++) { VisitLog_RxByteISR((uint8_t)*c); VisitLog_ProcessCommands(1); }
    }
    FSM_Init();
    NG_DspState_t dsp_prev = DSP_IDLE;

    for (tick = 0; tick < 200U * 300U; tick++)
    {
        sim_tick = tick;
        FSM_State_t st = FSM_GetState();
        NG_Hand_t h = DSP_GetCurrentHand(); NG_Test_t t = DSP_GetCurrentTest();

        if (st == FSM_RUN && !in_run) { in_run = 1; run_start = tick; }
        if (st != FSM_RUN) in_run = 0;

        /* guasto simulato: IMU staccato a 4 s nella prima prova di tapping DX */
        if (st == FSM_RUN && t == TEST_TAPPING && h == HAND_RIGHT && !fault_done && tick - run_start == 800)
            { faults = FAULT_IMU_I2C; fault_done = 1; }
        if (st == FSM_FAULT && faults && tick % 400 == 0) faults = 0;   /* cavo ricollegato */

        make_packet(&pkt, tick, h, t, tick - run_start, (uint8_t)(st == FSM_RUN));
        {   /* come in main.c: DSP e righe CSV durante la prova */
            NG_DspState_t ds = DSP_ProcessPacket(&pkt);
            char l[128];
            if (ds == DSP_RUNNING && dsp_prev != DSP_RUNNING) { DSP_FormatCsvHeader(l, sizeof l); fputs(l, stdout); }
            if (ds == DSP_RUNNING || (ds == DSP_DONE && dsp_prev == DSP_RUNNING)) { DSP_FormatCsvLine(l, sizeof l, &pkt); fputs(l, stdout); }
            dsp_prev = ds;
        }

        uint8_t sent = OLED_Task();
        uint32_t before = i2c_bytes;
        FSM_Update(sent == 0U);
        (void)before;

        /* pulsante: pressione breve (100 ms) negli stati che attendono conferma */
        if (btn)
        {
            if (tick >= release_at) { btn = 0; next_press = tick + 300; }
        }
        else if ((st == FSM_WELCOME || st == FSM_INSTR || st == FSM_RESULT || st == FSM_HAND_SWITCH ||
                  st == FSM_REPORT || st == FSM_FAULT) && tick >= next_press && !OLED_IsBusy())
        {
            if (shots < 60)
            {
                snprintf(name, sizeof name, "%02d_%s_%s_P%d", shots++, sname[st],
                         DSP_GetCurrentHand() == HAND_RIGHT ? "DX" : "SX", (int)DSP_GetCurrentTest());
                save_screen(name);
            }
            if (st == FSM_REPORT && report_shots++ >= 2) break;
            btn = 1; release_at = tick + 20;
        }

        /* schermate live a meta' prova e conto alla rovescia */
        if (st == FSM_RUN && (tick - run_start) == 1100 && shots < 60)
        { snprintf(name, sizeof name, "%02d_run_%s_P%d", shots++, h == HAND_RIGHT ? "DX" : "SX", (int)t); }
        if (st == FSM_RUN && (tick - run_start) == 1120 && shots < 61) save_screen(name);
        if (st != (FSM_State_t)last_state) state_start = tick;
        if (st == FSM_READY && tick - state_start == 60 && ready_shots++ == 0)
        { snprintf(name, sizeof name, "%02d_ready", shots++); save_screen(name); }
        last_state = st;
    }
    fflush(stdout);
    fprintf(stderr, "tick finali %u, stato %d, byte I2C %u, trasferimento max %u byte\n",
           tick, FSM_GetState(), i2c_bytes, max_xfer_bytes);
    fprintf(stderr, "log UART simulato: log_simulato.txt\n");
    (void)pages_in_tick_with_draw;
    return 0;
}
