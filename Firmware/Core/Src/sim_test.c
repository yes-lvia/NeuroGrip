#include "sim_test.h"
#include "signal_proc.h"
#include <math.h>
#include <string.h>

#define SIM_PI  3.14159265f

volatile SimTestReport_t g_sim_report;

bool SimTest_RunAll(void) {
    TremorBiquad_t   tremor_f;
    FsrFilter_t      fsr_f;
    ParkinsonLogic_t pk;
    ParkinsonAlert_t last_alert = ALERT_NONE;

    memset((void *)&g_sim_report, 0, sizeof(SimTestReport_t));

    /* =====================================================================
     * TEST 1: Segnale costante a 0 Hz (Gravità = 1.0 g, nessuna presa)
     * 200 campioni (2 s): il primo secondo assesta il filtro, il secondo
     * misura l'RMS a regime che deve scendere quasi a zero (< 0.01 g).
     * ===================================================================== */
    SignalProc_TremorFilterInit(&tremor_f);
    SignalProc_FsrFilterInit(&fsr_f);
    ParkinsonLogic_Init(&pk, 3000.0f);

    for (uint16_t i = 0; i < 200U; i++) {
        float fsr_out    = SignalProc_FsrFilterUpdate(&fsr_f, 0U);
        float tremor_out = SignalProc_TremorFilterUpdate(&tremor_f, 0.0f, 0.0f, 1.0f);
        last_alert       = ParkinsonLogic_Update(&pk, fsr_out, tremor_out);
    }

    g_sim_report.dc_tremor_rms   = pk.tremor_rms;
    g_sim_report.dc_alert        = last_alert;
    g_sim_report.test1_dc_passed = (pk.tremor_rms < 0.01f) && (last_alert == ALERT_NONE);

    /* =====================================================================
     * TEST 2: Onda sinusoidale a 5 Hz (ampiezza 0.20 g su 1.0 g di gravità)
     * Deve attraversare il passa-banda 4-6 Hz e attivare ALERT_REST_TREMOR.
     * ===================================================================== */
    SignalProc_TremorFilterInit(&tremor_f);
    SignalProc_FsrFilterInit(&fsr_f);
    ParkinsonLogic_Init(&pk, 3000.0f);

    for (uint16_t i = 0; i < 200U; i++) {
        float t          = (float)i / (float)SAMPLE_RATE_HZ;
        float az_sim     = 1.0f + 0.20f * sinf(2.0f * SIM_PI * 5.0f * t);
        float fsr_out    = SignalProc_FsrFilterUpdate(&fsr_f, 0U);
        float tremor_out = SignalProc_TremorFilterUpdate(&tremor_f, 0.0f, 0.0f, az_sim);
        last_alert       = ParkinsonLogic_Update(&pk, fsr_out, tremor_out);
    }

    g_sim_report.sine5hz_tremor_rms = pk.tremor_rms;
    g_sim_report.sine5hz_alert      = last_alert;
    g_sim_report.test2_5hz_passed   = (pk.tremor_rms >= TREMOR_RMS_THRESH_G) &&
                                      (last_alert == ALERT_REST_TREMOR);

    /* =====================================================================
     * TEST 3: Calo graduale della forza di presa (1.5 s = 150 campioni)
     * Parte forte (2400 -> 80%) e scende gradualmente (1200 -> 40%, sotto il
     * 70% del picco): deve attivare ALERT_GRIP_FATIGUE.
     * ===================================================================== */
    SignalProc_TremorFilterInit(&tremor_f);
    SignalProc_FsrFilterInit(&fsr_f);
    ParkinsonLogic_Init(&pk, 3000.0f);

    for (uint16_t i = 0; i < 150U; i++) {
        uint16_t fsr_sim;
        if (i < 30U) {
            fsr_sim = 2400U;  // Picco iniziale all'80%
        } else {
            // Discesa lineare da 2400 a 1200 in 120 campioni
            fsr_sim = (uint16_t)(2400U - ((i - 30U) * 10U));
        }

        float fsr_out    = SignalProc_FsrFilterUpdate(&fsr_f, fsr_sim);
        float tremor_out = SignalProc_TremorFilterUpdate(&tremor_f, 0.0f, 0.0f, 1.0f);
        last_alert       = ParkinsonLogic_Update(&pk, fsr_out, tremor_out);
    }

    g_sim_report.fatigue_peak_pct     = pk.peak_grip_pct;
    g_sim_report.fatigue_end_pct      = pk.grip_percent;
    g_sim_report.fatigue_alert        = last_alert;
    g_sim_report.test3_fatigue_passed = (last_alert == ALERT_GRIP_FATIGUE);

    /* =====================================================================
     * TEST 4: Valore fuori scala (-1.0f)
     * Simula sensore scollegato o lettura corrotta -> ALERT_SENSOR_INVALID.
     * ===================================================================== */
    ParkinsonLogic_Init(&pk, 3000.0f);
    last_alert = ParkinsonLogic_Update(&pk, -1.0f, 0.0f);

    g_sim_report.invalid_alert        = last_alert;
    g_sim_report.test4_invalid_passed = (last_alert == ALERT_SENSOR_INVALID);

    /* Esito complessivo */
    g_sim_report.all_passed = g_sim_report.test1_dc_passed &&
                              g_sim_report.test2_5hz_passed &&
                              g_sim_report.test3_fatigue_passed &&
                              g_sim_report.test4_invalid_passed;

    return g_sim_report.all_passed;
}
