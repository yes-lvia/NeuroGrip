# NeuroGrip – aggiornamento RTC DS1307 e registrazione su PC via UART

## Struttura
- `Firmware/Core/Inc`, `Firmware/Core/Src`: da copiare nelle cartelle `Core/Inc` e `Core/Src` del progetto STM32CubeIDE.
  Per `main.c` copiare solo il contenuto dei blocchi `USER CODE`.
- `PC_tools`: programmi per PC. **Non** vanno inseriti nel progetto STM32CubeIDE.

## Stato dei file

| File | Fase | Stato |
|---|---|---|
| Inc/neurogrip_types.h | 2 | MODIFICATO: nuovo bit `FAULT_RTC` (0x0100) |
| Inc/ds1307.h, Src/ds1307.c | 2 | NUOVO nel progetto: driver del corso con timeout finito, controllo del bit CH e maschera 12/24 h |
| Inc/acq_sync.h, Src/acq_sync.c | 2 | invariato |
| Inc/mpu6500.h, Src/mpu6500.c | 2 | invariato |
| Inc/dsp_filters.h, Src/dsp_filters.c | 3 | invariato |
| Inc/neurogrip_dsp.h, Src/neurogrip_dsp.c | 3 | invariato rispetto alla Fase 4 (contiene `DSP_AbortTest`) |
| Inc/visit_log.h, Src/visit_log.c | 4 | NUOVO: eventi con data e ora, comandi SETTIME / GETTIME |
| Inc/test_fsm.h, Src/test_fsm.c | 4 | MODIFICATO: eventi della visita, orologio nella schermata iniziale, report in 3 pagine |
| Inc/oled_ui.h, Src/oled_ui.c | 4 | MODIFICATO: `UI_Welcome(now, rtc_ok)`, nuova `UI_VisitInfo` |
| Src/main.c | 4 | MODIFICATO: I2C3, DS1307, ricezione UART in interrupt, `CSV_ENABLE 1`, ultimo campione della prova nel CSV |
| PC_tools/neurogrip_logger.py | PC | NUOVO: registrazione ed elaborazione della visita |
| PC_tools/sim/sim_visit.c, sim/stub/*.h | PC | MODIFICATI: DS1307 simulato e log UART simulato |
| altri file in PC_tools | PC | invariati |

## Modifiche al file .ioc
1. **I2C3** (nuovo): mode I2C, Standard Mode 100 kHz, SCL = **PC8**, SDA = **PC9**, GPIO pull-up
   (stessa configurazione del progetto del corso I2C_RTC_1).
2. **USART2**: Baud Rate **921600**; DMA USART2_TX (Normal, Byte); **USART2 global interrupt** abilitato
   (necessario sia per il DMA in trasmissione sia per la ricezione dei comandi in interrupt).
3. Nessun'altra modifica: I2C1, ADC1, DMA dell'ADC, TIM6 e GPIO restano come nella Fase 4.

## Collegamento del DS1307
| Modulo DS1307 | Nucleo |
|---|---|
| VCC | +5 V (CN7-18) |
| GND | GND |
| SCL | PC8 (CN10-2) |
| SDA | PC9 (CN10-1) |

Il DS1307 ha lo stesso indirizzo I2C del MPU-6500 (0x68): per questo e' su I2C3 e non su I2C1.
Prima del collegamento verificare nel datasheet STM32G474 che PC8 e PC9 siano tolleranti a 5 V
(I/O "FT"), perche' le resistenze di pull-up del modulo sono spesso collegate a 5 V.
Verificare le posizioni CN10-1 / CN10-2 sulla tabella dei connettori morpho di UM2505.

## Uso del logger
    pip install pyserial numpy matplotlib
    python neurogrip_logger.py --port COM5 --paziente P001
Il programma imposta l'ora del DS1307 con quella del PC, registra la visita e crea la cartella
`visite/P001_<data>_<ora>/` con log grezzo, eventi, risultati, CSV e grafici di ogni prova.
Usare un codice paziente, non nome e cognome.
