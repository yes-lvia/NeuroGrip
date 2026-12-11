# NeuroGrip – Revisione del firmware

Revisione del progetto rispetto a: specifiche del Final Project (Wearable Healthcare Devices 2026-2027),
dispense di teoria (WHD_finale_teoria.pdf, numeri di pagina del PDF) ed esempi svolti in aula
(GPIO, EXTI, TIM_PWM, ADC Poll/IT/DMA, UART, I2C).

Il progetto corretto compila senza errori e senza warning (`arm-none-eabi-gcc`, `-Wall -Wextra`).
Con ottimizzazione `-Os`: flash ~62 kB su 512 kB, RAM ~25 kB su 128 kB.

---

## 1. Errori di configurazione delle periferiche (corretti nel `.ioc` e nel codice generato)

| # | Problema | Effetto | Correzione | Riferimento |
|---|---|---|---|---|
| 1 | Pacchetto BSP della Nucleo attivo (VCP, LD2, BUTTON). `BSP_COM_Init(COM1)` configura **LPUART1** sugli stessi pin PA2/PA3 di USART2, dopo `MX_USART2_UART_Init()` e dopo `HAL_UART_Receive_IT()`. | PA2/PA3 restano assegnati a LPUART1: `printf`, CSV ed eventi trasmessi su USART2 non arrivano al PC; i comandi SETTIME/GETTIME non vengono ricevuti. | BSP rimosso (`BSP_LED_Init`, `BSP_PB_Init`, `BSP_COM_Init`, `EXTI15_10_IRQHandler`, `Drivers/BSP`, `stm32g4xx_nucleo_conf.h`, `USE_NUCLEO_64`). LD2 e B1 restano gestiti da `MX_GPIO_Init`, come negli esempi. | Esempi UART/ADC: nessun BSP, solo USART2 |
| 2 | USART2 in modalità **RS485** (`HAL_RS485Ex_Init`, PA1 = USART2_DE). | PA1 pilotato come Driver Enable senza alcun transceiver RS485. | Modalità asincrona semplice (`HAL_UART_Init`), PA1 libero. | Esempi UART |
| 3 | ADC1 + DMA: DMA in modalità **NORMAL** con lunghezza 1 e `DMAContinuousRequests = DISABLE`. | Dopo il primo campione il DMA si ferma (DMACFG = 0, modalità one-shot); il watchdog di `acq_sync` riavvia la catena ogni ~20 ms. Campionamento effettivo ~40–45 Hz invece di 200 Hz: durate delle prove e filtri (progettati per fs = 200 Hz) non corretti. | `DMA_CIRCULAR` + `DMAContinuousRequests = ENABLE` + `ADC_OVR_DATA_OVERWRITTEN`, come in `UART_BiosignalMonitoring_1`. | Teoria p. 176 e 178 (timer + ADC + DMA circolare) |
| 4 | Interrupt ADC1_2 non abilitato nell'NVIC. | `HAL_ADC_ErrorCallback` (overrun) non viene mai chiamata: `AcqSync_AdcErrorCallback` non è operativa. | `ADC1_2_IRQn` abilitato, handler in `stm32g4xx_it.c`. | Teoria p. 181 (overrun e riavvio) |
| 5 | I2C3 (DS1307) in **Fast mode 400 kHz**. | Il DS1307 supporta solo lo standard mode (0–100 kHz). Anche il commento in `main.c` e `ds1307.c` indicava 100 kHz. | I2C3 in Standard mode, `Timing = 0x30A0A7FB` (100 kHz con I2CCLK = 170 MHz). I2C1 (OLED + MPU-6500) resta a 400 kHz. | Teoria p. 228 e 236 |
| 6 | Tempo di campionamento del canale FSR = **2.5 cicli** (59 ns). | Il partitore FSR ha impedenza di uscita fino a ~10 kΩ: il condensatore di campionamento non si carica, la lettura risulta sottostimata e dipendente dal valore precedente. | `ADC_SAMPLETIME_247CYCLES_5` (~5.8 µs a 42.5 MHz). A 200 Hz il tempo di conversione non ha effetti. | Teoria p. 99 e 103 (t_C = (R_ADC + R_IN)·C_ADC, tempo per canale) |
| 7 | PC1 configurato come uscita e mai usato (residuo dei LED esterni rimossi). | Nessun effetto funzionale, incongruenza con la documentazione. | PC1 rimosso. | – |
| 8 | `CSV_ENABLE = 0` mentre il commento indica lo streaming attivo per la registrazione su PC. | Al PC arrivano solo eventi e risultati, non i segnali. | `CSV_ENABLE = 1`. | Scelta di progetto (registrazione su PC) |

**Nota sul baud rate.** Gli esempi usano 115200 baud. Una riga CSV è lunga circa 85 caratteri:
a 200 Hz servono ~17 000 byte/s (~170 kbit/s), quindi 115200 baud non bastano. I 921600 baud restano
necessari; impostare lo stesso valore nel terminale o nello script di registrazione.

---

## 2. Incongruenze con le specifiche cliniche (corrette nel DSP)

Verifica con segnali sintetici: `Test_PC/test_dsp_revisione.c` (istruzioni di compilazione nel file).

### 2.1 Prova 1 – Tremore a riposo
Il filtro passa-banda 4–6 Hz era applicato al **modulo** dell'accelerazione |a|. Con la gravità sempre
presente (~1 g), un tremore perpendicolare alla gravità modifica |a| solo al secondo ordine e a frequenza
doppia; il tremore di pronazione-supinazione, tipico del Parkinson, risultava quasi invisibile.

Correzione: passa-banda 4–6 Hz su ciascun asse (lo zero in continua elimina la gravità qualunque sia
l'orientamento della mano); RMS del vettore = sqrt(RMSx² + RMSy² + RMSz²); frequenza stimata
sull'asse con RMS maggiore.

| Tremore 5 Hz, 0.05 g di picco | Originale | Corretto |
|---|---|---|
| parallelo alla gravità | 0.0352 g, 5.00 Hz | 0.0352 g, 5.00 Hz |
| perpendicolare alla gravità | **0.0001 g, 0 Hz** | 0.0352 g, 5.00 Hz |

### 2.2 Prova 2 – Latenza di decontrazione
La specifica richiede la **latenza** di decontrazione. Il codice calcolava solo il tempo di discesa
90% → 10% del picco, indipendente dal momento in cui il paziente rilascia dopo il comando "RILASCIA".
Inoltre un rilascio anticipato (prima del comando) veniva accettato come prova valida.

Correzione:
- riferimento = livello di mantenimento (media dei 0.5 s prima del comando), invece del picco;
- **latenza** = dal comando "RILASCIA" (campione 1400) alla discesa sotto il 90% del mantenimento;
- tempo di rilascio 90% → 10% mantenuto come biomarcatore aggiuntivo;
- forza già sotto il 90% al momento del comando → prova non valida (rilascio anticipato);
- instabilità isometrica calcolata nella finestra di mantenimento fino al comando, in % del mantenimento.

| Rilascio dopo il comando | Originale (unico valore) | Corretto: latenza / rilascio |
|---|---|---|
| 150 ms | 111.8 ms | 168.7 ms / 110.9 ms |
| 300 ms | 112.2 ms | 318.4 ms / 111.2 ms |
| 450 ms | 112.0 ms | 468.5 ms / 111.1 ms |
| 500 ms **prima** del comando | valida | non valida |

La latenza misurata comprende due ritardi costanti, uguali per le due mani (l'indice di asimmetria
non ne risente): ~15–20 ms del filtro passa-basso a 15 Hz e ~25–75 ms per la comparsa del comando sul
display (invio di un frame a pagine, 5 ms per pagina). Vanno riportati nel report tecnico.

### 2.3 Prova 3 – Sequence Effect
La specifica indica il calo progressivo di **ampiezza e frequenza**. Il codice calcolava il calo di
ampiezza (picco FSR) e di velocità (picco del giroscopio), non quello di frequenza.

Correzione: `se_freq_pct` = 100·(1 − I_primi / I_ultimi), con I = intervallo medio tra i primi e
gli ultimi 3 colpi; incluso nell'alert `ALERT_TAP_DECREMENT`, nello score e nel confronto DX/SX.
Servono almeno 7 colpi validi.

| Tapping 4 Hz, ampiezza −40% | SE freq originale | SE freq corretto |
|---|---|---|
| frequenza costante | – | 0.0 % |
| frequenza −30% in 15 s | – | 26.8 % |

### 2.4 Effetti sull'interfaccia e sui dati
- Report OLED su 4 pagine: prove 1–2, prova 3, asimmetria/alert/score, dati della visita.
- Schermata di esito della prova 2: mantenimento, instabilità, latenza, rilascio; prova 3: anche SE frequenza.
- CSV: la colonna `acc_bp` è sostituita da `acc_bp_x, acc_bp_y, acc_bp_z`. Aggiornare lo script di
  registrazione e di analisi se legge le colonne per nome o per posizione.
- Nuove soglie `latency_alert_ms` e `score_latency_ms`: valori iniziali da tarare, come le altre.

---

## 3. Pulizia del repository
- `.gitignore.txt` rinominato in `.gitignore`: con l'estensione `.txt` Git non lo applicava,
  per questo `Debug/` (con percorsi assoluti di Windows) e il file `.launch` erano nel repository.
- Rimossi `Debug/` e `NeuroGrip Debug.launch` (rigenerati da STM32CubeIDE).

---

## 4. Verifiche da fare
1. Aprire `NeuroGrip.ioc` in STM32CubeIDE e rigenerare il codice: le modifiche sono state applicate
   sia al `.ioc` sia ai file generati, quindi la rigenerazione non deve produrre differenze sostanziali.
   Controllare in particolare il valore di Timing di I2C3 calcolato da CubeMX (Standard mode).
2. Ponticello JP7 della Nucleo non inserito: collega PB8-BOOT0 (I2C1_SCL) verso massa.
3. File citati nei commenti ma assenti nello zip: `PC_tools/neurogrip_logger.py`,
   `tools/design_filters.py`, `tools/test_dsp_host.c`, `tools/risposta_filtri.png`.

---

## 5. Complessità rispetto agli esercizi svolti in aula

Righe non vuote di codice scritto a mano (esclusi i file generati da CubeMX):

| Modulo NeuroGrip | Righe | Esercizio più vicino | Righe |
|---|---|---|---|
| `neurogrip_dsp` | ~810 | – (teoria p. 293–305) | – |
| `oled_ui` (driver SSD1306 + schermate) | ~570 | – | – |
| `test_fsm` | ~450 | `button.c` (debounce) | 40 |
| `acq_sync` | ~440 | `biosignal.c` (TIM6 + ADC + DMA) | 90 |
| `mpu6500` | ~270 | `ds1307.c` | 138 |
| `dsp_filters` | ~250 | – (teoria p. 296–297) | – |
| `visit_log` | ~200 | `UART_MessExchange` | – |
| `ds1307` | ~180 | `ds1307.c` (tre modifiche dichiarate) | 138 |
| `main.c` (USER CODE) | ~165 | `main.c` esempi | 34–61 |

Il progetto è di circa 3400 righe, contro 30–140 righe per esercizio. La dimensione è in parte inevitabile
(quattro periferiche, tre prove, interfaccia obbligatoria). Gli elementi seguenti, però, non compaiono
né negli esempi né nelle dispense e conviene saperli giustificare all'esame o semplificarli.

**Allineati al corso:** catena TIM6 → TRGO → ADC → DMA circolare (dopo la correzione); driver DS1307
del corso con modifiche minime; debounce a contatore (p. 57); biquad Butterworth in forma diretta II
trasposta (p. 296–297, equivalente a `arm_biquad_cascade_df2T_f32`); RMS in banda (p. 304);
progetto modulare in file .c/.h (p. 53); riavvio dopo overrun (p. 181); flag tra ISR e main loop (p. 160).

**Oltre il livello del corso (candidati alla semplificazione):**
1. **Recupero del bus I2C** (`I2C_BusRecovery`: 9 impulsi di clock in GPIO, condizione di STOP,
   reinizializzazione). Alternativa: segnalare `FAULT_IMU_I2C` e chiedere di ricollegare il sensore,
   come suggerito a p. 181 per l'overrun.
2. **Ring buffer da 64 pacchetti**: produttore e consumatore sono nello stesso ciclo, uno subito dopo
   l'altro; il buffer non contiene mai più di un pacchetto. Basta una variabile `SensorPacket_t`.
3. **Lettura diretta del flag BUSY** (`__HAL_I2C_GET_FLAG`) per evitare l'attesa di 25 ms della HAL.
4. **Gestione guasti** con 9 bit, contatori di persistenza e watchdog dell'ADC: corretta, ma ampia.
   Con il DMA circolare il watchdog serve solo come protezione aggiuntiva.
5. **Parser di comandi UART** (`SETTIME`/`GETTIME` con `sscanf`) e calcolo del giorno della settimana
   (metodo di Sakamoto). Alternativa: impostare l'ora una volta con il programma `I2C_RTC_1` del corso.
6. **Rilevatore di picchi con isteresi e tempo refrattario**, attraversamenti dello zero con banda morta,
   interpolazione sotto-campione, inizializzazione a regime dei biquad. La teoria presenta il picco come
   massimo locale sopra soglia (p. 300) e consiglia una **soglia relativa** (p. 301): le soglie del
   tapping (0.50 V / 0.25 V) sono invece assolute e dipendono da posizione e pressione dell'FSR.
7. **Driver SSD1306** con framebuffer e invio di una pagina ogni 5 ms. L'OLED è obbligatorio ma non è
   trattato a lezione; l'invio a pagine è motivato dal vincolo Ts = 5 ms e va spiegato nel report.

Le semplificazioni dei punti 1–5 non sono state applicate: riducono codice da spiegare ma eliminano
funzioni oggi operative. Il punto 6 (soglia relativa) richiede dati reali per essere tarato.
