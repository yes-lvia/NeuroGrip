# NeuroGrip – Revisione del firmware

Revisione del progetto rispetto a: specifiche del Final Project (Wearable Healthcare Devices 2026-2027),
dispense di teoria (WHD_finale_teoria.pdf, numeri di pagina del PDF) ed esempi svolti in aula
(GPIO, EXTI, TIM_PWM, ADC Poll/IT/DMA, UART, I2C).

Il progetto corretto compila senza errori e senza warning (`arm-none-eabi-gcc`, `-Wall -Wextra`).
Con ottimizzazione `-Os`: flash ~54 kB su 512 kB, RAM ~30 kB su 128 kB.

---

## 1. Errori di configurazione delle periferiche (corretti nel `.ioc` e nel codice generato)

| # | Problema | Effetto | Correzione | Riferimento |
|---|---|---|---|---|
| 1 | Pacchetto BSP della Nucleo attivo (VCP, LD2, BUTTON). `BSP_COM_Init(COM1)` configura **LPUART1** sugli stessi pin PA2/PA3 di USART2, dopo `MX_USART2_UART_Init()` e dopo `HAL_UART_Receive_IT()`. | PA2/PA3 restano assegnati a LPUART1: `printf`, CSV ed eventi trasmessi su USART2 non arrivano al PC; i comandi SETTIME/GETTIME non vengono ricevuti. | BSP rimosso (`BSP_LED_Init`, `BSP_PB_Init`, `BSP_COM_Init`, `EXTI15_10_IRQHandler`, `Drivers/BSP`, `stm32g4xx_nucleo_conf.h`, `USE_NUCLEO_64`). LD2 e B1 restano gestiti da `MX_GPIO_Init`, come negli esempi. | Esempi UART/ADC: nessun BSP, solo USART2 |
| 2 | USART2 in modalità **RS485** (`HAL_RS485Ex_Init`, PA1 = USART2_DE). | PA1 pilotato come Driver Enable senza alcun transceiver RS485. | Modalità asincrona semplice (`HAL_UART_Init`), PA1 libero. | Esempi UART |
| 3 | ADC1 + DMA: DMA in modalità **NORMAL** con lunghezza 1 e `DMAContinuousRequests = DISABLE`. | Dopo il primo campione il DMA si ferma (DMACFG = 0, modalità one-shot); il watchdog di `acq_sync` riavvia la catena ogni ~20 ms. Campionamento effettivo ~40–45 Hz invece di 200 Hz: durate delle prove e filtri (progettati per fs = 200 Hz) non corretti. | `DMA_CIRCULAR` + `DMAContinuousRequests = ENABLE` + `ADC_OVR_DATA_OVERWRITTEN`, come in `UART_BiosignalMonitoring_1`. | Teoria p. 176 e 178 (timer + ADC + DMA circolare) |
| 4 | Interrupt ADC1_2 non abilitato nell'NVIC. | `HAL_ADC_ErrorCallback` (overrun) non viene mai chiamata: `AcqSync_AdcErrorCallback` non è operativa. | `ADC1_2_IRQn` abilitato, handler in `stm32g4xx_it.c`. | Teoria p. 181 (overrun e riavvio) |
| 5 | I2C3 (DS1307) in **Fast mode 400 kHz**. | Il DS1307 supporta solo lo standard mode (0–100 kHz). Anche il commento in `main.c` e `ds1307.c` indicava 100 kHz. | I2C3 in Standard mode, `Timing = 0x40B285C2` (100 kHz con I2CCLK = 170 MHz). I2C1 (OLED + MPU-6500) resta a 400 kHz. | Teoria p. 228 e 236 |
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
- **latenza** = dal comando "RILASCIA" (campione 1400) al primo campione sotto il 90% del mantenimento
  (risoluzione Ts = 5 ms);
- tempo di rilascio 90% → 10% mantenuto come biomarcatore aggiuntivo;
- forza già sotto il 90% al momento del comando → prova non valida (rilascio anticipato);
- instabilità isometrica calcolata nella finestra di mantenimento fino al comando, in % del mantenimento.

| Rilascio dopo il comando | Originale (unico valore) | Corretto: latenza / rilascio |
|---|---|---|
| 150 ms | 111.8 ms | 170 ms / 110 ms |
| 300 ms | 112.2 ms | 320 ms / 110 ms |
| 450 ms | 112.0 ms | 470 ms / 110 ms |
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
3. Impostazione dell'ora del DS1307: `VLOG_SET_TIME = 1` in `visit_log.h` con data e ora correnti,
   una programmazione, poi `VLOG_SET_TIME = 0` e nuova programmazione (come in `I2C_RTC_1`).
   Il comando `SETTIME` non esiste più: se lo script di registrazione sul PC lo invia, va tolto.
4. File citati nei commenti ma assenti nello zip: `tools/design_filters.py`, `tools/test_dsp_host.c`,
   `tools/risposta_filtri.png`.

---

## 5. Semplificazioni applicate per l'allineamento al corso

Righe non vuote di codice scritto a mano: da circa 3400 a circa 3100. Esercizi: 30–140 righe.

| # | Elemento | Prima | Dopo |
|---|---|---|---|
| 1 | Recupero del bus I2C | `I2C_BusRecovery`: 9 impulsi di clock in GPIO, STOP, reinizializzazione della periferica | Rimosso. Dopo 3 letture fallite consecutive: `FAULT_IMU_I2C`, prova annullata, nuovo `MPU6500_Init()` una volta al secondo (sensore ricollegato → riconfigurato) |
| 2 | Ring buffer da 64 pacchetti | produttore e consumatore nello stesso ciclo | Una variabile `SensorPacket_t` e un flag; rimossi `FAULT_RING_FULL` e il contatore dei pacchetti scartati |
| 3 | Lettura del flag BUSY | `__HAL_I2C_GET_FLAG` prima di ogni transazione | Solo funzioni HAL con timeout, come nel driver `ds1307` del corso |
| 4 | Gestione guasti | 9 bit, persistenza, watchdog ADC | Rimossi watchdog ADC e `FAULT_RING_FULL`; l'errore ADC è gestito solo dalla callback di overrun (p. 181) |
| 5 | Comandi UART | `SETTIME`/`GETTIME` con `HAL_UART_Receive_IT`, `sscanf`, giorno della settimana con il metodo di Sakamoto | Rimossi. Ora impostata una volta con `VLOG_SET_TIME`, come in `I2C_RTC_1` |
| 6a | Picchi del tapping | rilevatore online con isteresi (0.50/0.25 V) e tempo refrattario; filtro di "fusione" sul giroscopio | Segnale memorizzato (15 s) e analizzato alla fine: soglia relativa th = TH·(max − min) + min, picco = massimo locale sopra soglia (p. 300–301); distanza minima 120 ms tra due picchi |
| 6b | Attraversamenti dello zero | con banda morta | semplice cambio di segno del segnale filtrato |
| 6c | Interpolazione sotto-campione | latenza e rilascio con frazioni di campione | risoluzione Ts = 5 ms |
| 6d | Inizializzazione dei biquad | stato di regime calcolato a ogni prova | linea di ritardo a zero (come `arm_biquad_cascade_df2T_init_f32`); i filtri elaborano tutti i campioni dall'accensione, quindi all'inizio della prova (dopo ≥ 3 s di conto alla rovescia) il transitorio è esaurito |

Verifica dopo le semplificazioni (`Test_PC/test_dsp_revisione.c`): risultati della sezione 2 invariati
entro la risoluzione di 5 ms; tapping con rumore di ±0.03 V sull'FSR: stesso numero di colpi (58 e 49).

**Valore di TH.** Gli esempi della teoria usano 0.5–0.7. Per il tapping è impostato 0.3, perché i colpi
finali sono più deboli dei primi per effetto del Sequence Effect: con TH = 0.7 un calo di ampiezza
superiore al 30% farebbe perdere gli ultimi colpi e ridurrebbe il Sequence Effect misurato.

### Elementi mantenuti, con motivazione
- **Contatori di persistenza dell'FSR**: stessa tecnica del debounce del pulsante (p. 57). Senza di essi
  ogni apertura delle dita nel tapping (forza ~0) verrebbe segnalata come FSR scollegato e annullerebbe la prova.
- **`FAULT_DEADLINE`** e conteggio dei campioni persi: un flag nella callback dell'ADC, stesso schema
  di p. 160; serve a documentare la qualità del segnale (richiesta dalle specifiche).
- **Driver SSD1306 con invio di una pagina ogni 5 ms** (punto 7). L'OLED è obbligatorio. Un invio completo
  bloccante dura ~25 ms: con un aggiornamento ogni 100 ms durante le prove si perderebbe circa un campione
  su quattro. L'invio a pagine (~3 ms ciascuna) mantiene ogni ciclo sotto Ts = 5 ms. Va spiegato nel report.
- **Macchina a stati della visita**: necessaria per guidare le tre prove sulle due mani con un solo pulsante.

### Elementi allineati al corso
Catena TIM6 → TRGO → ADC → DMA circolare; driver DS1307 del corso con modifiche minime; debounce a
contatore (p. 57); biquad Butterworth DF-II T (p. 296–297); RMS in banda (p. 304); picchi con soglia
relativa (p. 300–301); riavvio dopo overrun (p. 181); flag tra ISR e main loop (p. 160); progetto
modulare in file .c/.h (p. 53).

---

## 6. Display OLED: schermo pieno di punti casuali

All'accensione la memoria del display (GDDRAM) contiene valori casuali. `OLED_Init` inviava il comando
di accensione 0xAF in coda alla configurazione, prima di aver scritto la memoria: se la scrittura delle
pagine falliva (bus I2C1 instabile), restava visibile il contenuto casuale.

Correzione in `OLED_Init`: configurazione a display spento, scrittura bloccante delle 8 pagine
(`OLED_FlushBlocking`, ~25 ms), accensione solo se la scrittura è riuscita. Se il bus non risponde
il display resta spento e il guasto è segnalato da `FAULT_OLED_I2C`. La correzione elimina i punti
ma non la causa del guasto, che è nel collegamento del bus I2C1.
