# NeuroGrip – Filtri IIR biquad a fs = 200 Hz

## Metodo di progetto
Filtri Butterworth ottenuti per trasformazione bilineare con pre-warping delle frequenze di taglio
(scipy.signal.butter, fs = 200 Hz, Ts = 5 ms), coefficienti normalizzati con a0 = 1.

Pre-warping: Ω = 2·fs·tan(π·f/fs)

Funzione di trasferimento generale del biquad:

    H(z) = (b0 + b1·z^-1 + b2·z^-2) / (1 + a1·z^-1 + a2·z^-2)

Realizzazione in forma diretta II trasposta (DF-II T):

    y[n]  = b0·x[n] + z1[n-1]
    z1[n] = b1·x[n] − a1·y[n] + z2[n-1]
    z2[n] = b2·x[n] − a2·y[n]

### Passa-basso (prototipo Butterworth di ordine 2)
    H(s) = Ωc² / (s² + √2·Ωc·s + Ωc²)
    H(z) = K·(1 + z^-1)² / (1 + a1·z^-1 + a2·z^-2),   K = b0,  b1 = 2·b0,  b2 = b0,  H(z=1) = 1

### Passa-banda (prototipo Butterworth di ordine 1, risultato di ordine 2)
    H(s) = B·s / (s² + B·s + Ω0²),   B = Ω2 − Ω1,   Ω0² = Ω1·Ω2
    H(z) = K·(1 − z^-2) / (1 + a1·z^-1 + a2·z^-2),   K = b0,  b1 = 0,  b2 = −b0
    Guadagno unitario a f0 = √(f1·f2), −3 dB a f1 e f2, zero di trasmissione in continua (z = 1) e a fs/2 (z = −1)

## Coefficienti

| Filtro | Segnale | Banda | b0 | b1 | b2 | a1 | a2 |
|---|---|---|---|---|---|---|---|
| FSR_LP_15HZ  | forza FSR | LP fc = 15 Hz | 4.1253537242e-02 | 8.2507074483e-02 | 4.1253537242e-02 | −1.3489677453e+00 | 5.1398189422e-01 |
| FSR_BP_4_8HZ | forza FSR | BP 4–8 Hz (f0 = 5.66 Hz) | 5.9190703818e-02 | 0 | −5.9190703818e-02 | −1.8519443431e+00 | 8.8161859236e-01 |
| ACC_BP_4_6HZ | accelerazione (3 assi, filtro per asse) | BP 4–6 Hz (f0 = 4.90 Hz) | 3.0468747091e-02 | 0 | −3.0468747091e-02 | −1.9161349256e+00 | 9.3906250582e-01 |
| GYRO_LP_10HZ | giroscopio (3 assi) | LP fc = 10 Hz | 2.0083365564e-02 | 4.0166731128e-02 | 2.0083365564e-02 | −1.5610180758e+00 | 6.4135153806e-01 |

## Poli (stabilità: |p| < 1)

| Filtro | modulo dei poli | angolo equivalente |
|---|---|---|
| FSR_LP_15HZ  | 0.7169 | ±11.01 Hz |
| FSR_BP_4_8HZ | 0.9390 | ±5.30 Hz |
| ACC_BP_4_6HZ | 0.9691 | ±4.80 Hz |
| GYRO_LP_10HZ | 0.8008 | ±7.19 Hz |

## Modulo della risposta in frequenza [dB]

| f [Hz] | 0.5 | 1 | 2 | 3 | 4 | 5 | 6 | 8 | 10 | 15 | 20 | 30 | 50 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FSR_LP_15HZ  | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | −0.1 | −0.3 | −0.8 | −3.0 | −6.4 | −13.3 | −24.8 |
| FSR_BP_4_8HZ | −24.0 | −17.8 | −11.2 | −6.7 | −3.0 | −0.5 | −0.1 | −3.0 | −5.9 | −10.7 | −13.7 | −17.9 | −23.9 |
| ACC_BP_4_6HZ | −27.5 | −21.2 | −14.1 | −8.6 | −3.0 | 0.0 | −3.0 | −8.6 | −11.9 | −16.8 | −19.8 | −24.0 | −30.0 |
| GYRO_LP_10HZ | 0.0 | 0.0 | 0.0 | 0.0 | −0.1 | −0.3 | −0.5 | −1.5 | −3.0 | −8.0 | −12.7 | −20.3 | −32.0 |

Figura: tools/risposta_filtri.png (generata da tools/design_filters.py).

## Verifica numerica (tools/test_dsp_host.c)
Errore massimo tra l'implementazione float DF-II T e un riferimento in doppia precisione su 20 000 campioni:
FSR_LP 8.7e-07, FSR_BP 6.8e-07, ACC_BP 5.2e-07, GYRO_LP 1.7e-06.
