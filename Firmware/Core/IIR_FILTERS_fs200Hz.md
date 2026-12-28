# NeuroGrip - IIR filters at fs = 200 Hz

Butterworth filters designed with `scipy.signal.butter` (script `tools/filters_neurogrip.py`) and executed
with CMSIS-DSP (`arm_biquad_cascade_df2T_f32`), one biquad section each, one sample at a time.

To use them in CMSIS-DSP, for each SciPy SOS row `[b0, b1, b2, a0, a1, a2]`, `a0` (always 1) is removed
and the signs of `a1` and `a2` are inverted:

    y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] + a1*y[n-1] + a2*y[n-2]

| Coefficients | Signal | Filter | Reason |
|---|---|---|---|
| COEFF_FSR_LP  | force (FSR)          | low-pass 15 Hz, order 2      | removes noise and 50 Hz interference (-24.8 dB) |
| COEFF_FSR_BP  | force (FSR)          | band-pass 4-8 Hz, order 2    | force oscillation during the pinch |
| COEFF_ACC_BP  | acceleration, 3 axes | band-pass 4-6 Hz, order 2    | rest tremor; removes gravity (0 Hz) |
| COEFF_GYRO_BP | gyroscope, 3 axes    | band-pass 0.5-10 Hz, order 2 | hand movement during tapping; removes the sensor offset (0 Hz) |

The gyroscope offset at rest can reach +-5 deg/s (MPU-9250 datasheet, Table 1, "Initial ZRO Tolerance"):
a low-pass filter would leave it in the signal, the band-pass filter removes it.

The coefficients are valid only for fs = 200 Hz. They are shared among the 3 axes; the filter state is not.

## Magnitude of the frequency response [dB]

| f [Hz] | 0.1 | 0.5 | 1 | 2 | 3 | 4 | 5 | 6 | 8 | 10 | 15 | 20 | 50 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| COEFF_FSR_LP  | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | -0.1 | -0.3 | -0.8 | -3.0 | -6.4 | -24.8 |
| COEFF_FSR_BP  | -38.0 | -24.0 | -17.8 | -11.2 | -6.7 | -3.0 | -0.5 | -0.1 | -3.0 | -5.9 | -10.7 | -13.7 | -23.9 |
| COEFF_ACC_BP  | -41.6 | -27.5 | -21.2 | -14.1 | -8.6 | -3.0 | 0.0 | -3.0 | -8.6 | -11.9 | -16.8 | -19.8 | -30.0 |
| COEFF_GYRO_BP | -14.6 | -3.0 | -0.7 | 0.0 | -0.1 | -0.3 | -0.7 | -1.1 | -2.0 | -3.0 | -5.4 | -7.4 | -16.5 |
