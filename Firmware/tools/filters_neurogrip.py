"""NeuroGrip - design of the Butterworth IIR filters at fs = 200 Hz.

Prints the coefficients already in the CMSIS-DSP format ({b0, b1, b2, a1, a2}: a0 omitted,
signs of a1 and a2 inverted), to be copied into Core/Src/dsp_filters.c, and saves the
frequency response in fig_filters.png.

Usage: python filters_neurogrip.py      (requires numpy, scipy, matplotlib)
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")                           # Figures are only saved to file, no window is opened
import matplotlib.pyplot as plt
from scipy.signal import butter, sosfreqz

FS = 200                                        # Sampling frequency [Hz]

FILTERS = {                                     # Name, filter in SOS format, label of the plot
    "COEFF_FSR_LP":  (butter(2, 15, "lowpass", fs=FS, output="sos"), "Force: low-pass 15 Hz"),
    "COEFF_FSR_BP":  (butter(1, [4, 8], "bandpass", fs=FS, output="sos"), "Force: band-pass 4-8 Hz"),
    "COEFF_ACC_BP":  (butter(1, [4, 6], "bandpass", fs=FS, output="sos"), "Acceleration: band-pass 4-6 Hz"),
    "COEFF_GYRO_BP": (butter(1, [0.5, 10], "bandpass", fs=FS, output="sos"), "Gyroscope: band-pass 0.5-10 Hz"),
}

plt.figure(figsize=(8, 4.5))
for name, (sos, label) in FILTERS.items():
    print(f"const float32_t {name}[5U * IIR_NUM_STAGES] =\n{{")
    for b0, b1, b2, a0, a1, a2 in sos:
        print("    " + ", ".join(f"{c:.10e}f" for c in (b0, b1, b2, -a1, -a2)))    # Coefficients for CMSIS-DSP
    print("};\n")

    w, h = sosfreqz(sos, worN=np.logspace(-1, np.log10(90), 2000), fs=FS)          # Response from 0.1 to 90 Hz
    plt.semilogx(w, 20 * np.log10(np.abs(h) + 1e-12), label=label)                 # Magnitude in dB

plt.axhline(-3, color="gray", linestyle="--", linewidth=0.8, label="-3 dB")
plt.xlim(0.1, 90)
plt.ylim(-40, 3)
plt.xticks([0.1, 0.5, 1, 2, 4, 6, 8, 15, 50], ["0.1", "0.5", "1", "2", "4", "6", "8", "15", "50"])
plt.xlabel("Frequency [Hz]")
plt.ylabel("Magnitude [dB]")
plt.legend(loc="lower center", fontsize=8)
plt.grid(True, alpha=0.4)
plt.tight_layout()
plt.savefig("fig_filters.png", dpi=200)
