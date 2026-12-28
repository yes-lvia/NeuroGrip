"""NeuroGrip - design of the Butterworth IIR filters at fs = 200 Hz.

Prints the coefficients already in the CMSIS-DSP format ({b0, b1, b2, a1, a2}: a0 omitted,
signs of a1 and a2 inverted), to be copied into Core/Src/dsp_filters.c, and shows the frequency response.

Usage: python filtri_neurogrip.py      (requires numpy, scipy, matplotlib)
"""
<<<<<<< Updated upstream
import numpy as np                              # Numerical computation
import matplotlib.pyplot as plt                 # Plots
from scipy.signal import butter, sosfreqz       # Filter design and frequency response

FS = 200                                        # Sampling frequency [Hz]

FILTRI = {                                      # Filters in SOS format
=======
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import butter, sosfreqz

FS = 200                                        # Sampling frequency [Hz]

FILTERS = {                                     # Filters in SOS format
>>>>>>> Stashed changes
    "COEFF_FSR_LP":  butter(2, 15, "lowpass", fs=FS, output="sos"),            # Force: low-pass 15 Hz
    "COEFF_FSR_BP":  butter(1, [4, 8], "bandpass", fs=FS, output="sos"),       # Force: band-pass 4-8 Hz
    "COEFF_ACC_BP":  butter(1, [4, 6], "bandpass", fs=FS, output="sos"),       # Acceleration: band-pass 4-6 Hz
    "COEFF_GYRO_BP": butter(1, [0.5, 10], "bandpass", fs=FS, output="sos"),    # Gyroscope: band-pass 0.5-10 Hz
}

<<<<<<< Updated upstream
for nome, sos in FILTRI.items():                # For each filter
    print(f"const float32_t {nome}[] =\n{{")    # Opens the C array
    for b0, b1, b2, a0, a1, a2 in sos:          # For each biquad section
        print("    " + ", ".join(f"{c:.10e}f" for c in (b0, b1, b2, -a1, -a2)))    # Coefficients for CMSIS-DSP
    print("};\n")                               # Closes the C array

    w, h = sosfreqz(sos, worN=np.linspace(0.05, 50, 2000), fs=FS)       # Response between 0.05 and 50 Hz
    plt.plot(w, 20 * np.log10(np.abs(h) + 1e-12), label=nome)           # Magnitude in dB

plt.axhline(-3, color="gray", linestyle="--", linewidth=0.8)            # -3 dB reference
plt.ylim(-40, 3)                                # Vertical axis limits
plt.xlabel("Frequenza [Hz]")                    # Horizontal axis label
plt.ylabel("Modulo [dB]")                       # Vertical axis label
plt.legend()                                    # Filter names
plt.grid(True)                                  # Grid
plt.show()                                      # Shows the plot
=======
for name, sos in FILTERS.items():
    print(f"const float32_t {name}[] =\n{{")
    for b0, b1, b2, a0, a1, a2 in sos:
        print("    " + ", ".join(f"{c:.10e}f" for c in (b0, b1, b2, -a1, -a2)))    # Coefficients for CMSIS-DSP
    print("};\n")

    w, h = sosfreqz(sos, worN=np.linspace(0.05, 50, 2000), fs=FS)       # Response between 0.05 and 50 Hz
    plt.plot(w, 20 * np.log10(np.abs(h) + 1e-12), label=name)           # Magnitude in dB

plt.axhline(-3, color="gray", linestyle="--", linewidth=0.8)            # -3 dB reference
plt.ylim(-40, 3)
plt.xlabel("Frequency [Hz]")
plt.ylabel("Magnitude [dB]")
plt.legend()
plt.grid(True)
plt.show()
>>>>>>> Stashed changes
