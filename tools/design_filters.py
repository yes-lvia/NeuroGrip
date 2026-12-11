"""
design_filters.py - NeuroGrip Fase 3
Progetto dei biquad Butterworth a fs = 200 Hz, tabella dei coefficienti e risposta in frequenza.
Uso:  python design_filters.py        (richiede numpy, scipy, matplotlib)
"""
import numpy as np
from scipy import signal
import matplotlib.pyplot as plt

FS = 200.0
# nome, tipo, frequenze [Hz]. Passa-basso: N = 2. Passa-banda: N = 1 (-> biquad del 2 ordine)
DESIGNS = [("FSR_LP_15HZ", "low", 15.0),
           ("FSR_BP_4_8HZ", "band", [4.0, 8.0]),
           ("ACC_BP_4_6HZ", "band", [4.0, 6.0]),
           ("GYRO_LP_10HZ", "low", 10.0)]

fig, ax = plt.subplots(figsize=(8, 4.5))
print("| Filtro | b0 | b1 | b2 | a1 | a2 |")
print("|---|---|---|---|---|---|")
for name, btype, fc in DESIGNS:
    n = 2 if btype == "low" else 1
    b, a = signal.butter(n, fc, btype=btype, fs=FS)
    print(f"| {name} | {b[0]:.10e} | {b[1]:.10e} | {b[2]:.10e} | {a[1]:.10e} | {a[2]:.10e} |")
    w, h = signal.freqz(b, a, worN=4096, fs=FS)
    ax.semilogx(w[1:], 20 * np.log10(np.abs(h[1:])), label=name)

ax.axhline(-3, color="k", lw=0.6, ls="--")
ax.set_xlim(0.2, 100); ax.set_ylim(-40, 3)
ax.set_xlabel("Frequenza [Hz]"); ax.set_ylabel("|H| [dB]")
ax.set_title("Biquad Butterworth, fs = 200 Hz"); ax.grid(True, which="both", lw=0.3); ax.legend()
fig.tight_layout(); fig.savefig("risposta_filtri.png", dpi=200)
print("Figura salvata: risposta_filtri.png")
