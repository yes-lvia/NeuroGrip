"""
plot_freq_response.py - NeuroGrip Fase 3
Confronto tra risposta in frequenza misurata sul codice C (test_freq_response.c)
e risposta teorica calcolata con scipy.signal.freqz dagli stessi coefficienti.
Uso:  python plot_freq_response.py risposta_misurata.csv
"""
import sys
import numpy as np
from scipy import signal
import matplotlib.pyplot as plt

FS = 200.0
COEF = {  # b0, b1, b2, a1, a2 (come in dsp_filters.c)
    "FSR_LP_15HZ":  (4.1253537242e-02, 8.2507074483e-02, 4.1253537242e-02, -1.3489677453e+00, 5.1398189422e-01),
    "FSR_BP_4_8HZ": (5.9190703818e-02, 0.0, -5.9190703818e-02, -1.8519443431e+00, 8.8161859236e-01),
    "ACC_BP_4_6HZ": (3.0468747091e-02, 0.0, -3.0468747091e-02, -1.9161349256e+00, 9.3906250582e-01),
    "GYRO_LP_10HZ": (2.0083365564e-02, 4.0166731128e-02, 2.0083365564e-02, -1.5610180758e+00, 6.4135153806e-01),
}

rows = [l.strip().split(",") for l in open(sys.argv[1]) if l[0] != "f"]
fig, axs = plt.subplots(2, 2, figsize=(10, 7))
for ax, (name, c) in zip(axs.ravel(), COEF.items()):
    f_m = np.array([float(r[1]) for r in rows if r[0] == name])
    g_m = np.array([float(r[2]) for r in rows if r[0] == name])
    w, h = signal.freqz(c[:3], (1.0, c[3], c[4]), worN=f_m, fs=FS)
    g_t = 20 * np.log10(np.abs(h))
    ax.semilogx(f_m, g_t, "-", lw=1.2, label="teorica (freqz)")
    ax.semilogx(f_m, g_m, "o", ms=3, label="misurata (codice C)")
    ax.axhline(-3, color="k", lw=0.5, ls="--")
    ax.set_ylim(-45, 3); ax.grid(True, which="both", lw=0.3)
    ax.set_title(f"{name}  (scarto max {np.max(np.abs(g_m - g_t)):.3f} dB)", fontsize=9)
    ax.set_xlabel("Frequenza [Hz]"); ax.set_ylabel("|H| [dB]"); ax.legend(fontsize=8)
    print(f"{name}: scarto massimo misurata-teorica = {np.max(np.abs(g_m - g_t)):.4f} dB")
fig.tight_layout(); fig.savefig("verifica_risposta_filtri.png", dpi=200)
print("Figura salvata: verifica_risposta_filtri.png")
plt.show()
