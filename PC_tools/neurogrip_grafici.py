import sys
import time
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BAUD = 115200
CAMPI = ["idx", "t_ms", "test", "hand", "fsr_v", "fsr_lp", "fsr_bp",
         "acc_mag", "acc_bp", "gyro_mag", "flags"]
PROVE = {1: "Tremore a riposo", 2: "Pinza e rilascio", 3: "Finger tapping"}
MANI = {0: "DX", 1: "SX"}
PANNELLI = {
    1: [("acc_mag", "Accelerazione, modulo [g]"), ("acc_bp", "Accelerazione 4-6 Hz [g]")],
    2: [("fsr_v", "FSR grezzo [V]"), ("fsr_lp", "FSR filtrato 15 Hz [uS]"), ("fsr_bp", "FSR 4-8 Hz [uS]")],
    3: [("fsr_v", "FSR grezzo [V]"), ("fsr_lp", "FSR filtrato 15 Hz [uS]"), ("gyro_mag", "Giroscopio [gradi/s]")],
}


def trova_porta():
    from serial.tools import list_ports
    porte = list(list_ports.comports())
    for p in porte:
        testo = f"{p.device} {p.description} {p.manufacturer}".lower()
        if "stlink" in testo or "st-link" in testo or "stmicro" in testo or "usbmodem" in testo:
            return p.device
    print("Scheda non trovata. Porte disponibili:", [p.device for p in porte])
    sys.exit(1)


def registra(porta):
    import serial
    nome = Path(datetime.now().strftime("visita_%Y%m%d_%H%M%S.txt"))
    campioni = 0
    with serial.Serial(porta, BAUD, timeout=0.2) as s, open(nome, "w", encoding="utf-8") as f:
        print(f"Registrazione da {porta} in {nome}. Premere Ctrl+C per terminare.")
        resto = b""
        try:
            while True:
                resto += s.read(max(1, s.in_waiting))
                *righe, resto = resto.split(b"\n")
                for r in righe:
                    testo = r.decode("utf-8", "replace").strip()
                    f.write(testo + "\n")
                    if testo.startswith("#"):
                        print(testo)
                    elif testo[:1].isdigit():
                        campioni += 1
        except KeyboardInterrupt:
            pass
    print(f"\nRegistrazione terminata: {campioni} campioni.")
    return nome


def leggi(nome):
    prove, corrente = [], None
    for riga in open(nome, encoding="utf-8", errors="replace"):
        riga = riga.strip()
        if riga.startswith("idx,"):
            corrente = []
            prove.append(corrente)
            continue
        parti = riga.split(",")
        if corrente is None or riga.startswith("#") or len(parti) != len(CAMPI):
            continue
        try:
            corrente.append([float(x) for x in parti])
        except ValueError:
            continue
    return [p for p in prove if len(p) > 1]


def grafici(nome):
    nome = Path(nome)
    prove = leggi(nome)
    if not prove:
        print("Nessun campione nel file: avviare almeno una prova durante la registrazione.")
        return
    cartella = nome.with_name(nome.stem + "_grafici")
    cartella.mkdir(exist_ok=True)
    for n, dati in enumerate(prove, 1):
        col = {c: [r[i] for r in dati] for i, c in enumerate(CAMPI)}
        test, mano = int(col["test"][0]), MANI.get(int(col["hand"][0]), "?")
        if test not in PANNELLI:
            continue
        t = [(x - col["idx"][0]) * 0.005 for x in col["idx"]]
        passo = 2
        persi = int(col["idx"][-1] - col["idx"][0]) // passo + 1 - len(dati)
        pannelli = PANNELLI[test]
        fig, assi = plt.subplots(len(pannelli), 1, sharex=True, figsize=(11, 2.6 * len(pannelli) + 0.6))
        for ax, (campo, etichetta) in zip(assi, pannelli):
            ax.plot(t, col[campo], linewidth=0.9, color="#1d2bd8")
            ax.set_title(etichetta, loc="left", fontsize=10)
            ax.grid(alpha=0.3)
        assi[-1].set_xlabel("Tempo [s]")
        fig.suptitle(f"Prova {test}: {PROVE[test]}, mano {mano}")
        fig.tight_layout()
        uscita = cartella / f"{n:02d}_prova{test}_{mano}.png"
        fig.savefig(uscita, dpi=150)
        plt.close(fig)
        print(f"{uscita}: {len(dati)} campioni, {persi} mancanti")


if __name__ == "__main__":
    arg = sys.argv[1] if len(sys.argv) > 1 else None
    if arg and Path(arg).is_file():
        grafici(arg)
    else:
        grafici(registra(arg or trova_porta()))
