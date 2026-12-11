"""
plot_neurogrip.py - NeuroGrip Fase 3
Acquisizione da seriale (opzionale) e grafici dei segnali grezzi e filtrati per ciascuna prova.

Acquisizione:  python plot_neurogrip.py --port COM5 --baud 921600 --out sessione.csv
               (Ctrl+C per terminare; su macOS la porta e' /dev/tty.usbmodemXXXX)
Grafici:       python plot_neurogrip.py sessione.csv
Le righe che iniziano con '#' (risultati, fault) vengono stampate e non entrano nei grafici.
Ogni riga di intestazione 'idx,...' apre un nuovo segmento (una prova).
"""
import argparse
import numpy as np
import matplotlib.pyplot as plt

TEST = {1: "Prova 1 - tremore a riposo", 2: "Prova 2 - pinza e rilascio", 3: "Prova 3 - finger tapping"}
HAND = {0: "DX", 1: "SX"}


def capture(port, baud, out):
    import serial  # pip install pyserial
    with serial.Serial(port, baud, timeout=1) as s, open(out, "w") as f:
        print(f"Acquisizione su {out} (Ctrl+C per terminare)")
        try:
            while True:
                line = s.readline().decode("ascii", errors="ignore")
                if line:
                    f.write(line.rstrip("\r\n") + "\n")
                    if line.startswith("#"):
                        print(line.strip())
        except KeyboardInterrupt:
            pass


def load_segments(path):
    segments, cols, rows = [], None, []
    for line in open(path):
        line = line.strip()
        if not line:
            continue
        if line.startswith("#"):
            print(line)
            continue
        if line.startswith("idx"):
            if cols and rows:
                segments.append((cols, np.array(rows, dtype=float)))
            cols, rows = line.split(","), []
            continue
        parts = line.split(",")
        if cols and len(parts) == len(cols):
            try:
                rows.append([float(p) for p in parts])
            except ValueError:
                pass
    if cols and rows:
        segments.append((cols, np.array(rows, dtype=float)))
    return segments


def plot_segment(cols, d):
    c = {n: i for i, n in enumerate(cols)}
    t = (d[:, c["t_ms"]] - d[0, c["t_ms"]]) / 1000.0
    test, hand = int(d[0, c["test"]]), int(d[0, c["hand"]])
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
    ax[0].plot(t, d[:, c["fsr_v"]], lw=0.6, label="FSR grezzo")
    ax[0].plot(t, d[:, c["fsr_lp"]], lw=1.0, label="FSR LP 15 Hz")
    ax[0].set_ylabel("[V]")
    if test == 1:   # tremore: modulo dell'accelerazione filtrato 4-6 Hz
        ax[1].plot(t, d[:, c["acc_bp"]], lw=0.8, label="|a| BP 4-6 Hz")
        ax[1].set_ylabel("[g]")
    else:           # pinza e tapping: componente 4-8 Hz della forza
        ax[1].plot(t, d[:, c["fsr_bp"]], lw=0.8, label="FSR BP 4-8 Hz")
        ax[1].set_ylabel("[V]")
    ax[2].plot(t, d[:, c["gyro_mag"]], lw=0.8, label="|gyro| LP 10 Hz")
    ax[2].set_ylabel("[deg/s]"); ax[2].set_xlabel("Tempo [s]")
    for a in ax:
        a.grid(True, lw=0.3); a.legend(loc="upper right", fontsize=8)
    fig.suptitle(f"{TEST.get(test, test)} - mano {HAND.get(hand, hand)}")
    fig.tight_layout()
    name = f"prova{test}_{HAND.get(hand, hand)}.png"
    fig.savefig(name, dpi=200)
    print("Figura salvata:", name)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?")
    ap.add_argument("--port"); ap.add_argument("--baud", type=int, default=921600); ap.add_argument("--out", default="sessione.csv")
    args = ap.parse_args()
    if args.port:
        capture(args.port, args.baud, args.out)
        args.csv = args.out
    for cols, d in load_segments(args.csv):
        plot_segment(cols, d)
    plt.show()
