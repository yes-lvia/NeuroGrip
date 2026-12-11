"""
neurogrip_logger.py - NeuroGrip, registrazione della visita su PC via UART

1) Registrazione (scheda collegata via USB):
     python neurogrip_logger.py --port COM5 --paziente P001
   - imposta l'orologio del DS1307 con l'ora del PC (comando SETTIME);
   - salva tutto il traffico UART in <cartella visita>/log_grezzo.txt;
   - termina all'evento VISIT_END (o con Ctrl+C) e poi elabora il log.

2) Sola elaborazione di un log gia' salvato:
     python neurogrip_logger.py --elabora visite/P001_20261211_101500/log_grezzo.txt

Contenuto della cartella della visita (consultabile dal medico):
   log_grezzo.txt              traffico UART completo, senza modifiche
   eventi.csv                  eventi della visita con data e ora
   risultati.txt               risultati delle prove e report finale
   P<prova>_<mano>_<n>.csv     tracciati di ogni prova con colonna data_ora (ms)
   P<prova>_<mano>_<n>.png     grafici dei segnali grezzi e filtrati
Le prove annullate per guasto hanno il suffisso _ANNULLATA.

Ora assoluta di un campione = ora dell'evento TEST_START + (t_ms - tick_ms dell'evento).
L'RTC ha risoluzione di 1 s: l'ora assoluta ha incertezza < 1 s; i tempi relativi sono al ms.

Richiede: pip install pyserial numpy matplotlib
"""
import argparse
import csv
import datetime as dt
import os
import sys
import time

TEST_NAME = {1: "riposo", 2: "pinza", 3: "tapping"}


# ---------------------------------------------------------------------------
# Registrazione
# ---------------------------------------------------------------------------
def registra(port, baud, paziente, base_dir):
    import serial  # pyserial

    start = dt.datetime.now()
    cartella = os.path.join(base_dir, f"{paziente}_{start:%Y%m%d_%H%M%S}")
    os.makedirs(cartella, exist_ok=True)
    percorso_log = os.path.join(cartella, "log_grezzo.txt")

    with serial.Serial(port, baud, timeout=0.5) as s, open(percorso_log, "w", encoding="ascii", errors="ignore") as f:
        f.write(f"# PC paziente={paziente} inizio_registrazione={start:%Y-%m-%d %H:%M:%S}\n")
        time.sleep(0.5)
        s.reset_input_buffer()

        # Sincronizzazione dell'orologio: si attende il cambio di secondo per ridurre l'errore
        t0 = dt.datetime.now().second
        while dt.datetime.now().second == t0:
            time.sleep(0.01)
        s.write(f"SETTIME {dt.datetime.now():%Y-%m-%d %H:%M:%S}\n".encode("ascii"))
        time.sleep(0.2)
        s.write(b"GETTIME\n")

        print(f"Registrazione in {cartella}  (Ctrl+C per terminare)")
        fine = None
        try:
            while True:
                riga = s.readline().decode("ascii", errors="ignore").rstrip("\r\n")
                if riga:
                    f.write(riga + "\n")
                    if riga.startswith("#"):
                        print(riga)
                    if ",VISIT_END," in riga:
                        fine = time.time()
                if fine is not None and time.time() - fine > 1.0:
                    break
        except KeyboardInterrupt:
            print("Interrotto dall'utente")
    return percorso_log


# ---------------------------------------------------------------------------
# Elaborazione
# ---------------------------------------------------------------------------
def parse_dt(s):
    try:
        return dt.datetime.strptime(s, "%Y-%m-%d %H:%M:%S")
    except ValueError:
        return None


def salva_segmento(cartella, seg, contatori):
    if seg is None or not seg["righe"] or seg["colonne"] is None:
        return None
    chiave = (seg["prova"], seg["mano"])
    contatori[chiave] = contatori.get(chiave, 0) + 1
    nome = f"P{seg['prova']}_{seg['mano']}_{contatori[chiave]}" + ("_ANNULLATA" if seg["annullata"] else "")
    col = seg["colonne"]
    i_t = col.index("t_ms")

    with open(os.path.join(cartella, nome + ".csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["data_ora"] + col)
        for r in seg["righe"]:
            if seg["ora"] is not None:
                ora = seg["ora"] + dt.timedelta(milliseconds=int(r[i_t]) - seg["tick"])
                ora_txt = ora.strftime("%Y-%m-%d %H:%M:%S.") + f"{ora.microsecond // 1000:03d}"
            else:
                ora_txt = ""
            w.writerow([ora_txt] + r)
    grafico(cartella, nome, seg)
    return nome


def grafico(cartella, nome, seg):
    try:
        import numpy as np
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    c = {n: i for i, n in enumerate(seg["colonne"])}
    d = np.array(seg["righe"], dtype=float)
    t = (d[:, c["t_ms"]] - d[0, c["t_ms"]]) / 1000.0
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
    ax[0].plot(t, d[:, c["fsr_v"]], lw=0.6, label="FSR grezzo")
    ax[0].plot(t, d[:, c["fsr_lp"]], lw=1.0, label="FSR LP 15 Hz")
    ax[0].set_ylabel("[V]")
    if seg["prova"] == 1:
        ax[1].plot(t, d[:, c["acc_bp"]], lw=0.8, label="|a| BP 4-6 Hz"); ax[1].set_ylabel("[g]")
    else:
        ax[1].plot(t, d[:, c["fsr_bp"]], lw=0.8, label="FSR BP 4-8 Hz"); ax[1].set_ylabel("[V]")
    ax[2].plot(t, d[:, c["gyro_mag"]], lw=0.8, label="|gyro| LP 10 Hz")
    ax[2].set_ylabel("[deg/s]"); ax[2].set_xlabel("Tempo dall'inizio della prova [s]")
    for a in ax:
        a.grid(True, lw=0.3); a.legend(loc="upper right", fontsize=8)
    inizio = seg["ora"].strftime("%d/%m/%Y %H:%M:%S") if seg["ora"] else "ora non disponibile"
    fig.suptitle(f"Prova {seg['prova']} ({TEST_NAME.get(seg['prova'], '')}) - mano {seg['mano']} - {inizio}")
    fig.tight_layout()
    fig.savefig(os.path.join(cartella, nome + ".png"), dpi=150)
    plt.close(fig)


def elabora(percorso_log):
    cartella = os.path.dirname(os.path.abspath(percorso_log))
    eventi, risultati, contatori, creati = [], [], {}, []
    colonne, seg = None, None

    for riga in open(percorso_log, encoding="ascii", errors="ignore"):
        riga = riga.strip()
        if not riga:
            continue
        if riga.startswith("# EVT,"):
            p = riga[6:].split(",")
            if len(p) < 6:
                continue
            visita, tipo, mano, prova, ora_txt, tick = p[0], p[1], p[2], int(p[3]), p[4], int(p[5])
            eventi.append([visita, tipo, mano, prova, ora_txt, tick])
            if tipo == "TEST_START":
                seg = {"prova": prova, "mano": mano, "ora": parse_dt(ora_txt), "tick": tick,
                       "colonne": None, "righe": [], "annullata": False}
            elif tipo in ("TEST_END", "TEST_ABORT") and seg is not None:
                seg["annullata"] = (tipo == "TEST_ABORT")
                nome = salva_segmento(cartella, seg, contatori)
                if nome:
                    creati.append(nome)
                seg = None
            continue
        if riga.startswith("#"):
            risultati.append(riga[1:].strip())
            continue
        if riga.startswith("idx,"):
            colonne = riga.split(",")
            if seg is not None:
                seg["colonne"] = colonne
            continue
        if seg is not None and seg["colonne"] is not None:
            parti = riga.split(",")
            if len(parti) == len(seg["colonne"]):
                seg["righe"].append(parti)

    with open(os.path.join(cartella, "eventi.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["visita", "evento", "mano", "prova", "data_ora", "tick_ms"])
        w.writerows(eventi)
    with open(os.path.join(cartella, "risultati.txt"), "w") as f:
        f.write("NeuroGrip - risultati della visita (orientativi, non diagnostici)\n\n")
        f.write("\n".join(risultati) + "\n")

    print(f"Elaborazione completata in {cartella}")
    print(f"  eventi: {len(eventi)}, tracciati: {', '.join(creati) if creati else 'nessuno'}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Registrazione ed elaborazione delle visite NeuroGrip")
    ap.add_argument("--port", help="porta seriale (es. COM5 o /dev/tty.usbmodemXXXX)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--paziente", default="anonimo", help="codice paziente (non usare nome e cognome)")
    ap.add_argument("--cartella", default="visite")
    ap.add_argument("--elabora", help="elabora un log_grezzo.txt esistente")
    a = ap.parse_args()

    if a.elabora:
        elabora(a.elabora)
    elif a.port:
        elabora(registra(a.port, a.baud, a.paziente, a.cartella))
    else:
        ap.print_help()
        sys.exit(1)
