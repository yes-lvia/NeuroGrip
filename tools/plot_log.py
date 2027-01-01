"""NeuroGrip - plots the signals of a visit recorded with record_log.py.

Usage: python plot_log.py visit1.txt      (requires numpy, matplotlib)

Saves one figure for each test and hand found in the file (RH = right hand, LH = left hand):
    fig_rest_RH.png,    fig_rest_LH.png       test 1, rest tremor
    fig_pinch_RH.png,   fig_pinch_LH.png      test 2, pinch and release
    fig_tapping_RH.png, fig_tapping_LH.png    test 3, finger tapping
If a test was repeated, the last complete attempt is used. The results computed by the firmware
(rows starting with #) are printed on the screen.
"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")                           # Figures are only saved to file, no window is opened
import matplotlib.pyplot as plt

FS = 200                                        # Sampling frequency of the firmware [Hz]
HANDS = {0: "RH", 1: "LH"}
DURATION = {1: 10, 2: 10, 3: 15}                # Duration of each test [s]

# Same values as the firmware (neurogrip_dsp.h and neurogrip_dsp.c)
SKIP_S = 0.5                                    # Initial part not analyzed
TREMOR_TH_G = 0.010                             # Alert threshold of the tremor
SQUEEZE_S, HOLD_S, RELEASE_S = 2.0, 4.0, 7.0    # Instants of test 2
TAP_STOP_S = 14.4                               # End of the analysis of test 3
TAP_PEAK_TH = 0.2                               # Peak threshold: 20% of the range


def read_log(file_name):
    """Returns the last complete recording of each (test, hand); prints the rows starting with #."""
    tests = {}
    rows = []
    with open(file_name) as log:
        lines = [line.strip() for line in log] + ["idx"]        # The final "idx" closes the last test
    for line in lines:
        if line.startswith("#"):
            print(line)
        elif line.startswith("idx"):                            # CSV header: a new test starts
            if rows:
                data = np.array(rows)
                test, hand = int(data[0, 2]), int(data[0, 3])
                if data[-1, 0] - data[0, 0] >= 0.95 * DURATION[test] * FS:     # Complete test
                    tests[(test, hand)] = data
            rows = []
        else:
            try:
                values = [float(v) for v in line.split(",")]
            except ValueError:                                  # Text message or damaged row
                continue
            if len(values) == 11:
                rows.append(values)
    return tests


def new_figure(titles, y_labels):
    """Figure with one plot under the other and a common time axis."""
    fig, axes = plt.subplots(len(titles), 1, sharex=True, figsize=(8, 2.3 * len(titles)))
    for ax, title, y_label in zip(axes, titles, y_labels):
        ax.set_title(title, fontsize=10, loc="left")
        ax.set_ylabel(y_label)
        ax.grid(True, alpha=0.4)
    axes[-1].set_xlabel("Time from the start of the test [s]")
    return fig, axes


def plot_rest(t, d):
    fig, ax = new_figure(["Acceleration magnitude (unfiltered)", "Acceleration in the 4-6 Hz band (magnitude of the 3 axes)"],
                         ["[g]", "[g]"])
    ax[0].plot(t, d["acc_mag"], linewidth=0.8)
    ax[1].plot(t, d["acc_bp"], linewidth=0.8)
    rms = np.sqrt(np.mean(d["acc_bp"][t >= SKIP_S] ** 2))       # Same value as the firmware
    ax[1].axhline(rms, color="C1", label=f"RMS = {rms:.4f} g")
    ax[1].axhline(TREMOR_TH_G, color="C3", linestyle="--", label=f"Alert threshold = {TREMOR_TH_G:.3f} g")
    ax[1].legend(fontsize=8, loc="upper right")
    return fig


def plot_pinch(t, d):
    fig, ax = new_figure(["Voltage divider output (unfiltered)", "Force index, low-pass 15 Hz", "Force oscillation, band-pass 4-8 Hz"],
                         ["[V]", "[uS]", "[uS]"])
    ax[0].plot(t, d["fsr_v"], linewidth=0.8)
    ax[1].plot(t, d["fsr_lp"], linewidth=0.8)
    ax[2].plot(t, d["fsr_bp"], linewidth=0.8)
    ref = np.mean(d["fsr_lp"][(t >= RELEASE_S - 0.5) & (t < RELEASE_S)])    # Force before the release cue
    ax[1].axhline(0.9 * ref, color="C1", linestyle=":", label="90% and 10% of the held force")
    ax[1].axhline(0.1 * ref, color="C1", linestyle=":")
    ax[1].legend(fontsize=8, loc="upper left")
    for a in ax:
        a.axvline(SQUEEZE_S, color="C2", linestyle="--", linewidth=0.8)
        a.axvline(RELEASE_S, color="C3", linestyle="--", linewidth=0.8)
        a.axvspan(HOLD_S, RELEASE_S, color="gray", alpha=0.12)              # Analyzed holding phase
    ax[0].set_ylim(top=1.25 * max(d["fsr_v"].max(), 0.1))       # Room for the labels
    ax[0].text(SQUEEZE_S, ax[0].get_ylim()[1], " SQUEEZE", color="C2", fontsize=8, va="top")
    ax[0].text(RELEASE_S, ax[0].get_ylim()[1], " RELEASE", color="C3", fontsize=8, va="top")
    return fig


def find_peaks(x, th_frac):
    """Same algorithm as find_peaks() of the firmware: highest local maximum of each pulse."""
    th = th_frac * (x.max() - x.min()) + x.min()
    peaks = []
    new_pulse = True
    for i in range(1, len(x) - 1):
        if x[i] <= th:
            new_pulse = True
        elif x[i] > x[i - 1] and x[i] > x[i + 1]:
            if new_pulse:
                peaks.append(i)
                new_pulse = False
            elif x[i] > x[peaks[-1]]:
                peaks[-1] = i
    return np.array(peaks, dtype=int), th


def plot_tapping(t, d):
    fig, ax = new_figure(["Force index, low-pass 15 Hz", "Angular velocity, band-pass 0.5-10 Hz (magnitude of the 3 axes)"],
                         ["[uS]", "[deg/s]"])
    ax[0].plot(t, d["fsr_lp"], linewidth=0.8)
    ax[1].plot(t, d["gyro_mag"], linewidth=0.8)
    window = (t >= SKIP_S) & (t < TAP_STOP_S)
    peaks, th = find_peaks(d["fsr_lp"][window], TAP_PEAK_TH)
    ax[0].plot(t[window][peaks], d["fsr_lp"][window][peaks], "v", color="C3", markersize=5, label="Detected peaks")
    ax[0].axhline(th, color="C1", linestyle="--", linewidth=0.8, label="Peak threshold (20% of the range)")
    ax[0].legend(fontsize=8, loc="upper right")
    return fig


if len(sys.argv) != 2:
    sys.exit("Usage: python plot_log.py FILE")

NAMES = ["idx", "t_ms", "test", "hand", "fsr_v", "fsr_lp", "fsr_bp", "acc_mag", "acc_bp", "gyro_mag", "flags"]
PLOTS = {1: ("rest", plot_rest), 2: ("pinch", plot_pinch), 3: ("tapping", plot_tapping)}

recordings = read_log(sys.argv[1])
if not recordings:
    sys.exit("No complete test found in the file")

for (test, hand), data in sorted(recordings.items()):
    signals = dict(zip(NAMES, data.T))                          # One array for each CSV column
    t = (signals["idx"] - signals["idx"][0]) / FS               # The first row is sent about 20 ms after the start
    name, plot = PLOTS[test]
    fig = plot(t, signals)
    fig.tight_layout()
    file_name = f"fig_{name}_{HANDS[hand]}.png"
    fig.savefig(file_name, dpi=200)
    print("Saved", file_name)
