"""
ESP32 Photodiode ADC - Offline Marker Extraction
Loads .bin recording, applies adaptive threshold + Schmitt trigger
with debounce filtering, outputs time marks CSV.

Usage:
  python analyze_marks.py recordings/adc_20260320_003316.bin
  python analyze_marks.py recordings/adc_20260320_003316.bin -t 2027 --hysteresis 8
  python analyze_marks.py recordings/adc_20260320_003316.bin --plot
  python analyze_marks.py recordings/adc_20260320_003316.bin --plot-range 90 95
"""
import sys
import os
import argparse

import numpy as np


SAMPLE_RATE_HZ = 10000
SAMPLE_PERIOD_S = 1.0 / SAMPLE_RATE_HZ


def load_bin(path):
    """Load uint16 LE binary file -> numpy array."""
    raw = np.fromfile(path, dtype=np.uint16)
    print(f"Loaded {len(raw):,} samples from {path}")
    return raw


def load_meta(bin_path):
    """Load .meta sidecar file. Returns dict or None."""
    meta_path = bin_path.replace(".bin", ".meta")
    if not os.path.exists(meta_path):
        return None
    meta = {}
    with open(meta_path) as f:
        for line in f:
            if "=" in line:
                k, v = line.strip().split("=", 1)
                meta[k] = v
    return meta


def auto_threshold(data):
    """
    Adaptive threshold via histogram peak detection.
    Finds two dominant clusters (dark/bright) and returns midpoint.
    """
    # Use histogram to find peaks
    vmin, vmax = int(data.min()), int(data.max())
    if vmax - vmin < 5:
        print("WARNING: ADC range too narrow, no clear dark/bright separation")
        return (vmin + vmax) / 2.0

    bins = min(vmax - vmin + 1, 200)
    hist, edges = np.histogram(data, bins=bins)
    centers = (edges[:-1] + edges[1:]) / 2

    # Smooth histogram to avoid noise peaks
    kernel = np.ones(max(3, bins // 20)) / max(3, bins // 20)
    smooth = np.convolve(hist, kernel, mode="same")

    # Find two highest peaks
    from scipy.signal import find_peaks
    peaks, props = find_peaks(smooth, distance=bins // 4, prominence=len(data) * 0.01)

    if len(peaks) >= 2:
        # Sort by height, take top 2
        top2 = peaks[np.argsort(smooth[peaks])[-2:]]
        top2.sort()
        dark_val = centers[top2[0]]
        bright_val = centers[top2[1]]
        thresh = (dark_val + bright_val) / 2.0
        print(f"Auto threshold: {thresh:.1f}  (dark={dark_val:.0f}, bright={bright_val:.0f})")
    else:
        # Fallback: percentile method
        lo = np.percentile(data, 25)
        hi = np.percentile(data, 75)
        thresh = (lo + hi) / 2.0
        print(f"Auto threshold (percentile fallback): {thresh:.1f}  (p25={lo:.0f}, p75={hi:.0f})")

    return thresh


def find_transitions(data, threshold, hysteresis=5, min_hold=50):
    """
    Schmitt trigger + debounce filter.

    Args:
        data: 1D numpy array of ADC values
        threshold: center threshold
        hysteresis: half-width of dead zone
        min_hold: minimum samples in new state to confirm transition
                  (50 samples = 5ms at 10kHz, filters noise spikes)

    Returns:
        List of (sample_index, type) where type is 'rising' or 'falling'
    """
    hi_thresh = threshold + hysteresis
    lo_thresh = threshold - hysteresis
    is_bright = data[0] >= threshold if len(data) > 0 else False
    transitions = []

    i = 0
    n = len(data)
    while i < n:
        val = int(data[i])
        if not is_bright and val >= hi_thresh:
            # Candidate rising edge - verify it holds
            hold_end = min(i + min_hold, n)
            hold_ok = True
            for j in range(i + 1, hold_end):
                if int(data[j]) <= lo_thresh:
                    hold_ok = False
                    break
            if hold_ok and (hold_end - i) >= min_hold:
                is_bright = True
                transitions.append((i, "rising"))
                i = hold_end
                continue
            else:
                # False trigger, skip past the spike
                i += 1
                continue
        elif is_bright and val <= lo_thresh:
            # Candidate falling edge - verify it holds
            hold_end = min(i + min_hold, n)
            hold_ok = True
            for j in range(i + 1, hold_end):
                if int(data[j]) >= hi_thresh:
                    hold_ok = False
                    break
            if hold_ok and (hold_end - i) >= min_hold:
                is_bright = False
                transitions.append((i, "falling"))
                i = hold_end
                continue
            else:
                i += 1
                continue
        i += 1

    return transitions


def write_csv(transitions, out_path, meta=None):
    """Write transitions to CSV."""
    cv2_tick_start = None
    cv2_freq = None
    if meta:
        try:
            cv2_tick_start = int(meta.get("cv2_tick_start", 0))
            cv2_freq = float(meta.get("cv2_tick_freq", 0))
        except (ValueError, TypeError):
            cv2_tick_start = None

    with open(out_path, "w") as f:
        if cv2_tick_start and cv2_freq:
            f.write("sample_idx,time_s,cv2_tick,type\n")
        else:
            f.write("sample_idx,time_s,type\n")

        for idx, typ in transitions:
            time_s = idx * SAMPLE_PERIOD_S
            if cv2_tick_start and cv2_freq:
                cv2_tick = cv2_tick_start + int(time_s * cv2_freq)
                f.write(f"{idx},{time_s:.6f},{cv2_tick},{typ}\n")
            else:
                f.write(f"{idx},{time_s:.6f},{typ}\n")

    print(f"Wrote {len(transitions)} marks to {out_path}")


def plot_result(data, transitions, threshold, hysteresis, time_range=None):
    """Plot waveform with detected transitions."""
    import matplotlib.pyplot as plt

    t = np.arange(len(data)) * SAMPLE_PERIOD_S

    if time_range:
        t0, t1 = time_range
        mask = (t >= t0) & (t <= t1)
        t_plot = t[mask]
        d_plot = data[mask]
    else:
        t_plot = t
        d_plot = data

    fig, axes = plt.subplots(2, 1, figsize=(14, 8), gridspec_kw={"height_ratios": [3, 1]})

    # Top: waveform
    ax = axes[0]
    ax.plot(t_plot, d_plot, "b-", linewidth=0.3, alpha=0.7, label="ADC")
    ax.axhline(threshold, color="orange", linestyle="--", linewidth=1.5,
               label=f"Threshold={threshold:.0f}")
    ax.axhline(threshold + hysteresis, color="orange", linestyle=":", alpha=0.4)
    ax.axhline(threshold - hysteresis, color="orange", linestyle=":", alpha=0.4)
    ax.fill_between([t_plot[0], t_plot[-1]],
                     threshold - hysteresis, threshold + hysteresis,
                     alpha=0.08, color="orange", label="Dead zone")

    for idx, typ in transitions:
        ts = idx * SAMPLE_PERIOD_S
        if time_range and (ts < time_range[0] or ts > time_range[1]):
            continue
        color = "green" if typ == "rising" else "red"
        label = typ if idx == transitions[0][0] or (transitions[0][1] != typ and
                idx == next(i for i, t in transitions if t == typ)) else None
        ax.axvline(ts, color=color, alpha=0.6, linewidth=1.2, label=label)

    rising = sum(1 for _, t in transitions if t == "rising")
    falling = sum(1 for _, t in transitions if t == "falling")
    rng = f" [{time_range[0]:.1f}s-{time_range[1]:.1f}s]" if time_range else ""
    ax.set_title(f"ADC waveform{rng} — {rising} rising, {falling} falling")
    ax.set_ylabel("ADC value")
    ax.legend(loc="upper right", fontsize=8)

    # Bottom: state diagram
    ax2 = axes[1]
    state = np.full(len(data), np.nan)
    is_bright = False
    last_idx = 0
    for idx, typ in transitions:
        state[last_idx:idx] = 1 if is_bright else 0
        is_bright = (typ == "rising")
        last_idx = idx
    state[last_idx:] = 1 if is_bright else 0

    if time_range:
        state_plot = state[mask]
    else:
        state_plot = state
    ax2.fill_between(t_plot, 0, state_plot, step="post", alpha=0.4, color="gold")
    ax2.set_ylabel("State")
    ax2.set_xlabel("Time (s)")
    ax2.set_yticks([0, 1])
    ax2.set_yticklabels(["Dark", "Bright"])
    ax2.set_ylim(-0.1, 1.3)

    plt.tight_layout()
    plt.show()


def main():
    parser = argparse.ArgumentParser(
        description="Offline ADC marker extraction with debounce filtering")
    parser.add_argument("binfile", help="Path to .bin recording file")
    parser.add_argument("-t", "--threshold", type=float, default=None,
                        help="Manual threshold (default: auto-detect from histogram)")
    parser.add_argument("--hysteresis", type=float, default=5,
                        help="Schmitt trigger half-width (default: 5)")
    parser.add_argument("--min-hold", type=int, default=50,
                        help="Min samples in new state to confirm (default: 50 = 5ms)")
    parser.add_argument("-o", "--output", default=None,
                        help="Output CSV path (default: <input>_marks.csv)")
    parser.add_argument("--plot", action="store_true",
                        help="Show matplotlib plot")
    parser.add_argument("--plot-range", nargs=2, type=float, metavar=("T0", "T1"),
                        help="Time range for plot in seconds (e.g., --plot-range 8 20)")
    args = parser.parse_args()

    if not os.path.exists(args.binfile):
        print(f"File not found: {args.binfile}")
        sys.exit(1)

    data = load_bin(args.binfile)
    meta = load_meta(args.binfile)

    if meta:
        sr = meta.get("sample_rate_hz")
        if sr:
            global SAMPLE_RATE_HZ, SAMPLE_PERIOD_S
            SAMPLE_RATE_HZ = int(sr)
            SAMPLE_PERIOD_S = 1.0 / SAMPLE_RATE_HZ

    # Stats
    print(f"  Range: {data.min()}-{data.max()}, Mean={data.mean():.0f}, Std={data.std():.1f}")
    print(f"  Duration: {len(data) * SAMPLE_PERIOD_S:.2f}s @ {SAMPLE_RATE_HZ}Hz")

    # Threshold
    if args.threshold is not None:
        threshold = args.threshold
        print(f"Manual threshold: {threshold:.0f}")
    else:
        threshold = auto_threshold(data)

    # Detect
    transitions = find_transitions(
        data, threshold, args.hysteresis, args.min_hold)
    rising = sum(1 for _, t in transitions if t == "rising")
    falling = sum(1 for _, t in transitions if t == "falling")
    print(f"\nFound {len(transitions)} transitions ({rising} rising, {falling} falling)"
          f"  [hysteresis={args.hysteresis}, min_hold={args.min_hold}]")

    if transitions:
        print("\nTransitions:")
        for i, (idx, typ) in enumerate(transitions):
            t = idx * SAMPLE_PERIOD_S
            # Duration in current state (time until next opposite transition)
            if i + 1 < len(transitions):
                dt = (transitions[i + 1][0] - idx) * SAMPLE_PERIOD_S
                dt_str = f"  hold={dt*1000:.1f}ms"
            else:
                dt_str = ""
            print(f"  [{idx:>8d}] {t:>10.4f}s  {typ:<8s}{dt_str}")

        # Intervals
        rising_idx = [i for i, t in transitions if t == "rising"]
        if len(rising_idx) >= 2:
            intervals = np.diff(rising_idx) * SAMPLE_PERIOD_S
            print(f"\nRising-to-rising intervals (cycle time):")
            print(f"  Mean={intervals.mean()*1000:.2f}ms  Std={intervals.std()*1000:.2f}ms")
            print(f"  Min={intervals.min()*1000:.2f}ms  Max={intervals.max()*1000:.2f}ms")

        # Bright durations
        bright_durations = []
        dark_durations = []
        for i in range(len(transitions) - 1):
            dur = (transitions[i + 1][0] - transitions[i][0]) * SAMPLE_PERIOD_S
            if transitions[i][1] == "rising":
                bright_durations.append(dur)
            else:
                dark_durations.append(dur)
        if bright_durations:
            bd = np.array(bright_durations)
            print(f"\nBright durations:")
            print(f"  Mean={bd.mean()*1000:.2f}ms  Std={bd.std()*1000:.2f}ms")
            print(f"  Min={bd.min()*1000:.2f}ms  Max={bd.max()*1000:.2f}ms")
        if dark_durations:
            dd = np.array(dark_durations)
            print(f"\nDark durations:")
            print(f"  Mean={dd.mean()*1000:.2f}ms  Std={dd.std()*1000:.2f}ms")
            print(f"  Min={dd.min()*1000:.2f}ms  Max={dd.max()*1000:.2f}ms")

    # Write CSV
    csv_path = args.output or args.binfile.replace(".bin", "_marks.csv")
    write_csv(transitions, csv_path, meta)

    # Plot
    if args.plot or args.plot_range:
        plot_result(data, transitions, threshold, args.hysteresis, args.plot_range)


if __name__ == "__main__":
    main()
