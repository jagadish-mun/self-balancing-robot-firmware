#!/usr/bin/env python3
"""Plot a sim_main CSV.  Usage: python3 sim/plot.py sim.csv [--save out.png]"""
import argparse
import csv
import os

import matplotlib

STATES = ["BOOT", "CALIB", "IDLE", "ARMED", "BALANCING", "FAULT"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--save", help="write a PNG instead of opening a window")
    args = ap.parse_args()
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with open(args.csv, newline="") as f:
        rows = list(csv.DictReader(f))
    col = {k: [float(r[k]) for r in rows] for k in rows[0]}
    t = col["t_s"]

    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    ax[0].plot(t, col["pitch_true_deg"], label="pitch (true)")
    ax[0].plot(t, col["pitch_est_deg"], label="pitch (estimate)", alpha=0.8)
    ax[0].plot(t, col["pitch_sp_deg"], label="pitch setpoint", ls="--")
    ax[0].set_ylabel("deg")
    ax[1].plot(t, col["vel_true_mps"], label="velocity (true)")
    ax[1].plot(t, col["vel_est_mps"], label="velocity (estimate)", alpha=0.8)
    ax[1].plot(t, col["wheel_pos_m"], label="position (m)")
    ax[1].set_ylabel("m/s, m")
    ax[2].plot(t, col["duty_left"], label="duty L")
    ax[2].plot(t, col["duty_right"], label="duty R", ls="--")
    ax[2].set_ylabel("duty")
    ax[3].step(t, col["state"], where="post", label="state")
    ax[3].set_yticks(range(len(STATES)), STATES)
    ax[3].set_xlabel("t (s)")
    for a in ax:
        a.grid(True, alpha=0.3)
        a.legend(loc="upper right", fontsize=8)
    fig.suptitle(os.path.splitext(os.path.basename(args.csv))[0])
    fig.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=110)
        print("wrote", args.save)
    else:
        plt.show()


if __name__ == "__main__":
    main()
