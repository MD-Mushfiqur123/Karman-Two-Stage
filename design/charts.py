#!/usr/bin/env python3
"""Regenerate docs/*.png from real OpenRocket engine data (data/or_profile.csv)."""
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

G0 = 9.80665
R_AIR = 287.05


def isa(alt):
    if alt < 11000.0:
        T = 288.15 - 0.0065 * alt
        p = 101325.0 * (T / 288.15) ** 5.2559
    elif alt < 20000.0:
        T = 216.65
        p = 22632.0 * math.exp(-G0 * (alt - 11000.0) / (R_AIR * T))
    else:
        T = 216.65 + 0.001 * (alt - 20000.0)
        p = 5474.9 * (216.65 / T) ** (G0 / (R_AIR * 0.001))
    return T, p, p / (R_AIR * T)


def load(path="data/or_profile.csv"):
    br = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            br.setdefault(row["branch"], []).append(
                {k: float(v) for k, v in row.items() if k != "branch"})
    return br


def main():
    br = load()
    os.makedirs("docs", exist_ok=True)

    # ---------------- ascent profile
    fig, ax = plt.subplots(2, 2, figsize=(13, 9))
    for name, c in (("Sustainer", "#d62728"), ("Booster", "#1f77b4")):
        b = br[name]
        t = [s["t"] for s in b]
        ax[0, 0].plot(t, [s["alt"] / 1000 for s in b], c, label=name, lw=1.4)
        ax[0, 1].plot(t, [s["v"] for s in b], c, label=name, lw=1.2)
        ax[1, 0].plot(t, [s["mass"] for s in b], c, label=name, lw=1.2)
        ax[1, 1].plot([s["alt"] / 1000 for s in b if s["t"] < 60],
                      [0.5 * isa(s["alt"])[2] * s["v"] ** 2 / 1000
                       for s in b if s["t"] < 60], c, label=name, lw=1.2)
    ax[0, 0].axhline(100, color="k", ls="--", lw=0.8)
    ax[0, 0].text(160, 102, "Karman line (100 km)", fontsize=8)
    apo = max(s["alt"] for s in br["Sustainer"]) / 1000
    ax[0, 0].annotate(f"apogee {apo:.1f} km", xy=(176, apo), fontsize=9,
                      xytext=(300, 88), arrowprops=dict(arrowstyle="->", lw=0.8))
    ax[0, 0].set_xlabel("time [s]"); ax[0, 0].set_ylabel("altitude [km]")
    ax[0, 0].set_title("Altitude (OpenRocket 24.12)"); ax[0, 0].legend(); ax[0, 0].grid(alpha=0.3)
    ax[0, 1].set_xlabel("time [s]"); ax[0, 1].set_ylabel("speed [m/s]")
    ax[0, 1].set_title("Total speed (incl. Coriolis drift)"); ax[0, 1].legend(); ax[0, 1].grid(alpha=0.3)
    ax[1, 0].set_xlabel("time [s]"); ax[1, 0].set_ylabel("mass [kg]")
    ax[1, 0].set_title("Mass (staging @ t=34 s)"); ax[1, 0].legend(); ax[1, 0].grid(alpha=0.3)
    ax[1, 1].set_xlabel("altitude [km]"); ax[1, 1].set_ylabel("dynamic pressure [kPa]")
    ax[1, 1].set_title("max-Q (sustainer ~177 kPa @ 16.5 km)"); ax[1, 1].legend(); ax[1, 1].grid(alpha=0.3)
    fig.suptitle("Karman Two-Stage - flight profile from OpenRocket engine", fontsize=13)
    fig.tight_layout()
    fig.savefig("docs/ascent_profile.png", dpi=130)
    plt.close(fig)

    # ---------------- thrust curves (from .rse files)
    fig, ax = plt.subplots(figsize=(10, 5.5))
    for f, c, lbl in (("motor/Q7900-P.rse", "#d62728", "Booster Q7900-P (55 kg APCP)"),
                      ("motor/P6300-P.rse", "#1f77b4", "Sustainer P6300-P (25 kg APCP)")):
        t, F = [], []
        for line in open(f):
            if "<eng-data" in line:
                d = dict(p.split("=")[0:2] for p in
                         line.replace("<eng-data", "").replace("/>", "").split())
                t.append(float(d[' t'.strip()].strip('"')))
                F.append(float(d[' f'.strip()].strip('"')) / 1000.0)
        ax.plot(t, F, c, label=lbl, lw=1.6)
        ax.fill_between(t, F, alpha=0.15, color=c)
    ax.set_xlabel("time [s]"); ax.set_ylabel("thrust [kN]")
    ax.set_title("Custom motor thrust curves (embedded in .ork as RSE)")
    ax.legend(); ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("docs/thrust_curves.png", dpi=130)
    print("[ok] docs/ascent_profile.png, docs/thrust_curves.png")


if __name__ == "__main__":
    main()
