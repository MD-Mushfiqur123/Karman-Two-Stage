#!/usr/bin/env python3
"""CSXT GoFast 2004 benchmark + Cd calibration for our point-mass sim.

Real flight (publicly reported data):
  - motor: 196 kg APCP, Itot 431.6 kNs, Isp ~224 s, burn ~13.4 s
  - liftoff mass ~350 kg, diameter 0.178 m
  - burnout: 14.9 km @ Mach ~5.0,  t ~13.4 s
  - apogee:  116 km @ t ~101 s

Method: single-stage point-mass sim with ISA atmosphere; sweep a global Cd
multiplier k so that apogee matches 116 km; then check burnout alt/Mach.
"""
import math
import sys

sys.path.insert(0, "design")
from simulate import isa_density, speed_of_sound, cd_mach, G0

GOFAST = dict(
    prop=196.0, itot=431.6e3, isp=224.0, burn=13.4,
    m0=350.0, dia=0.178,
    real_burnout_alt=14900.0, real_burnout_mach=5.0, real_apogee=116000.0,
)


def gofast_sim(k_cd, dt=0.02):
    m0 = GOFAST["m0"]
    mdot = GOFAST["prop"] / GOFAST["burn"]
    tb = GOFAST["burn"]
    # constant thrust from itot/burn (close to real BATES plateau)
    T = GOFAST["itot"] / GOFAST["burn"]
    A = math.pi * GOFAST["dia"] ** 2 / 4
    h, v, m, t = 0.0, 0.0, m0, 0.0
    vmax = 0.0
    burnout_h = burnout_m = 0.0
    t_ap = 0.0
    while t < 400:
        rho = isa_density(h) if h < 130000 else 0.0
        mach = v / speed_of_sound(h) if h < 130000 else 0.0
        if t <= tb:
            D = 0.5 * rho * v * v * k_cd * cd_mach(mach) * A
            a = (T - D) / m - G0 * (6371e3 / (6371e3 + h)) ** 2
            m -= mdot * dt
        else:
            D = 0.5 * rho * v * v * k_cd * cd_mach(mach) * A
            a = -D / m - G0 * (6371e3 / (6371e3 + h)) ** 2
        if t <= tb and (t + dt) > tb:
            burnout_h, burnout_m = h, mach
        vmax = max(vmax, v)
        if v < 0 and t > tb:
            t_ap = t
            break
        v += a * dt
        h += v * dt
        t += dt
    return dict(apogee=h, vmax=vmax, burnout_h=burnout_h, burnout_m=burnout_m, t_ap=t_ap)


def main():
    print(f"CSXT GoFast 2004 real: burnout {GOFAST['real_burnout_alt']/1e3:.1f} km "
          f"@ M{GOFAST['real_burnout_mach']}, apogee {GOFAST['real_apogee']/1e3:.0f} km")
    print(f"{'k_cd':>6} {'apogee km':>10} {'burnout km':>11} {'burnout M':>10}")
    best = None
    for k in (0.5, 0.7, 0.85, 1.0, 1.2, 1.5, 2.0):
        r = gofast_sim(k)
        print(f"{k:6.2f} {r['apogee']/1e3:10.1f} {r['burnout_h']/1e3:11.1f} {r['burnout_m']:10.2f}")
        if best is None or abs(r["apogee"] - GOFAST["real_apogee"]) < best[1]:
            best = (k, abs(r["apogee"] - GOFAST["real_apogee"]), r)
    # refine around best
    k0 = best[0]
    for k in [k0 - 0.05, k0 + 0.05, k0 + 0.1]:
        r = gofast_sim(k)
        if abs(r["apogee"] - GOFAST["real_apogee"]) < best[1]:
            best = (k, abs(r["apogee"] - GOFAST["real_apogee"]), r)
    k, _, r = best
    print(f"\nCALIBRATED: k_cd = {k:.2f}")
    print(f"  sim apogee {r['apogee']/1e3:.1f} km (real 116), "
          f"burnout {r['burnout_h']/1e3:.1f} km @ M{r['burnout_m']:.2f} "
          f"(real 14.9 @ M5.0), max v {r['vmax']:.0f} m/s")
    lines = [
        "GOFAST BENCHMARK (design/gofast.py)",
        f"calibrated Cd multiplier k={k:.2f} reproduces apogee {r['apogee']/1e3:.1f} km vs real 116 km",
        f"sim burnout {r['burnout_h']/1e3:.1f} km @ M{r['burnout_m']:.2f} vs real 14.9 km @ M5.0",
        "",
        "NOTE: our two-stage design was verified directly in OpenRocket 24.12",
        "(which has its own drag model); this calibration validates the quick",
        "python sim only as a sanity tool, not as the reference.",
    ]
    with open("data/gofast_benchmark.txt", "w") as f:
        f.write("\n".join(lines) + "\n")
    print("[saved] data/gofast_benchmark.txt")


if __name__ == "__main__":
    main()
