#!/usr/bin/env python3
"""Solid-motor grain design calculations (BATES, APCP).

Chamber pressure from Kn = Ab/At with de St. Robert:  r = a Pc^n
  a = 5.8 mm/s @ 6.9 MPa ref? -> use standard: a=6.6 mm/s at Pc=6.9 MPa, n=0.35
  (typical fast-burn APCP; documentation values vary - design study)
C*: ~1500 m/s (typical APCP), rho_p = 1750 kg/m^3, volumetric fill <= 0.92
"""
import math

G0 = 9.80665


def bates_ab(n, dc, do, lg, r):
    """Burning area of n BATES grains, core radius r (inhibited OD,
    both annular ends + core surface burn). r from dc/2 up."""
    core = n * 2 * math.pi * r * lg
    ends = n * 2 * math.pi * ((do / 2) ** 2 - r ** 2)
    return core + max(ends, 0.0)


def grain_report(name, prop_kg, burn_s, chamber_id, motor_len, isp,
                 cstar=1500.0, pc_target=5.5e6, n_grains=3):
    L = []
    P = L.append
    rho_p, fill = 1750.0, 0.91
    grain_od = chamber_id - 0.004            # 2 mm clearance
    grain_len_total = motor_len - 0.20       # nozzle + bulkhead allowance
    # required core volume to hit propellant mass at ~fill
    vol_prop = prop_kg / rho_p
    vol_avail = math.pi / 4 * grain_od ** 2 * grain_len_total
    # choose core dia so that (vol_avail - core_vol) = vol_prop
    core_area = (vol_avail - vol_prop) / grain_len_total
    dc = math.sqrt(4 * core_area / math.pi)
    lg = grain_len_total / n_grains
    web = (grain_od - dc) / 2
    P(f"--- {name}: {prop_kg} kg APCP, {burn_s:.2f} s, Isp={isp:.0f} s")
    P(f"    chamber ID {chamber_id*1000:.0f} mm, grain OD {grain_od*1000:.0f} mm, "
      f"{n_grains} x BATES Lg={lg*1000:.0f} mm (total {grain_len_total*1000:.0f} mm)")
    P(f"    core dia {dc*1000:.0f} mm, web {web*1000:.1f} mm, "
      f"fill {vol_prop/vol_avail*100:.0f} % of available volume")
    mdot = prop_kg / burn_s
    # self-consistent loop: pick throat -> Kn -> equilibrium Pc = rho*C* * Kn * r(Pc)
    # with burn-rate requirement r_req = web / burn_time anchoring the propellant
    r_req = web / burn_s
    # mdot is set by grain geometry + burn rate: mdot = rho * r * Ab(t)
    ab_i = bates_ab(n_grains, dc, grain_od, lg, dc / 2)
    ab_m = bates_ab(n_grains, dc, grain_od, lg, (dc / 2 + grain_od / 2) / 2)
    ab_f = bates_ab(n_grains, dc, grain_od, lg, grain_od / 2)
    mdot = rho_p * r_req * ab_m
    At = mdot * cstar / pc_target
    dt = math.sqrt(4 * At / math.pi)
    kn_i, kn_m, kn_f = ab_i / At, ab_m / At, ab_f / At
    P(f"    required avg burn rate r = web/burn = {r_req*1000:.2f} mm/s (slow-burn APCP)")
    P(f"    mdot(mid) = rho*r*Ab = {mdot:.2f} kg/s -> At {At*1e4:.2f} cm^2 "
      f"(throat dia {dt*1000:.1f} mm) @ Pc={pc_target/1e6:.1f} MPa")
    P(f"    Kn: initial {kn_i:.0f}, mid {kn_m:.0f}, end {kn_f:.0f}  "
      f"(typical APCP: 300-800; tail-heavy -> consider tapered/finocyl core)")
    P(f"    thrust progression (Kn_i->Kn_f): {kn_i/kn_m:.2f}x -> {kn_f/kn_m:.2f}x of mid")
    # nozzle expansion for average operating altitude
    for pa, tag in ((4.6e4, "launch ~6.4 km"), (1.2e4, "~15 km")):
        pe = pa
        # epsilon from pe/pc (approx via area-ratio for gamma=1.2)
        g = 1.2
        pr = pe / pc_target
        eps = (1 / pr) ** (1 / g) / math.sqrt(
            ((g + 1) / 2) ** (1 / (g - 1)) * (g + 1) / (g - 1) * (1 - pr ** ((g - 1) / g)))
        de = dt * math.sqrt(eps)
        P(f"    nozzle {tag}: eps ~ {eps:.1f}, exit dia {de*1000:.0f} mm")
    # delivered impulse sanity
    itot = prop_kg * isp * G0
    P(f"    total impulse {itot/1e3:.1f} kN-s -> class "
      f"{impulse_class(itot)}; avg thrust {itot/burn_s/1000:.2f} kN")
    return "\n".join(L) + "\n"


def impulse_class(itot):
    # impulse classes in kN-s (NAR/TRA letter classes)
    bounds = [(0.00125, "1/2A"), (0.0025, "A"), (0.005, "B"), (0.01, "C"),
              (0.02, "D"), (0.04, "E"), (0.08, "F"), (0.16, "G"), (0.32, "H"),
              (0.64, "I"), (1.28, "J"), (2.56, "K"), (5.12, "L"), (10.24, "M"),
              (20.48, "N"), (40.96, "O"), (81.92, "P"), (163.84, "Q")]
    kn = itot / 1000
    for hi, c in bounds:
        if kn <= hi:
            return c
    return "S+ (beyond Q: 327.7+ kN-s, research-class)"


def main():
    out = []
    out.append("MOTOR GRAIN DESIGN (BATES APCP, rho=1750 kg/m3, C*=1500 m/s)\n")
    out.append(grain_report("Booster Q7900-P", 55.0, 16.0, 0.178, 1.65, 235.0,
                            pc_target=5.5e6, n_grains=3))
    out.append(grain_report("Sustainer P6300-P", 25.0, 9.375, 0.132, 1.60, 240.0,
                            pc_target=5.5e6, n_grains=3))
    out.append("NOTE: Kn tail-heaviness is typical of long high-load BATES grains;\n"
               "mitigations: tapered/finocyl core, or accept tail Kn with fast propellant.\n"
               "Chamber pressure 5.5 MPa is conservative for amateur composite hardware\n"
               "(commercial 98-150 mm hardware: 5-7 MPa). Wall stress check:\n")
    # chamber wall hoop stress, CFRP 3.5 mm wall, R=0.089
    for name, R, t, pc in (("booster", 0.089, 0.0035, 5.5e6),
                           ("sustainer", 0.066, 0.003, 5.5e6)):
        sig = pc * R / t
        out.append(f"  {name} chamber: hoop stress sigma={sig/1e6:.0f} MPa "
                   f"(CFRP allowable ~600 MPa -> SF {600/(sig/1e6):.1f})")
    rep = "\n".join(out)
    print(rep)
    with open("data/grain_report.txt", "w") as f:
        f.write(rep)


if __name__ == "__main__":
    main()
