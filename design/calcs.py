#!/usr/bin/env python3
"""Engineering calculations for the Karman two-stage design.

All trajectory data comes from the real OpenRocket 24.12 engine
(data/or_profile.csv, exported via tools/DumpProfile.java).

Covers:
  1. max-Q (dynamic pressure) profile and structural axial-buckling margins
  2. Aerothermal heating: Sutton-Graves stagnation + radiative equilibrium T
  3. Ideal delta-v budget from OR mass history (Tsiolkovsky)
  4. Fin flutter (NACA TN 4197 / Martin 1958, corrected form)
  5. Recovery: terminal velocities, descent timeline, drogue-deploy q check

References:
  - Sutton & Graves, NASA TR R-356 (stagnation heating)
  - Martin, NACA TN 4197 (1958)  (fin flutter boundary)
  - NASA SP-8007 (cylinder shell buckling), ko=0.605 conservative short-cyl
"""
import csv
import math

G0 = 9.80665
R_AIR = 287.05
GAMMA = 1.4
SB_CONST = 5.670374419e-8

# ------------------------------------------------------------------ ISA
def isa(alt):
    """T [K], p [Pa], rho [kg/m^3] for ISA (+11 km geopotential)."""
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


def sos(T):
    return math.sqrt(GAMMA * R_AIR * T)


# --------------------------------------------------- load OR trajectory
def load_profile(path="data/or_profile.csv"):
    branches = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            b = branches.setdefault(row["branch"], [])
            b.append({k: float(v) for k, v in row.items() if k != "branch"})
    return branches


# ------------------------------------------------------- design constants
CFRP_E = 60e9          # Pa, quasi-isotropic laminate young's modulus
CFRP_G = 23e9          # Pa, shear modulus  G = E / (2(1+nu)), nu=0.30
CFRP_SIG_BUCKLE_K = 0.605   # NASA SP-8007 short-cylinder coefficient
EPS_IR = 0.80          # emissivity of carbon surface
NOSE_R_TIP = 0.05      # m, nose-tip radius of curvature (options checked below)

# Fin geometry (exposed): root, tip, span, thickness  [m]
FINS = {
    "Booster": dict(root=0.60, tip=0.24, span=0.38, t=0.008, n=4, material="CFRP"),
    "Sustainer": dict(root=0.55, tip=0.22, span=0.32, t=0.008, n=3, material="CFRP"),
}

# Tubes: (name, outer R [m], wall [m])
TUBES = [
    ("Sustainer body (0.152 m)", 0.076, 0.002),
    ("Booster body (0.203 m)", 0.1015, 0.0035),
    ("Interstage", 0.1015, 0.0035),
]


# ================================================================ 1. max-Q
def max_q(branch):
    best = (0.0, 0, 0, 0.0)
    for s in branch:
        _, p, rho = isa(s["alt"])
        q = 0.5 * rho * s["v"] ** 2
        if q > best[0]:
            best = (q, s["alt"], s["v"], s["mach"])
    q, alt, v, mach = best
    # axial load = thrust + drag acting on structure (conservative sum)
    _, p, rho = isa(alt)
    Cd = 0.45
    A = math.pi * 0.1015 ** 2
    drag = q * Cd * A
    return q, alt, v, mach, drag


def buckling_margins(q_max, drag_max, thrust_max):
    out = []
    for name, R, t in TUBES:
        A = 2 * math.pi * R * t
        sig_cr = CFRP_SIG_BUCKLE_K * CFRP_E * t / R
        P_cr = sig_cr * A
        # worst case: full thrust carried by this tube + drag component
        load = thrust_max + drag_max * 0.3
        out.append((name, sig_cr / 1e6, P_cr / 1e3, load / 1e3, P_cr / load))
    return out


# ============================================================ 2. heating
def sutton_graves(rho, v, r_n):
    """Stagnation-point convective heating [W/m^2], NASA TR R-356."""
    return 1.7415e-4 * math.sqrt(rho / r_n) * v ** 3


def heating_report(sustainer):
    peak = (0.0, 0, 0, 0.0, 0.0)
    for s in sustainer:
        if s["alt"] < 5000:      # heating negligible in dense low air? no: keep all
            pass
        _, p, rho = isa(s["alt"])
        q = sutton_graves(rho, s["v"], NOSE_R_TIP)
        if q > peak[0]:
            T_rad = (q / (EPS_IR * SB_CONST)) ** 0.25
            peak = (q, s["alt"], s["v"], s["mach"], T_rad)
    return peak


# ================================================================ 3. dv
def dv_budget(branches):
    """Tsiolkovsky ideal dv from OR mass history + our thrust curves."""
    sust = branches["Sustainer"]
    # liftoff mass = first mass; mass at booster burnout t=16 s
    m0 = sust[0]["mass"]

    def mass_at(t_query, br):
        best = min(br, key=lambda s: abs(s["t"] - t_query))
        return best["mass"]

    m1 = mass_at(16.0, sust)            # booster burnout (full stack)
    m_ign2 = mass_at(34.0, sust)        # sustainer ignition
    m2 = mass_at(44.5, sust)            # sustainer burnout
    isp1, isp2 = 235.0, 240.0
    dv1 = isp1 * G0 * math.log(m0 / m1)
    dv2 = isp2 * G0 * math.log(m_ign2 / m2)
    # actual velocity at sustainer burnout from OR (vector sum)
    v_actual = max(s["v"] for s in sust if s["t"] <= 50)
    return m0, m1, dv1, m_ign2, m2, dv2, v_actual


# ============================================================= 4. flutter
def fin_flutter(fin, alt):
    """NACA TN 4197 (Martin 1958), corrected form:
       Vf = a * sqrt( 2 G (t/c)^3 (AR+2) / (1.337 AR^3 (lam+1) P) )
    """
    T, p, rho = isa(alt)
    a = sos(T)
    c = fin["root"]
    tc = fin["t"] / c
    S = (fin["root"] + fin["tip"]) / 2 * fin["span"]
    AR = fin["span"] ** 2 / S
    lam = fin["tip"] / fin["root"]
    num = 2 * CFRP_G * tc ** 3 * (AR + 2)
    den = 1.337 * AR ** 3 * (lam + 1) * p
    return a * math.sqrt(num / den)


# ============================================================ 5. recovery
def terminal_v(mass, dia, alt=0.0, cd=0.8):
    _, p, rho = isa(alt)
    A = math.pi * dia ** 2 / 4
    return math.sqrt(2 * mass * G0 / (rho * cd * A))


def descent_report(sustainer):
    apogee = max(s["alt"] for s in sustainer)
    t_ap = [s for s in sustainer if s["alt"] == apogee][0]["t"]
    t_land = sustainer[-1]["t"]
    # max descent speed between apogee and 30 km (ballistic phase)
    vmax_desc = 0.0
    for s in sustainer:
        if s["t"] > t_ap and s["alt"] > 30000:
            vmax_desc = max(vmax_desc, s["v"])
    # drogue deploy dynamic pressure at apogee (Coriolis horizontal v!)
    s_ap = [s for s in sustainer if abs(s["t"] - t_ap) < 1][0]
    _, p, rho = isa(apogee)
    q_deploy = 0.5 * rho * s_ap["v"] ** 2
    return apogee, t_land - t_ap, vmax_desc, q_deploy, s_ap["v"]


# ================================================================== main
def main():
    br = load_profile()
    sust = br["Sustainer"]
    boost = br["Booster"]
    lines = []
    P = lines.append

    P("=" * 74)
    P("ENGINEERING REPORT - Karman Two-Stage Sounding Rocket")
    P("(all trajectory data: OpenRocket 24.12 engine, data/or_profile.csv)")
    P("=" * 74)

    # ---- 1 max-Q + structure
    q_b, alt_b, v_b, m_b, drag_b = max_q(boost)
    q_s, alt_s, v_s, m_s, drag_s = max_q([s for s in sust if s["t"] < 60])
    qmax = max((q_b, "Booster", alt_b, v_b, m_b), (q_s, "Sustainer", alt_s, v_s, m_s))
    q, stage, qa, va, ma = qmax
    P("")
    P("1) DYNAMIC PRESSURE (max-Q)")
    P(f"   Booster  : q={q_b/1000:7.1f} kPa @ {alt_b:6.0f} m, v={v_b:6.0f} m/s (M{m_b:.2f})")
    P(f"   Sustainer: q={q_s/1000:7.1f} kPa @ {alt_s:6.0f} m, v={v_s:6.0f} m/s (M{m_s:.2f})")
    P(f"   MAX-Q    : {stage} {q/1000:.1f} kPa  (compare: LEO launchers ~30-35 kPa)")
    thrust_max = 7.93e3
    P("")
    P("   Structural axial buckling (NASA SP-8007, ko=0.605, E=60 GPa):")
    for name, sig, Pcr, load, sf in buckling_margins(q, max(drag_b, drag_s), thrust_max):
        P(f"   {name:26s} sig_cr={sig:6.0f} MPa  Pcr={Pcr:6.0f} kN  "
          f"load~{load:5.1f} kN  SF={sf:5.1f} {'OK' if sf>2 else 'CHECK'}")

    # ---- 2 heating
    q_peak, halt, hv, hm, T_rad = heating_report(sust)
    P("")
    P("2) AEROTHERMAL HEATING (Sutton-Graves, NASA TR R-356)")
    P(f"   Peak stagnation: {q_peak/1e4:.1f} W/cm^2 @ {halt/1000:.1f} km, "
      f"v={hv:.0f} m/s (M{hm:.2f})")
    P(f"   Radiative-equilibrium wall temp (eps=0.8): {T_rad:.0f} K = {T_rad-273:.0f} C")
    for rn in (0.025, 0.05, 0.10):
        q_r = sutton_graves(isa(halt)[2], hv, rn)
        T_r = (q_r / (EPS_IR * SB_CONST)) ** 0.25
        P(f"   nose tip r={rn*100:.1f} cm -> {q_r/1e4:5.1f} W/cm^2, T_wall~{T_r-273:4.0f} C")
    P("   >> Carbon/epoxy matrix fails ~300 C: nose tip MUST be graphite/")
    P("      carbon-carbon or ablative (G10 phenolic + graphite tip).")
    P("   >> Descent check: max ballistic descent v (30-104 km) below.")

    # ---- 3 dv
    m0, m1, dv1, mi2, m2, dv2, v_act = dv_budget(br)
    P("")
    P("3) DELTA-V BUDGET (Tsiolkovsky, OR mass history)")
    P(f"   Stage 1: m0={m0:6.1f} -> m1={m1:6.1f} kg, Isp=235 s  -> dv={dv1:6.0f} m/s")
    P(f"   Stage 2: m0={mi2:6.1f} -> m2={m2:6.1f} kg, Isp=240 s  -> dv={dv2:6.0f} m/s")
    P(f"   Total ideal dv = {dv1+dv2:.0f} m/s")
    P(f"   OR actual velocity @ sustainer burnout = {v_act:.0f} m/s")
    P(f"   gravity+drag+steering losses ~ {dv1+dv2-v_act:.0f} m/s "
      f"({100*(dv1+dv2-v_act)/(dv1+dv2):.0f}%)")

    # ---- 4 flutter
    P("")
    P("4) FIN FLUTTER (NACA TN 4197 / Martin 1958, G_cf=23 GPa)")
    vfr = fin_flutter(FINS["Booster"], alt_b)
    vfs = fin_flutter(FINS["Sustainer"], alt_s)
    vmax_b = max(s["v"] for s in boost)
    vmax_s = max(s["v"] for s in sust)
    P(f"   Booster fins  (t={FINS['Booster']['t']*1000:.0f} mm): "
      f"Vf={vfr:5.0f} m/s vs Vmax={vmax_b:5.0f} m/s  "
      f"ratio={vfr/vmax_b:4.2f} {'OK' if vfr>vmax_b*1.1 else 'MARGINAL'}")
    P(f"   Sustainer fins(t={FINS['Sustainer']['t']*1000:.0f} mm): "
      f"Vf={vfs:5.0f} m/s vs Vmax={vmax_s:5.0f} m/s  "
      f"ratio={vfs/vmax_s:4.2f} {'OK' if vfs>vmax_s*1.1 else 'MARGINAL'}")
    P("   (ratio>1.10 target; G sensitivity: Vf ~ sqrt(G), verify layup G by test)")

    # ---- 5 recovery
    apo, tdesc, vdmax, q_dep, v_dep = descent_report(sust)
    m_sust_dry = m2  # sustainer burnout mass (OR)
    P("")
    P("5) RECOVERY")
    P(f"   Apogee {apo/1000:.1f} km; descent time {tdesc/60:.1f} min; "
      f"max ballistic descent v = {vdmax:.0f} m/s (30 km, thin air)")
    P(f"   Drogue deploys at apogee: v={v_dep:.0f} m/s but rho={isa(apo)[2]:.1e} kg/m^3")
    P(f"      -> dynamic pressure q = {q_dep:.4f} Pa  (BENIGN - Coriolis drift, not descent)")
    P(f"   Terminal velocities (sea level, Cd=0.8):")
    P(f"      drogue 0.8 m, {m_sust_dry:.1f} kg: {terminal_v(m_sust_dry, 0.8):5.1f} m/s")
    P(f"      main   3.2 m, {m_sust_dry:.1f} kg: {terminal_v(m_sust_dry, 3.2):5.1f} m/s  "
      f"(OR ground hit: 7.3 m/s)")
    b_mass = boost[-1]["mass"]
    P(f"      booster drogue 1.0 m, {b_mass:.1f} kg: {terminal_v(b_mass, 1.0):5.1f} m/s")

    report = "\n".join(lines)
    print(report)
    with open("data/engineering_report.txt", "w") as f:
        f.write(report + "\n")
    print("\n[saved] data/engineering_report.txt")


if __name__ == "__main__":
    main()
