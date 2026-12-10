#!/usr/bin/env python3
"""Two-stage Kármán-line sounding rocket - flight simulation & design sizing.

Point-mass vertical ascent model with ISA atmosphere, Mach-dependent drag,
two-stage burn/coast sequence. Used to size propellant loads, thrust levels
and staging coast time before generating the OpenRocket .ork file.
"""
import math

G0 = 9.80665
R_EARTH = 6_371_000.0

# ---------------------------------------------------------------- ISA atmosphere
def isa_density(h):
    """Air density [kg/m^3] at geometric altitude h [m] (ISA + exponential above 86 km)."""
    # geopotential altitude
    hg = h * R_EARTH / (R_EARTH + h)
    layers = [  # (h_base, T_base[K], p_base[Pa], lapse[K/m], H?)
        (0.0,      288.15, 101325.0,   -0.0065),
        (11000.0,  216.65, 22632.06,    0.0),
        (20000.0,  216.65, 5474.889,    0.0010),
        (32000.0,  228.65, 868.0187,    0.0028),
        (47000.0,  270.65, 110.9063,    0.0),
        (51000.0,  270.65, 66.93887,   -0.0028),
        (71000.0,  214.65, 3.956420,    0.0020),
        (84852.0,  186.87, 0.373384,    0.0),
    ]
    if hg >= 86000.0:
        rho86 = 6.958e-6
        H = 7200.0
        return rho86 * math.exp(-(h - 86000.0) / H)
    # find layer
    for i in range(len(layers) - 1, -1, -1):
        if hg >= layers[i][0]:
            hb, Tb, pb, L = layers[i]
            break
    if L == 0.0:
        T = Tb
        p = pb * math.exp(-G0 * (hg - hb) / (287.053 * Tb))
    else:
        T = Tb + L * (hg - hb)
        p = pb * (T / Tb) ** (-G0 / (287.053 * L))
    return p / (287.053 * T)


def speed_of_sound(h):
    hg = h * R_EARTH / (R_EARTH + h)
    if hg >= 86000.0:
        T = 186.87
    else:
        layers = [
            (0.0, 288.15, -0.0065), (11000.0, 216.65, 0.0), (20000.0, 216.65, 0.0010),
            (32000.0, 228.65, 0.0028), (47000.0, 270.65, 0.0), (51000.0, 270.65, -0.0028),
            (71000.0, 214.65, 0.0020), (84852.0, 186.87, 0.0),
        ]
        for i in range(len(layers) - 1, -1, -1):
            if hg >= layers[i][0]:
                hb, Tb, L = layers[i]
                break
        T = Tb + L * (hg - hb)
    return math.sqrt(1.4 * 287.053 * T)


# ---------------------------------------------------------------- drag model
def cd_mach(m):
    """Axial Cd of a slender carbon rocket (reference = max body cross-section)."""
    pts = [
        (0.0, 0.42), (0.6, 0.43), (0.85, 0.48), (1.0, 0.58),
        (1.15, 0.62), (1.5, 0.55), (2.0, 0.46), (3.0, 0.36),
        (5.0, 0.27), (8.0, 0.22),
    ]
    if m >= pts[-1][0]:
        return pts[-1][1]
    for (m0, c0), (m1, c1) in zip(pts, pts[1:]):
        if m0 <= m <= m1:
            f = (m - m0) / (m1 - m0) if m1 > m0 else 0.0
            return c0 + f * (c1 - c0)
    return 0.42


# ---------------------------------------------------------------- vehicle
class Design:
    # geometry
    d_booster = 0.203          # booster airframe OD [m]
    d_sust = 0.152             # sustainer airframe OD [m]
    # masses
    dry_sust = 20.0            # sustainer burnout (avionics+recovery+structure) [kg]
    prop_sust = 25.0           # sustainer propellant [kg]
    dry_boost = 25.0           # booster burnout (structure+casing+recovery) [kg]
    prop_boost = 80.0          # booster propellant [kg]
    # propulsion
    isp_boost = 235.0
    isp_sust = 240.0
    t_boost = 16.0             # booster burn time [s]
    t_sust = 9.0               # sustainer burn time [s]
    t_coast = 5.0              # coast between booster burnout and sustainer ignition [s]


def simulate(d: Design, dt=0.005):
    c_boost = d.isp_boost * G0
    c_sust = d.isp_sust * G0
    mdot_b = d.prop_boost / d.t_boost
    mdot_s = d.prop_sust / d.t_sust

    m = d.dry_sust + d.prop_sust + d.dry_boost + d.prop_boost
    v, h, t = 0.0, 0.0, 0.0
    qmax, machmax, amax = 0.0, 0.0, 0.0
    phase = "boost1"
    ign2_t = None
    events = []

    def drag(m_ref, dia):
        if v < 0.5 or h > 130000:
            return 0.0
        rho = isa_density(h)
        q = 0.5 * rho * v * v
        return q * cd_mach(v / speed_of_sound(h)) * (math.pi * dia * dia / 4.0)

    vmax_ms = 0.0
    while t < 600:
        rho = isa_density(h) if h < 130000 else 0.0
        q = 0.5 * rho * v * v
        mach = v / speed_of_sound(h) if h < 130000 else 0.0
        qmax = max(qmax, q if phase in ("boost1", "coast", "boost2") else qmax)
        machmax = max(machmax, mach)
        vmax_ms = max(vmax_ms, v)

        if phase == "boost1":
            T = c_boost * mdot_b
            dm = mdot_b
            dia = d.d_booster
            m_eff = m
            if d.prop_boost - mdot_b * t <= 0:
                phase = "coast"
                events.append(("booster burnout", t, h, v))
        elif phase == "coast":
            T, dm, dia, m_eff = 0.0, 0.0, d.d_booster, m
            if ign2_t is None:
                ign2_t = t + d.t_coast
            if t >= ign2_t:
                phase = "boost2"
                m = d.dry_sust + d.prop_sust
                events.append(("sustainer ignition (separation)", t, h, v))
        elif phase == "boost2":
            T = c_sust * mdot_s
            dm = mdot_s
            dia = d.d_sust
            m_eff = m
            if d.prop_sust - mdot_s * (t - ign2_t) <= 0:
                phase = "coast2"
                events.append(("sustainer burnout", t, h, v))
        else:  # coast2
            T, dm, dia, m_eff = 0.0, 0.0, d.d_sust, m
            if v < 0:
                break

        g = G0 * (R_EARTH / (R_EARTH + h)) ** 2
        D = drag(m_eff, dia)
        a = (T - D) / max(m_eff, 1.0) - g
        amax = max(amax, a / G0)
        v += a * dt
        h += v * dt
        m -= dm * dt
        t += dt
        if h < 0 and phase == "coast2":
            break

    apogee = h
    return dict(apogee=apogee, vmax=machmax, vmax_ms=vmax_ms, qmax=qmax / 1000.0,
                gmax=amax, events=events)


def barrowman_margin(d: Design, cn_fins_b, fin_span_s, fin_root_s, fin_span_b, fin_root_b, boost=True):
    """Very rough static-stability margin (calibers) for each stack configuration."""
    # CP position approx via Barrowman for nose + tube (0) + fins
    results = {}
    # Sustainer stack: nose (ogive) + fins
    ln = 0.70
    X_n = ln * 0.466          # ogive CP from tip ~ 0.466*L for 3:1 fineness... keep simple
    cn_n = 2.0
    area_ref_s = math.pi * d.d_sust**2 / 4
    fin_planform_s = 0.5 * (fin_root_s + 0.10) * fin_span_s
    cn_fs = 4.4 * fin_planform_s * (1 + fin_span_s / (d.d_sust/2 + fin_span_s)) / area_ref_s * (d.d_sust/2 + fin_span_s) / d.d_sust
    # distances from nose tip
    x_n_cp = X_n
    tube_len_s = 2.75
    x_fin_mid_s = ln + tube_len_s - 0.30
    cp = (cn_n * x_n_cp + 3 * cn_fs * x_fin_mid_s) / (cn_n + 3 * cn_fs)
    results["sustainer_cp_from_nose"] = cp
    return results


if __name__ == "__main__":
    d = Design()
    r = simulate(d)
    print(f"=== Baseline design ===")
    print(f"Liftoff mass      : {d.dry_sust + d.prop_sust + d.dry_boost + d.prop_boost:.1f} kg")
    print(f"Impulse stage 1   : {d.prop_boost * d.isp_boost * G0 / 1000:.1f} kNs (class S)")
    print(f"Impulse stage 2   : {d.prop_sust * d.isp_sust * G0 / 1000:.1f} kNs (class O)")
    for name, t, h, v in r["events"]:
        print(f"{name:38s} t={t:7.2f}s  h={h/1000:8.2f} km  v={v:8.1f} m/s (M{v/speed_of_sound(h) if h<130000 else 0:.2f})")
    print(f"APOGEE            : {r['apogee']/1000:.1f} km")
    print(f"Max Mach          : {r['vmax']:.2f}")
    print(f"Max dynamic press.: {r['qmax']:.1f} kPa")
    print(f"Max accel         : {r['gmax']:.1f} g")
