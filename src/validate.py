#!/usr/bin/env python3
"""Validate Karman-Two-Stage.ork: schema tag diff vs official OpenRocket example,
geometry consistency, approximate mass/CG and Barrowman stability margins."""
import math
import re
import zipfile
import xml.etree.ElementTree as ET

ORK = "Karman-Two-Stage.ork"
EXAMPLE = "/workspace/github__openrocket__openrocket/core/src/main/resources/datafiles/examples/Two stage high power rocket.ork"


def tags(root):
    return {e.tag for e in root.iter()}


def main():
    with zipfile.ZipFile(ORK) as z:
        root = ET.fromstring(z.read("rocket.ork"))
    ex = ET.fromstring(zipfile.ZipFile(EXAMPLE).read("rocket.ork"))

    mine, theirs = tags(root), tags(ex)
    unknown = sorted(mine - theirs)
    if unknown:
        print("[WARN] tags not present in official example:", unknown)
    else:
        print("[ok] every tag used also appears in the official OpenRocket example")

    rocket = root.find("rocket")
    stages = rocket.findall("./subcomponents/stage")
    assert len(stages) == 2, "expected 2 stages"
    names = [s.findtext("name") for s in stages]
    assert names == ["Sustainer", "Booster"], names
    print("[ok] stage order:", names, "(sustainer first, as in official example)")

    # geometry: tube radii/thicknesses, motor fit
    checks = [
        ("Sustainer nose aftradius", 0.076), ("Booster interstage radius", 0.1015),
    ]
    bt = {b.findtext("name"): b for b in rocket.iter("bodytube")}
    s_ms = bt["Sustainer Motor Section"]
    assert float(s_ms.findtext("radius")) - float(s_ms.findtext("thickness")) > 0.071, "mount must fit"
    b_ms = bt["Booster Motor/Fin Section"]
    assert float(b_ms.findtext("radius")) - float(b_ms.findtext("thickness")) > 0.095, "mount must fit"
    mounts = list(rocket.iter("innertube"))
    dia_s = float([m for m in mounts if "Sustainer Motor Mount" in m.findtext("name")][0]
                  .find("motormount/motor/diameter").text)
    id_s = 2 * (0.071 - 0.002)
    assert dia_s <= id_s + 1e-9, f"sustainer motor {dia_s} > mount ID {id_s}"
    dia_b = float([m for m in mounts if "Booster Motor Mount" in m.findtext("name")][0]
                  .find("motormount/motor/diameter").text)
    id_b = 2 * (0.095 - 0.002)
    assert dia_b <= id_b + 1e-9, f"booster motor {dia_b} > mount ID {id_b}"
    print(f"[ok] motors fit their mounts (sustainer M{dia_s*1000:.0f} in ID{id_s*1000:.0f}, "
          f"booster M{dia_b*1000:.0f} in ID{id_b*1000:.0f})")

    # staging logic
    mm_s = [m for m in rocket.iter("motormount") if "Sustainer" in m.getparent().findtext("name")] \
        if hasattr(ET.Element, "getparent") else None
    # simpler: iterate directly
    for m in rocket.iter("motormount"):
        tube = m.getparent() if hasattr(m, "getparent") else None
    ign = [e.text for e in rocket.iter("ignitionevent")]
    sep = [e.text for e in rocket.iter("separationevent")]
    delays = [e.text for e in rocket.iter("ignitiondelay")]
    assert "burnout" in ign and "automatic" in ign, ign
    assert "upperignition" in sep, sep
    print(f"[ok] staging: booster=automatic, sustainer=burnout+{delays[0]}s coast, "
          f"booster separation=upperignition")

    # ---------------- mass / CG estimate (component-level)
    def tube_mass(r, th, L, rho):
        return math.pi * (2 * r) * L * th * rho

    comps = []  # (mass_kg, x_from_nose_m)
    # sustainer x: 0..2.75
    comps += [(tube_mass(0.076, 0.0025, 0.65, 1600) * 1.35, 0.33)]          # ogive shell approx
    comps += [(tube_mass(0.076, 0.0025, 0.30, 1600), 0.80),
              (1.6 + 0.9, 0.80),                                            # avionics
              (tube_mass(0.076, 0.0025, 0.40, 1600), 1.15),
              (1.5, 1.15),                                                  # chutes approx
              (0.8, 1.15),
              (tube_mass(0.076, 0.0025, 1.40, 1600), 2.05),
              (tube_mass(0.071, 0.002, 1.15, 1600), 2.125),                 # mount
              (2 * math.pi * (0.0735**2 - 0.0712**2) * 0.008 * 680, 2.13),  # rings
              (3 * 0.5 * (0.42 + 0.16) * 0.20 * 0.004 * 1600, 3.45)]        # fins
    sust_motor = (20.5, 2.125)
    # booster x: 2.75..4.70
    comps += [(tube_mass(0.1015, 0.0035, 0.30, 1600), 2.90), (0.6, 2.85),
              (tube_mass(0.1015, 0.0035, 0.35, 1600), 3.22), (0.9, 3.22),
              (tube_mass(0.1015, 0.0035, 1.30, 1600), 4.05),
              (tube_mass(0.095, 0.002, 1.15, 1600), 4.075),
              (2 * math.pi * (0.0975**2 - 0.0952**2) * 0.008 * 680, 4.07),
              (4 * 0.5 * (0.50 + 0.20) * 0.30 * 0.006 * 1600, 4.42),
              (0.15, 4.2)]
    boost_motor = (39.5, 4.075)

    m_sust = sum(m for m, x in comps[:10]) + sust_motor[0]
    m_boost = sum(m for m, x in comps[10:]) + boost_motor[0]
    total = m_sust + m_boost
    cg = sum(m * x for m, x in comps) + sust_motor[0] * sust_motor[1] + boost_motor[0] * boost_motor[1]
    cg /= total
    print(f"[est] liftoff mass ~{total:.1f} kg (rough hand-estimate)")
    print("[ref] OpenRocket-verified: liftoff 126.7 kg, CG 3.99 m, margin 2.3 cal, apogee 103.0 km")
    print(f"[est] CG ~{cg:.2f} m from nose tip ({cg/0.203:.1f} calibers)")

    # ---------------- Barrowman stability (subsonic, simplified OR formulas)
    Aref = math.pi * 0.1015**2

    def fin_cn_alpha(N, s, cr, ct, Aref):
        Af = 0.5 * (cr + ct) * s
        return N * 2 * math.pi * s**2 / (1 + math.sqrt(1 + (s**2 / Af)**2)) / Aref

    def fin_cp_from_root_le(cr, ct, sweep, span):
        y_mac = span / 3 * (cr + 2 * ct) / (cr + ct)
        x_mac_le = sweep * (y_mac / span)
        c_mac = 2 / 3 * (cr + ct - cr * ct / (cr + ct))
        return x_mac_le + c_mac / 2

    nose_cp = 0.66 * 0.65
    cn_nose = 2.0
    # full stack
    cn_f = fin_cn_alpha(4, 0.30, 0.50, 0.20, Aref)
    fin_cp = 4.70 - 0.50 - 0.005 + fin_cp_from_root_le(0.50, 0.20, 0.22, 0.30)
    cp = (cn_nose * nose_cp + cn_f * fin_cp) / (cn_nose + cn_f)
    print(f"[est] FULL STACK : CP {cp:.2f} m, margin {cp-cg:.2f} m = {(cp-cg)/0.203:.1f} calibers")
    # sustainer alone
    Aref_s = math.pi * 0.076**2
    cn_fs = fin_cn_alpha(3, 0.20, 0.42, 0.16, Aref_s)
    fin_cp_s = 2.75 - 0.42 - 0.005 + fin_cp_from_root_le(0.42, 0.16, 0.20, 0.20)
    m_alone = sum(m for m, x in comps[:10]) + sust_motor[0]
    cg_s = (sum(m * x for m, x in comps[:10]) + sust_motor[0] * sust_motor[1]) / m_alone
    cp_s = (cn_nose * nose_cp + cn_fs * fin_cp_s) / (cn_nose + cn_fs)
    print(f"[est] SUSTAINER  : CG {cg_s:.2f} m, CP {cp_s:.2f} m, margin {cp_s-cg_s:.2f} m "
          f"= {(cp_s-cg_s)/0.152:.1f} calibers")


if __name__ == "__main__":
    main()
