#!/usr/bin/env python3
"""Generate the Kármán two-stage OpenRocket .ork file with embedded custom motors.

Produces:
  Karman-Two-Stage.ork          (zip: rocket.ork + thrustcurves/<digest>.rse x2)
  motor/O6200-P.rse, motor/O6000-P.rse  (standalone copies)

Digest algorithm replicated from OpenRocket MotorDigest.java and validated
against the golden vector in MotorDigestTest.java.
"""
import os
import hashlib
import math
import struct
import uuid
import zipfile

G0 = 9.80665

# ================================================================ design
DESIGN = {
    "booster": dict(
        designation="Q7900-P",
        diameter=0.185, length=1.65,
        prop_mass=float(os.environ.get("BOOST_PROP", "55.0")),
        casing_mass=6.0,
        isp=float(os.environ.get("BOOST_ISP", "235.0")), burn_time=float(os.environ.get("BOOST_BURN", "16.0")),
    ),
    "sustainer": dict(
        designation="P6300-P",
        diameter=0.138, length=1.60,
        prop_mass=float(os.environ.get("SUST_PROP", "28.0")),
        casing_mass=3.0,
        isp=float(os.environ.get("SUST_ISP", "240.0")), burn_time=float(os.environ.get("SUST_BURN", "10.5")),
    ),
}

# ================================================================ MotorDigest (Java port)
class MotorDigest:
    TIME_ARRAY = (0, 1000)
    MASS_PER_TIME = (2, 10000)
    MASS_SPECIFIC = (1, 10000)
    CG_PER_TIME = (4, 1000)
    FORCE_PER_TIME = (5, 1000)
    EPS = 1e-11

    def __init__(self):
        self._buf = b""
        self._last_order = -1
        self._used = False

    def update(self, dtype, values):
        order, mult = dtype
        assert order > self._last_order, "digest order violated"
        self._last_order = order
        ints = []
        for v in values:
            v = v + math.copysign(self.EPS, v) if v != 0 else v + self.EPS
            v *= mult
            ints.append(int(math.floor(v + 0.5)))  # Java Math.round (half-up)
        ints = [i & 0xFFFFFFFF for i in ints]
        self._buf += struct.pack(">i", order)
        self._buf += struct.pack(">i", len(ints))
        for i in ints:
            self._buf += struct.pack(">I", i)
        return ints

    def get_digest(self):
        assert not self._used
        self._used = True
        return hashlib.md5(self._buf).hexdigest()


def validate_digest_implementation():
    """Golden vector from OpenRocket MotorDigestTest.java."""
    time_array = [0.0, 0.123456789, 0.4115, 1.4444999999999998]
    mass_array = [0.54321, 0.43211]
    thrust_array = [0.0, 0.2345678, 9999.3335, 0.0]
    expected_ints = [
        0, 4, 0, 123, 412, 1445,
        1, 2, 5432, 4321,
        5, 4, 0, 235, 9999334, 0,
    ]
    md = MotorDigest()
    md.update(MotorDigest.TIME_ARRAY, time_array)
    md.update(MotorDigest.MASS_SPECIFIC, mass_array)
    md.update(MotorDigest.FORCE_PER_TIME, thrust_array)
    # The Java test asserts OR's digest == md5 of exactly the expected_ints
    # byte stream (order + length + values, 4-byte big-endian each).
    expected_bytes = b"".join(struct.pack(">I", v & 0xFFFFFFFF) for v in expected_ints)
    assert md.get_digest() == hashlib.md5(expected_bytes).hexdigest(), \
        "digest implementation does not match MotorDigestTest golden vector"
    return True


# ================================================================ thrust curves
def make_thrust_curve(total_impulse, burn_time, rise=0.3, tail=0.45):
    """Plateau curve: fast rise, slightly regressive plateau, tail-off.
    Returns list of (t, thrust) with exact trapezoidal integral == total_impulse."""
    pts = [(0.0, 0.0), (rise, 1.00), (burn_time * 0.25, 0.98),
           (burn_time * 0.75, 0.88), (burn_time - tail, 0.82),
           (burn_time, 0.0)]
    area = sum((pts[i + 1][0] - pts[i][0]) * (pts[i][1] + pts[i + 1][1]) / 2
               for i in range(len(pts) - 1))
    scale = total_impulse / area
    out = []
    for t, f in pts:
        ft = f * scale
        # quantize to what will be written (1e-6 N) so digest sees identical values
        out.append((round(t, 6), round(ft, 6)))
    return out


def make_motor_rse(m):
    """Build RSE XML + digest for one motor. Returns (xml, digest, points)."""
    c = m["isp"] * G0
    impulse = m["prop_mass"] * c
    curve = make_thrust_curve(impulse, m["burn_time"])
    init_mass = m["prop_mass"] + m["casing_mass"]
    burn_mass = m["casing_mass"]

    # Explicit mass points: linear propellant depletion, CG fixed at motor mid.
    data = []
    n = len(curve)
    for i, (t, f) in enumerate(curve):
        frac = t / m["burn_time"] if m["burn_time"] else 0
        mass = init_mass - (init_mass - burn_mass) * frac
        if i == n - 1:
            mass = burn_mass
        data.append((t, f, round(mass, 9), m["length"] / 2))

    # Digest must be computed from values as they will be re-parsed from the
    # RSE text, so round-trip through the serialized representation first.
    rt = [(float(f"{t:.6f}"), float(f"{f:.6f}"), float(f"{ms:.6f}"), float(f"{cg:.6f}"))
          for t, f, ms, cg in data]

    md = MotorDigest()
    md.update(MotorDigest.TIME_ARRAY, [p[0] for p in rt])
    md.update(MotorDigest.MASS_PER_TIME, [p[2] for p in rt])
    md.update(MotorDigest.CG_PER_TIME, [p[3] for p in rt])
    md.update(MotorDigest.FORCE_PER_TIME, [p[1] for p in rt])
    digest = md.get_digest()

    lines = [
        "<engine-database>",
        " <engine-list>",
        f'  <engine mfg="Karmann Rocketry" code="{m["designation"]}" Type="reloadable"'
        f' dia="{m["diameter"]*1000:.1f}" len="{m["length"]*1000:.1f}"'
        f' initWt="{init_mass*1000:.1f}" propWt="{m["prop_mass"]*1000:.1f}"'
        f' delays="1000" auto-calc-mass="0" auto-calc-cg="0">',
        "   <comments>Custom solid motor design study for Karman-line two-stage "
        "sounding rocket. Isp %.0f s, total impulse %.1f kNs, burn %.1f s. "
        "NOT a real certified motor.</comments>" % (m["isp"], impulse / 1000, m["burn_time"]),
        "   <data>",
    ]
    for t, f, ms, cg in data:
        lines.append(
            f'    <eng-data t="{t:.6f}" f="{f:.6f}" m="{ms*1000:.6f}" cg="{cg*1000:.6f}"/>')
    lines += ["   </data>", "  </engine>", " </engine-list>", "</engine-database>", ""]
    return "\n".join(lines), digest, rt


# ================================================================ .ork XML helpers
def _uuid():
    return str(uuid.uuid4())


def material(density, name="Carbon fiber (CFRP)", mtype="bulk", tag="material"):
    return f'<{tag} type="{mtype}" density="{density}" shearModulus="0.0" group="Custom">{name}</{tag}>'


_DS = float(os.environ.get("DENS_SCALE", "1.0"))
CFRP = 1600.0 * _DS
PLYWOOD = 680.0 * _DS


def head(tag, name, extra=""):
    return f"<{tag}>\n<name>{name}</name>\n<id>{_uuid()}</id>\n{extra}"


def bodytube(name, length, radius, thickness, density=CFRP, extra=""):
    return (f"{head('bodytube', name, extra)}"
            f"{material(density)}\n<length>{length}</length>\n"
            f"<thickness>{thickness}</thickness>\n<radius>{radius}</radius>\n")


def masscomp(name, mass, top, mtype="payload"):
    return (f"{head('masscomponent', name)}"
            f'<axialoffset method="top">{top}</axialoffset>\n'
            f'<position type="top">{top}</position>\n'
            f"<mass>{mass}</mass>\n"
            f'<radialposition>0.0</radialposition>\n<radialdirection>0.0</radialdirection>\n'
            f"<masscomponenttype>{mtype}</masscomponenttype>\n"
            f"<packedlength>0.05</packedlength>\n<packedradius>0.03</packedradius>\n"
            f"</masscomponent>\n")


def parachute(name, diameter, deploy_event, deploy_alt, top, lines=6, line_len=1.0,
              configid=None):
    dep_cfg = ""
    if configid:
        dep_cfg = (f'<deploymentconfiguration configid="{configid}">\n'
                   f"<deployevent>{deploy_event}</deployevent>\n"
                   f"<deployaltitude>{deploy_alt}</deployaltitude>\n"
                   f"<deploydelay>0.0</deploydelay>\n</deploymentconfiguration>\n")
    return (f"{head('parachute', name)}"
            f'<axialoffset method="top">{top}</axialoffset>\n'
            f'<position type="top">{top}</position>\n'
            f"<packedlength>0.10</packedlength>\n<packedradius>0.05</packedradius>\n"
            f'<radialposition>0.0</radialposition>\n<radialdirection>0.0</radialdirection>\n'
            f"<cd>auto</cd>\n"
            f'{material(0.0589, "Nylon fabric, ripstop, 1.9 oz actual", "surface")}\n'
            f"<deployevent>{deploy_event}</deployevent>\n"
            f"<deployaltitude>{deploy_alt}</deployaltitude>\n"
            f"<deploydelay>0.0</deploydelay>\n{dep_cfg}"
            f"<diameter>{diameter}</diameter>\n<linecount>{lines}</linecount>\n"
            f"<linelength>{line_len}</linelength>\n"
            f'{material(0.0016, "Nylon Paracord, 110 lb, 1/16 in. dia.", "line", tag="linematerial")}\n'
            f"</parachute>\n")


def finset(name, count, root, tip, sweep, span, thickness, bottom_offset,
           density=CFRP):
    return (f"{head('trapezoidfinset', name)}"
            f"<instancecount>{count}</instancecount>\n<fincount>{count}</fincount>\n"
            f'<radiusoffset method="surface">0.0</radiusoffset>\n'
            f'<angleoffset method="relative">0.0</angleoffset>\n<rotation>0.0</rotation>\n'
            f'<axialoffset method="bottom">{bottom_offset}</axialoffset>\n'
            f'<position type="bottom">{bottom_offset}</position>\n'
            f"{material(density)}\n<thickness>{thickness}</thickness>\n"
            f"<crosssection>square</crosssection>\n<cant>0.0</cant>\n"
            f"<tabheight>0.0</tabheight>\n<tablength>0.0</tablength>\n"
            f'<tabposition relativeto="center">0.0</tabposition>\n'
            f'<tabposition relativeto="middle">0.0</tabposition>\n'
            f"<filletradius>0.0</filletradius>\n"
            f'<filletmaterial type="bulk" density="680.0" shearModulus="4.0E8" group="PaperProducts">Cardboard</filletmaterial>\n'
            f"<rootchord>{root}</rootchord>\n<tipchord>{tip}</tipchord>\n"
            f"<sweeplength>{sweep}</sweeplength>\n<height>{span}</height>\n"
            f"</trapezoidfinset>\n")


def ring(name, orad, irad, thickness, top, density=PLYWOOD):
    return (f"{head('centeringring', name)}"
            f"<instancecount>1</instancecount>\n<instanceseparation>0.0</instanceseparation>\n"
            f'<axialoffset method="top">{top}</axialoffset>\n'
            f'<position type="top">{top}</position>\n'
            f"{material(density, 'Plywood, Baltic birch, bulk')}\n"
            f"<length>{thickness}</length>\n"
            f'<radialposition>0.0</radialposition>\n<radialdirection>0.0</radialdirection>\n'
            f"<outerradius>{orad}</outerradius>\n<innerradius>{irad}</innerradius>\n"
            f"</centeringring>\n")


def motor_xml(m, digest, configid):
    return (f'<motor configid="{configid}">\n<type>reload</type>\n'
            f"<manufacturer>Karmann Rocketry</manufacturer>\n"
            f"<digest>{digest}</digest>\n<designation>{m['designation']}</designation>\n"
            f"<diameter>{m['diameter']}</diameter>\n<length>{m['length']}</length>\n"
            f"<delay>none</delay>\n</motor>\n")


def railbutton(name, top, od=0.0254, ihd=0.0095):
    return (f"{head('railbutton', name)}"
            f"<instancecount>2</instancecount>\n<instanceseparation>0.70</instanceseparation>\n"
            f'<angleoffset method="relative">180.0</angleoffset>\n'
            f'<axialoffset method="top">{top}</axialoffset>\n'
            f'<position type="top">{top}</position>\n'
            f'{material(1420.0, "Delrin", "bulk")}\n'
            f"<outerdiameter>{od}</outerdiameter>\n<innerdiameter>{ihd}</innerdiameter>\n"
            f"<height>{od}</height>\n<baseheight>0.004</baseheight>\n"
            f"<flangeheight>0.004</flangeheight>\n<screwheight>0.0</screwheight>\n"
            f"</railbutton>\n")


def build_ork(motors, digests, configid):
    m_b = DESIGN["booster"]
    m_s = DESIGN["sustainer"]

    # ---------------- sustainer stage
    sust = ""
    sust += (f"{head('nosecone', 'Sustainer Nose Cone')}"
             f"{material(CFRP)}\n<length>0.65</length>\n<thickness>0.0025</thickness>\n"
             f"<shape>ogive</shape>\n<shapeparameter>1.0</shapeparameter>\n"
             f"<aftradius>0.076</aftradius>\n"
             f"<aftshoulderradius>0.0735</aftshoulderradius>\n"
             f"<aftshoulderlength>0.06</aftshoulderlength>\n"
             f"<aftshoulderthickness>0.0025</aftshoulderthickness>\n"
             f"<aftshouldercapped>false</aftshouldercapped>\n"
             f"<isflipped>false</isflipped>\n</nosecone>\n")

    av = bodytube("Sustainer Avionics Bay", 0.30, 0.076, 0.0025)
    av += "<subcomponents>\n"
    av += masscomp("Flight Computers x2 + GPS", 1.6, 0.06, "altimeter")
    av += masscomp("Battery Pack", 0.9, 0.16, "battery")
    av += "</subcomponents>\n</bodytube>\n"
    sust += av

    rec = bodytube("Sustainer Recovery Bay", 0.40, 0.076, 0.0025)
    rec += "<subcomponents>\n"
    rec += parachute("Sustainer Drogue", 0.8, "apogee", 200.0, 0.05, 6, 0.8, configid)
    rec += parachute("Sustainer Main", 3.2, "altitude", 400.0, 0.20, 8, 3.2, configid)
    rec += masscomp("Shock Cords + Hardware", 0.8, 0.12, "payload")
    rec += "</subcomponents>\n</bodytube>\n"
    sust += rec

    ms = bodytube("Sustainer Motor Section", 1.95, 0.076, 0.0025)
    ms += "<subcomponents>\n"
    mount_s = (f"{head('innertube', 'Sustainer Motor Mount')}"
               f'<axialoffset method="top">0.20</axialoffset>\n'
               f'<position type="top">0.20</position>\n'
               f"{material(CFRP)}\n<length>1.70</length>\n"
               f'<radialposition>0.0</radialposition>\n<radialdirection>0.0</radialdirection>\n'
               f"<outerradius>0.071</outerradius>\n<thickness>0.002</thickness>\n"
               f"<clusterconfiguration>single</clusterconfiguration>\n"
               f"<clusterscale>1.0</clusterscale>\n<clusterrotation>0.0</clusterrotation>\n"
               f"<motormount>\n<ignitionevent>burnout</ignitionevent>\n"
               f"<ignitiondelay>18.0</ignitiondelay>\n<overhang>0.0</overhang>\n"
               + motor_xml(m_s, digests["sustainer"], configid) +
               f'<ignitionconfiguration configid="{configid}">\n'
               f"<ignitionevent>burnout</ignitionevent>\n"
               f"<ignitiondelay>18.0</ignitiondelay>\n</ignitionconfiguration>\n"
               f"</motormount>\n</innertube>\n")
    ms += mount_s
    ms += ring("Forward Centering Ring", 0.0735, 0.0712, 0.008, 0.20)
    ms += ring("Aft Centering Ring", 0.0735, 0.0712, 0.008, 1.892)
    ms += finset("Sustainer Fins", 3, 0.55, 0.22, 0.24, 0.32, 0.008, -0.005)
    ms += "</subcomponents>\n</bodytube>\n"
    sust += ms

    sust_stage = (f"{head('stage', 'Sustainer')}\n<subcomponents>\n{sust}</subcomponents>\n</stage>\n")

    # ---------------- booster stage
    inter = bodytube("Interstage", 0.30, 0.1015, 0.0035)
    inter += "<subcomponents>\n" + masscomp("Staging Avionics", 0.6, 0.10, "altimeter") + "</subcomponents>\n</bodytube>\n"

    brec = bodytube("Booster Recovery Bay", 0.35, 0.1015, 0.0035)
    brec += "<subcomponents>\n"
    brec += parachute("Booster Drogue", 1.0, "apogee", 200.0, 0.08, 6, 1.0, configid)
    brec += "</subcomponents>\n</bodytube>\n"

    bfin = bodytube("Booster Motor/Fin Section", 1.85, 0.1015, 0.0035)
    bfin += "<subcomponents>\n"
    mount_b = (f"{head('innertube', 'Booster Motor Mount')}"
               f'<axialoffset method="top">0.10</axialoffset>\n'
               f'<position type="top">0.10</position>\n'
               f"{material(CFRP)}\n<length>1.70</length>\n"
               f'<radialposition>0.0</radialposition>\n<radialdirection>0.0</radialdirection>\n'
               f"<outerradius>0.095</outerradius>\n<thickness>0.002</thickness>\n"
               f"<clusterconfiguration>single</clusterconfiguration>\n"
               f"<clusterscale>1.0</clusterscale>\n<clusterrotation>0.0</clusterrotation>\n"
               f"<motormount>\n<ignitionevent>automatic</ignitionevent>\n"
               f"<ignitiondelay>0.0</ignitiondelay>\n<overhang>0.0</overhang>\n"
               + motor_xml(m_b, digests["booster"], configid) +
               f'<ignitionconfiguration configid="{configid}">\n'
               f"<ignitionevent>automatic</ignitionevent>\n"
               f"<ignitiondelay>0.0</ignitiondelay>\n</ignitionconfiguration>\n"
               f"</motormount>\n</innertube>\n")
    bfin += mount_b
    bfin += ring("Forward Centering Ring", 0.0975, 0.0952, 0.008, 0.10)
    bfin += ring("Aft Centering Ring", 0.0975, 0.0952, 0.008, 1.792)
    bfin += finset("Booster Fins", 4, 0.60, 0.24, 0.26, 0.38, 0.008, -0.005)
    bfin += railbutton("Rail Button", 0.15)
    bfin += "</subcomponents>\n</bodytube>\n"

    sep_cfg = (f'<separationconfiguration configid="{configid}">\n'
               f"<separationevent>upperignition</separationevent>\n"
               f"<separationaltitude>200.0</separationaltitude>\n"
               f"<separationdelay>0.0</separationdelay>\n</separationconfiguration>\n")
    booster_stage = (f"{head('stage', 'Booster')}\n"
                     f"<separationevent>upperignition</separationevent>\n"
                     f"<separationaltitude>200.0</separationaltitude>\n"
                     f"<separationdelay>0.0</separationdelay>\n{sep_cfg}\n"
                     f"<subcomponents>\n{inter}{brec}{bfin}</subcomponents>\n</stage>\n")

    # ---------------- rocket + document
    mc_name = f"[{m_b['designation']}; {m_s['designation']}]"
    xml = f"""<?xml version='1.0' encoding='utf-8'?>
<openrocket version="1.11" creator="Karman design study generator">
  <rocket>
    <name>Karman Two-Stage Sounding Rocket</name>
    <id>{_uuid()}</id>
    <axialoffset method="absolute">0.0</axialoffset>
    <position type="absolute">0.0</position>
    <comment>Two-stage carbon-fiber sounding rocket design study targeting ~120 km apogee (near Karman line).
Booster: custom O6200-P (80.7 kNs, 13 s burn). Sustainer: custom O6000-P (42.4 kNs, 7.1 s burn).
Sustainer ignites 18 s after booster burnout (~11 km, subsonic). Design study only - not a buildable certified design.</comment>
    <designer>Vibe Code design study</designer>
    <designtype>original</designtype>
    <motorconfiguration configid="{configid}" default="true">
      <name>{mc_name}</name>
      <stage number="0" active="true"/>
      <stage number="1" active="true"/>
    </motorconfiguration>
    <referencetype>maximum</referencetype>
    <subcomponents>
      {sust_stage}
      {booster_stage}
    </subcomponents>
  </rocket>
  <simulations>
    <simulation status="outdated">
      <name>Karman ascent</name>
      <simulator>RK4Simulator</simulator>
      <calculator>BarrowmanCalculator</calculator>
      <conditions>
        <configid>{configid}</configid>
        <launchrodlength>6.0</launchrodlength>
        <launchintowind>true</launchintowind>
        <launchrodangle>0.0</launchrodangle>
        <launchroddirection>90.0</launchroddirection>
        <wind model="average">
          <speed>2.0</speed>
          <direction>1.5707963267948966</direction>
          <standarddeviation>0.2</standarddeviation>
        </wind>
        <windmodeltype>Average</windmodeltype>
        <launchaltitude>1200.0</launchaltitude>
        <launchlatitude>32.9</launchlatitude>
        <launchlongitude>-106.9</launchlongitude>
        <geodeticmethod>spherical</geodeticmethod>
        <simulationsteppermethod>rk4</simulationsteppermethod>
        <atmosphere model="isa"/>
        <gravity model="wgs"/>
        <timestep>0.05</timestep>
        <maxtime>1200.0</maxtime>
      </conditions>
    </simulation>
  </simulations>
</openrocket>
"""
    return xml


# ================================================================ packaging
def main():
    assert validate_digest_implementation()
    print("[ok] MotorDigest implementation matches OpenRocket MotorDigestTest golden vector")

    configid = str(uuid.uuid4())
    rse_b, d_b, _ = make_motor_rse(DESIGN["booster"])
    rse_s, d_s, _ = make_motor_rse(DESIGN["sustainer"])
    print(f"[ok] booster   digest ({DESIGN['booster']['designation']}): {d_b}")
    print(f"[ok] sustainer digest ({DESIGN['sustainer']['designation']}): {d_s}")

    ork_xml = build_ork(DESIGN, {"booster": d_b, "sustainer": d_s}, configid)

    import os
    os.makedirs("motor", exist_ok=True)
    with open(f"motor/{DESIGN['booster']['designation']}.rse", "w") as f:
        f.write(rse_b)
    with open(f"motor/{DESIGN['sustainer']['designation']}.rse", "w") as f:
        f.write(rse_s)

    import xml.etree.ElementTree as ET
    ET.fromstring(ork_xml)
    ET.fromstring(rse_b)
    ET.fromstring(rse_s)
    print("[ok] all generated XML is well-formed")

    with zipfile.ZipFile("Karman-Two-Stage.ork", "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("rocket.ork", ork_xml)
        z.writestr(f"thrustcurves/{d_b}.rse", rse_b)
        z.writestr(f"thrustcurves/{d_s}.rse", rse_s)
    print("[ok] wrote Karman-Two-Stage.ork")

    # -------- independent re-validation: simulate OpenRocket's load path
    with zipfile.ZipFile("Karman-Two-Stage.ork") as z:
        names = z.namelist()
        assert "rocket.ork" in names
        xml2 = z.read("rocket.ork").decode()
        ET.fromstring(xml2)
        for digest, mkey in ((d_b, "booster"), (d_s, "sustainer")):
            entry = f"thrustcurves/{digest}.rse"
            assert entry in names, f"missing {entry}"
            rse_text = z.read(entry).decode()
            # re-parse like RockSimMotorLoader and recompute the digest
            import re
            pts = []
            for mo in re.finditer(r'<eng-data t="([^"]+)" f="([^"]+)" m="([^"]+)" cg="([^"]+)"/>', rse_text):
                t, f_, m_, cg_ = mo.groups()
                pts.append((float(t), float(f_), float(m_) / 1000.0, float(cg_) / 1000.0))
            assert pts, "no data points found"
            md = MotorDigest()
            md.update(MotorDigest.TIME_ARRAY, [p[0] for p in pts])
            md.update(MotorDigest.MASS_PER_TIME, [p[2] for p in pts])
            md.update(MotorDigest.CG_PER_TIME, [p[3] for p in pts])
            md.update(MotorDigest.FORCE_PER_TIME, [p[1] for p in pts])
            assert md.get_digest() == digest, f"digest mismatch for {entry}"
        # verify the .ork references the same digests
        assert f"<digest>{d_b}</digest>" in xml2
        assert f"<digest>{d_s}</digest>" in xml2
    print("[ok] embedded thrust curves re-parsed from zip; digests match .ork references")


if __name__ == "__main__":
    main()
