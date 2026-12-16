"""Rigid-body model and design checks for the six-axis arm actuator-selection task.

Shared by the grader (tests/) and the author's tools. Pure numpy; SI units
throughout (m, kg, s, rad, N, N*m, kg*m^2, W). Duty-cycle files are in degrees
and are converted on load.
"""
import csv
import json
import math
import xml.etree.ElementTree as ET

import numpy as np

# ----------------------------------------------------------------------------- URDF


def _vec(text, n=3):
    vals = [float(x) for x in text.split()]
    if len(vals) != n:
        raise ValueError(f"expected {n} numbers, got {text!r}")
    return np.array(vals, dtype=float)


def parse_urdf(path):
    """Parse a serial-chain URDF whose joint origins have zero rpy.

    Returns dict with:
      joints: list of 6 dicts {name, origin (3,), axis (3,), lower, upper, velocity}
      links: list of 6 dicts {name, mass, com (3,), inertia (3,3)} for link1..link6
      flange_origin: (3,) offset of the tool flange in the last link's frame
    """
    root = ET.parse(path).getroot()
    links = {}
    for l in root.findall("link"):
        inert = l.find("inertial")
        if inert is None:
            links[l.get("name")] = None
            continue
        m = float(inert.find("mass").get("value"))
        o = inert.find("origin")
        com = _vec(o.get("xyz")) if o is not None else np.zeros(3)
        if o is not None and o.get("rpy") is not None and np.any(_vec(o.get("rpy")) != 0):
            raise ValueError("inertial rpy must be zero")
        i = inert.find("inertia")
        ixx, iyy, izz = (float(i.get(k)) for k in ("ixx", "iyy", "izz"))
        ixy, ixz, iyz = (float(i.get(k, "0")) for k in ("ixy", "ixz", "iyz"))
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        links[l.get("name")] = {"name": l.get("name"), "mass": m, "com": com, "inertia": I}

    jl = []
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = _vec(o.get("xyz")) if o is not None else np.zeros(3)
        if o is not None and o.get("rpy") is not None and np.any(_vec(o.get("rpy")) != 0):
            raise ValueError("joint rpy must be zero in this model")
        rec = {
            "name": j.get("name"),
            "type": j.get("type"),
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "origin": xyz,
        }
        if rec["type"] == "revolute":
            a = _vec(j.find("axis").get("xyz"))
            rec["axis"] = a / np.linalg.norm(a)
            lim = j.find("limit")
            rec["lower"] = float(lim.get("lower"))
            rec["upper"] = float(lim.get("upper"))
            rec["velocity"] = float(lim.get("velocity"))
        jl.append(rec)

    # order the revolute chain from the root link
    rev = [j for j in jl if j["type"] == "revolute"]
    children = {j["parent"]: j for j in rev}
    parents = {j["child"] for j in rev}
    base = [j["parent"] for j in rev if j["parent"] not in parents]
    if len(base) != 1:
        raise ValueError("not a single serial chain")
    chain, cur = [], base[0]
    while cur in children:
        j = children[cur]
        chain.append(j)
        cur = j["child"]
    if len(chain) != 6:
        raise ValueError("expected six revolute joints")
    fixed = [j for j in jl if j["type"] == "fixed" and j["parent"] == chain[-1]["child"]]
    if len(fixed) != 1:
        raise ValueError("expected one fixed flange joint on the last link")
    return {
        "joints": chain,
        "links": [links[j["child"]] for j in chain],
        "flange_origin": fixed[0]["origin"],
    }


# ----------------------------------------------------------------------------- kinematics


def _rodrigues(axis, q):
    """Rotation matrices (N,3,3) about a fixed unit axis by angles q (N,)."""
    k = np.array(axis, dtype=float)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    K2 = K @ K
    s, c = np.sin(q)[:, None, None], np.cos(q)[:, None, None]
    return np.eye(3)[None] + s * K[None] + (1.0 - c) * K2[None]


def fk(arm, q):
    """World rotation R (N,6,3,3), origin p (N,6,3) and axis z (N,6,3) of each joint frame."""
    q = np.atleast_2d(q)
    n = q.shape[0]
    R = np.empty((n, 6, 3, 3))
    p = np.empty((n, 6, 3))
    z = np.empty((n, 6, 3))
    Rprev = np.broadcast_to(np.eye(3), (n, 3, 3))
    pprev = np.zeros((n, 3))
    for i, j in enumerate(arm["joints"]):
        p[:, i] = pprev + Rprev @ j["origin"]
        z[:, i] = Rprev @ j["axis"]
        R[:, i] = Rprev @ _rodrigues(j["axis"], q[:, i])
        Rprev, pprev = R[:, i], p[:, i]
    return R, p, z


def point_world(arm, q, link_index, local):
    """World position (N,3) of a point fixed in link `link_index` (0..5)."""
    R, p, _ = fk(arm, q)
    return p[:, link_index] + R[:, link_index] @ np.asarray(local, dtype=float)


# ----------------------------------------------------------------------------- dynamics


def rnea(arm, bodies, q, qd, qdd, gravity=9.81):
    """Joint torques (N,6) by the recursive Newton-Euler algorithm.

    bodies: list over links 0..5 of lists of (mass, com, inertia):
      mass: scalar or (N,) array; com: (3,) in the link frame;
      inertia: (3,3) about the com in the link frame, or None for a point mass.
    Gravity acts along -z of the base frame.
    """
    q, qd, qdd = (np.atleast_2d(x).astype(float) for x in (q, qd, qdd))
    n = q.shape[0]
    R, p, z = fk(arm, q)
    w = np.zeros((n, 3))
    wd = np.zeros((n, 3))
    a = np.zeros((n, 3))
    a[:, 2] = gravity
    pprev = np.zeros((n, 3))
    F = np.zeros((n, 6, 3))
    M = np.zeros((n, 6, 3))  # moment about the link frame origin
    for i in range(6):
        d = p[:, i] - pprev
        a = a + np.cross(wd, d) + np.cross(w, np.cross(w, d))
        zi = z[:, i]
        wd = wd + zi * qdd[:, i:i + 1] + np.cross(w, zi * qd[:, i:i + 1])
        w = w + zi * qd[:, i:i + 1]
        pprev = p[:, i]
        for (m, com, I) in bodies[i]:
            m = np.asarray(m, dtype=float)
            if m.ndim == 0 and m == 0:
                continue
            r = R[:, i] @ np.asarray(com, dtype=float)
            ac = a + np.cross(wd, r) + np.cross(w, np.cross(w, r))
            Fb = (m[:, None] if m.ndim == 1 else m) * ac
            Mb = np.cross(r, Fb)
            if I is not None:
                # I may be (3,3) or (N,3,3) (a payload that is picked up and released)
                Iw = R[:, i] @ np.asarray(I, dtype=float) @ np.swapaxes(R[:, i], 1, 2)
                Iwd = np.einsum("nij,nj->ni", Iw, wd)
                Iw_w = np.einsum("nij,nj->ni", Iw, w)
                Mb = Mb + Iwd + np.cross(w, Iw_w)
            F[:, i] += Fb
            M[:, i] += Mb
    tau = np.zeros((n, 6))
    f = np.zeros((n, 3))
    m_ = np.zeros((n, 3))
    for i in range(5, -1, -1):
        if i < 5:
            d = p[:, i + 1] - p[:, i]
            m_ = m_ + np.cross(d, f)
        f = f + F[:, i]
        m_ = m_ + M[:, i]
        tau[:, i] = np.einsum("ni,ni->n", m_, z[:, i])
    return tau


# ----------------------------------------------------------------------------- task model


def load_json(path):
    with open(path) as fh:
        return json.load(fh)


def load_cycle(path):
    """Duty-cycle CSV in degrees -> dict of SI arrays."""
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    t = np.array([float(r["t_s"]) for r in rows])
    deg = math.pi / 180.0
    q = np.array([[float(r[f"q{j}_deg"]) for j in range(1, 7)] for r in rows]) * deg
    qd = np.array([[float(r[f"qd{j}_deg_s"]) for j in range(1, 7)] for r in rows]) * deg
    qdd = np.array([[float(r[f"qdd{j}_deg_s2"]) for j in range(1, 7)] for r in rows]) * deg
    pay = np.array([float(r["payload_kg"]) for r in rows])
    return {"t": t, "q": q, "qd": qd, "qdd": qdd, "payload": pay}


def fixed_bodies(arm, spec):
    """Link structure plus the tool; payload and modules are handled separately."""
    bodies = [[(l["mass"], l["com"], l["inertia"])] for l in arm["links"]]
    fo = arm["flange_origin"]
    axis6 = arm["joints"][5]["axis"]  # flange axis = last joint axis
    tool_local = fo + axis6 * spec["tool"]["com_offset_m"]
    bodies[5].append((spec["tool"]["mass_kg"], tool_local, np.diag(spec["tool"]["inertia_kgm2"])))
    return bodies


def tcp_local(arm, spec):
    """Tool centre point, on the flange axis, in the last link's frame."""
    return arm["flange_origin"] + arm["joints"][5]["axis"] * spec["tcp_offset_m"]


def payload_body(arm, spec, payload_kg):
    """Payload as a rigid box: mass array (N,), com in link-6 frame, inertia (N,3,3) scaled with mass."""
    p = spec["payload"]
    com = tcp_local(arm, spec) + np.asarray(p["com_offset_from_tcp_m"], dtype=float)
    m = np.asarray(payload_kg, dtype=float)
    I = np.diag(p["inertia_kgm2"])[None] * (m / p["rated_kg"])[:, None, None]
    return (m, com, I)


def module_local(arm, j):
    """Module of joint j (0-based) sits at that joint's origin, in link j-1's frame."""
    return arm["joints"][j]["origin"]


def torque_parts(arm, spec, cyc, gravity_only=False):
    """Linear decomposition of joint torque for one cycle.

    Returns (base, unit) with base (N,6) = structure + tool + payload and
    unit[j] (N,6) = torque from 1 kg at joint j's module position (j = 1..5;
    joint 0's module rides on the base and loads no joint).
    """
    q = cyc["q"]
    if gravity_only:
        qd = np.zeros_like(q)
        qdd = np.zeros_like(q)
    else:
        qd, qdd = cyc["qd"], cyc["qdd"]
    bodies = fixed_bodies(arm, spec)
    bodies[5] = bodies[5] + [payload_body(arm, spec, cyc["payload"])]
    base = rnea(arm, bodies, q, qd, qdd, gravity=spec["gravity_m_s2"])
    unit = {}
    for j in range(1, 6):
        b = [[] for _ in range(6)]
        b[j - 1] = [(1.0, module_local(arm, j), None)]
        unit[j] = rnea(arm, b, q, qd, qdd, gravity=spec["gravity_m_s2"])
    return base, unit


def mass_matrix_diag(arm, spec, cyc, module_masses):
    """M_ii(q) (N,6) including links, tool, payload and modules; no rotor inertia."""
    q = cyc["q"]
    n = q.shape[0]
    bodies = fixed_bodies(arm, spec)
    bodies[5] = bodies[5] + [payload_body(arm, spec, cyc["payload"])]
    for j in range(1, 6):
        bodies[j - 1] = bodies[j - 1] + [(module_masses[j], module_local(arm, j), None)]
    out = np.zeros((n, 6))
    zero = np.zeros_like(q)
    for i in range(6):
        e = np.zeros_like(q)
        e[:, i] = 1.0
        out[:, i] = rnea(arm, bodies, q, zero, e, gravity=0.0)[:, i]
    return out


# ----------------------------------------------------------------------------- catalog


def module_of(catalog, motor_id, gear_id, brake_id):
    mot = catalog["motors"][motor_id]
    gear = catalog["gearboxes"][gear_id]
    brk = catalog["brakes"][brake_id]
    frame = gear["frame"]
    hous = catalog["housings"][str(frame)]
    return {
        "frame_ok": mot["frame"] == frame and brk["frame"] == frame,
        "frame": frame,
        "mass": mot["mass_kg"] + gear["mass_kg"] + brk["mass_kg"] + hous["mass_kg"],
        "cost": mot["price_usd"] + gear["price_usd"] + brk["price_usd"] + hous["price_usd"],
        "J_in": mot["rotor_inertia_kgm2"] + brk["inertia_kgm2"] + gear["input_inertia_kgm2"],
        "mot": mot,
        "gear": gear,
        "brk": brk,
    }


def derate(spec):
    d = spec["motor_derating"]
    return math.sqrt((d["winding_max_C"] - d["ambient_C"]) / (d["winding_max_C"] - d["rated_ambient_C"]))


def motor_torque(tau_out, qd, qdd, N, eta, J_in):
    """Motor-side torque: gear efficiency by power direction plus rotor-side inertia."""
    driving = tau_out * qd >= 0.0
    return np.where(driving, tau_out / (N * eta), tau_out * eta / N) + J_in * N * qdd


RPM = 60.0 / (2.0 * math.pi)


def joint_metrics(tau_out_by_cycle, cycles, j, mod, spec):
    """Per-joint metrics across all cycles for one module choice."""
    gear, mot = mod["gear"], mod["mot"]
    N, eta = gear["ratio"], gear["efficiency"]
    out = {"peak_out": 0.0, "peak_motor": 0.0, "peak_in_rpm": 0.0, "rms_motor": 0.0,
           "T_avg": 0.0, "n_avg": 0.0, "L10_h": float("inf"), "peak_power_parts": []}
    life = spec["gear_life"]
    for c, cyc in enumerate(cycles):
        to = tau_out_by_cycle[c][:, j]
        qd, qdd = cyc["qd"][:, j], cyc["qdd"][:, j]
        tm = motor_torque(to, qd, qdd, N, eta, mod["J_in"])
        n_in = np.abs(qd) * N * RPM
        out["peak_out"] = max(out["peak_out"], float(np.max(np.abs(to))))
        out["peak_motor"] = max(out["peak_motor"], float(np.max(np.abs(tm))))
        out["peak_in_rpm"] = max(out["peak_in_rpm"], float(np.max(n_in)))
        out["rms_motor"] = max(out["rms_motor"], float(np.sqrt(np.mean(tm ** 2))))
        moving = n_in > 0
        if np.any(moving):
            Tavg = float(np.sum(n_in * np.abs(to) ** 3) / np.sum(n_in)) ** (1.0 / 3.0)
            navg = float(np.mean(n_in))
            L10 = life["rated_hours"] * (gear["T_N_Nm"] / Tavg) ** 3 * (life["rated_input_rpm"] / navg)
        else:
            Tavg, navg, L10 = 0.0, 0.0, float("inf")
        out["T_avg"] = max(out["T_avg"], Tavg)
        out["n_avg"] = max(out["n_avg"], navg)
        out["L10_h"] = min(out["L10_h"], L10)
        w_m = qd * N
        p_el = np.maximum(tm * w_m, 0.0) + mot["resistance_ohm"] * (tm / mot["Kt_Nm_A"]) ** 2
        out["peak_power_parts"].append(p_el)
    return out


# ----------------------------------------------------------------------------- full evaluation

HARD_JOINT = ["C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9"]
SOFT_JOINT = ["C10", "C11", "C12", "C13"]
CONSTRAINT_NAMES = {
    "C1": "frame_match",
    "C2": "frame_allowed",
    "C3": "gear_repeated_peak_torque",
    "C4": "gear_momentary_torque_estop",
    "C5": "motor_peak_torque",
    "C6": "motor_max_speed",
    "C7": "gear_max_input_speed",
    "C8": "motor_rms_torque_thermal",
    "C9": "brake_holding_torque",
    "C10": "gear_life_L10",
    "C11": "gear_average_input_speed",
    "C12": "gear_average_output_torque",
    "C13": "inertia_ratio",
    "G1": "arm_mass",
    "G2": "bus_peak_power",
    "G3": "tcp_static_deflection",
}
# constraints whose margin decides the governing constraint (per joint)
MARGIN_IDS = ["C3", "C4", "C5", "C6", "C7", "C8", "C9"]


class Model:
    """Precomputed kinematics/dynamics for the arm, spec and cycles."""

    def __init__(self, arm, spec, catalog, cycles):
        self.arm, self.spec, self.catalog, self.cycles = arm, spec, catalog, cycles
        self.parts = [torque_parts(arm, spec, c) for c in cycles]
        self.gparts = [torque_parts(arm, spec, c, gravity_only=True) for c in cycles]
        qS = np.deg2rad(np.array(spec["pose_S_deg"], dtype=float))[None]
        self.pose_S = {"q": qS, "qd": np.zeros_like(qS), "qdd": np.zeros_like(qS),
                       "payload": np.array([spec["payload"]["rated_kg"]])}
        self.gS = torque_parts(arm, spec, self.pose_S, gravity_only=True)
        R, p, z = fk(arm, qS)
        tcp = p[0, 5] + R[0, 5] @ tcp_local(arm, spec)
        self.Jv = np.stack([np.cross(z[0, i], tcp - p[0, i]) for i in range(6)], axis=1)
        self.structure_mass = sum(l["mass"] for l in arm["links"]) + spec["tool"]["mass_kg"]

    def torques(self, module_masses, which="dyn"):
        """Gearbox output torque per cycle (list of (N,6))."""
        parts = self.parts if which == "dyn" else self.gparts
        out = []
        for base, unit in parts:
            t = base.copy()
            for j in range(1, 6):
                t += module_masses[j] * unit[j]
            out.append(t)
        return out

    def gravity_S(self, module_masses):
        base, unit = self.gS
        t = base.copy()
        for j in range(1, 6):
            t += module_masses[j] * unit[j]
        return t[0]

    def evaluate(self, selection):
        """selection: list of 6 dicts {motor, gearbox, brake}. Returns a full report."""
        cat, spec = self.catalog, self.spec
        mods = [module_of(cat, s["motor"], s["gearbox"], s["brake"]) for s in selection]
        masses = [m["mass"] for m in mods]
        tau = self.torques(masses)
        grav = self.torques(masses, which="grav")
        gS = self.gravity_S(masses)
        kder = derate(spec)
        joints = []
        bus = [np.zeros(len(c["t"])) for c in self.cycles]
        for j, mod in enumerate(mods):
            gear, mot, brk = mod["gear"], mod["mot"], mod["brk"]
            N, eta = gear["ratio"], gear["efficiency"]
            met = joint_metrics(tau, self.cycles, j, mod, spec)
            for c, pe in enumerate(met.pop("peak_power_parts")):
                bus[c] = bus[c] + pe
            grav_peak = max(float(np.max(np.abs(g[:, j]))) for g in grav)
            grav_peak = max(grav_peak, abs(float(gS[j])))
            vals = {}
            # value, limit, sense ('le': value <= limit)
            vals["C1"] = (1.0 if mod["frame_ok"] else 0.0, 1.0, "eq")
            vals["C2"] = (float(mod["frame"]), None, "in")
            vals["C3"] = (met["peak_out"], gear["T_R_Nm"], "le")
            vals["C4"] = (mot["T_peak_Nm"] * N * eta, gear["T_M_Nm"], "le")
            vals["C5"] = (met["peak_motor"], mot["T_peak_Nm"], "le")
            vals["C6"] = (met["peak_in_rpm"], mot["n_max_rpm"], "le")
            vals["C7"] = (met["peak_in_rpm"], gear["n_in_max_rpm"], "le")
            vals["C8"] = (met["rms_motor"], mot["T_cont_Nm"] * kder, "le")
            vals["C9"] = (spec["brake_factor"] * grav_peak, brk["holding_Nm"] * N, "le")
            vals["C10"] = (met["L10_h"], spec["gear_life"]["required_hours"], "ge")
            vals["C11"] = (met["n_avg"], gear["n_avg_max_rpm"], "le")
            vals["C12"] = (met["T_avg"], gear["T_A_Nm"], "le")
            vals["C13"] = (None, spec["inertia_ratio_max"], "le")  # filled below
            joints.append({"module": mod, "metrics": met, "vals": vals, "grav_peak": grav_peak})
        # inertia ratio needs the mass-matrix diagonal with these module masses
        Mmax = np.zeros(6)
        for cyc in self.cycles:
            Mmax = np.maximum(Mmax, mass_matrix_diag(self.arm, spec, cyc, masses).max(axis=0))
        for j, J in enumerate(joints):
            N = J["module"]["gear"]["ratio"]
            J["vals"]["C13"] = (float(Mmax[j] / (N ** 2 * J["module"]["J_in"])), spec["inertia_ratio_max"], "le")
        # global
        arm_mass = self.structure_mass + sum(masses)
        bus_peak = max(float(np.max(b)) for b in bus)
        dq = np.array([gS[j] / joints[j]["module"]["gear"]["stiffness_Nm_rad"] for j in range(6)])
        defl = float(np.linalg.norm(self.Jv @ dq)) * 1000.0
        glob = {
            "G1": (arm_mass, spec["arm_mass_max_kg"], "le"),
            "G2": (bus_peak, spec["bus"]["voltage_V"] * spec["bus"]["current_max_A"], "le"),
            "G3": (defl, spec["tcp_deflection_max_mm"], "le"),
        }
        allowed = spec["allowed_frames"]
        checks = {}
        for j, J in enumerate(joints):
            for cid, (v, lim, sense) in J["vals"].items():
                if sense == "eq":
                    ok = v == lim
                elif sense == "in":
                    ok = int(v) in allowed[j]
                elif sense == "le":
                    ok = v <= lim
                else:
                    ok = v >= lim
                checks[(j + 1, cid)] = bool(ok)
        for gid, (v, lim, sense) in glob.items():
            checks[(0, gid)] = bool(v <= lim)
        cost = sum(m["cost"] for m in mods)
        return {"joints": joints, "global": glob, "checks": checks, "cost": cost,
                "masses": masses, "arm_mass": arm_mass}


def relative_margin(value, limit, sense):
    if sense == "le":
        return (limit - value) / limit
    if sense == "ge":
        return (value - limit) / limit
    return None


def governing(joint_report):
    best, bm = None, None
    for cid in MARGIN_IDS:
        v, lim, sense = joint_report["vals"][cid]
        m = relative_margin(v, lim, sense)
        if bm is None or m < bm:
            best, bm = cid, m
    return best, bm
