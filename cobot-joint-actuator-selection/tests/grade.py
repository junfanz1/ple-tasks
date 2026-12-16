#!/usr/bin/env python3
"""Grader for the Project Heron joint-actuator selection task.

Reads the agent's deliverables, recomputes every demand from the selected part
numbers with the reference dynamics (cobot_model.py), and scores the design as
    s = 0.4 * p + 0.6 * G * O'
where p is the fraction of checks met, G = 1 only if every hard (safety and
feasibility) constraint is met, and O' = clip((O - O_naive) / (1 - O_naive), 0, 1)
with O = C_min / C_design (C_min: certified minimum cost of a design meeting all
hard constraints; O_naive: the same ratio for an unoptimised compliant baseline).
Numbers the agent reports are never used to decide feasibility; they are only
compared with the recomputed values in the documentation checks.

Writes reward.txt (the score) and grade.json (every check) to --out.
"""
import argparse
import csv
import json
import os
import re
import sys
import traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cobot_model as cm  # noqa: E402

REPORT_FIELDS = {
    # column: (metric key, relative tolerance, absolute tolerance)
    "peak_output_torque_Nm": ("peak_out", 0.02, 0.5),
    "rms_motor_torque_Nm": ("rms_motor", 0.02, 0.005),
    "peak_input_speed_rpm": ("peak_in_rpm", 0.02, 10.0),
}
SEL_COLUMNS = ["joint", "motor_id", "gearbox_id", "brake_id", "peak_output_torque_Nm",
               "rms_motor_torque_Nm", "peak_input_speed_rpm", "governing_constraint"]
REG_COLUMNS = ["joint", "constraint_id", "value", "limit", "pass"]
MARGIN_TIE = 0.005       # governing constraint: accept any within 0.5 points of the smallest margin
FLAG_TIE = 0.005         # register flags: accept either answer within 0.5 % of the limit
JOINT_IDS = cm.HARD_JOINT + cm.SOFT_JOINT
GLOBAL_IDS = ["G1", "G2", "G3"]


def read_csv(path):
    with open(path, newline="", encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    return [{(k or "").strip(): (v or "").strip() for k, v in r.items()} for r in rows]


def parse_flag(s):
    s = str(s).strip().lower()
    if s in ("true", "yes", "y", "1", "pass", "passed", "ok", "t"):
        return True
    if s in ("false", "no", "n", "0", "fail", "failed", "f"):
        return False
    return None


def parse_float(s):
    try:
        return float(str(s).replace(",", "").strip())
    except ValueError:
        return None


def close(reported, truth, rel, absol):
    return reported is not None and abs(reported - truth) <= max(rel * abs(truth), absol)


def cid_of(text):
    m = re.search(r"\b([CG]\d{1,2})\b", str(text).upper())
    return m.group(1) if m else None


def numeric_margin(vals, cid):
    v, lim, sense = vals[cid]
    if sense in ("le", "ge") and v is not None and lim not in (None, 0):
        return cm.relative_margin(v, lim, sense)
    return None


def grade(deliverables, data):
    out = {"reward": 0.0, "checks": [], "summary": {}, "errors": []}
    arm = cm.parse_urdf(os.path.join(data, "arm.urdf"))
    spec = cm.load_json(os.path.join(data, "spec.json"))
    catalog = cm.load_json(os.path.join(data, "catalog.json"))
    bounds = cm.load_json(os.path.join(data, "bounds.json"))
    cycles = [cm.load_cycle(os.path.join(data, "duty_cycles", f)) for f in spec["cycles"]]

    # ---------------------------------------------------------------- selection (format gate)
    sel_path = os.path.join(deliverables, "selection.csv")
    if not os.path.isfile(sel_path):
        out["errors"].append("selection.csv not found")
        return out
    rows = read_csv(sel_path)
    missing = [c for c in SEL_COLUMNS if rows and c not in rows[0]]
    if not rows or missing:
        out["errors"].append(f"selection.csv: missing columns {missing}" if missing else "selection.csv is empty")
        return out
    by_joint = {}
    for r in rows:
        j = parse_float(r["joint"])
        if j is None or int(j) != j:
            out["errors"].append(f"selection.csv: bad joint value {r['joint']!r}")
            return out
        by_joint[int(j)] = r
    if sorted(by_joint) != [1, 2, 3, 4, 5, 6] or len(rows) != 6:
        out["errors"].append("selection.csv must have exactly one row for each joint 1..6")
        return out
    selection = []
    for j in range(1, 7):
        r = by_joint[j]
        ids = {"motor": r["motor_id"], "gearbox": r["gearbox_id"], "brake": r["brake_id"]}
        for kind, key in (("motor", "motors"), ("gearbox", "gearboxes"), ("brake", "brakes")):
            if ids[kind] not in catalog[key]:
                out["errors"].append(f"joint {j}: unknown {kind} part number {ids[kind]!r}")
                return out
        selection.append(ids)

    # ---------------------------------------------------------------- design evaluation
    model = cm.Model(arm, spec, catalog, cycles)
    rep = model.evaluate(selection)
    checks = out["checks"]
    for (j, cid), ok in sorted(rep["checks"].items(), key=lambda kv: (kv[0][0] == 0, kv[0][0], int(kv[0][1][1:]))):
        if j == 0:
            v, lim, sense = rep["global"][cid]
            kind = "hard" if cid in ("G1", "G2") else "soft"
        else:
            v, lim, sense = rep["joints"][j - 1]["vals"][cid]
            kind = "hard" if cid in cm.HARD_JOINT else "soft"
        checks.append({"joint": j if j else "arm", "id": cid, "name": cm.CONSTRAINT_NAMES[cid], "kind": kind,
                       "passed": bool(ok), "value": v, "limit": lim if not isinstance(lim, list) else None})

    # ---------------------------------------------------------------- documentation checks
    reg_path = os.path.join(deliverables, "constraint_register.csv")
    reg = None
    if os.path.isfile(reg_path):
        try:
            reg = read_csv(reg_path)
            if reg and any(c not in reg[0] for c in REG_COLUMNS):
                out["errors"].append("constraint_register.csv: missing columns")
                reg = None
        except Exception as exc:  # unreadable register: its checks fail
            out["errors"].append(f"constraint_register.csv unreadable: {exc}")
            reg = None
    reg_map = {}
    for r in reg or []:
        jtxt = r["joint"].strip().lower()
        jkey = "arm" if jtxt in ("arm", "all", "global", "0", "") else (int(parse_float(jtxt)) if parse_float(jtxt) else None)
        cid = cid_of(r["constraint_id"])
        if jkey is not None and cid:
            reg_map[(jkey, cid)] = parse_flag(r["pass"])

    def flag_ok(jkey, cid, truth, margin):
        f = reg_map.get((jkey, cid))
        if f is None:
            return False
        if margin is not None and abs(margin) <= FLAG_TIE:
            return True
        return f == truth

    for j in range(1, 7):
        J = rep["joints"][j - 1]
        met = J["metrics"]
        r = by_joint[j]
        for col, (key, rel, absol) in REPORT_FIELDS.items():
            ok = close(parse_float(r[col]), met[key], rel, absol)
            checks.append({"joint": j, "id": "D:" + col, "kind": "doc", "passed": ok,
                           "value": parse_float(r[col]), "limit": met[key]})
        gov, gmar = cm.governing(J)
        rep_gov = cid_of(r["governing_constraint"])
        ok = rep_gov == gov
        if not ok and rep_gov in cm.MARGIN_IDS:
            m = numeric_margin(J["vals"], rep_gov)
            ok = m is not None and m - gmar <= MARGIN_TIE
        checks.append({"joint": j, "id": "D:governing_constraint", "kind": "doc", "passed": bool(ok),
                       "value": rep_gov, "limit": gov})
        okreg = reg is not None and all(
            flag_ok(j, cid, rep["checks"][(j, cid)], numeric_margin(J["vals"], cid)) for cid in JOINT_IDS)
        checks.append({"joint": j, "id": "D:register_flags", "kind": "doc", "passed": bool(okreg),
                       "value": None, "limit": None})
    okreg = reg is not None and all(
        flag_ok("arm", gid, rep["checks"][(0, gid)], numeric_margin(rep["global"], gid)) for gid in GLOBAL_IDS)
    checks.append({"joint": "arm", "id": "D:register_flags", "kind": "doc", "passed": bool(okreg),
                   "value": None, "limit": None})
    basis = os.path.join(deliverables, "design_basis.md")
    words = 0
    if os.path.isfile(basis):
        with open(basis, encoding="utf-8", errors="replace") as fh:
            words = len(fh.read().split())
    checks.append({"joint": "arm", "id": "D:design_basis", "kind": "doc", "passed": words >= 150,
                   "value": words, "limit": 150})

    # ---------------------------------------------------------------- score
    n_pass = sum(c["passed"] for c in checks)
    p = n_pass / len(checks)
    G = all(c["passed"] for c in checks if c["kind"] == "hard")
    cost = float(rep["cost"])
    c_min = float(bounds["certified_min_cost_usd"])
    c_naive = float(bounds["naive_baseline_cost_usd"])
    O = min(1.0, c_min / cost)
    O_naive = c_min / c_naive
    O_prime = min(1.0, max(0.0, (O - O_naive) / (1.0 - O_naive)))
    s = 0.4 * p + 0.6 * (1.0 if G else 0.0) * O_prime
    out["reward"] = round(s, 6)
    out["summary"] = {
        "p": p, "checks_passed": n_pass, "checks_total": len(checks), "G": int(G),
        "hard_failed": [f"J{c['joint']}:{c['id']}" for c in checks if c["kind"] == "hard" and not c["passed"]],
        "design_cost_usd": cost, "certified_min_cost_usd": c_min, "naive_baseline_cost_usd": c_naive,
        "O": O, "O_naive": O_naive, "O_prime": O_prime, "arm_mass_kg": rep["arm_mass"],
        "selection": selection,
    }
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deliverables", default="/app/output")
    ap.add_argument("--data", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "data"))
    ap.add_argument("--out", default="/logs/verifier")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    try:
        res = grade(a.deliverables, a.data)
    except Exception:
        res = {"reward": 0.0, "errors": ["grader exception", traceback.format_exc()], "checks": [], "summary": {}}
    with open(os.path.join(a.out, "grade.json"), "w") as fh:
        json.dump(res, fh, indent=1, default=lambda o: None if o != o else str(o))
    with open(os.path.join(a.out, "reward.txt"), "w") as fh:
        fh.write(f"{res['reward']:.6f}\n")
    sm = res.get("summary", {})
    print(f"reward {res['reward']:.4f}")
    if sm:
        print(f"p {sm['p']:.3f} ({sm['checks_passed']}/{sm['checks_total']})  G {sm['G']}  "
              f"cost {sm['design_cost_usd']:.0f} (min {sm['certified_min_cost_usd']:.0f}, "
              f"naive {sm['naive_baseline_cost_usd']:.0f})  O' {sm['O_prime']:.3f}")
        if sm["hard_failed"]:
            print("hard constraints failed:", ", ".join(sm["hard_failed"]))
    for e in res.get("errors", []):
        print("error:", e.splitlines()[-1] if e else e)


if __name__ == "__main__":
    main()
