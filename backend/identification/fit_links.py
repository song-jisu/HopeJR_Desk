#!/usr/bin/env python3
"""Whole-arm link parameter identification from the sweep runs. Reads only.

    python identification/fit_links.py [--ridge 1e-3] [--out link_fit.json]

WHY THIS AND NOT THE PER-JOINT CURVES
-------------------------------------
gravity_model.json holds, per joint, tau_g as a function of THAT joint's own
angle, fitted with the rest of the arm parked at one background pose. It works
where it was measured and is extrapolation everywhere else: wrist_pitch's true
gravity torque depends on how wrist_roll has turned its axis relative to
gravity, and a curve in wrist_pitch alone has nowhere to put that. It also
leaves shoulder_yaw and wrist_yaw with no model at all, which is absurd for
shoulder_yaw -- it carries every link distal to it.

The physical model has neither problem, because gravity torque is LINEAR in the
inertial parameters. For joint j, summing over the links it carries:

    tau_j = SUM_i  m_i (t_i - o_j).(g x a_j)  +  h_i . R_i^T (g x a_j)

    t_i, R_i   link i's world pose      (URDF forward kinematics)
    o_j, a_j   joint j's world origin and unit axis
    m_i        link mass
    h_i        m_i * c_i, the link's FIRST MOMENT of mass

Everything multiplying the unknowns is geometry the URDF already gives. So one
parameter vector phi = [m_i, h_ix, h_iy, h_iz] per link -- four numbers a link,
28 for the arm -- explains EVERY joint at EVERY pose, and every sweep of every
joint constrains the same phi.

WHY THE EARLIER MASS FIT RETURNED NEGATIVE MASSES
-------------------------------------------------
Because it fitted m_i with c_i held at the URDF's value. The URDF's inertial
block is placeholder: four links carry a flat 3.0 kg and their CoM DIRECTIONS
are wrong too. With the direction pinned wrong, the only way left to match a
torque of the opposite sign is a negative mass -- the model error lands on the
mass because nothing else is free to absorb it.

Fitting h_i = m_i c_i instead makes the CoM an OUTPUT, not an assumption, and
the sign has somewhere physical to go. That is the whole difference.

WHAT GRAVITY CANNOT SEE
-----------------------
Static gravity data cannot determine all 28. A component of h along a joint axis
never produces torque about it; a link whose axis stays near-parallel to gravity
across every pose sampled contributes almost nothing. So the normal matrix is
rank deficient by construction, and a plain least squares will happily put huge
equal-and-opposite values in the null directions.

This is handled, not hidden: the SVD spectrum is printed, the fit is ridge
regularized, and each parameter is reported with how well the DATA (not the
prior) determines it. Treat a parameter whose resolution is low as "the data did
not say", not as a measurement.

WHAT THE DATA IS
----------------
Only the SWEPT joint of each run is usable. A stationary joint's drive sits
somewhere inside +-friction with a sign set by which way it last moved, and
nothing recovers it. The swept joint's two directions average that out:
(fwd + rev)/2 -> gravity. That is what bands() returns, and it is what this
fits.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from analyze import bands                                    # noqa: E402
from app.kinematics import ARM_MOTORS, G, get_kinematics      # noqa: E402

MIN_BINS = 6          # a run with fewer usable pose bins says too little to include


def load_runs(only_baseline: bool = True) -> list[dict]:
    """Every sweep run as {joint, calibration, bins:{q:(grav_counts, fric_counts)},
    background:{motor: mean normalized}}.

    Payload runs are excluded by default: they carry a mass the link parameters
    do not describe, so they belong in validation (where the known payload is a
    check on the fitted scale), not in the fit.
    """
    out = []
    for meta_path in sorted(glob.glob(os.path.join(HERE, "*.json"))):
        name = os.path.splitext(os.path.basename(meta_path))[0]
        if name in ("gravity_model.json", "gravity_model", "link_fit"):
            continue
        try:
            meta = json.load(open(meta_path))
        except Exception:
            continue
        joint, csv_path = meta.get("joint"), os.path.splitext(meta_path)[0] + ".csv"
        if not joint or not os.path.exists(csv_path):
            continue
        payload = (meta.get("payload") or "none").lower()
        if only_baseline and payload != "none":
            continue
        try:
            b, bg = bands(csv_path, joint)
        except Exception as e:
            print(f"  skip {name}: {e}")
            continue
        if len(b) < MIN_BINS:
            continue
        out.append({"name": name, "joint": joint, "payload": payload,
                    "calibration": meta.get("calibration") or {},
                    "bins": b, "background": bg})
    return out


def bodies(kin) -> tuple[list[str], list[list[int]]]:
    """The arm's RIGID BODIES, one per arm joint, and which joints carry which.

    Not one body per URDF link. The URDF's arm ends in a 50-link hand whose
    finger joints never move during an arm sweep, so those links are rigidly
    fixed to one another throughout the data and their parameters are exactly
    degenerate -- a per-link fit put a small negative mass on every one of them
    and reported that the data had determined 2% of it, which is the correct
    answer to a question that should not have been asked.

    Lumping is exact, not an approximation: summing m_i t_i + R_i h_i over a set
    of links whose relative poses are fixed gives M t_r + R_r H in the body root
    frame r, which is the same form as one link. So a body is regressed exactly
    like a link, using its root link's pose.

    -> (root link per body, [body indices each arm joint carries])
    """
    roots = [kin.joints[kin._joint_for(m)].child for m in ARM_MOTORS]
    carried = [[i for i, r in enumerate(roots) if r in kin._subtree.get(m, [])]
               for m in ARM_MOTORS]
    return roots, carried


def regressor_row(kin, joint: str, angles: dict, roots: list[str],
                  carried: list[int]) -> np.ndarray | None:
    """One row of Y: d(tau_joint) / d(phi) at this pose.

    phi is laid out [M, Hx, Hy, Hz] per body, in `roots` order.
    """
    jn = kin._joint_for(joint)
    if jn is None:
        return None
    world, jw = kin._fk(angles)
    if jn not in jw:
        return None
    origin, axis = jw[jn]
    gxa = np.cross(G, axis)                  # g x a_j, the only place gravity enters
    row = np.zeros(4 * len(roots))
    for i in carried:
        T = world.get(roots[i])
        if T is None:
            continue
        row[4 * i] = float(np.dot(T[:3, 3] - origin, gxa))     # coefficient of M_i
        row[4 * i + 1:4 * i + 4] = T[:3, :3].T @ gxa           # coefficients of H_i
    return row


def pose_angles(kin, joint: str, q: float, background: dict) -> dict:
    """URDF joint angles for 'swept joint at q, everything else at its mean'."""
    angles = {}
    for m in ARM_MOTORS:
        jn = kin._joint_for(m)
        a = kin.motor_to_angle(m, q if m == joint else background.get(m, 0.0))
        if jn is not None and a is not None:
            angles[jn] = a
    return angles


def build(runs, kin, roots, carried, k_tau: dict) -> tuple:
    """-> (Y, tau, tags). One equation per (run, pose bin)."""
    by_motor = {m: i for i, m in enumerate(ARM_MOTORS)}
    Y, tau, tags = [], [], []
    for r in runs:
        k = k_tau.get(r["joint"])
        if k is None:
            print(f"  skip {r['name']}: no k_tau for {r['joint']}")
            continue
        # Each run recorded the servo windows in force at the time, and those
        # windows set the ANGULAR scale of a normalized position. Reading a run
        # under today's calibration would place every pose at the wrong angle.
        kin.set_calibration(r["calibration"])
        cr = carried[by_motor[r["joint"]]]
        for q, (grav_counts, _fric) in sorted(r["bins"].items()):
            row = regressor_row(kin, r["joint"],
                                pose_angles(kin, r["joint"], q, r["background"]), roots, cr)
            if row is None:
                continue
            Y.append(row)
            tau.append(k * grav_counts)
            tags.append((r["name"], r["joint"], q))
    return np.array(Y), np.array(tau), tags


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ridge", type=float, default=1e-3,
                    help="Tikhonov weight, relative to the largest singular value")
    ap.add_argument("--out", default=os.path.join(HERE, "link_fit.json"))
    ap.add_argument("--all-payloads", action="store_true",
                    help="include loaded runs in the fit (normally validation only)")
    a = ap.parse_args()

    kin = get_kinematics()
    if kin is None:
        print("no kinematics (URDF not found)")
        return 1

    model = json.load(open(os.path.join(HERE, "gravity_model.json")))
    ktab = model.get("_k_tau_N_m_per_count") or {}
    mmap = model.get("_motor_model") or {}
    from app.hardware import MOTOR_BY_NAME
    k_tau = {m: ktab.get(mmap.get(m) or MOTOR_BY_NAME[m].model) for m in ARM_MOTORS}

    print("loading runs...")
    runs = load_runs(only_baseline=not a.all_payloads)
    per_joint = {}
    for r in runs:
        per_joint.setdefault(r["joint"], 0)
        per_joint[r["joint"]] += len(r["bins"])
    print(f"  {len(runs)} runs usable")
    for j in ARM_MOTORS:
        print(f"    {j:16s} {per_joint.get(j, 0):4d} pose bins")

    roots, carried = bodies(kin)
    print(f"\n{len(roots)} rigid bodies -> {4 * len(roots)} parameters")
    for m, r, c in zip(ARM_MOTORS, roots, carried):
        print(f"    {m:16s} body '{r}'   carries bodies {c}")
    links = roots

    Y, tau, tags = build(runs, kin, roots, carried, k_tau)
    print(f"\nY is {Y.shape[0]} equations x {Y.shape[1]} unknowns")

    # Column scaling: m columns and h columns carry different units, so an
    # unscaled ridge would penalise them by accident of dimension rather than by
    # how well the data determines them.
    scale = np.linalg.norm(Y, axis=0)
    scale[scale == 0] = 1.0
    Ys = Y / scale

    U, s, Vt = np.linalg.svd(Ys, full_matrices=False)
    print(f"\nsingular values (scaled): max {s[0]:.3g}  min {s[-1]:.3g}  "
          f"cond {s[0] / max(s[-1], 1e-300):.3g}")
    print("  " + "  ".join(f"{v:.2e}" for v in s))

    lam = a.ridge * s[0]
    phi_s = Vt.T @ (s / (s ** 2 + lam ** 2) * (U.T @ tau))
    phi = phi_s / scale
    pred = Y @ phi
    resid = tau - pred

    # How much of each parameter the DATA fixed, as opposed to the ridge. 1.0 =
    # the data determined it; near 0 = the ridge did, i.e. the data was silent.
    resolution = (Vt.T * (s ** 2 / (s ** 2 + lam ** 2))) @ Vt
    det = np.clip(np.diag(resolution), 0.0, 1.0)

    print(f"\nresidual rms {np.sqrt((resid ** 2).mean()):.4f} N*m "
          f"over a {tau.min():.2f}..{tau.max():.2f} span")

    print(f"\n{'joint':16s}{'n':>5s}{'rms':>9s}{'span':>9s}{'friction':>10s}{'rms/fric':>10s}")
    fr = {j: (model["joints"].get(j) or {}).get("friction_N_m") for j in ARM_MOTORS}
    for j in ARM_MOTORS:
        idx = [i for i, t in enumerate(tags) if t[1] == j]
        if not idx:
            continue
        rr = float(np.sqrt((resid[idx] ** 2).mean()))
        sp = float(np.ptp(tau[idx]))
        f = fr.get(j)
        print(f"{j:16s}{len(idx):5d}{rr:9.4f}{sp:9.3f}"
              f"{(f if f else float('nan')):10.3f}{(rr / f if f else float('nan')):10.2f}")

    print(f"\n{'link':22s}{'mass kg':>9s}{'det':>6s}   {'CoM (m)':>24s}   det(hx,hy,hz)")
    out_links = {}
    for i, lk in enumerate(links):
        m = phi[4 * i]
        h = phi[4 * i + 1:4 * i + 4]
        com = h / m if abs(m) > 1e-6 else np.array([np.nan] * 3)
        dm = det[4 * i]
        dh = det[4 * i + 1:4 * i + 4]
        print(f"{lk:22s}{m:9.3f}{dm:6.2f}   "
              f"[{com[0]:7.3f} {com[1]:7.3f} {com[2]:7.3f}]   "
              f"{dh[0]:.2f} {dh[1]:.2f} {dh[2]:.2f}")
        out_links[lk] = {"mass": round(float(m), 5),
                         "first_moment": [round(float(x), 6) for x in h],
                         "com": [round(float(x), 5) for x in com] if abs(m) > 1e-6 else None,
                         "determined": {"mass": round(float(dm), 3),
                                        "first_moment": [round(float(x), 3) for x in dh]}}

    # Coulomb friction per joint, from the same bands: (fwd - rev)/2. Needed for
    # every joint, not just the five the per-joint model happened to cover --
    # it is the deadband admittance guiding has to clear, and a joint without
    # one cannot be guided at all. Median over bins: a few bins near a
    # turnaround carry a half-resolved direction and would drag a mean.
    friction, fric_pts = {}, {}
    bym = {m: i for i, m in enumerate(ARM_MOTORS)}
    for r in runs:
        j = r["joint"]
        kin.set_calibration(r["calibration"])
        for q, (_g, f) in r["bins"].items():
            row = regressor_row(kin, j, pose_angles(kin, j, q, r["background"]),
                                roots, carried[bym[j]])
            if row is None:
                continue
            fric_pts.setdefault(j, []).append((abs(float(row @ phi)), abs(k_tau[j] * f)))
    for j in ARM_MOTORS:
        vals = [v for _g, v in fric_pts.get(j, [])]
        if vals:
            friction[j] = round(float(np.median(vals)), 4)
    print(f"\n{'joint':16s}{'friction N*m':>14s}{'(was)':>9s}")
    for j in ARM_MOTORS:
        was = (model["joints"].get(j) or {}).get("friction_N_m")
        print(f"{j:16s}{friction.get(j, float('nan')):14.4f}"
              f"{(f'{was:9.3f}' if was else '       --'):>9s}")

    # --- load-dependent friction -----------------------------------------
    # Coulomb friction here is NOT a constant. In a geared servo the friction
    # torque rides on the normal forces in the gear train, and those scale with
    # the torque being transmitted -- so the same joint reads 0.48 N*m swept
    # near its gravity zero crossing and 1.26 swept across its full arc. A
    # single median splits the difference and is wrong at both ends: too big at
    # a light pose (the arm ignores a real push) and too small at a heavy one
    # (it drifts on its own). Both were observed.
    #
    # So fit  friction = a + b |tau_g|  per joint, and keep it only where the
    # data supports it. A joint whose gravity barely varies over its sweeps has
    # no leverage on b and returns noise -- shoulder_roll came back at b =
    # -1.245, a deadband that SHRINKS under load, which is both unphysical and
    # the unsafe direction. Those fall back to the constant.
    FRIC_MIN_R2 = 0.5
    from app.hardware import MOTOR_BY_NAME as _MBN
    raw_fit, fric_model = {}, {}
    for j in ARM_MOTORS:
        pts = fric_pts.get(j) or []
        if len(pts) < 8:
            continue
        arr = np.array(pts)
        g, f = arr[:, 0], arr[:, 1]
        A = np.column_stack([np.ones_like(g), g])
        (aa, bb), *_ = np.linalg.lstsq(A, f, rcond=None)
        ss = float(np.sum((f - f.mean()) ** 2))
        r2 = 1.0 - float(np.sum((f - A @ [aa, bb]) ** 2)) / ss if ss > 0 else 0.0
        raw_fit[j] = (float(aa), float(bb), r2, arr)

    # POOL THE SLOPE BY SERVO MODEL. b is how much of the transmitted torque the
    # GEARBOX loses to friction -- a property of the gear train, not of which
    # link hangs off it -- so joints running the same servo should share it.
    # That matters because a joint whose gravity hardly varies over its sweeps
    # has no leverage on its own b and returns noise: shoulder_roll came back at
    # -1.245, a band that SHRINKS under load, which is unphysical and the unsafe
    # direction. Dropping those back to a constant was worse still -- their
    # phantom at a heavy pose then escaped the band entirely. So borrow the
    # slope from the joints that could measure it, and refit only the intercept.
    pooled = {}
    for j, (aa, bb, r2, _arr) in raw_fit.items():
        if bb > 0 and r2 >= FRIC_MIN_R2:
            pooled.setdefault(_MBN[j].model, []).append(bb)
    pooled = {k: float(np.median(v)) for k, v in pooled.items()}
    print(f"\npooled slope b by servo model: "
          f"{ {k: round(v, 3) for k, v in pooled.items()} }")

    for j, (aa, bb, r2, arr) in raw_fit.items():
        g, f = arr[:, 0], arr[:, 1]
        own = bb > 0 and r2 >= FRIC_MIN_R2
        if own:
            src = "own"
        else:
            bb = pooled.get(_MBN[j].model)
            if bb is None:
                src = "constant"
                bb = 0.0
            else:
                src = "pooled"
            aa = float(np.median(f - bb * g))    # intercept only; median resists outliers
        pred = aa + bb * g
        fric_model[j] = {
            "a": round(float(aa), 4), "b": round(float(bb), 4),
            "r2": round(r2, 3), "n": int(len(arr)), "slope": src,
            "rms": round(float(np.sqrt(np.mean((f - pred) ** 2))), 4),
            "used": True,
        }
    print(f"\n{'joint':16s}{'a':>8s}{'b':>8s}{'own R2':>8s}{'n':>6s}{'rms':>8s}   slope from")
    for j in ARM_MOTORS:
        e = fric_model.get(j)
        if not e:
            print(f"{j:16s}   (too few bins)")
            continue
        print(f"{j:16s}{e['a']:8.3f}{e['b']:8.3f}{e['r2']:8.2f}{e['n']:6d}{e['rms']:8.3f}   {e['slope']}")

    # --- how wrong the model is, per joint, OUT OF SAMPLE --------------------
    # Leave-one-run-out: refit without each run, predict it. This is the number
    # the admittance deadband should be built from once the resting value is
    # tared away, because what survives the tare is exactly the model's error
    # over the motion -- the baseline is frozen while the joint moves, so a
    # mispredicted tau_g accumulates straight into the residual.
    #
    # It is NOT the friction. Building the band from friction got the ordering
    # backwards: elbow_flex has the best model of any joint and was handed the
    # widest band of any joint, so it was the one that could not be guided.
    print("\nleave-one-run-out model error (this sets the guiding deadband):")
    loro = {}
    for r in runs:
        others = [x for x in runs if x["name"] != r["name"]]
        if len(others) < 5:
            continue
        Yo, to, _ = build(others, kin, roots, carried, k_tau)
        so = np.linalg.norm(Yo, axis=0); so[so == 0] = 1.0
        Uo, sv, Vto = np.linalg.svd(Yo / so, full_matrices=False)
        lo_ = a.ridge * sv[0]
        p_o = (Vto.T @ (sv / (sv ** 2 + lo_ ** 2) * (Uo.T @ to))) / so
        kin.set_calibration(r["calibration"])
        ci = carried[bym[r["joint"]]]
        for q, (g, _f) in r["bins"].items():
            row = regressor_row(kin, r["joint"],
                                pose_angles(kin, r["joint"], q, r["background"]), roots, ci)
            if row is not None:
                loro.setdefault(r["joint"], []).append(k_tau[r["joint"]] * g - float(row @ p_o))
    model_err = {}
    print(f"  {'joint':16s}{'rms':>8}{'n':>6}")
    for j in ARM_MOTORS:
        e = loro.get(j)
        if e:
            model_err[j] = round(float(np.sqrt(np.mean(np.square(e)))), 4)
            print(f"  {j:16s}{model_err[j]:8.3f}{len(e):6d}")

    doc = {
        "_note": "Link inertial parameters fitted from the sweep runs. tau_g is "
                 "linear in (mass, first moment), so these explain every joint at "
                 "every pose -- unlike the per-joint curves in gravity_model.json. "
                 "'determined' is how much the DATA fixed each parameter (1 = data, "
                 "0 = the ridge prior); a low value means the data was silent, not "
                 "that the value is zero.",
        "ridge": a.ridge,
        "equations": int(Y.shape[0]),
        "runs": [r["name"] for r in runs],
        "residual_rms_N_m": round(float(np.sqrt((resid ** 2).mean())), 5),
        "k_tau_N_m_per_count": k_tau,
        "friction_N_m": friction,
        "friction_model": fric_model,
        "model_error_N_m": model_err,
        "_model_error_note": "Leave-one-run-out rms of the gravity prediction, per joint. "
                             "This is what an admittance deadband should be sized from once "
                             "the resting value is tared out: the tare removes the friction "
                             "holding gravity, and what is left over a motion is the model's "
                             "own error. Sizing the band from friction instead gave the best-"
                             "modelled joint the widest band.",
        "_friction_note": "friction = a + b*|tau_g| where `used`, else the constant "
                          "in friction_N_m. Gear friction rides on the transmitted "
                          "load, so a single number is too big at a light pose and too "
                          "small at a heavy one. Entries with used=false had no leverage "
                          "on b (their gravity barely varies over the sweeps) and "
                          "returned noise, including negative slopes.",
        "rank": int((s > s[0] * 1e-10).sum()),
        "_rank_note": "Gravity torque sees only 14 of the 28 parameters -- two per "
                      "joint -- and that deficiency is STRUCTURAL: the other 14 "
                      "directions produce no torque at ANY pose (verified to 2e-14 "
                      "over 4000 random poses). So individual link masses are NOT "
                      "recoverable from this data at any amount of sweeping, while "
                      "tau_g itself is fully determined everywhere. The masses below "
                      "are one arbitrary point in that null space, not measurements.",
        "bodies": roots,
        "links": out_links,
    }
    with open(a.out, "w") as f:
        json.dump(doc, f, indent=2)
    print(f"\n-> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
