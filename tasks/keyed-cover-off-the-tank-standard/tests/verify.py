#!/usr/bin/env python3
"""Verifier of keyed-cover-off-the-tank: judges the recorded live episode from its files, with no learned judge
and nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py)
calls verify(record_dir) on the record the robot service wrote.

Success = the cast access cover is OFF the tank (its centre well outside the rebate), lying FLAT and FULLY on the
grey bench mat and resting on it, RELEASED (no robot/tool contact above 0.5 N) and STILL - stillness measured from
pose finite differences of the 30 Hz log, never from PhysX velocity read-back - held for the last >= 1 s, with the
cover never having touched the floor, CARRIED WITHOUT PITCHING (<= 5 deg about the axis perpendicular to the lift
axis, over the carry window - the one predicate that reads the mechanism and not the end state; see the long note
beside it), plus two one-sided damage caps (median of 3 consecutive 30 Hz samples, i.e. a 0.1 s window, never an
instantaneous reading and never a two-sided band) and physics integrity.

Stages (in order, each a state of the world): cover out of the rebate (its underside up to the tank's top
face, i.e. an 18.0 mm top-face rise, so the undercut engagement carried it the whole depth of the rebate), cover clear of the tank (centre outside the rebate
footprint by the final margin), cover on the mat (inside the mat, resting on it, flat), done.

usage: python3 verify.py <episode_dir>   (exit code 0 = success, 1 = failure)
"""
import json, math, sys
from pathlib import Path
import numpy as np

TOL = {
    "off_tank_margin_mm": 60.0,      # cover centre must clear the rebate footprint by this much
    "on_mat_margin_mm": 5.0,         # every plate corner inside the mat rectangle by this much
    "rest_low_mm": -0.5,             # lowest cover point relative to the mat top face
    "rest_high_mm": 2.0,
    "flat_deg": 5.0,
    "still_lin_mm_s": 1.0,           # from pose finite differences
    "still_ang_deg_s": 2.0,
    "contact_eps_N": 0.5,            # speculative contacts below this are not contacts
    "release_clear_mm": 25.0,        # TCP clear of the cover's bounding box
    "hold_s": 1.0,                   # of the platform's 2.0 s post-finish hold, which live.py:264 makes conditional
    "carry_pitch_max_deg": 5.0,      # pitch about the axis perpendicular to the lift axis, over the carry window
    "fixture_force_cap_N": 150.0,    # one-sided damage cap, median of 3 consecutive 30 Hz samples
    "plate_force_cap_N": 60.0,
    "median_window": 3,
    "out_of_rebate_mm": 18.0,        # stage 1. cover_above_tank_mm is the TOP-FACE rise (scene.py extra_state);
                                     # the cover is 18.0 mm tall in an 18 mm rebate, so this is exactly the rise at
                                     # which its underside reaches the tank's top face. At 10 mm it is still 8 mm in.
}
STAGES = ["cover out of the rebate", "cover clear of the tank", "cover on the mat", "done"]
# Static fixtures the cover must not be driven into hard: the machined rebate and top plate (prying the cover out
# one-sided grinds it against the rebate wall) and the bench / mat / floor (dropping it).
FIXTURES = ["tank_plate", "tank", "mat", "bench", "floor"]
PARTS = ["cover"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    return math.degrees(math.acos(max(-1., min(1., R(q)[2, 2]))))


def carry_attitude(rows, spec):
    """Split the carried tilt into ROLL about the keyway line and PITCH about the perpendicular horizontal axis.

    The scalar tilt cannot tell the two apart, and they are different claims about the mechanism: pitch is the mode a
    pair of engagement points is supposed to constrain (both points move vertically, in opposite directions, so the
    lips stop it), roll about the line THROUGH the two points is the mode they cannot constrain (neither point moves
    vertically at all). With R the cover's local-to-world rotation and n = R z_local its normal, a rotation by theta
    about the horizontal keyway direction k sends z to z cos + (k x z) sin, so n . (k x z) = sin theta; a rotation by
    phi about the perpendicular horizontal axis z x k sends z to z cos + k sin, so n . k = sin phi. The two
    signatures are orthogonal, so this separates either pure mode exactly and a mix to second order.
    """
    e = np.array([1.0, 0.0, 0.0]) if spec["cover"]["lift_axis"] == "x" else np.array([0.0, 1.0, 0.0])
    z = np.array([0.0, 0.0, 1.0])
    roll, pitch = [], []
    for r in rows:
        Rm = R(r["parts"]["cover"]["quat_wxyz"])
        n = Rm @ z
        k = Rm @ e; k[2] = 0.0
        nk = float(np.linalg.norm(k))
        if nk < 1e-9:
            continue
        k /= nk
        roll.append(abs(math.degrees(math.asin(max(-1.0, min(1.0, float(np.dot(n, np.cross(k, z)))))))))
        pitch.append(abs(math.degrees(math.asin(max(-1.0, min(1.0, float(np.dot(n, k))))))))
    if not roll:
        return {}
    roll.sort(); pitch.sort()
    return {"carry_roll_about_keyway_median_deg": round(roll[len(roll) // 2], 3),
            "carry_roll_about_keyway_max_deg": round(roll[-1], 3),
            "carry_pitch_about_perp_median_deg": round(pitch[len(pitch) // 2], 3),
            "carry_pitch_about_perp_max_deg": round(pitch[-1], 3)}


def plate_corners(st, cv):
    """The eight corners of the cover's plate (its visible 240 x 240 x plate_t slab), world frame."""
    p = np.array(st["pos"], float); Rm = R(st["quat_wxyz"])
    h = cv["side"] / 2; zt = cv["height"] / 2; zb = zt - cv["plate_t"]
    return [p + Rm @ np.array([sx * h, sy * h, sz]) for sx in (-1, 1) for sy in (-1, 1) for sz in (zb, zt)]


def lowest_point(st, cv):
    """Lowest point of the whole cover (the underside rim rail / pocket bosses), world frame."""
    p = np.array(st["pos"], float); Rm = R(st["quat_wxyz"])
    h = cv["side"] / 2; zb = -cv["height"] / 2
    return min((p + Rm @ np.array([sx * h, sy * h, zb]))[2] for sx in (-1, 1) for sy in (-1, 1))


def _pair_force(row, a, b):
    """Total contact force this tick over every logged pair that mentions both `a` and `b`."""
    tot = 0.0
    for k, v in row.get("contacts", {}).items():
        if a in k and b in k and v["F"] > TOL["contact_eps_N"]:
            tot += float(v["F"])
    return tot


def _tool_force_on(row, target):
    tot = 0.0
    for k, v in row.get("contacts", {}).items():
        if target in k and ("tool:" in k or "robot:" in k) and v["F"] > TOL["contact_eps_N"]:
            tot += float(v["F"])
    return tot


def _median_cap(f):
    """Max over the episode of the median of `median_window` consecutive 30 Hz samples (a 0.1 s window).
    Never an instantaneous reading; the raw peak is kept as a diagnostic only."""
    w = TOL["median_window"]
    if len(f) < w:
        return (max(f) if f else 0.0), (max(f) if f else 0.0)
    med = [float(np.median(f[i:i + w])) for i in range(len(f) - w + 1)]
    return max(med), max(f)


def predicates_at(row, spec):
    cv = spec["cover"]; t = spec["tank"]; m = spec["mat"]
    st = row["parts"]["cover"]; c = np.array(st["pos"], float)
    out = {}
    tx, ty = t["center_xy"]; r2 = t["rebate"] / 2
    off = 1000.0 * (max(abs(c[0] - tx), abs(c[1] - ty)) - r2)
    out["cover_off_tank"] = {"ok": bool(off >= TOL["off_tank_margin_mm"]),
                             "centre_clear_of_rebate_mm": round(off, 2)}
    mx, my = m["center_xy"]; sx, sy = m["size"]
    cor = plate_corners(st, cv)
    inset = 1000.0 * min(min(sx / 2 - abs(p[0] - mx), sy / 2 - abs(p[1] - my)) for p in cor)
    out["cover_on_mat"] = {"ok": bool(inset >= TOL["on_mat_margin_mm"]), "worst_corner_inside_mat_mm": round(inset, 2)}
    dz = 1000.0 * (lowest_point(st, cv) - m["top_z"])
    out["cover_resting"] = {"ok": bool(TOL["rest_low_mm"] <= dz <= TOL["rest_high_mm"]),
                            "lowest_point_above_mat_mm": round(dz, 3)}
    td = tilt_deg(st["quat_wxyz"])
    out["cover_flat"] = {"ok": bool(td <= TOL["flat_deg"]), "tilt_deg": round(td, 3)}
    touch = sorted(k for k, v in row.get("contacts", {}).items()
                   if "cover" in k and ("tool:" in k or "robot:" in k) and v["F"] > TOL["contact_eps_N"])
    tcp = np.array(row["tcp"], float)
    Rm = R(st["quat_wxyz"]); loc = Rm.T @ (tcp - c)
    half = np.array([cv["side"] / 2, cv["side"] / 2, cv["height"] / 2])
    gap = 1000.0 * float(np.linalg.norm(np.maximum(np.abs(loc) - half, 0.0)))
    out["released"] = {"ok": bool(not touch and not row.get("vacuum") and not row.get("attached")
                                  and gap >= TOL["release_clear_mm"]),
                       "tool_contacts": touch, "tcp_clear_of_cover_mm": round(gap, 2)}
    lin, ang = row.get("_fd_lin", 0.0), row.get("_fd_ang", 0.0)
    out["still"] = {"ok": bool(lin < TOL["still_lin_mm_s"] and ang < TOL["still_ang_deg_s"]),
                    "max_lin_mm_s": round(float(lin), 4), "max_ang_deg_s": round(float(ang), 4)}
    return out


CORE = ["cover_off_tank", "cover_on_mat", "cover_resting", "cover_flat", "released", "still"]


def stages_of(trace, spec, success):
    """The ordered states of the world, each timed at its first sample at or after the previous stage's, so the
    list is monotone and no later stage can be credited before an earlier one."""
    conds = [
        lambda r: r.get("cover_above_tank_mm", 0.0) >= TOL["out_of_rebate_mm"],
        lambda r: predicates_at(r, spec)["cover_off_tank"]["ok"],
        lambda r: all(predicates_at(r, spec)[k]["ok"] for k in ("cover_on_mat", "cover_resting", "cover_flat")),
    ]
    out, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        out.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    done = bool(success and t_prev is not None)
    out.append({"name": "done", "ok": done, "t": trace[-1]["t"] if done else None})
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    events = json.loads((ep / "events.json").read_text()) if (ep / "events.json").exists() else []
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    # stillness from the recorded POSES (finite differences between consecutive 30 Hz samples), in mm/s and deg/s
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin, ang = 0.0, 0.0
        for k in PARTS:
            lin = max(lin, 1000.0 * float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) -
                                                         np.array(r0["parts"][k]["pos"]))) / dt)
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            ang = max(ang, math.degrees(2 * math.acos(min(1.0, abs(float(q0 @ q1))))) / dt)
        r1["_fd_lin"], r1["_fd_ang"] = lin, ang
    final = predicates_at(trace[-1], spec)
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        pr = predicates_at(r, spec)
        if not all(pr[k]["ok"] for k in CORE):
            hold_ok = False; bad = {"t": r["t"], **{k: bool(pr[k]["ok"]) for k in pr}}; break
    fix_med, fix_peak = _median_cap([max((_pair_force(r, "cover", f) for f in FIXTURES), default=0.0) for r in trace])
    pl_med, pl_peak = _median_cap([_tool_force_on(r, "tank_plate") for r in trace])
    # Diagnostic only, deliberately NOT a predicate: the tool-on-cover pair force. Any finger tool that engages by
    # OPENING its jaws necessarily applies the drive's full symmetric squeeze - hard-limited to 2 x 70 N and
    # self-cancelling across 240 mm of casting - so a cap here would penalise the sanctioned mechanism instead of
    # measuring damage. The damage modes that matter are driving the cover into a fixture (capped above) and
    # scoring the tank's machined sealing face (capped above).
    tool_med, tool_peak = _median_cap([_tool_force_on(r, "cover") for r in trace])
    floor_touch = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                          if "floor" in k and "cover" in k and v["F"] > TOL["contact_eps_N"]})
    zlow = min(lowest_point(r["parts"]["cover"], spec["cover"]) for r in trace)
    dropped = bool(floor_touch) or zlow < spec["mat"]["top_z"] - 0.005
    # ---- carried attitude. THE PREDICATE THIS TASK TURNS ON, and the only one that reads the mechanism rather
    # than the end state. Every other predicate describes where the cover finishes, and a one-point rigid hook can
    # finish there: the `wrong_tool_hook` control reaches the mat, flat, released and still if its descent is
    # continued the way the Oracle's is. What a single engagement point cannot do is carry the cover without
    # PITCHING about the axis perpendicular to the lift axis, because one point cannot react the moment of a
    # 240 mm casting hanging off it. Two opposed points can, and that is the whole argument of this task; it was
    # measured here from the start and, until this predicate existed, not enforced.
    #
    #   two-point key  0.06-0.22 deg median, 0.32 deg worst   (16 Oracle episodes, both keyway orientations)
    #   one-point hook 38.17 deg median, 43.75 deg worst      (controls/wrong_tool_hook.py, same practice seed)
    #
    # Threshold 5.0 deg, placed above the worst case a LEGITIMATE two-point design could show rather than midway
    # between the two measurements. Each boss moves inside a cavity 6.0 mm tall (lip underside at 6.5 mm depth to
    # the pocket floor at 12.5 mm, P_NECK..P_DEPTH), so a boss of section height t has 6.0 - t mm of free travel --
    # 6.0 mm is the PER-BOSS RANGE, not the differential. Pitch needs the two points to move vertically in OPPOSITE
    # directions, so the differential is TWICE the per-boss travel, across the 160 mm separating an opposed pair
    # (2 x the 80 mm pocket radius, not the 80 mm half-span):
    #
    #   Oracle boss, 3.0 mm section          travel 3.0/boss   differential 6.0 mm    atan(6.0/160)  = 2.15 deg
    #   thinnest printable boss, 1.2 mm      travel 4.8/boss   differential 9.6 mm    atan(9.6/160)  = 3.43 deg
    #   zero-thickness limit                 travel 6.0/boss   differential 12.0 mm   atan(12.0/160) = 4.29 deg
    #
    # 5.0 deg clears even the unbuildable limit and clears the thinnest boss the printer accepts by 1.46x. These
    # are kinematic bounds on what the pockets PERMIT; gravity loads both lips in a hanging carry and holds both
    # bosses at the top of their travel, which is why the Oracle measures 0.318 deg, an order below its own 2.15.
    #
    # PITCH, not total tilt: the legitimate solution carries at 6.73-7.33 deg of ROLL about the lift axis, which is
    # a free mode (see the card) and would leave only a 5x separation on a tilt test. The decomposition in
    # carry_attitude() separates them and gives 119x.
    #
    # Scoped to the CARRY: a cover is legitimately tilted while it is being levelled and seated, and legitimately
    # tilted before it leaves the rebate. If the cover was never carried - never lifted clear while held - the
    # predicate passes vacuously, because there is then no engagement to judge and the geometric predicates have
    # already failed the episode.
    carry = [r for r in trace if r.get("cover_above_tank_mm", 0.0) > TOL["off_tank_margin_mm"]
             and _tool_force_on(r, "cover") > TOL["contact_eps_N"]]
    att = carry_attitude(carry, spec)
    pitch = att.get("carry_pitch_about_perp_max_deg")
    carried_level = {"ok": bool(pitch is None or pitch <= TOL["carry_pitch_max_deg"]),
                     "carry_samples": len(carry), "cap_deg": TOL["carry_pitch_max_deg"],
                     "max_pitch_about_perp_deg": pitch,
                     "median_pitch_about_perp_deg": att.get("carry_pitch_about_perp_median_deg"),
                     "max_roll_about_lift_axis_deg_diagnostic_only": att.get("carry_roll_about_keyway_max_deg"),
                     "note": ("no carry window: the cover was never held clear of the tank"
                              if not carry else None)}

    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    integ = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] for v in parts.values())
             and all(j.get("declared") and not j.get("enabled") for j in joints), "parts": parts, "joints": joints}
    preds = {
        **{k: final[k] for k in CORE},
        "hold_1s_final": {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad},
        "cover_carried_without_pitching": carried_level,
        "cover_not_driven_into_fixtures": {"ok": bool(fix_med <= TOL["fixture_force_cap_N"]),
                                           "median_0p1s_max_N": round(fix_med, 2),
                                           "cap_N": TOL["fixture_force_cap_N"],
                                           "raw_peak_N_diagnostic_only": round(fix_peak, 2),
                                           "fixtures": FIXTURES},
        "tank_plate_undamaged": {"ok": bool(pl_med <= TOL["plate_force_cap_N"]),
                                 "median_0p1s_max_N": round(pl_med, 2), "cap_N": TOL["plate_force_cap_N"],
                                 "raw_peak_N_diagnostic_only": round(pl_peak, 2)},
        "cover_not_dropped": {"ok": bool(not dropped), "floor_contacts": floor_touch,
                              "lowest_point_z": round(float(zlow), 5)},
        "physics_integrity": integ,
    }
    swaps = [e for e in events if e.get("kind") == "service_swap_assumed"]
    # mechanism diagnostics (no predicate reads these): how much of the lift ran through a normal contact on the
    # undercut lip versus through friction anchors.
    #
    # The episode maxima below cover the WHOLE episode, which includes the set-down, where the two prongs load the
    # pocket walls against each other and the magnitudes are dominated by that internal self-stress. The question
    # this task actually asks is about the LIFT, so the window below isolates it: from the last sample at which the
    # cover was still within 2 mm of flush, up to the sample at which it is highest. Inside that window the cover's
    # weight is the only load there is to carry, so the normal:friction ratio there is the one that means something.
    lifts = [r.get("cover_above_tank_mm", 0.0) for r in trace]
    win = {}
    if lifts:
        i_pk = max(range(len(lifts)), key=lambda i: lifts[i])
        i_0 = max((i for i in range(i_pk + 1) if lifts[i] < 2.0), default=0)
        w = trace[i_0:i_pk + 1] or trace[i_pk:i_pk + 1]
        wn = max((r.get("lift_normal_N", 0.0) for r in w), default=0.0)
        wf = max((r.get("lift_friction_N", 0.0) for r in w), default=0.0)
        # The CARRY window is the one the card leads with: every sample in which the cover is clear of the tank by
        # more than the cover_off_tank threshold and still held, so its weight is the only load in the path and the
        # numbers are sustained rather than transient. The lift window above still catches the load-transfer spike
        # as the cover's weight moves from the rebate floor onto the lips (~0.7 s, 28x the weight on seed 4), which
        # is solver stiffness at contact closure and is reported but not led with.
        car = [r for r in trace if r.get("cover_above_tank_mm", 0.0) > TOL["off_tank_margin_mm"]
               and _tool_force_on(r, "cover") > TOL["contact_eps_N"]]
        if car:
            cn = sorted(r.get("lift_normal_N", 0.0) for r in car)
            cf = sorted(r.get("lift_friction_N", 0.0) for r in car)
            mn, mf = cn[len(cn) // 2], cf[len(cf) // 2]
            win.update({"carry_window_samples": len(car),
                        "carry_normal_median_N": round(mn, 2), "carry_friction_median_N": round(mf, 2),
                        "carry_normal_share_pct": round(100.0 * mn / (mn + mf), 2) if (mn + mf) > 0 else None,
                        "carry_friction_p90_N": round(cf[int(0.9 * (len(cf) - 1))], 2)})
            # Carry ROLL. Two opposed pockets lie on a line through the cover's centre of mass, so the engagement
            # constrains pitch about the perpendicular axis and leaves roll about the keyway line itself free: the
            # cover hangs from that line and rolls until the prongs jam in their own 13 mm necks. cover_flat reads
            # only the FINAL pose, so nothing else in this file can see a carried tilt, and a carried tilt is what
            # decides where a guarded set-down stops (a 240 mm cover at 7.3 deg stands its low corner 15.3 mm below
            # a flat one). Diagnostic only - no predicate reads it.
            ct = sorted(tilt_deg(r["parts"]["cover"]["quat_wxyz"]) for r in car)
            win.update({"carry_tilt_max_deg": round(ct[-1], 2),
                        "carry_tilt_median_deg": round(ct[len(ct) // 2], 2),
                        **carry_attitude(car, spec)})
        win = {**win, "lift_window_s": [round(w[0]["t"], 3), round(w[-1]["t"], 3)],
               "lift_window_normal_N": round(wn, 2), "lift_window_friction_N": round(wf, 2),
               "lift_window_normal_share_pct": round(100.0 * wn / (wn + wf), 2) if (wn + wf) > 0 else None,
               "lift_window_tool_on_cover_peak_N": round(max((_tool_force_on(r, "cover") for r in w), default=0.0), 2)}
    load = {**win,
            "max_normal_N": max((r.get("lift_normal_N", 0.0) for r in trace), default=0.0),
            "max_friction_N": max((r.get("lift_friction_N", 0.0) for r in trace), default=0.0),
            "max_cover_above_tank_mm": max((r.get("cover_above_tank_mm", 0.0) for r in trace), default=0.0),
            "min_jaw_opening_m": min((r["jaw"] for r in trace if r.get("jaw") is not None), default=None),
            "max_jaw_opening_m": max((r["jaw"] for r in trace if r.get("jaw") is not None), default=None),
            "tool_on_cover_median_0p1s_max_N": round(tool_med, 2),
            "tool_on_cover_raw_peak_N": round(tool_peak, 2)}
    success = bool(all(v["ok"] for v in preds.values()))
    return {"success": success, "predicates": preds, "stages": stages_of(trace, spec, success),
            "load_path_diagnostics": load,
            "tool_swaps": [(e["from_tool"], e["to_tool"], e["t"]) for e in swaps],
            "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
