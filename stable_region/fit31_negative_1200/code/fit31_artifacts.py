#!/usr/bin/env python3
"""Read-only numerical audit and exact-cell rendering for fit_31 negative 1200.

This module never executes vehicle dynamics. A valid MAT is not evidence of a
new CarSim run. Only an explicitly hash-bound packaged CarSim reference can
produce a paired comparison; the remaining operating cases stay unvalidated.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import re
from datetime import datetime, timezone

import numpy as np
from scipy.io import loadmat, savemat

MODEL_ID = "fit_31"
TOTAL = 1200
ARCHIVE_SHA256 = "dba8690a0ecd298c863b62c680e0c8a1503d45d5a54f326c47e5cb30498a2c8b"
REFERENCE_MODE = "shared_physical_model_own_actual_trim"
WEARS = np.asarray([[0, 0, 0, 0], [25, 25, 0, 0], [50, 50, 25, 25],
                    [0, 0, 25, 25], [25, 25, 50, 50]], dtype=float)
TOLERANCE = np.asarray([.1, .005, .2, .2, .5, .5, .5])
STEERING_COMMAND_MULTIPLIER = 1.001652002400388
HASH_KEYS = ("frozen_shared_model_sha256", "native_binary_sha256",
             "context_sha256", "batch_signature", "package_archive_sha256")


def now():
    return datetime.now(timezone.utc).isoformat()


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for data in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(data)
    return h.hexdigest()


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name + ".pending")
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    os.replace(temp, path)


def _require(test, message):
    if not bool(test):
        raise ValueError(message)


def _scalar(value, name):
    a = np.asarray(value)
    _require(a.size == 1 and a.dtype.kind in "biuf" and np.isfinite(a).all(),
             f"{name} must be one finite number")
    return float(a.reshape(-1)[0])


def _logical(value, shape, name):
    a = np.asarray(value)
    _require(a.shape == shape and a.dtype.kind in "biuf" and
             np.isfinite(a).all() and np.isin(a, [0, 1]).all(),
             f"{name}: expected finite binary array {shape}, got {a.shape}")
    return a.astype(bool)


def _matrix(value, n, m, name, *, finite=True):
    a = np.asarray(value, dtype=float)
    accepted = (n, m)
    squeezed = tuple(x for x in accepted if x != 1)
    _require(a.shape == accepted or (1 in accepted and a.shape == squeezed) or
             (n == 0 and a.size == 0), f"{name}: expected {accepted}, got {a.shape}")
    a = a.reshape(accepted)
    if finite:
        _require(np.isfinite(a).all(), f"{name} contains nonfinite values")
    return a


def _empty_error(value):
    if isinstance(value, str):
        return value == ""
    a = np.asarray(value)
    if not a.size:
        return True
    return a.dtype.kind == "O" and all(_empty_error(v) for v in a.reshape(-1))


def _case(record):
    value = record["CASE"]
    if isinstance(value, dict):
        return value
    flat = np.asarray(value, dtype=object).reshape(-1)
    _require(len(flat) == 1, "Each result must contain exactly one CASE")
    return flat[0]


def expected_case(job_id):
    job_id = int(job_id)
    _require(1 <= job_id <= TOTAL, "job_id must be in 1..1200")
    wear, remainder = divmod(job_id - 1, 240)
    speed, remainder = divmod(remainder, 40)
    mu, steering = divmod(remainder, 8)
    return {"job_id": job_id, "condition_id": (job_id - 1) % 240 + 1,
            "wear_case_id": wear + 1, "tire_case": f"C{wear + 1}",
            "speed_kmh": 50. + 10 * speed, "mu": [.5, .6, .7, .8, .9][mu],
            "steer_target_deg": -.5 * (steering + 1), "wear": WEARS[wear].tolist()}


def archived_carsim_scope(spec):
    return (spec["speed_kmh"] == 70 and abs(spec["mu"] - .6) < 1e-12 and
            spec["steer_target_deg"] in [-.5, -1., -1.5, -2., -2.5, -3., -3.5])


def four(points):
    return points[:-1, :-1, ...] & points[1:, :-1, ...] & points[:-1, 1:, ...] & points[1:, 1:, ...]


def reference_points(points, q):
    """Independent NumPy evaluation of the supplied static MF Jacobian H."""
    points = np.asarray(points, float).reshape(-1, 2)
    v, r = points[:, 0].reshape(1, -1), points[:, 1].reshape(1, -1)
    col = lambda key: np.asarray(q[key], float).reshape(4, 1)
    xw, yw, cd, sd = col("xw"), col("yw"), col("cdelta"), col("sdelta")
    ub, vb = float(q["ux"]) - yw * r, v + xw * r
    uw, vw = cd * ub + sd * vb, -sd * ub + cd * vb
    alpha = np.arctan2(vw, uw)
    fz, fz0 = col("Fz_static"), col("Fz0_vec")
    mf = np.asarray(q["MFy"], float)
    _require(mf.shape == (4, 12), "Static reference needs four 12-coefficient MF rows")
    m = lambda i: mf[:, i - 1].reshape(4, 1)
    df = (fz - fz0) / fz0
    d = (m(2) + m(3) * df) * fz * float(q["mu_scale_y"])
    k = m(6) * fz0 * np.sin(m(8) * np.arctan(fz / (m(7) * fz0)))
    b = np.divide(k, m(1) * d, out=np.zeros_like(k), where=np.abs(m(1) * d) >= 1e-9)
    e = np.minimum(m(4) + m(5) * df, 1)
    z = b * (alpha + m(9) + m(10) * df)
    u = z - e * (z - np.arctan(z))
    derivative = d * np.cos(m(1) * np.arctan(u)) * m(1) / (1 + u*u) * b * (1-e+e/(1+z*z))
    den = ub*ub + vb*vb
    av, ar = ub/den, (xw*ub + yw*vb)/den
    body = cd / float(q["m"])
    yaw = (xw*cd + yw*sd) / float(q["Iz"])
    a11 = np.sum(body*derivative*av, axis=0)
    a12 = np.sum(body*derivative*ar, axis=0) - float(q["ux"])
    a21 = np.sum(yaw*derivative*av, axis=0)
    a22 = np.sum(yaw*derivative*ar, axis=0)
    trace, det = a11+a22, a11*a22-a12*a21
    valid = np.all(uw > .1, axis=0) & np.all(np.isfinite(derivative), axis=0) & np.isfinite(trace) & np.isfinite(det)
    return valid & (trace < 0) & (det > 0) & np.all(-derivative > 0, axis=0)


def _audit_policy(cfg):
    for name, expected in {"dt": .0005, "observe_dt": .001, "terminal_window": 1,
                           "policy_g": 9.81, "yaw_factor": .85, "ay_factor": 1,
                           "LTR_limit": 1, "roll_limit_rad": np.deg2rad(40)}.items():
        _require(abs(_scalar(cfg[name], name) - expected) <= 1e-13, f"Changed fixed policy {name}")
    _require(np.array_equal(np.asarray(cfg["horizons"]).reshape(-1), [5, 10]), "Both 5s and 10s are required")
    _require(np.array_equal(np.asarray(cfg["terminal_tolerance"]).reshape(-1), TOLERANCE), "Seven-signal terminal tolerances changed")
    for name, value in {"window_start_inclusive": True, "main_requires_ay": False, "early_reject_final": True}.items():
        _require(bool(_scalar(cfg[name], name)) == value, f"Changed fixed policy {name}")


def _audit_raw(raw, coords, cfg, label):
    n = len(coords)
    if n == 0:
        _require(not isinstance(raw, dict) or np.asarray(raw.get("final", [])).size == 0,
                 f"Unexpected {label} trajectories")
        return np.zeros((0, 2), dtype=bool)
    _require(isinstance(raw, dict), f"Missing self-contained {label} raw records")
    saved = _matrix(raw["initial_points"], n, 2, label + ".initial_points")
    _require(np.allclose(saved, coords, rtol=0, atol=2e-12), f"{label} coordinates changed or reordered")
    f = _matrix(raw["final"], n, 2, label + ".final")
    _require(np.isin(f, [0, 1]).all(), f"{label} final flags are not binary")
    f = f.astype(bool)
    _matrix(raw["final_state"], 34, n, label + ".final_state")
    _require(_empty_error(raw["error_message"]), f"{label} native exception present")
    _require(np.array_equal(np.asarray(raw["horizons_s"]).reshape(-1), [5, 10]), "Raw horizons differ")
    _require(np.array_equal(np.asarray(raw["terminal_tolerance"]).reshape(-1), TOLERANCE), "Raw tolerances differ")
    _require(abs(float(raw["dt_s"]) - cfg["dt"]) < 1e-15 and
             abs(float(raw["observe_dt_s"]) - cfg["observe_dt"]) < 1e-15, "Raw sample periods differ")
    _require(bool(raw["window_start_inclusive"]) and not bool(raw["main_requires_ay"]), "Raw main policy differs")
    for name in ["full_horizon_evaluated", "terminal_window_satisfied", "stayed_in_handling", "model_safe"]:
        a = _matrix(raw[name], n, 2, label + "." + name, finite=False)
        _require(np.all(a[f] == 1), f"Passing {label} point lacks {name}")
    terminal = _matrix(raw["terminal_error"], n, 2, label + ".terminal_error", finite=False)
    _require(np.isfinite(terminal[f]).all() and np.all(terminal[f] <= 1 + 1e-12), "Passing point failed terminal window")
    until = _matrix(raw["observed_until"], n, 2, label + ".observed_until", finite=False)
    wanted = np.broadcast_to([5., 10.], (n, 2))
    _require(np.all(np.abs(until[f] - wanted[f]) < 1e-8), "Passing point was not observed through its full horizon")
    for name in ["peak_LTR", "peak_LTR_front", "peak_LTR_rear"]:
        a = _matrix(raw[name], n, 2, label + "." + name, finite=False)
        _require(np.isfinite(a[f]).all() and np.all(a[f] < 1 + 1e-12), "Passing point failed LTR policy")
    fz = _matrix(raw["min_Fz"], n, 2, label + ".min_Fz", finite=False)
    _require(np.isfinite(fz[f]).all() and np.all(fz[f] > 0), "Passing point has nonpositive wheel load")
    if "final_inclusive" in raw:
        inclusive = _matrix(raw["final_inclusive"], n, 2, label + ".final_inclusive")
        _require(np.array_equal(inclusive, f), "Closed-window flags differ from final masks")
    return f


def _audit_geometry(record):
    """Geometry/policy audit also usable to inspect preserved archive records."""
    case, cfg = _case(record), record["cfg"]
    _audit_policy(cfg)
    vc = np.asarray(case["grid"]["vc"], float).reshape(-1)
    yaw = np.asarray(case["grid"]["r"], float).reshape(-1)
    _require(vc.shape == (61,) and yaw.shape == (121,) and
             np.allclose(vc, np.linspace(-3, 3, 61), rtol=0, atol=2e-12) and
             np.allclose(yaw, np.linspace(-1.5, 1.5, 121), rtol=0, atol=2e-12), "Original 61x121 lattice changed")
    vv, rr = np.meshgrid(vc, yaw, indexing="ij")
    coords = np.column_stack([vv.ravel(order="F"), rr.ravel(order="F")])
    h = _logical(case["handling"]["mask"], (61, 121), "handling.mask")
    _require(np.array_equal(reference_points(coords, cfg["reference"]).reshape(h.shape, order="F"), h),
             "Stored H differs from independent static MF calculation")
    f = _logical(case["masks"]["final"], (61, 121, 2), "masks.final")
    if "reference" in case["masks"]:
        _require(np.array_equal(_logical(case["masks"]["reference"], h.shape, "masks.reference"), h), "Reference masks disagree")
    _require(not np.any(f & ~h[:, :, None]), "Passing point lies in untested exterior H")
    trim = case["trim"]
    state = np.asarray(trim["x"], float).reshape(-1)
    _require(state.shape == (34,) and np.isfinite(state).all() and
             bool(trim["root_found"]) and bool(trim["usable"]), "Own trim did not converge to a usable 34-state equilibrium")
    trim_inside = bool(reference_points(state[:2].reshape(1, 2), cfg["reference"])[0])
    _require(bool(cfg["trim_inside_reference"]) == trim_inside, "Trim-H necessary condition differs")
    if "trim_in_reference" in case:
        _require(bool(case["trim_in_reference"]) == trim_inside, "Saved trim-H flag differs")
    hc_coords = np.column_stack([((vv[:-1, :-1] + vv[1:, :-1])/2).ravel(order="F"),
                                 ((rr[:-1, :-1] + rr[:-1, 1:])/2).ravel(order="F")])
    region = case["region"]
    hc = _logical(region["centers_H"], (60, 120), "centers_H")
    _require(np.array_equal(reference_points(hc_coords, cfg["reference"]).reshape(hc.shape, order="F"), hc), "Center H differs")
    center_final = _logical(region["centers_final"], (60, 120, 2), "centers_final")
    candidates = np.any(four(f), axis=2) & hc
    ids = np.flatnonzero(h.ravel(order="F")) if trim_inside else np.empty(0, dtype=int)
    center_ids = np.flatnonzero(candidates.ravel(order="F"))
    point_raw = _audit_raw(case.get("raw", {}), coords[ids], cfg, "vertices")
    if len(ids):
        actual_ids = np.asarray(case["raw"]["initial_grid_linear_index_1based"], int).reshape(-1) - 1
        _require(np.array_equal(actual_ids, ids), "Raw vertex indices differ from evaluated H")
        _require(np.array_equal(point_raw, f.reshape(-1, 2, order="F")[ids]), "Raw vertex masks differ from saved grids")
    elif not trim_inside:
        _require(not f.any(), "An outside-H trim cannot produce passing final points")
    center_raw = _audit_raw(case.get("center_raw", {}), hc_coords[center_ids], cfg, "centers")
    if len(center_ids):
        actual_ids = np.asarray(case["center_raw"]["initial_cell_linear_index_1based"], int).reshape(-1) - 1
        _require(np.array_equal(actual_ids, center_ids), "Raw center indices differ from candidates")
    mapped = np.zeros_like(center_final)
    for k in range(2):
        layer = np.zeros((60, 120), bool)
        vi, ri = np.unravel_index(center_ids, layer.shape, order="F")
        layer[vi, ri] = center_raw[:, k]
        mapped[:, :, k] = layer
    _require(np.array_equal(mapped, center_final), "Stored center flags differ from actual integrated center results")
    cells = np.stack([_logical(region["cell_mask_5s"], (60, 120), "cell_mask_5s"),
                      _logical(region["cell_mask"], (60, 120), "cell_mask_10s")], axis=2)
    _require(np.array_equal(cells, four(f) & center_final), "Cell mask differs from four vertices AND actual center")
    weights = np.diff(vc)[:, None] * np.diff(yaw)[None, :]
    areas = [float(weights[cells[:, :, k]].sum()) for k in range(2)]
    _require(abs(float(region["cell_area"]) - areas[1]) < 1e-12, "Saved 10s area differs from exact cell union")
    _require(int(region["accepted_cells"]) == int(cells[:, :, 1].sum()), "Saved cell count differs")
    if 'cell_area_5s' in region:
        _require(abs(_scalar(region['cell_area_5s'],'cell_area_5s')-areas[0])<1e-12, 'Saved 5s area differs from exact cell union')
    if 'accepted_cells_5s' in region:
        _require(_scalar(region['accepted_cells_5s'],'accepted_cells_5s')==int(cells[:,:,0].sum()), 'Saved 5s cell count differs')
    return {"case": case, "cfg": cfg, "vc": vc, "r": yaw, "reference": h,
            "centers_H": hc, "final": f, "cells": cells, "trim_state": state,
            "trim_inside": trim_inside, "areas": areas, "candidate_centers": len(center_ids),
            "vertex_trajectories": len(ids), "center_trajectories": len(center_ids)}


def audit_result(path, expected_spec=None, bindings=None):
    """Audit a new production fit_31 result; source archive records are not accepted."""
    path = Path(path)
    record = loadmat(path, simplify_cells=True, verify_compressed_data_integrity=True)["RESEARCH2D"]
    meta = record["meta"]
    _require(meta.get("model_id") == MODEL_ID, "Result is not labelled fit_31")
    _require(meta.get("status") == "complete", "Result does not claim a completed case")
    job = int(_scalar(meta["job_id"], "job_id"))
    spec = expected_case(job)
    match = re.fullmatch(r"case_(\d{4})\.mat", path.name)
    if match:
        _require(int(match[1]) == job, "Filename/job_id mismatch")
    expected_spec = dict(expected_spec or {})
    for key in ["job_id", "wear_case_id", "speed_kmh", "mu", "steer_target_deg"]:
        actual = _scalar(meta[key], key)
        _require(abs(actual - float(spec[key])) < 1e-12, f"Case ordering differs for {key}")
        if key in expected_spec:
            _require(abs(float(expected_spec[key]) - actual) < 1e-12, f"Caller spec differs for {key}")
    case = _case(record)
    _require(np.array_equal(np.asarray(meta["wear"]).reshape(-1), spec["wear"]) and
             np.array_equal(np.asarray(case["wear"]).reshape(-1), spec["wear"]), "Wheel tire assignment differs")
    _require(int(case['wear_case_id'])==spec['wear_case_id'], 'CASE tire-case ID differs')
    c=case['model_configuration']
    for key,expected in [('speed_kmh',spec['speed_kmh']),('mu',spec['mu']),
                         ('steer_deg',spec['steer_target_deg']*STEERING_COMMAND_MULTIPLIER),
                         ('damper_sample_dt',.001),('damper_delay_s',.002)]:
        _require(abs(_scalar(c[key],key)-expected)<1e-11, f'Actual model configuration differs: {key}')
    _require(np.array_equal(np.asarray(c['wear']).reshape(-1),spec['wear']) and
             np.array_equal(np.asarray(c['I_mA']).reshape(-1),[950]*4) and
             np.array_equal(np.asarray(c['spring_modes']).reshape(-1),[2]*4),
             'Actual tire assignment/CDC current/NNNN spring mode differs')
    _require(meta["reference_mode"] == REFERENCE_MODE, "Reference mode changed")
    _require(np.array_equal(np.asarray(meta["horizons_s"]).reshape(-1), [5, 10]), "Missing requested horizons")
    for key in HASH_KEYS:
        _require(isinstance(meta.get(key), str) and re.fullmatch(r"[0-9a-fA-F]{64}", meta[key]), f"Missing signed field {key}")
        if key in expected_spec:
            _require(meta[key].lower() == expected_spec[key].lower(), f"Expected spec differs for {key}")
        if bindings and key in bindings:
            _require(meta[key].lower() == bindings[key].lower(), f"Frozen run binding differs for {key}")
    _require(meta["package_archive_sha256"].lower() == ARCHIVE_SHA256, "Wrong uploaded source ZIP")
    geo = _audit_geometry(record)
    cfg = geo["cfg"]
    _require(abs(float(cfg["reference"]["ux"]) - spec["speed_kmh"]/3.6) < 1e-10 and
             abs(float(cfg["reference"]["mu"]) - spec["mu"]) < 1e-12 and
             abs(float(cfg["mu"]) - spec["mu"]) < 1e-12, "Reference operating point differs from actual case")
    _require(np.array_equal(np.asarray(cfg["reference"]["wear"]).reshape(-1), spec["wear"]), "Reference tire assignment differs")
    q=cfg['reference'];delta=np.asarray(q['delta'],float).reshape(-1)
    _require(delta.shape==(4,) and np.isfinite(delta).all() and abs(delta[0]-delta[1])<1e-13 and
             np.array_equal(delta[2:],[0,0]) and
             np.allclose(np.asarray(q['cdelta']).reshape(-1),np.cos(delta),rtol=0,atol=1e-13) and
             np.allclose(np.asarray(q['sdelta']).reshape(-1),np.sin(delta),rtol=0,atol=1e-13),
             'Static H steering vector/cosine/sine is inconsistent')
    for key in ['mu_scale_x','mu_scale_y']:
        _require(abs(_scalar(q[key],key)-spec['mu']/.9)<1e-12, 'Static H friction scale differs')
    actual_steer = float(meta["model_actual_front_steer_deg"])
    reference_steer = float(np.mean(np.asarray(cfg["reference"]["delta"]).reshape(-1)[:2]) * 180/np.pi)
    _require(np.isfinite(actual_steer) and abs(actual_steer - reference_steer) < 1e-8, "H is not anchored to this model's actual trim steering")
    completion = meta.get("completion_kind", "integrated")
    _require(completion in {"integrated", "trim_outside_reference", "empty_reference_grid"}, "Unknown completion kind")
    if completion == "trim_outside_reference":
        _require(not geo["trim_inside"] and not geo["cells"].any() and geo["vertex_trajectories"] == 0,
                 "Outside-H empty outcome lacks necessary-condition proof")
    elif completion == "empty_reference_grid":
        _require(not geo["reference"].any() and not geo["cells"].any() and geo["vertex_trajectories"] == 0,
                 "Empty-reference outcome lacks grid proof")
    else:
        _require(geo["trim_inside"], "Integrated outcome has outside-H trim")
    scope = archived_carsim_scope(spec)
    if meta.get("archived_carsim_validation_available", False):
        _require(scope, "CarSim validation was claimed outside the archived 35-case domain")
    summary = dict(spec)
    summary.update({"model_id": MODEL_ID, "source_file": str(path), "source_sha256": sha256(path),
                    "reference_mode": REFERENCE_MODE, "reference_nodes": int(geo["reference"].sum()),
                    "reference_parameter_family": "archived frozen external static-MF constants per tire case",
                    "grid_vc_sha256": hashlib.sha256(np.asarray(geo['vc'],dtype='<f8').tobytes()).hexdigest(),
                    "grid_r_sha256": hashlib.sha256(np.asarray(geo['r'],dtype='<f8').tobytes()).hexdigest(),
                    "final_nodes_5s": int(geo["final"][:, :, 0].sum()),
                    "final_nodes_10s": int(geo["final"][:, :, 1].sum()),
                    "accepted_cells_5s": int(geo["cells"][:, :, 0].sum()),
                    "accepted_cells_10s": int(geo["cells"][:, :, 1].sum()),
                    "cell_area_5s": geo["areas"][0], "cell_area_10s": geo["areas"][1],
                    "candidate_centers": geo["candidate_centers"],
                    "vertex_trajectories": geo["vertex_trajectories"],
                    "center_trajectories": geo["center_trajectories"],
                    "trim_in_reference": geo["trim_inside"], "completion_kind": completion,
                    "outcome": "success" if geo["cells"].any() else "empty",
                    "grid_truncated_5s": bool(_touches(geo["cells"][:, :, 0])),
                    "grid_truncated_10s": bool(_touches(geo["cells"][:, :, 1])),
                    "trim_vy_mps": float(geo["trim_state"][0]), "trim_r_radps": float(geo["trim_state"][1]),
                    "model_actual_front_steer_deg": actual_steer,
                    "native_command_steer_deg": float(c['steer_deg']),
                    "frozen_command_multiplier": STEERING_COMMAND_MULTIPLIER,
                    "wall_seconds": float(meta.get("wall_seconds", 0)),
                    "archived_carsim_scope": scope,
                    "carsim_comparison_status": "not_compared_here" if scope else "no_actual_carsim_reference",
                    "carsim_iou_5s": None, "carsim_iou_10s": None,
                    "outside_reference_semantics": "untested, not demonstrated unstable"})
    for key in HASH_KEYS:
        summary[key] = meta[key]
    return summary


def _touches(mask):
    return mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any()


def compare_packaged_carsim(path, reference_path, expected_reference_sha256):
    """Compare against an exact, explicitly hash-bound archived CarSim result."""
    summary = audit_result(path)
    _require(summary["archived_carsim_scope"], "No archived CarSim evidence for this operating point")
    refpath = Path(reference_path)
    _require(sha256(refpath) == expected_reference_sha256, "Packaged CarSim reference hash differs")
    a = loadmat(path, simplify_cells=True)["RESEARCH2D"]
    b = loadmat(refpath, simplify_cells=True)["RESEARCH2D"]
    bm, bc = b["meta"], _case(b)
    _require(bm.get("stage") == "COMPLETE" and str(bm.get("source", "")).startswith("CarSim 2016.2"),
             "Reference is not a completed archived CarSim result")
    _require(abs(float(bm["speed_kmh"]) - summary["speed_kmh"]) < 1e-12 and
             abs(float(bm["mu_road_manually_set"]) - summary["mu"]) < 1e-12 and
             abs(float(bm["steer_target_deg"]) - summary["steer_target_deg"]) < 1e-12 and
             bm["tire_case"] == summary["tire_case"] and
             np.array_equal(np.asarray(bc["wear"]).reshape(-1), summary["wear"]), "CarSim conditions differ")
    ac = _case(a)
    for key in ["vc", "r"]:
        _require(np.array_equal(np.asarray(ac["grid"][key]).reshape(-1), np.asarray(bc["grid"][key]).reshape(-1)),
                 "CarSim lattice differs; interpolation is prohibited")
    weights = np.diff(np.asarray(ac["grid"]["vc"]).reshape(-1))[:, None] * np.diff(np.asarray(ac["grid"]["r"]).reshape(-1))[None, :]
    scores = []
    for key in ["cell_mask_5s", "cell_mask"]:
        aa = _logical(ac["region"][key], (60, 120), "native " + key)
        bb = _logical(bc["region"][key], (60, 120), "CarSim " + key)
        union = float(weights[aa | bb].sum())
        scores.append(float(weights[aa & bb].sum()) / union if union else None)
    return {"carsim_comparison_status": "compared_to_hash_bound_archived_carsim",
            "carsim_execution_in_this_batch": False, "carsim_reference_sha256": expected_reference_sha256,
            "carsim_reference_file": str(refpath), "carsim_iou_5s": scores[0], "carsim_iou_10s": scores[1],
            "comparison_scope": "sampled finite-time cell-region agreement; no invariant-set certificate"}


def _edges(mask, vc, r):
    edges = []
    n, m = mask.shape
    for i, j in np.argwhere(mask):
        if i == 0 or not mask[i-1, j]: edges.append([(vc[i], r[j]), (vc[i], r[j+1])])
        if i == n-1 or not mask[i+1, j]: edges.append([(vc[i+1], r[j]), (vc[i+1], r[j+1])])
        if j == 0 or not mask[i, j-1]: edges.append([(vc[i], r[j]), (vc[i+1], r[j])])
        if j == m-1 or not mask[i, j+1]: edges.append([(vc[i], r[j+1]), (vc[i+1], r[j+1])])
    return edges


def render_result(path, output_path, expected_spec=None, bindings=None):
    """One PNG with both horizons, exact accepted-cell edges and fixed axes."""
    cache = Path('/tmp/fit31-artifacts-cache')
    cache.mkdir(exist_ok=True)
    os.environ.setdefault('MPLCONFIGDIR', str(cache/'matplotlib'))
    os.environ.setdefault('XDG_CACHE_HOME', str(cache))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection, PolyCollection
    from matplotlib.lines import Line2D

    summary = audit_result(path, expected_spec, bindings)
    record = loadmat(path, simplify_cells=True)["RESEARCH2D"]
    case = _case(record)
    vc, r = np.asarray(case["grid"]["vc"]).reshape(-1), np.asarray(case["grid"]["r"]).reshape(-1)
    reference = np.asarray(case["handling"]["mask"], bool)
    hcells = four(reference)
    cells = [np.asarray(case["region"]["cell_mask_5s"], bool), np.asarray(case["region"]["cell_mask"], bool)]
    fig, axes = plt.subplots(1, 2, figsize=(12.2, 5.7))
    for k, ax in enumerate(axes):
        mask = cells[k]
        polygons = [[(vc[i], r[j]), (vc[i+1], r[j]), (vc[i+1], r[j+1]), (vc[i], r[j+1])] for i, j in np.argwhere(mask)]
        if polygons:
            ax.add_collection(PolyCollection(polygons, facecolors="#1476bb", edgecolors="none", alpha=.22))
        if hcells.any():
            ax.add_collection(LineCollection(_edges(hcells, vc, r), colors="#7f8790", linewidths=.8, linestyles="dashed"))
        if mask.any():
            ax.add_collection(LineCollection(_edges(mask, vc, r), colors="#126db2", linewidths=1.4))
        ax.plot(summary["trim_vy_mps"], summary["trim_r_radps"], "+", color="#c02b2b", ms=8, mew=1.8)
        ax.set(xlim=(-3, 3), ylim=(-1.5, 1.5), xlabel="Initial lateral velocity command (m/s)",
               ylabel="Initial yaw-rate command (rad/s)", title=f"Final {5 if k == 0 else 10} s")
        ax.grid(alpha=.2)
        note = f"{summary['accepted_cells_5s' if k == 0 else 'accepted_cells_10s']} cells; area {summary['cell_area_5s' if k == 0 else 'cell_area_10s']:.6g} (m/s)*(rad/s)"
        if summary["outcome"] == "empty":
            note += "\nEmpty accepted sampled region: " + summary["completion_kind"]
        ax.text(.02, .025, note, transform=ax.transAxes, va="bottom", fontsize=8,
                bbox={"facecolor": "white", "alpha": .9, "edgecolor": "#d5dbe3"})
    fig.suptitle(f"fit_31 | {summary['tire_case']} | case {summary['job_id']}/1200 | {summary['speed_kmh']:g} km/h | mu={summary['mu']:g} | steering={summary['steer_target_deg']:g} deg\nShared dynamics; frozen external static-MF H at own actual front-wheel trim", fontsize=11)
    fig.legend(handles=[Line2D([], [], color="#126db2", label="Accepted cell union"),
                        Line2D([], [], color="#7f8790", linestyle="--", label="Own-trim H cells"),
                        Line2D([], [], color="#c02b2b", marker="+", linestyle="none", label="Own numerical trim")],
               loc="lower center", ncol=3, bbox_to_anchor=(.5, .065), frameon=False, fontsize=9)
    fig.text(.5, .017, "Outside-H states are untested. Exact four-vertex + integrated-center cells; no hull or interpolation.\nFinite-time sampled recovery; actual CarSim agreement is reported only for paired archived cases.", ha="center", fontsize=8, color="#45515f")
    fig.subplots_adjust(top=.81, bottom=.23, left=.065, right=.985, wspace=.24)
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    temp = output.with_name(output.name + ".pending")
    fig.savefig(temp, format="png", dpi=160, facecolor="white")
    plt.close(fig)
    os.replace(temp, output)
    sidecar = {"model_id": MODEL_ID, "job_id": summary["job_id"], "source_mat_sha256": summary["source_sha256"],
               "image_sha256": sha256(output), "created_at_utc": now(), "horizons_s": [5, 10],
               "fixed_axes": [-3, 3, -1.5, 1.5], "reference_mode": REFERENCE_MODE,
               "geometry": "exact exposed edges of accepted cell unions; four vertices AND actual integrated center",
               "carsim_comparison_status": summary["carsim_comparison_status"],
               "carsim_reference_available_in_archive": summary["archived_carsim_scope"]}
    atomic_json(output.with_suffix(".json"), sidecar)
    return sidecar


def verify_image(mat_path, image_path):
    image = Path(image_path)
    binding = json.loads(image.with_suffix(".json").read_text())
    _require(binding["model_id"] == MODEL_ID and binding["source_mat_sha256"] == sha256(mat_path) and
             binding["image_sha256"] == sha256(image) and binding["horizons_s"] == [5, 10], "Image/source binding differs")
    return binding


def process_case(path, base, receipt_dir, expected_spec=None, bindings=None):
    """Audit and render one atomic MAT before issuing an external PASS receipt."""
    path, base = Path(path).resolve(), Path(base).resolve()
    summary = audit_result(path, expected_spec, bindings)
    job = summary["job_id"]
    _require(path == base / "regions" / f"case_{job:04d}.mat", "Process only the canonical result path")
    output = base / "images" / f"case_{job:04d}.png"
    try:
        sidecar = verify_image(path, output)
    except (OSError, KeyError, ValueError):
        sidecar = render_result(path, output, expected_spec, bindings)
        verify_image(path, output)
    sidecar_path = output.with_suffix(".json")
    receipt = {"schema": "fit31_case_artifact_receipt_v1", "status": "PASS", "model_id": MODEL_ID,
               "job_id": job, "created_at_utc": now(), "audit_source_sha256": sha256(__file__),
               "source_mat": {"path": str(path.relative_to(base)), "sha256": summary["source_sha256"],
                              "bytes": path.stat().st_size},
               "images": [{"path": str(output.relative_to(base)), "sha256": sidecar["image_sha256"],
                           "sidecar": str(sidecar_path.relative_to(base)),
                           "sidecar_sha256": sha256(sidecar_path), "horizons_s": [5, 10]}],
               "summary": summary,
               "actual_carsim_execution_in_this_batch": False,
               "classification": "completed_success" if summary["outcome"] == "success" else "completed_empty",
               "empty_semantics": "No accepted sampled cell at both horizons; not an assertion about every continuous state"}
    atomic_json(Path(receipt_dir) / f"case_{job:04d}.json", receipt)
    return receipt


def _write_csv(path, rows):
    stream = io.StringIO(newline="")
    fields = list(rows[0]) if rows else ["job_id", "outcome"]
    fields += sorted(set().union(*(set(x) for x in rows)) - set(fields)) if rows else []
    writer = csv.DictWriter(stream, fieldnames=fields)
    writer.writeheader()
    for row in rows:
        writer.writerow({k: json.dumps(v, separators=(",", ":")) if isinstance(v, (list, dict)) else v for k, v in row.items()})
    path = Path(path)
    temp = path.with_name(path.name + ".pending")
    temp.write_text(stream.getvalue())
    os.replace(temp, path)


def refresh_progress(base, *, bindings=None, expected_cases=None, force=False, receipt_dir=None):
    """Cache audits by bytes metadata, code SHA and exact expected bindings."""
    base = Path(base)
    cache_path = base / ".artifact_audit_cache.json"
    try:
        cache = json.loads(cache_path.read_text())
    except (OSError, ValueError):
        cache = {}
    code_sha = sha256(__file__)
    if cache.get("code_sha256") != code_sha:
        cache = {"code_sha256": code_sha, "cases": {}}
    found, invalid, ready = {}, {}, set()
    receipts = Path(receipt_dir) if receipt_dir else None
    for path in sorted((base / "regions").glob("case_[0-9][0-9][0-9][0-9].mat")):
        job = int(path.stem.split("_")[-1])
        try:
            spec = (expected_cases or {}).get(job, {})
            image = base / "images" / (path.stem + ".png")
            files = [path, image, image.with_suffix(".json")]
            fingerprint = [[p.stat().st_size, p.stat().st_mtime_ns] if p.exists() else None for p in files]
            fingerprint.append(hashlib.sha256(json.dumps([spec, bindings], sort_keys=True).encode()).hexdigest())
            entry = cache["cases"].get(str(job), {})
            if force or entry.get("fingerprint") != fingerprint:
                receipt = None
                receipt_path = receipts / f'case_{job:04d}.json' if receipts else None
                if not force and receipt_path and receipt_path.is_file():
                    receipt = json.loads(receipt_path.read_text())
                    _require(receipt['schema'] == 'fit31_case_artifact_receipt_v1' and receipt['status'] == 'PASS' and
                             receipt['model_id'] == MODEL_ID and receipt['job_id'] == job and
                             receipt['audit_source_sha256'] == code_sha and
                             receipt['source_mat']['sha256'] == sha256(path), 'Receipt/source audit binding differs')
                    for key in HASH_KEYS:
                        if bindings and key in bindings:
                            _require(receipt['summary'][key] == bindings[key], f'Receipt frozen binding differs: {key}')
                summary = receipt['summary'] if receipt else audit_result(path, spec, bindings)
                entry = {"fingerprint": fingerprint, "summary": summary, "image_ready": False}
                if image.is_file() and image.with_suffix(".json").is_file():
                    verify_image(path, image)
                    entry["image_ready"] = True
                cache["cases"][str(job)] = entry
            found[job] = entry["summary"]
            if entry.get("image_ready"):
                ready.add(job)
        except Exception as exc:
            invalid[job] = f"{type(exc).__name__}: {exc}"
    failures = set(invalid)
    for name in ["errors", "failures", "preparation_errors"]:
        for path in (base / name).glob("case_*.json"):
            match = re.fullmatch(r"case_(\d{4})\.json", path.name)
            if match and 1 <= int(match[1]) <= TOTAL:
                failures.add(int(match[1]))
    failures = (failures - set(found)) & set(range(1, TOTAL+1))
    success = sum(x["outcome"] == "success" for x in found.values())
    empty = sum(x["outcome"] == "empty" for x in found.values())
    rows = [found[k] for k in sorted(found)]
    progress = {"model_id": MODEL_ID, "updated_at_utc": now(), "total": TOTAL,
                "zero_steer_cases": 0, "completed": len(found), "success": success, "empty": empty,
                "failed": len(failures), "not_run": TOTAL-len(found)-len(failures),
                "artifacts_ready": len(ready), "progress": f"{len(found)}/{TOTAL}",
                "status": "invalid_artifacts" if invalid else ("artifacts_complete" if len(ready) == TOTAL else "in_progress"),
                "invalid_results": {str(k): v for k, v in invalid.items()},
                "archived_carsim_reference_scope_total": 35,
                "remaining_cases_have_no_carsim_validation_claim": True,
                "case_groups": [{"tire_case": f"C{i}", "total": 240,
                                  "completed": sum(x["wear_case_id"] == i for x in rows)} for i in range(1, 6)]}
    base.mkdir(parents=True, exist_ok=True)
    atomic_json(cache_path, cache)
    atomic_json(base / "progress.json", progress)
    _write_csv(base / "summary.csv", rows)
    return progress


def finalize(base, *, bindings=None, expected_cases=None):
    """Freshly reload all 1200 MATs and image bindings before a local LUT seal.

    A local seal does not establish the final GitHub commit or CarSim accuracy;
    the external publisher must verify the remote branch separately.
    """
    base = Path(base)
    paths = {int(p.stem.split('_')[-1]): p for p in (base/'regions').glob('case_[0-9][0-9][0-9][0-9].mat')}
    _require(set(paths) == set(range(1, TOTAL+1)), 'Finalization requires exactly 1200 negative cases')
    refs = np.zeros((61,121,TOTAL), bool)
    center_h = np.zeros((60,120,TOTAL), bool)
    final = np.zeros((61,121,2,TOTAL), bool)
    cells = np.zeros((60,120,2,TOTAL), bool)
    trims = np.zeros((34,TOTAL))
    case_vc = np.zeros((61,TOTAL))
    case_r = np.zeros((121,TOTAL))
    summaries, inputs = [], []
    for job in range(1,TOTAL+1):
        path = paths[job]
        summary = audit_result(path, (expected_cases or {}).get(job), bindings)
        image = base/'images'/f'case_{job:04d}.png'
        sidecar = verify_image(path,image)
        record = loadmat(path,simplify_cells=True)['RESEARCH2D']; c = _case(record)
        refs[:,:,job-1] = c['handling']['mask']
        center_h[:,:,job-1] = c['region']['centers_H']
        final[:,:,:,job-1] = c['masks']['final']
        cells[:,:,0,job-1] = c['region']['cell_mask_5s']
        cells[:,:,1,job-1] = c['region']['cell_mask']
        trims[:,job-1] = np.asarray(c['trim']['x']).reshape(-1)
        case_vc[:,job-1] = np.asarray(c['grid']['vc']).reshape(-1)
        case_r[:,job-1] = np.asarray(c['grid']['r']).reshape(-1)
        summaries.append(summary)
        inputs.append({'job_id':job,'region_file':str(path.relative_to(base)),
                       'region_sha256':summary['source_sha256'],
                       'image_file':str(image.relative_to(base)),'image_sha256':sidecar['image_sha256'],
                       'sidecar_file':str(image.with_suffix('.json').relative_to(base)),
                       'sidecar_sha256':sha256(image.with_suffix('.json')),
                       'grid_vc_sha256':summary['grid_vc_sha256'],'grid_r_sha256':summary['grid_r_sha256']})
    for key in ['frozen_shared_model_sha256','native_binary_sha256','batch_signature','package_archive_sha256']:
        _require(len({x[key] for x in summaries})==1, f'Aggregate mixes frozen bindings: {key}')
    columns=['job_id','wear_case_id','speed_kmh','mu','steer_target_deg']
    all_grids_identical = all(np.array_equal(case_vc[:,0],case_vc[:,i]) and
                             np.array_equal(case_r[:,0],case_r[:,i]) for i in range(TOTAL))
    lut={'schema':'fit31_negative_1200_LUT_v1','model_id':MODEL_ID,'created_at_utc':now(),
         'grid':{'vc':case_vc[:,0],'r':case_r[:,0]},
         'case_grid_vc':case_vc,'case_grid_r':case_r,'all_case_grids_byte_identical':all_grids_identical,
         'grid_policy':'Per-case exact double axes are authoritative; grid is case1 for convenience, never a synthesized replacement',
         'horizons_s':np.asarray([5,10]),'case_columns':np.asarray(columns,dtype=object),
         'case_spec':np.asarray([[s[k] for k in columns] for s in summaries]),
         'wear':np.asarray([s['wear'] for s in summaries]).T,'reference_mode':REFERENCE_MODE,
         'reference_parameter_family':'frozen external static MF constants, not assumed identical to dynamic D',
         'reference_mask':refs,'center_H':center_h,'final':final,'cell_mask':cells,'trim_state':trims,
         'accepted_cells':np.asarray([[s['accepted_cells_5s'],s['accepted_cells_10s']] for s in summaries]),
         'cell_area':np.asarray([[s['cell_area_5s'],s['cell_area_10s']] for s in summaries]),
         'archived_carsim_comparison_scope':np.asarray([s['archived_carsim_scope'] for s in summaries]),
         'actual_carsim_executed_by_this_batch':False,'zero_steer_cases':0,
         'not_an_invariant_set_certificate':True}
    for key in ['frozen_shared_model_sha256','native_binary_sha256','batch_signature','package_archive_sha256']:
        lut[key]=summaries[0][key]
    output=base/'fit31_negative_1200_LUT.mat';temporary=output.with_name(output.name+'.pending')
    with temporary.open('wb') as stream:
        savemat(stream,{'LUT':lut},long_field_names=True,do_compression=True)
    reloaded=loadmat(temporary,simplify_cells=True)['LUT']
    for key,value in [('reference_mask',refs),('center_H',center_h),('final',final),('cell_mask',cells),
                      ('trim_state',trims),('case_grid_vc',case_vc),('case_grid_r',case_r)]:
        _require(np.array_equal(reloaded[key],value), f'Aggregate reread differs: {key}')
    os.replace(temporary,output)
    _write_csv(base/'summary.csv',summaries)
    manifest={'schema':'fit31_negative_1200_input_manifest_v1','model_id':MODEL_ID,'total':TOTAL,
              'zero_steer_cases':0,'cases':inputs,'shared_bindings':{k:summaries[0][k] for k in HASH_KEYS if k!='context_sha256'},
              'exact_per_case_axes_preserved':True,'all_case_grids_byte_identical':all_grids_identical,
              'actual_carsim_executed_by_this_batch':False,'archived_carsim_reference_scope_total':35}
    atomic_json(base/'input_manifest.json',manifest)
    seal={'status':'local_complete','model_id':MODEL_ID,'completed':TOTAL,'total':TOTAL,'zero_steer_cases':0,
          'success':sum(s['outcome']=='success' for s in summaries),'empty':sum(s['outcome']=='empty' for s in summaries),
          'failed':0,'not_run':0,'recorded_at_utc':now(),'all_arrays_reread_equal':True,
          'aggregate_file':output.name,'aggregate_sha256':sha256(output),
          'qc_csv':'summary.csv','qc_csv_sha256':sha256(base/'summary.csv'),
          'manifest_file':'input_manifest.json','manifest_sha256':sha256(base/'input_manifest.json'),
          'github_final_commit_verified':False,'actual_carsim_executed_by_this_batch':False}
    atomic_json(base/'finalization.json',seal)
    return seal


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)
    for command in ["audit", "render"]:
        q = sub.add_parser(command)
        q.add_argument("mat", type=Path)
        q.add_argument("--expected-json", type=Path)
        q.add_argument("--bindings-json", type=Path)
        if command == "render": q.add_argument("--output", type=Path, required=True)
    q = sub.add_parser("process")
    q.add_argument("mat", type=Path)
    q.add_argument("--base", type=Path, required=True)
    q.add_argument("--receipt-dir", type=Path, required=True)
    q.add_argument("--expected-json", type=Path)
    q.add_argument("--bindings-json", type=Path)
    q = sub.add_parser("refresh")
    q.add_argument("base", type=Path)
    q.add_argument("--bindings-json", type=Path)
    q.add_argument("--force", action="store_true")
    q.add_argument("--receipt-dir", type=Path)
    q = sub.add_parser("finalize")
    q.add_argument("base", type=Path)
    q.add_argument("--bindings-json", type=Path)
    args = p.parse_args()
    bindings = json.loads(args.bindings_json.read_text()) if args.bindings_json else None
    if args.command == "refresh":
        result = refresh_progress(args.base, bindings=bindings, force=args.force, receipt_dir=args.receipt_dir)
    elif args.command == "finalize":
        result = finalize(args.base, bindings=bindings)
    elif args.command == "process":
        expected = json.loads(args.expected_json.read_text()) if args.expected_json else None
        result = process_case(args.mat, args.base, args.receipt_dir, expected, bindings)
    else:
        expected = json.loads(args.expected_json.read_text()) if args.expected_json else None
        result = (audit_result(args.mat, expected, bindings) if args.command == "audit" else
                  render_result(args.mat, args.output, expected, bindings))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
