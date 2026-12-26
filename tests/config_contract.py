#!/usr/bin/env python3
"""Check the effective P26-P overlay keeps the ordering/threading contract.

This is a configuration regression guard, not a hardware measurement.  It
fails if the A7Z late-frame fix (reorder hold), the big-core node affinity,
the visual service budget or the validated native threading defaults are
silently reverted.
"""
import copy
import pathlib
import sys

try:
    import yaml
except ImportError:
    print("PyYAML unavailable; skipping config contract check")
    sys.exit(0)

ROOT = pathlib.Path(__file__).resolve().parents[1]
OVERLAYS = [
    "rm_flying_robot_p25a.yaml",
    "p26_three_camera.yaml",
    "p26r_stability.yaml",
    "p26p_performance.yaml",
]


def merge(dst, src):
    for key, value in src.items():
        if isinstance(value, dict) and isinstance(dst.get(key), dict):
            merge(dst[key], value)
        else:
            dst[key] = value


def load(name):
    data = yaml.safe_load((ROOT / "config" / name).read_text())
    return data["raviro"]["ros__parameters"]


def main():
    params = {}
    for name in OVERLAYS:
        merge(params, load(name))
        if name == "p26p_performance.yaml":
            # The last overlay must not silently change health, geometry or
            # estimator gates; it is limited to ordering/threading/compute.
            allowed = {"reorder_ms", "compute"}
            unexpected = set(load(name)) - allowed
            if unexpected:
                raise SystemExit(
                    "P26-P overlay adds unexpected top-level keys: %s"
                    % sorted(unexpected))
    compute = params["compute"]
    checks = {
        "reorder_ms": params["reorder_ms"] == 40,
        "stereo_tolerance_ms < reorder_ms":
            params["timing"]["stereo_tolerance_ms"] < params["reorder_ms"],
        "max_visual_lag_ms > reorder_ms":
            compute["max_visual_lag_ms"] > params["reorder_ms"],
        "balanced_visual_budget": compute["balanced_visual_budget"] is True,
        "native_image_parallel": compute["native_image_parallel"] is True,
        "opencv_threads": compute["opencv_threads"] == 4,
        "vision_threads": compute["vision_threads"] == 3,
        "parallel_lk disabled for native backend": compute["parallel_lk"] is False,
        "cpu_affinity": compute["cpu_affinity"] == "auto",
        "visual_budget_ms": compute["visual_budget_ms"] == 880.0,
        "three cameras enabled": params["enable"]["mono"] is True
            and params["enable"]["left"] is True and params["enable"]["right"] is True,
        "ToF remains disabled": params["enable"]["tof"] is False,
        "batch gauge": params["vision"]["batch_gauge"] is True,
        "transported gauge off": params["vision"]["transported_gauge"] is False,
        "mono cadence": compute["mono_min_period_ms"] == 90.0,
    }
    failed = [name for name, ok in checks.items() if not ok]
    if failed:
        raise SystemExit("P26-P config contract FAIL: " + ", ".join(failed))
    print("P26-P config contract PASS: reorder=%dms budget=%.0fms affinity=%s native=%s threads=%d" % (
        params["reorder_ms"], compute["visual_budget_ms"], compute["cpu_affinity"],
        compute["native_image_parallel"], compute["opencv_threads"]))
    # P26-S is additive: only the three experiment switches and prep affinity
    # may differ from the validated DS layer.
    s_overlay = load("p26s_pipeline.yaml")
    if set(s_overlay) != {"compute", "vision"} or set(s_overlay["compute"]) != {
        "preprocess_threads", "preprocess_cpu_affinity"
    } or set(s_overlay["vision"]) != {
        "batch_landmark_observations", "stereo_temporal_gate"
    }:
        raise SystemExit("P26-S overlay changes the frozen DS contract")
    merged = copy.deepcopy(params)
    merge(merged, s_overlay)
    assert merged["compute"]["preprocess_threads"] == 2
    assert merged["compute"]["preprocess_cpu_affinity"] == "spare"
    assert merged["vision"]["batch_landmark_observations"] is False
    assert isinstance(merged["vision"]["stereo_temporal_gate"], bool)
    for group, keys in s_overlay.items():
        for key in keys:
            assert key not in params[group]
            del merged[group][key]
    assert merged == params, "P26-S changes base parameters"
    print("P26-S config contract PASS: frozen DS settings, optional prep/gate/landmark switches")
    merge(merged, s_overlay)
    original=copy.deepcopy(merged)
    t_overlay=load("p26t_openvins_consistency.yaml")
    assert set(t_overlay)=={"compute","vision"}
    assert set(t_overlay["compute"])=={"opencv_threads","preprocess_threads"}
    assert set(t_overlay["vision"])=={"feature_lifecycle","two_view_mono",
        "anchored_triangulation","sparse_visual_covariance","fixed_linearization","reference_jacobians"}
    merge(merged,t_overlay)
    assert merged["compute"]["opencv_threads"]==4
    assert merged["compute"]["preprocess_threads"]==0
    assert all(merged["vision"][k] for k in t_overlay["vision"])
    for group, entries in t_overlay.items():
        for key in entries:
            if key in original[group]:
                merged[group][key]=original[group][key]
            else:
                del merged[group][key]
    assert original==merged
    only=load("p26t_msckf_only.yaml")
    assert only=={"landmarks_per_camera":0,"vision":{"mono_landmarks":0}}
    print("P26-T config contract PASS: fixed health/calibration/scheduling, four OpenCV threads")
    u_overlay=load("p26u_robust_vision.yaml")
    assert set(u_overlay)=={"pixel_sigma","landmarks_per_camera","compute","vision"}
    assert u_overlay["landmarks_per_camera"]==18
    assert set(u_overlay["compute"])=={"opencv_threads","preprocess_threads"}
    assert u_overlay["compute"]=={"opencv_threads":4,"preprocess_threads":0}
    uv=u_overlay["vision"]
    assert set(uv)=={"mono_landmarks","feature_lifecycle","two_view_mono",
        "anchored_triangulation","reference_jacobians","fixed_linearization",
        "sparse_visual_covariance","mono_pixel_sigma","flow_consensus",
        "robust_triangulation","robust_track_innovation","mono_parallax_gate",
        "paired_landmark_update","batch_landmark_observations"}
    assert uv["mono_landmarks"]==6 and uv["sparse_visual_covariance"] is True
    assert all(uv[k] is False for k in ("feature_lifecycle","two_view_mono",
        "anchored_triangulation","reference_jacobians","fixed_linearization",
        "flow_consensus","robust_triangulation","robust_track_innovation",
        "mono_parallax_gate","paired_landmark_update","batch_landmark_observations"))
    assert u_overlay["pixel_sigma"]>0. and (uv["mono_pixel_sigma"]==-1. or
        u_overlay["pixel_sigma"]<=uv["mono_pixel_sigma"]<=5.)
    u=copy.deepcopy(original);merge(u,u_overlay)
    for key in ("enable","timing","extrinsics","intrinsics","imu","reorder_ms","window"):
        assert u[key]==original[key]
    for key in ("visual_budget_ms","cpu_affinity","mono_min_period_ms","max_visual_lag_ms"):
        assert u["compute"][key]==original["compute"][key]
    print("P26-U config contract PASS: preserved health/IMU/calibration, three cameras, bounded compute")



if __name__ == "__main__":
    main()
