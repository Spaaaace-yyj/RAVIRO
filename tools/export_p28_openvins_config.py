#!/usr/bin/env python3
"""Generate matched P28 profiles from the calibrated RAVIRO rig and pinned OpenVINS."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from pathlib import Path
from export_openvins_config import export, read, write

ROOT = Path(__file__).resolve().parents[1]

def generate(source, template, output, rate, imu_calibration=None):
    p = read(source)["raviro"]["ros__parameters"]
    for mode in ("stereo", "three"):
        dest = output / mode
        common, _ = export(source, template, dest, rate, imu_calibration)
        est = read(dest / "estimator_config.yaml")
        cams = read(dest / "kalibr_imucam_chain.yaml")
        # Optional native timings point into /tmp, not an installed share directory.
        est["record_timing_information"] = False
        est["record_timing_filepath"] = f"/tmp/p28_{mode}_timing.txt"
        est["multi_threading_subs"] = False
        est["multi_threading_pubs"] = False
        if mode == "three":
            k = p["intrinsics"]["mono"]
            tf = p["extrinsics"]["T_imu_mono"]
            cams["cam2"] = dict(
                T_imu_cam=[tf[j:j+4] for j in range(0, 16, 4)],
                camera_model="pinhole", distortion_model="radtan",
                intrinsics=k["K"], distortion_coeffs=k["D"],
                resolution=[k["width"], k["height"]], cam_overlaps=[],
                rostopic=p["topics"]["mono_image"],
                timeshift_cam_imu=p["timing"]["mono_offset_sec"])
            # Preserve per-camera feature budgets (OpenVINS divides total by N)
            # and approximately the same temporal span at up to twice the event rate.
            est.update(max_cameras=3, num_pts=est["num_pts"]*3//2,
                       init_max_features=est["init_max_features"]*3//2,
                       max_clones=est["max_clones"]*2)
        write(dest / "estimator_config.yaml", est)
        write(dest / "kalibr_imucam_chain.yaml", cams)
        (dest / "BASELINE.txt").unlink()
        print(mode, "common offset:", common, "camera count:", est["max_cameras"])

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--raviro", type=Path, default=ROOT/"config/rm_flying_robot_p25a.yaml")
    ap.add_argument("--template", type=Path, default=ROOT/"third_party/open_vins/config/euroc_mav")
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--imu-rate", type=float, required=True)
    ap.add_argument("--imu-calibration", type=Path)
    a = ap.parse_args()
    generate(a.raviro, a.template, a.output, a.imu_rate, a.imu_calibration)
