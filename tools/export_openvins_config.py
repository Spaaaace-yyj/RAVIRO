#!/usr/bin/env python3
"""Export calibrated stereo OpenVINS baseline, independent of RAVIRO code.

Use an installed/cloned upstream config template, not a bundled copy of it.
Only stereo is exported: current upstream ROS frontend treats >2 as mono;
different camera clock offsets must not be silently collapsed across 3 sensors.
"""
import argparse
import math
from pathlib import Path
import yaml


def read(path):
    # OpenCV FileStorage header is not valid standard YAML.
    return yaml.safe_load("\n".join(
        line for line in path.read_text().splitlines()
        if not line.startswith("%YAML:1.0")))


class OpenCVDumper(yaml.SafeDumper):
    def increase_indent(self, flow=False, indentless=False):
        # OpenCV FileStorage does not support indentless block sequences.
        return super().increase_indent(flow, False)


def write(path, data):
    path.write_text("%YAML:1.0\n---\n" + yaml.dump(
        data, Dumper=OpenCVDumper, sort_keys=False, default_flow_style=None, width=140))


def export(source, template, output, imu_rate, imu_calibration=None):
    if not math.isfinite(imu_rate) or imu_rate <= 0.:
        raise ValueError("supply actual IMU rate > 0 Hz")
    p = read(source)["raviro"]["ros__parameters"]
    if p["extrinsics"]["source"] != "yaml" or p["intrinsics"]["source"] != "yaml":
        raise ValueError("requires fixed calibrated YAML camera parameters")
    est = read(template / "estimator_config.yaml")
    ic = read(template / "kalibr_imu_chain.yaml")
    for key in ("use_fej", "use_stereo", "max_cameras", "calib_cam_intrinsics",
                "calib_cam_extrinsics", "calib_cam_timeoffset",
                "num_opencv_threads", "relative_config_imu", "relative_config_imucam"):
        if key not in est:
            raise ValueError(f"unrecognized upstream config (missing {key})")
    est.update(use_fej=True, use_stereo=True, max_cameras=2,
               calib_cam_intrinsics=False, calib_cam_extrinsics=False,
               calib_cam_timeoffset=False, calib_imu_intrinsics=False,
               calib_imu_g_sensitivity=False, num_opencv_threads=4,
               track_frequency=30., use_aruco=False, try_zupt=False,
               record_timing_information=True,
               record_timing_filepath=str(output.resolve()/"timing.txt"),
               relative_config_imu="kalibr_imu_chain.yaml",
               relative_config_imucam="kalibr_imucam_chain.yaml")
    # Native OpenVINS estimates one cam-to-IMU clock offset, from cam0.
    # The calibrated front offsets differ by only ~30 microseconds.
    offsets = [p["timing"][name+"_offset_sec"] for name in ("left","right")]
    if not all(math.isfinite(v) for v in offsets) or abs(offsets[0]-offsets[1]) > .0001:
        raise ValueError("front offsets differ >100 us; retime before using shared offset")
    common = sum(offsets)/2.
    cams = {}
    for i, name in enumerate(("left", "right")):
        tf = p["extrinsics"]["T_imu_"+name]
        k = p["intrinsics"][name]
        if len(tf)!=16 or len(k["K"])!=4 or len(k["D"])!=4:
            raise ValueError(f"unexpected calibration shape: {name}")
        cams[f"cam{i}"] = dict(
            T_imu_cam=[tf[j:j+4] for j in range(0,16,4)],
            camera_model="pinhole", distortion_model="radtan",
            intrinsics=k["K"], distortion_coeffs=k["D"],
            resolution=[k["width"],k["height"]],
            cam_overlaps=[1-i], rostopic=p["topics"][name+"_image"],
            timeshift_cam_imu=common)
    imu = ic["imu0"]
    fields=("gyroscope_noise_density","gyroscope_random_walk",
            "accelerometer_noise_density","accelerometer_random_walk")
    if imu_calibration:
        calibrated = read(imu_calibration)
        calibrated = calibrated.get("imu0",calibrated)
        for key in fields:
            imu[key] = float(calibrated[key])
        noise_source="provided calibrated noise and random walk"
    else:
        # Approximation for independent sampled white noise. Template
        # random walks remain provisional: these require static Allan data.
        imu["gyroscope_noise_density"]=p["imu"]["gyro_sigma"]/math.sqrt(imu_rate)
        imu["accelerometer_noise_density"]=p["imu"]["accel_sigma"]/math.sqrt(imu_rate)
        noise_source="RAVIRO sample std/sqrt(rate); upstream template random walks (unvalidated)"
    for field in fields:
        if not math.isfinite(imu[field]) or imu[field]<=0.:
            raise ValueError(f"invalid IMU noise: {field}")
    imu.update(rostopic=p["topics"]["imu"],update_rate=float(imu_rate),time_offset=0.)
    if output.exists() and any(output.iterdir()):
        raise FileExistsError("use a new/empty output folder, no template overwrite")
    output.mkdir(parents=True,exist_ok=True)
    write(output/"estimator_config.yaml",est)
    write(output/"kalibr_imu_chain.yaml",ic)
    write(output/"kalibr_imucam_chain.yaml",cams)
    (output/"BASELINE.txt").write_text(
        f"RAVIRO: {source}\nOpenVINS template: {template}\n"
        f"Front offsets: {offsets}; shared: {common}\n"
        f"IMU rate: {imu_rate} Hz; noise: {noise_source}\n"
        "Fixed camera calibration, native OpenVINS stereo. Down camera omitted.\n")
    return common, noise_source


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raviro",type=Path,required=True)
    parser.add_argument("--template",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--imu-rate",type=float,required=True,help="measured input Hz")
    parser.add_argument("--imu-calibration",type=Path,help="optional Kalibr/Allan IMU YAML")
    args=parser.parse_args()
    common,noise=export(args.raviro,args.template,args.output,args.imu_rate,args.imu_calibration)
    print(f"Exported stereo baseline: {args.output}; offset={common:.9f} s; {noise}")


if __name__=="__main__":
    main()
