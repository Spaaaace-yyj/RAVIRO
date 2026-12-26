"""Exercise real subscriptions and YAML-only calibration, without any TF publisher."""
import math
import os
import signal
import subprocess
import tempfile
import time

import numpy as np
import yaml
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String


def matrix(rotation, translation=(0., 0., 0.)):
    return [float(v) for row, offset in zip(rotation, translation)
            for v in (*row, offset)] + [0., 0., 0., 1.]


class NoAliasSafeDumper(yaml.SafeDumper):
    # ROS 2 Humble's parameter parser does not support YAML aliases.
    def ignore_aliases(self, data):
        return True


identity = matrix(((1, 0, 0), (0, 1, 0), (0, 0, 1)))
down = matrix(((1, 0, 0), (0, -1, 0), (0, 0, -1)))


def stamp(message, frame, t):
    sec = int(t)
    message.header.frame_id = frame
    message.header.stamp.sec = sec
    message.header.stamp.nanosec = int((t - sec) * 1e9)
    return message


def run_case(node, mode):
    stereo = mode.startswith("stereo")
    yaml_intrinsics = mode.startswith("stereo_yaml")
    p26s = mode.endswith("_p26s")
    p26p = p26s or mode.endswith("_p26p")
    p26r = p26p or mode.endswith("_p26r")
    p26 = p26r or mode.endswith("_p26")
    p2 = p26 or mode.endswith(("_p2", "_p21", "_p22", "_p23", "_p25", "_p25r"))
    p21 = p26 or mode.endswith(("_p21", "_p22", "_p23", "_p25", "_p25r"))
    p22 = p26 or mode.endswith(("_p22", "_p23", "_p25", "_p25r"))
    p23 = p26 or mode.endswith(("_p23", "_p25", "_p25r"))
    p25 = mode.endswith("_p25")
    p25r = p26 or mode.endswith("_p25r")
    enabled = ("left", "right", "mono") if p26 else (("left", "right") if stereo else ("mono", "tof"))
    params = {
        "use_sim_time": False, "publish_tf": False, "publish_prediction": False,
        "reorder_ms": 80, "extrinsics.source": "yaml",
        "compute.vision_threads": 3, "compute.opencv_threads": 1,
        "extrinsics.T_base_imu": identity,
        "topics.imu": "/config_test/imu", "frames.imu": "test_imu",
    }
    if p2:
        params.update({"reorder_ms": 15,
                       "compute.fast_prediction": True,
                       "compute.coalesce_stereo": True,
                       "compute.max_visual_lag_ms": 100.,
                       "vision.persistent_updates": True,
                       "vision.innovation_gate": True})
    if p21:
        params["imu.hybrid_input"] = True
    if p22:
        params["vision.gauge_consistency"] = True
        params["vision.gyro_bias_gain"] = .25
    if p23:
        params.update({"vision.gyro_bias_gain": 1.,
                       "vision.rotation_tracking": True,
                       "imu.gyro_bias_guard": True,
                       "imu.init_duration": .5})
    if p25:
        params.update({"vision.transported_gauge": True,
                       "vision.gauge_reset_landmarks": False,
                       "vision.gauge_reset_msckf": False})
    if p25r:
        params.update({"vision.batch_gauge": True,
                       "vision.gauge_reset_landmarks": False,
                       "vision.gauge_reset_msckf": False,
                       "debug.images": True, "debug.image_hz": 5.})
    if p26:
        params.update({"vision.async_tracks": True, "vision.mono_features": 60,
                       "vision.mono_landmarks": 6, "vision.mono_factor_reserve": 20,
                       "vision.mono_track_update_sec": .18, "window": 14,
                       "compute.parallel_lk": True, "compute.parallel_rectify": True,
                       "compute.mono_min_period_ms": 50.})
    if p26r:
        params.update({"vision.retain_short_tracks": True,
                       "vision.rolling_visual_evidence": True,
                       "vision.clone_horizon": .45,
                       "compute.stereo_priority": True,
                       "compute.parallel_lk": False, "compute.mono_min_period_ms": 90.})
    if p26p:
        params.update({"compute.balanced_visual_budget": True,
                       "compute.native_image_parallel": True,
                       "compute.prune_reverse_lk": True,
                       "compute.opencv_threads": 3})
    if p26s:
        params.update({"reorder_ms": 40, "compute.preprocess_threads": 2,
                       "compute.preprocess_cpu_affinity": "",
                       "vision.batch_landmark_observations": False,
                       "vision.stereo_temporal_gate": True})
    for label in ("left", "right", "mono", "tof"):
        params["enable." + label] = label in enabled
        params["frames." + label] = "test_" + label
        params["topics." + label + "_info"] = "/config_test/" + label + "/info"
        params["topics." + label + ("_range" if label == "tof" else "_image")] = (
            "/config_test/" + label + "/data")
    if yaml_intrinsics:
        params["intrinsics.source"] = "yaml"
        params["timing.left_offset_sec"] = .003
        params["timing.right_offset_sec"] = .003
        params["timing.stereo_tolerance_ms"] = 3.
        for label in enabled:
            key = "intrinsics." + label
            params[key+".width"], params[key+".height"] = 320, 240
            params[key+".K"] = [200.,200.,159.5,119.5]
            params[key+".D"] = [0.,0.,0.,0.]
    if stereo:
        params["extrinsics.T_imu_left"] = identity
        params["extrinsics.T_imu_right"] = matrix(
            ((1, 0, 0), (0, 1, 0), (0, 0, 1)), (.04, 0., 0.))
    if p26:
        params["extrinsics.T_imu_mono"] = down
        params["timing.mono_offset_sec"] = .001
    if not stereo:
        params["extrinsics.T_imu_mono"] = down
        params["extrinsics.T_imu_tof"] = down
    status, odom, fast, fast_status = [], [], [], []
    debug = []
    mono_debug = []
    imu_stamps = set()
    subscribers = [
        node.create_subscription(String, "/raviro/status",
                                 lambda m: status.append(m.data), 10),
        node.create_subscription(Odometry, "/raviro/odometry",
                                 lambda m: odom.append(m), 10)]
    if p2:
        subscribers += [
            node.create_subscription(Odometry, "/raviro/imu_propagate",
                                     lambda m: fast.append(m), 10),
            node.create_subscription(String, "/raviro/prediction_status",
                                     lambda m: fast_status.append(m.data), 10)]
    if p25r:
        subscribers.append(node.create_subscription(Image, "/raviro/debug/stereo",
                                                      lambda m: debug.append(m), qos_profile_sensor_data))
    if p26:
        subscribers.append(node.create_subscription(Image, "/raviro/debug/mono",
                                                      lambda m: mono_debug.append(m), qos_profile_sensor_data))
    pubs = {}
    imu = node.create_publisher(Imu, "/config_test/imu", qos_profile_sensor_data)
    for label in enabled:
        pubs[label] = (
            (None if yaml_intrinsics else
             node.create_publisher(CameraInfo, "/config_test/" + label + "/info",
                                   qos_profile_sensor_data)),
            node.create_publisher(Image, "/config_test/" + label + "/data",
                                  qos_profile_sensor_data))
    rng = np.random.default_rng(42)
    left = rng.integers(0, 256, size=(240, 320), dtype=np.uint8)
    right = np.roll(left, -8, axis=1)
    y, x = np.mgrid[:8, :8]
    distance = np.sqrt(1 + ((x-3.5)/5.)**2 + ((y-3.5)/5.)**2).astype("<f4")
    data = {"left": left, "right": right, "mono": left, "tof": distance}

    with tempfile.TemporaryDirectory() as tmp:
        config = os.path.join(tmp, "test.yaml")
        logfile = os.path.join(tmp, "node.log")
        with open(config, "w") as f:
            yaml.dump({"raviro": {"ros__parameters": params}}, f, Dumper=NoAliasSafeDumper)
        with open(logfile, "w") as log:
            proc = subprocess.Popen(
                ["ros2", "run", "raviro", "raviro_node", "--ros-args",
                 "--params-file", config],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                until = time.monotonic() + 15
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.1)
                    if (imu.get_subscription_count() and
                            all(p.get_subscription_count() for pair in pubs.values()
                                for p in pair if p is not None)):
                        break
                    assert proc.poll() is None, "node exited during startup"
                else:
                    raise AssertionError("enabled subscriptions not discovered")
                for label in set(("left", "right", "mono", "tof")) - set(enabled):
                    for topic in ("info", "data"):
                        assert not any(e.node_name == "raviro" for e in
                                       node.get_subscriptions_info_by_topic(
                                           f"/config_test/{label}/{topic}"))
                assert not any(e.node_name == "raviro" for e in
                               node.get_subscriptions_info_by_topic("/tf_static"))
                if yaml_intrinsics:
                    for label in enabled:
                        assert not any(e.node_name == "raviro" for e in
                                       node.get_subscriptions_info_by_topic(
                                           f"/config_test/{label}/info"))
                start = time.time()
                for i in range(75):
                    t = start + i * .033
                    for offset in (-.022, -.011, 0.):
                        m = stamp(Imu(), "test_imu", t + offset)
                        m.linear_acceleration.z = 9.81
                        imu_stamps.add((m.header.stamp.sec, m.header.stamp.nanosec))
                        imu.publish(m)
                    for label in enabled:
                        f = 5. if label == "tof" else 200.
                        h, w = data[label].shape
                        cx, cy = (w-1)/2., (h-1)/2.
                        ci = stamp(CameraInfo(), "test_" + label, t)
                        ci.width, ci.height = w, h
                        ci.k = [f, 0., cx, 0., f, cy, 0., 0., 1.]
                        ci.p = [f, 0., cx, -8. if label == "right" else 0.,
                                0., f, cy, 0., 0., 0., 1., 0.]
                        image_t = t
                        if yaml_intrinsics:
                            # Different delivered stamps, same calibrated time base.
                            image_t = t - .003 + (.001 if label == "right" else 0.)
                        im = stamp(Image(), "test_" + label, image_t)
                        im.width, im.height = w, h
                        im.encoding = "32FC1" if label == "tof" else "mono8"
                        im.step = w * data[label].dtype.itemsize
                        im.data = data[label].tobytes()
                        if pubs[label][0] is not None:
                            pubs[label][0].publish(ci)
                        pubs[label][1].publish(im)
                    deadline = time.monotonic() + .035
                    while time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=.003)
                # The estimator runs on a separate thread; let its reorder
                # buffer flush while keeping the subscriber responsive.
                deadline = time.monotonic() + 2.
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.02)
                expected = "scale_source=1" if stereo else "scale_source=2"
                mask = "enabled_mask=23" if p26 else ("enabled_mask=19" if stereo else "enabled_mask=28")
                assert any(s.startswith("TRACKING ") and expected in s and mask in s
                           for s in status), f"no healthy metric status: {status[-3:]}"
                if yaml_intrinsics:
                    assert any(int(s.split("async_pairs=")[1].split()[0]) > 0
                               for s in status if "async_pairs=" in s)
                assert len(odom) > 10, f"only {len(odom)} odometry messages"
                assert all(math.isfinite(m.pose.pose.position.z) for m in odom)
                if p21:
                    assert any("imu_input_mask=63" in s for s in status)
                if p22 and not p23:
                    assert any("gauge_consistency=1" in s and "gyro_bias_gain=0.25" in s
                               for s in status)
                if p23:
                    assert any("rotation_tracking=1" in s and "gyro_bias_guard=1" in s
                               for s in status)
                if p25:
                    assert any("transported_gauge=1" in s and "fixed_linearization=0" in s
                               for s in status)
                if p25r:
                    assert any("batch_gauge=1" in s and "transported_gauge=0" in s
                               and "health_reason=" in s and "pos_variance_sum=" in s
                               for s in status)
                    assert debug, "no stereo debug image"
                    assert all(m.encoding == "bgr8" and m.width == 640 and m.height == 240
                               and m.step == 1920 and len(m.data) == 460800 for m in debug)
                if p26:
                    assert mono_debug and all(m.encoding == "bgr8" and m.width == 320
                                              and m.height == 240 for m in mono_debug)
                    assert any(("parallel_lk=0" if p26r else "parallel_lk=1") in s and "parallel_rectify=1" in s and "async_tracks=1" in s for s in status)
                    if p26r:
                        assert any("stereo_priority=1" in s and "rolling_visual_evidence=1" in s for s in status)
                    if p26p:
                        assert any("balanced_visual_budget=1" in s and "native_image_parallel=1" in s and "prune_reverse_lk=1" in s for s in status)
                    if p26s:
                        assert any("prep_threads=2" in s and "batched_landmarks=0" in s and "stereo_temporal_gate=1" in s for s in status)
                        assert max(int(s.split("prep_hits=")[1].split()[0]) for s in status if "prep_hits=" in s) > 0, "no prepared frames consumed"
                        assert max(int(s.split("prep_failed=")[1].split()[0]) for s in status if "prep_failed=" in s) == 0
                    assert any(int(s.split("mono_frames=")[1].split()[0]) > 0 for s in status)
                    assert any(int(s.split("mono_budget_skipped=")[1].split()[0]) > 0 for s in status)
                if p2:
                    assert len(fast) > 10, "fast prediction never initialized"
                    actual = [(m.header.stamp.sec,m.header.stamp.nanosec) for m in fast]
                    assert actual == sorted(set(actual)), "non-monotonic fast stamps"
                    assert set(actual) <= imu_stamps, "fast output stamp is not a real IMU sample"
                    assert any(s.startswith("valid=1") for s in fast_status)
                    print(f"Fast IMU output: {len(fast)} actual-sample timestamps")
                print(f"YAML-only {mode}: {len(odom)} odometry messages, TRACKING")
            finally:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
                log.flush()
                with open(logfile) as f:
                    print(f.read())
                for pair in pubs.values():
                    for p in pair:
                        if p is not None:
                            node.destroy_publisher(p)
                node.destroy_publisher(imu)
                for s in subscribers:
                    node.destroy_subscription(s)
                # Allow DDS to remove endpoints before the next case.
                time.sleep(.5)


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("raviro_config_test")
    try:
        run_case(node, "stereo")
        run_case(node, "stereo_yaml")
        run_case(node, "stereo_yaml_p2")
        run_case(node, "stereo_yaml_p21")
        run_case(node, "stereo_yaml_p22")
        run_case(node, "stereo_yaml_p23")
        run_case(node, "stereo_yaml_p25")
        run_case(node, "stereo_yaml_p25r")
        run_case(node, "stereo_yaml_p26")
        run_case(node, "stereo_yaml_p26r")
        run_case(node, "stereo_yaml_p26p")
        run_case(node, "stereo_yaml_p26s")
        run_case(node, "plane")
    finally:
        node.destroy_node()
        rclpy.shutdown()
