#include "camera_renderer.hpp"
#include "raviro.hpp"
#include "sensor_rig.hpp"
#include <cstdio>
#include <stdexcept>
using namespace raviro;
namespace {
void pose(Camera &c, const drone::SensorPose &p) {
  auto q = p.quaternion_xyzw;
  c.rot = Eigen::Quaterniond(q[3], q[0], q[1], q[2]).toRotationMatrix();
  c.p = Eigen::Map<const V>(p.position.data());
}
struct Trial {
  Estimator e;
  V origin = V::Zero();
  std::string name;
  double sum = 0, peak = 0, vel = 0, end = 0, att = 0;
  int count = 0, lost = 0, plane_frames = 0, mono_frames = 0, stereo_frames = 0,
      right_frames = 0, healthy_frames = 0, map_frames = 0, coasting = 0;
  void score(mjData *d) {
    if (!e.ready || d->time < .4)
      return;
    auto &x = e.output.x;
    V p = Eigen::Map<V>(d->qpos) - origin;
    end = (x.p - p).norm();
    sum += end * end;
    peak = std::max(peak, end);
    count++;
    vel += (x.v - Eigen::Map<V>(d->qvel)).squaredNorm();
    auto q = d->qpos + 3;
    double a = Eigen::Quaterniond(q[0], q[1], q[2], q[3])
                   .angularDistance(Eigen::Quaterniond(x.rot));
    att += a * a;
    if (!e.output.P.allFinite() || e.output.P.diagonal().minCoeff() < -1e-7 ||
        !std::isfinite(end))
      throw std::runtime_error("numerical failure");
  }
};
} // namespace
extern "C" int simulate(const char *file, int down, int shock) {
  cv::setNumThreads(1);
  char error[1024] = {};
  mjModel *m = mj_loadXML(file, nullptr, error, sizeof(error));
  if (!m) {
    fprintf(stderr, "%s\n", error);
    return 1;
  }
  auto *d = mj_makeData(m);
  d->qpos[2] = 1.25;
  if (shock == 2)
    d->qpos[1] = 28.5;
  int contacts = 0;
  double peak_accel = 0;
  mj_forward(m, d);
  drone::CameraRenderer render;
  int fail = 0;
  try {
    auto c = drone::RigConfig::Default();
    drone::SensorRig rig;
    if (down) {
      auto f = c.cameras[0].pose;
      for (int i : {0, 1}) {
        c.cameras[i].pose = c.tof_pose;
        c.cameras[i].pose.position = {0, i == 0 ? .03 : -.03, -.045};
      }
      c.cameras[2].pose = f;
      c.cameras[2].pose.position = {.1, 0, 0};
    }
    rig.Configure(m, d, c);
    std::vector<Trial> trials;
    std::vector<std::string> cases = {"full", "no_jump"};
    if (!shock)
      cases = {"full", "left", "right", "mono", "tof", "imu", "launch"};
    if (shock == 4 || shock == 5)
      cases = {"white_left", "white_right", "white_both"};
    if (shock == 6)
      cases = {"mono_imu", "left_imu", "right_imu", "all_blind"};
    if (shock == 1)
      cases.insert(cases.end(),
                   {"cam_gap", "imu_gap", "joint_gap", "gyro_clip", "long"});
    for (const auto &name : cases) {
      Trial a;
      a.name = name;
      a.origin = Eigen::Map<V>(d->qpos);
      a.e.cfg.jump = name != "no_jump";
      for (int i = 0; i < 3; i++)
        pose(a.e.cam[i], rig.CameraExtrinsic(d, i));
      pose(a.e.cam[3], c.tof_pose);
      trials.push_back(a);
    }
    drone::SampleClock images, tof;
    auto sensor = [&](const char *name) {
      return Eigen::Map<V>(d->sensordata +
                           m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, name)]);
    };
    for (int step = 0; step <= (shock == 6   ? 11000
                                : shock >= 4 ? 3500
                                             : 1500);
         step++) {
      double time = d->time;
      auto *force = d->xfrc_applied + 6 * rig.BaseBody();
      double u = time - .4;
      force[0] = u > 0 ? 1.4 * std::sin(3 * u) : 0;
      force[1] = u > 0 ? .8 * std::sin(4 * u) : 0;
      force[2] = 9.81 + (u > 0 ? .55 * std::sin(5 * u) : 0);
      force[5] = u > 0 ? .004 * std::sin(4 * u) : 0;
      if (shock == 4) {
        // Stationary, zero visual parallax. The ToF plane must supply
        // metric depth support without translating to create parallax.
        force[0] = force[1] = force[5] = 0;
        force[2] = 9.81;
      }
      if (shock == 5) {
        force[0] = u > 0 ? .45 * std::sin(2 * u) : 0;
        force[1] = u > 0 ? .25 * std::sin(3 * u) : 0;
        force[2] = 9.81;
        force[5] = 0;
      }
      if (shock == 6) {
        // Move first to establish independent monocular depths, then hover
        // under truth-based simulation-only velocity damping, with no ToF.
        // Resume translation before restoring sensors.
        const double move =
            (time > .4 && time < 2.5) || (time > 17. && time < 19.) ? .45 : 0.;
        force[0] = 3.0 * (move - d->qvel[0]);
        force[1] = -3.0 * d->qvel[1];
        force[2] = 9.81 - 3.0 * d->qvel[2] - 4.0 * (d->qpos[2] - 1.25);
        force[5] = 0.;
      }
      if (shock == 2) {
        force[0] = 0;
        force[1] = u > 0 && u < .5 ? 5. : 0;
        force[2] = 9.81;
        force[5] = 0;
      }
      if (shock == 1 && step == 706)
        force[0] -= 400;
      mj_forward(m, d);
      if (d->ncon)
        contacts++;
      peak_accel = std::max(peak_accel, sensor("accel").cwiseAbs().maxCoeff());
      V g = sensor("gyro"),
        a = sensor("accel").cwiseMax(-156.96).cwiseMin(156.96);
      if (shock == 3 && step == 706)
        a.x() = 156.96;
      bool take = images.Due(time, 30), depth = tof.Due(time, 15);
      drone::TofFrame tf;
      if (depth)
        tf = rig.SampleTof(m, d);
      drone::CameraFrame frames[3];
      if (take)
        for (int i = 0; i < 3; i++)
          if (!render.Render(m, d, shock == 4 ? 640 : 320,
                             shock == 4 ? 480 : 240, frames[i],
                             rig.CameraId(i)))
            throw std::runtime_error("render");
      for (auto &test : trials) {
        auto &e = test.e;
        bool gap = time >= 1.1 && time < 1.28;
        bool launch = test.name == "launch" && time < .9;
        bool blind = time >= 1.39 && time < 1.49;
        bool dropimu =
            (blind && (test.name == "imu_gap" || test.name == "joint_gap")) ||
            (test.name == "long" && time > .8) || (test.name == "imu" && gap);
        if (!dropimu)
          e.imu(time, (test.name == "gyro_clip" && blind) ? V(35, 35, 35) : g,
                a);
        bool long_blind = shock == 6 && time >= 3. && time < 20.;
        if (depth && !(gap && test.name == "tof") && !launch) {
          auto &k = e.cam[3];
          k.fx = tf.fx;
          k.fy = tf.fy;
          k.cx = tf.cx;
          k.cy = tf.cy;
          if (long_blind)
            e.range(time, cv::Mat(8, 8, CV_32FC1, cv::Scalar(100)));
          else
            e.range(time, cv::Mat(8, 8, CV_32FC1, tf.ranges.data()));
        }
        if (take) {
          std::array<cv::Mat, 3> imgs;
          for (int i = 0; i < 3; i++) {
            auto &f = frames[i];
            auto &k = e.cam[i];
            k.fx = f.fx;
            k.fy = f.fy;
            k.cx = f.cx;
            k.cy = f.cy;
            if ((launch && (down ? i < 2 : i == 2)) ||
                (gap && test.name == std::array<std::string, 3>{"left", "right",
                                                                "mono"}[i]))
              continue;
            imgs[i] = cv::Mat(f.height, f.width, CV_8U, f.gray.data());
            if (long_blind && ((test.name == "mono_imu" && i != 2) ||
                               (test.name == "left_imu" && i != 0) ||
                               (test.name == "right_imu" && i != 1) ||
                               test.name == "all_blind"))
              imgs[i] = cv::Mat(f.height, f.width, CV_8U,
                                cv::Scalar(i == 1 ? 0 : 255));
            if ((shock == 4 || shock == 5) && time >= 1. && time < 6. &&
                ((i == 0 &&
                  (test.name == "white_left" || test.name == "white_both")) ||
                 (i == 1 &&
                  (test.name == "white_right" || test.name == "white_both"))))
              imgs[i] = cv::Mat(f.height, f.width, CV_8U, cv::Scalar(255));
          }
          if (!blind || (test.name != "cam_gap" && test.name != "joint_gap"))
            e.images(time, imgs);
          test.score(d);
          if ((shock == 4 || shock == 5) && time > 1.5 && time < 6. ||
              shock == 6 && time > 3.5 && time < 20.) {
            test.lost += e.health() == "LOST";
            test.coasting += e.health() == "COASTING";
            test.map_frames += e.stats.visual_map >= 5;
            test.healthy_frames += e.health() == "TRACKING";
            test.right_frames += e.stats.features[1] >= 5;
            test.plane_frames += e.stats.visual_plane >= 5;
            test.mono_frames += e.stats.visual_by_camera[2] >= 5;
            test.stereo_frames += e.stats.visual_stereo >= 5;
          }
        }
      }
      mj_step(m, d);
    }
    if (shock == 2) {
      printf("wall contact steps=%d peak=%.2f m/s^2\n", contacts, peak_accel);
      if (!contacts)
        fail = 1;
    }
    for (auto &test : trials) {
      auto &e = test.e;
      auto &s = e.stats;
      double rms = sqrt(test.sum / test.count);
      printf("%s shock=%d %-8s N=%d pos_rmse=%.5f peak=%.5f end=%.5f "
             "vel_rmse=%.5f rot_deg=%.4f stereo=%d mono=%d right=%d planes=%d "
             "clips=%d events=%d confirmed=%d rejected=%d score=%.2f %s\n",
             down ? "down" : "front", shock, test.name.c_str(), test.count, rms,
             test.peak, test.end, sqrt(test.vel / test.count),
             sqrt(test.att / test.count) * 57.29578, s.stereo, s.mono, s.right,
             s.planes, s.clips, s.events, s.confirmed, s.rejected, s.score,
             e.health().c_str());
      if (shock == 6) {
        printf("long dropout lost=%d coasting=%d map_frames=%d mono_frames=%d "
               "healthy_frames=%d map_added=%d\n",
               test.lost, test.coasting, test.map_frames, test.mono_frames,
               test.healthy_frames, s.map_added);
        if (!e.scale || test.healthy_frames ||
            (test.name != "all_blind" &&
             (e.health() != "TRACKING" || (test.lost || test.map_frames < 100 ||
                                           rms > .15 || test.peak > .3))) ||
            (test.name == "all_blind" && !test.lost))
          fail = 1;
        continue;
      }
      if (shock >= 4) {
        printf("occlusion lost=%d plane_frames=%d mono_frames=%d "
               "stereo_frames=%d right_frames=%d healthy_frames=%d "
               "map_frames=%d coasting=%d\n",
               test.lost, test.plane_frames, test.mono_frames,
               test.stereo_frames, test.right_frames, test.healthy_frames,
               test.map_frames, test.coasting);
        const bool must_track = test.name != "white_both" || !down;
        if ((test.name == "white_left" && test.right_frames < 50) ||
            test.healthy_frames || !e.scale || !e.stats.planes ||
            !e.stats.stereo || e.health() != "TRACKING" ||
            (must_track &&
             (test.lost ||
              (shock == 4 && test.plane_frames + test.map_frames < 50) ||
              test.stereo_frames ||
              (!down && shock == 4 && test.mono_frames < 50) || rms > .12 ||
              test.peak > .25)))
          fail = 1;
        continue;
      }
      if (test.count < 70 || !e.scale || !s.stereo || !s.mono || !s.planes ||
          (shock && test.name == "full" && (!s.clips || !s.events)) ||
          (shock == 3 && test.name == "full" && (!s.rejected || s.confirmed)) ||
          ((shock == 1 || shock == 2) && test.name == "full" && !s.confirmed) ||
          (test.name == "gyro_clip" &&
           (test.peak > .15 || sqrt(test.att / test.count) > .04)) ||
          (test.name == "left" && !s.right))
        fail = 1;
      if (test.name != "no_jump" &&
          (!(rms < (shock ? .25 : .12)) || test.end > .4))
        fail = 1;
    }
    fflush(stdout);
  } catch (const std::exception &ex) {
    fprintf(stderr, "%s\n", ex.what());
    fail = 1;
  }
  render.Release();
  mj_deleteData(d);
  mj_deleteModel(m);
  return fail;
}
