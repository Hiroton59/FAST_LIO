// 初期姿勢を与えたときに重力も一緒に回しているかの試験．
// 静止中の IMU データを合成して ImuProcess（IMU_init）で初期化し，
// rotᵀ·(−grav) と加速度の平均の向きの角度差を調べる．
#include <gtest/gtest.h>
#include <random>
#include <rclcpp/rclcpp.hpp>  // common_lib.h が rclcpp を前提にしている
#include "IMU_Processing.hpp"
#include "gravity_check.h"

namespace
{
M3D rpy(double r, double p, double y)  // [deg]，R = Rz·Ry·Rx（パラメータ mapping.init_rpy_deg と同じ）
{
  const double d = M_PI / 180.0;
  return (Eigen::AngleAxisd(y * d, V3D::UnitZ()) * Eigen::AngleAxisd(p * d, V3D::UnitY()) *
          Eigen::AngleAxisd(r * d, V3D::UnitX())).toRotationMatrix();
}

// 初期化して角度差 [deg] を返す．acc は静止中の加速度の真値 [g]（Livox は g 単位）．
double initAndCheck(const M3D &init_rot, bool rotate_grav, const V3D &acc)
{
  ImuProcess imu;
  imu.init_rot = init_rot;
  imu.init_pos = V3D(0.3, 0.02, 0.05);
  imu.init_rotate_grav = rotate_grav;
  esekfom::esekf<state_ikfom, 12, input_ikfom> kf;

  std::mt19937 rng(1);
  std::normal_distribution<double> acc_noise(0.0, 0.015), gyr_noise(0.0, 0.002);
  MeasureGroup meas;
  meas.lidar_beg_time = 100.0;
  meas.lidar_end_time = 100.1;
  for (int i = 0; i < 200; ++i)  // 200 Hz で 1 秒
  {
    auto m = std::make_shared<sensor_msgs::msg::Imu>();
    const double t = 99.0 + i * 0.005;
    m->header.stamp.sec = static_cast<int32_t>(t);
    m->header.stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
    m->linear_acceleration.x = acc.x() + acc_noise(rng);
    m->linear_acceleration.y = acc.y() + acc_noise(rng);
    m->linear_acceleration.z = acc.z() + acc_noise(rng);
    m->angular_velocity.x = 0.001 + gyr_noise(rng);
    m->angular_velocity.y = -0.002 + gyr_noise(rng);
    m->angular_velocity.z = gyr_noise(rng);
    meas.imu.push_back(m);
  }
  PointCloudXYZI::Ptr out(new PointCloudXYZI());
  imu.Process(meas, kf, out);
  EXPECT_TRUE(imu.init_done());
  const state_ikfom s = kf.get_x();
  return gravityAlignmentErrorDeg(s.rot.toRotationMatrix(), V3D(s.grav[0], s.grav[1], s.grav[2]),
                                  imu.init_mean_acc());
}

// bag 1 の静止中の加速度の平均（IMU が約 17° 前に傾いている）
const V3D kAccBag1(-0.2955, -0.0037, 0.9496);
}  // namespace

TEST(GravityInit, CheckFunction)
{
  const V3D g(0, 0, -G_m_s2);
  EXPECT_NEAR(gravityAlignmentErrorDeg(M3D::Identity(), g, V3D(0, 0, 1)), 0.0, 1e-9);
  EXPECT_NEAR(gravityAlignmentErrorDeg(rpy(0, 15, 0), g, V3D(0, 0, 1)), 15.0, 1e-9);
  EXPECT_NEAR(gravityAlignmentErrorDeg(rpy(0, 15, 0), rpy(0, 15, 0) * g, V3D(0, 0, 1)), 0.0, 1e-9);
}

TEST(GravityInit, CorrectImplementationWithinHalfDegree)
{
  const double angles[][3] = {{0, 0, 0}, {0, 15, 0}, {0, 30, 0}, {0, 0, 15}, {5, -10, 90}};
  for (const auto &a : angles)
  {
    EXPECT_LE(initAndCheck(rpy(a[0], a[1], a[2]), true, kAccBag1), 0.5)
        << "rpy " << a[0] << " " << a[1] << " " << a[2];
  }
}

TEST(GravityInit, ForgettingToRotateGravityIsDetected)
{
  // init_rotate_gravity: false で 15° 回す（誤った実装）
  EXPECT_GE(initAndCheck(rpy(0, 15, 0), false, kAccBag1), 10.0);
}

TEST(GravityInit, InitialPoseIsApplied)
{
  ImuProcess imu;
  imu.init_rot = rpy(0, 15, 0);
  imu.init_pos = V3D(0.3, 0.02, 0.05);
  esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
  MeasureGroup meas;
  for (int i = 0; i < 50; ++i)
  {
    auto m = std::make_shared<sensor_msgs::msg::Imu>();
    m->linear_acceleration.x = kAccBag1.x();
    m->linear_acceleration.y = kAccBag1.y();
    m->linear_acceleration.z = kAccBag1.z();
    meas.imu.push_back(m);
  }
  PointCloudXYZI::Ptr out(new PointCloudXYZI());
  imu.Process(meas, kf, out);
  const state_ikfom s = kf.get_x();
  EXPECT_TRUE(s.rot.toRotationMatrix().isApprox(rpy(0, 15, 0), 1e-9));
  EXPECT_TRUE(s.pos.isApprox(V3D(0.3, 0.02, 0.05), 1e-12));
  // S2 は大きさを 98090/10000 = 9.809 に固定して持つ（use-ikfom.hpp）
  EXPECT_NEAR(V3D(s.grav[0], s.grav[1], s.grav[2]).norm(), 9.809, 1e-9);
}

TEST(GravityInit, GravityForNewPoseKeepsAlignment)
{
  // IMU の初期化直後（姿勢 rot0，重力 grav0 は静止中の加速度と合っている）から，
  // 初期位置の姿勢 R_new に置き換えたとき，grav = R_new·rot0ᵀ·grav0 なら加速度との差は 0 のまま．
  // 重力を置き換えない（grav0 のまま）と，R_new と rot0 の傾きの差がそのまま出る．
  const M3D rot0 = Eye3d;
  const V3D grav0 = -kAccBag1.normalized() * 9.809;
  const M3D R_new = rpy(-0.413, 3.557 + 15.0, -171.42);
  const V3D g = gravityForNewPose(R_new, rot0, grav0);
  EXPECT_LT(gravityAlignmentErrorDeg(R_new, g, kAccBag1), 1e-6);
  EXPECT_NEAR(g.norm(), 9.809, 1e-9);
  EXPECT_GE(gravityAlignmentErrorDeg(R_new, grav0, kAccBag1), 10.0);
}

TEST(GravityInit, LevelingRotationKeepsYaw)
{
  // 地図の重力（bag 1 の map.yaml）を -z に重ねる回転：回転角は傾きと同じ，x 軸の向き（yaw）はほぼ変わらない
  const V3D g(0.039913293, 0.003670608, -0.999196405);
  const M3D Rl = levelingRotation(g);
  EXPECT_LT(vectorAngleDeg(Rl * g, V3D(0, 0, -1)), 1e-6);
  EXPECT_NEAR(Eigen::AngleAxisd(Rl).angle() * 180.0 / M_PI, vectorAngleDeg(g, V3D(0, 0, -1)), 1e-9);
  const V3D fx = Rl * V3D::UnitX();
  EXPECT_LT(std::fabs(std::atan2(fx.y(), fx.x()) * 180.0 / M_PI), 0.01);
}

TEST(GravityInit, RollPitchFromGravityOnLevelMap)
{
  // 地図が水平なら，向き yaw によらず roll・pitch は base の上向き（加速度計）の傾きそのもの
  const M3D Rtilt = rpy(-0.6, 2.2, 0);
  const V3D up_base = Rtilt.transpose() * V3D(0, 0, 1);
  for (double yaw : {0.0, 90.0, -171.42})
  {
    const Eigen::Vector2d rp = rollPitchFromGravity(yaw * M_PI / 180.0, up_base, V3D(0, 0, 1));
    EXPECT_NEAR(rp[0] * 180.0 / M_PI, -0.6, 1e-6);
    EXPECT_NEAR(rp[1] * 180.0 / M_PI, 2.2, 1e-6);
  }
}
