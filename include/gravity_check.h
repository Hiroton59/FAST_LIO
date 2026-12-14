#ifndef FASTLIO_GRAVITY_CHECK_H
#define FASTLIO_GRAVITY_CHECK_H
// 初期化の直後に，推定した姿勢 rot と重力 grav が静止中の加速度計と矛盾しないかを調べる．
// 静止中の加速度計は IMU 座標系で rotᵀ·(−grav) の向きを測るはず．その向きと
// 加速度の平均の向きとの角度 [deg] を返す．姿勢だけ回して重力を回し忘れると，
// 回した角度がそのまま出る．
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>

inline double gravityAlignmentErrorDeg(const Eigen::Matrix3d &rot, const Eigen::Vector3d &grav,
                                       const Eigen::Vector3d &mean_acc)
{
  const Eigen::Vector3d expected = rot.transpose() * (-grav);
  return std::atan2(expected.cross(mean_acc).norm(), expected.dot(mean_acc)) * 180.0 / M_PI;
}

// 初期位置を与えるときの重力（world 座標系）．IMU の初期化直後の姿勢 rot0 と重力 grav0 から，
// IMU 座標系で見た重力の向きを保ったまま姿勢を R_new にする：grav = R_new·rot0ᵀ·grav0．
// こうすると gravityAlignmentErrorDeg(R_new, grav, mean_acc) は初期化直後と同じ値（ふつう 0）になる．
inline Eigen::Vector3d gravityForNewPose(const Eigen::Matrix3d &R_new, const Eigen::Matrix3d &rot0,
                                         const Eigen::Vector3d &grav0)
{
  return R_new * rot0.transpose() * grav0;
}

// 2 つのベクトルの間の角度 [deg]
inline double vectorAngleDeg(const Eigen::Vector3d &a, const Eigen::Vector3d &b)
{
  return std::atan2(a.cross(b).norm(), a.dot(b)) * 180.0 / M_PI;
}

// 重力の向き g（下向き）を (0, 0, -1) に重ねる最小の回転（回転軸は水平なので yaw の向きは変わらない）．
// 地図を重力で水平にするのに使う（test/prior_map/level_map.py と同じ計算）
inline Eigen::Matrix3d levelingRotation(const Eigen::Vector3d &g)
{
  return Eigen::Quaterniond::FromTwoVectors(g.normalized(), Eigen::Vector3d(0, 0, -1)).toRotationMatrix();
}

// 向き yaw [rad] を固定して，base の上向き up_base（base の座標系）が地図の上向き up_map に重なる roll・pitch [rad] を求める．
// R = Rz(yaw)·Ry(pitch)·Rx(roll)．ガウス・ニュートン（数値微分）．地図が水平（up_map = z）なら加速度計の傾きそのもの
inline Eigen::Vector2d rollPitchFromGravity(double yaw, const Eigen::Vector3d &up_base, const Eigen::Vector3d &up_map)
{
  auto R = [yaw](double r, double p) {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())).toRotationMatrix();
  };
  const Eigen::Vector3d ub = up_base.normalized(), um = up_map.normalized();
  Eigen::Vector2d x(0.0, 0.0);
  for (int it = 0; it < 20; ++it)
  {
    const Eigen::Vector3d f = R(x[0], x[1]) * ub - um;
    Eigen::Matrix<double, 3, 2> J;
    const double h = 1e-7;
    J.col(0) = (R(x[0] + h, x[1]) * ub - um - f) / h;
    J.col(1) = (R(x[0], x[1] + h) * ub - um - f) / h;
    const Eigen::Vector2d dx = (J.transpose() * J).ldlt().solve(-J.transpose() * f);
    x += dx;
    if (dx.norm() < 1e-12) break;
  }
  return x;
}
#endif
