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
#endif
