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
#endif
