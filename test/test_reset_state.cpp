// 地図固定モードのリセットで使う重力とバイアスの試験（段階 4 の設計，段階 5 の試験 9）．
//  - 控え（BiasSnapshotBuffer）の取り方と選び方
//  - chooseResetValues：重力は地図のメタデータ，バイアスは「最初に OK でなくなった時刻 − lookback」以前で最も新しい控え
//  - 破綻した状態（重力が傾き，ba が外れた）から，置き換えた場合と今の値をそのまま使った場合を
//    FAST-LIO の ESKF の予測（get_f）で 1 秒進め，静止しているはずの IMU の位置のずれを比べる
#include <gtest/gtest.h>
#include <deque>
#include <rclcpp/rclcpp.hpp>  // common_lib.h が rclcpp を前提にしている
#include "common_lib.h"
#include "use-ikfom.hpp"
#include "reset_state.h"

namespace
{
const V3D kMapGravDir(0.031476902, 0.002831481, -0.999500469);  // map_level2 の gravity_direction（map 座標系）
const V3D kBaTrue(-0.0820225, 0.0146938, -0.128643);              // bag 1 の地図作成の終わりの ba
const V3D kBgTrue(0.0012, -0.0008, 0.0005);

void dummyH(state_ikfom &, esekfom::dyn_share_datastruct<double> &d) { d.valid = false; }

M3D rpy(double r, double p, double y)  // [deg]
{
  const double d = M_PI / 180.0;
  return (Eigen::AngleAxisd(y * d, V3D::UnitZ()) * Eigen::AngleAxisd(p * d, V3D::UnitY()) *
          Eigen::AngleAxisd(r * d, V3D::UnitX())).toRotationMatrix();
}

// 状態 x から，静止している IMU の測定値（真の重力と真のバイアス）で T 秒予測し，位置のずれ [m] を返す
double staticDrift(const state_ikfom &x0, const M3D &R_true, double T)
{
  esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
  double eps[23];
  for (double &e : eps) e = 0.001;
  kf.init_dyn_share(get_f, df_dx, df_dw, dummyH, 4, eps);
  state_ikfom x = x0;
  kf.change_x(x);
  const V3D g_true = kMapGravDir.normalized() * 9.809;
  input_ikfom in;
  in.acc = R_true.transpose() * (-g_true) + kBaTrue;  // 加速度計が測る比力 + バイアス
  in.gyro = kBgTrue;
  Eigen::Matrix<double, 12, 12> Q = process_noise_cov();
  double dt = 0.005;
  for (int i = 0; i < int(T / dt + 0.5); i++) kf.predict(dt, Q, in);
  return (V3D(kf.get_x().pos) - V3D(x0.pos)).norm();
}
}  // namespace

TEST(BiasSnapshotBuffer, IntervalAndWindow)
{
  BiasSnapshotBuffer b(1.0, 30.0);
  int pushed = 0;
  for (int i = 0; i <= 600; i++)  // 0.1 s ごと，60 s
    pushed += b.maybePush(100.0 + 0.1 * i, V3D::Constant(i), V3D::Constant(-i));
  EXPECT_EQ(pushed, 61);  // 1 s ごと
  // 最新が 160 s．30 s 分（130〜160 s）だけ残る
  EXPECT_EQ(b.size(), 31u);
  EXPECT_NEAR(b.data().front().t, 130.0, 1e-6);
  const BiasSnapshot *s = b.latestAtOrBefore(150.5);
  ASSERT_NE(s, nullptr);
  EXPECT_NEAR(s->t, 150.0, 1e-6);
  EXPECT_EQ(b.latestAtOrBefore(129.0), nullptr);
  // 時刻が戻ったら捨ててやり直す
  EXPECT_TRUE(b.maybePush(50.0, V3D::Zero(), V3D::Zero()));
  EXPECT_EQ(b.size(), 1u);
}

TEST(ChooseResetValues, MapGravityAndSnapshotBeforeDegradation)
{
  BiasSnapshotBuffer b(1.0, 30.0);
  for (int i = 0; i <= 20; i++) b.maybePush(100.0 + i, V3D::Constant(0.001 * i), V3D::Constant(0.01 * i));
  const V3D g_cur = rpy(10, 0, 0) * kMapGravDir * 9.809;  // 破綻して 10° 傾いた重力
  // 115.3 s に最初に OK でなくなった → 110.3 s 以前で最も新しい控え（110 s）
  ResetValues r = chooseResetValues(true, kMapGravDir, G_m_s2, g_cur, b, true, 115.3, 120.0, 5.0, V3D::Zero(), V3D::Zero());
  EXPECT_TRUE(r.grav_from_map);
  EXPECT_LT((r.grav.normalized() - kMapGravDir.normalized()).norm(), 1e-9);
  EXPECT_NEAR(r.grav.norm(), G_m_s2, 1e-9);
  EXPECT_TRUE(r.bias_from_snapshot);
  EXPECT_NEAR(r.snapshot_t, 110.0, 1e-9);
  EXPECT_NEAR(r.ba.x(), 0.10, 1e-9);
  EXPECT_NEAR(r.bg.x(), 0.010, 1e-9);

  // 悪化の時刻が分からない（OK のまま手動でリセット）：今 − lookback
  r = chooseResetValues(true, kMapGravDir, G_m_s2, g_cur, b, false, 0.0, 117.5, 5.0, V3D::Zero(), V3D::Zero());
  EXPECT_NEAR(r.snapshot_t, 112.0, 1e-9);
}

TEST(ChooseResetValues, FallbacksWithoutSnapshotOrMapGravity)
{
  BiasSnapshotBuffer b(1.0, 30.0);
  b.maybePush(100.0, V3D::Constant(9), V3D::Constant(9));
  const V3D init_bg(1e-3, 2e-3, 3e-3), init_ba(0.1, 0.2, 0.3), g_cur(0.5, 0.0, -9.79);
  // 起動してすぐ LOST（悪化 102 s − 5 s = 97 s 以前の控えが無い）→ IMU の初期化直後の値
  ResetValues r = chooseResetValues(true, kMapGravDir, G_m_s2, g_cur, b, true, 102.0, 103.0, 5.0, init_bg, init_ba);
  EXPECT_FALSE(r.bias_from_snapshot);
  EXPECT_EQ(r.bg, init_bg);
  EXPECT_EQ(r.ba, init_ba);
  // 地図に重力が無い → 今の値
  r = chooseResetValues(false, V3D::Zero(), G_m_s2, g_cur, b, true, 102.0, 103.0, 5.0, init_bg, init_ba);
  EXPECT_FALSE(r.grav_from_map);
  EXPECT_EQ(r.grav, g_cur);
}

// 破綻した後のリセット：重力を地図の値に，バイアスを控えに置き換えれば静止中にほぼ動かない．
// 今の grav と ba をそのまま使うと大きく外れる．
TEST(ResetAfterBreakdown, ReplacedValuesStayKeptValuesDiverge)
{
  const M3D R_true = rpy(0.0, 15.0, 30.0);  // 静止している IMU の本当の姿勢（map 座標系）
  state_ikfom good;
  good.rot = Eigen::Quaterniond(R_true);
  good.pos = V3D(1.0, 2.0, 0.3);
  good.vel.setZero();
  good.bg = kBgTrue;
  good.ba = kBaTrue;
  good.grav = S2(kMapGravDir * 9.809);
  const double d_good = staticDrift(good, R_true, 1.0);

  // 破綻した状態：重力が 5° 傾き，ba が 0.3 m/s² 外れた（姿勢と位置は正しい値でリセットされたとする）
  state_ikfom broken = good;
  broken.grav = S2(rpy(5.0, 0.0, 0.0) * kMapGravDir * 9.809);
  broken.ba = kBaTrue + V3D(0.3, -0.2, 0.1);
  broken.bg = kBgTrue + V3D(0.01, 0.0, -0.01);

  // 控え：破綻前の値
  BiasSnapshotBuffer b(1.0, 30.0);
  for (int i = 0; i <= 20; i++) b.maybePush(100.0 + i, kBgTrue, kBaTrue);
  const ResetValues rv = chooseResetValues(true, kMapGravDir, G_m_s2, V3D(broken.grav[0], broken.grav[1], broken.grav[2]),
                                           b, true, 118.0, 125.0, 5.0, V3D::Zero(), V3D::Zero());
  state_ikfom replaced = broken;
  replaced.grav = S2(rv.grav);
  replaced.bg = rv.bg;
  replaced.ba = rv.ba;
  const double d_replaced = staticDrift(replaced, R_true, 1.0);
  const double d_kept = staticDrift(broken, R_true, 1.0);
  std::printf("static drift in 1 s: true values %.4f m, replaced %.4f m, kept %.4f m\n", d_good, d_replaced, d_kept);
  EXPECT_LT(d_good, 1e-3);
  EXPECT_LT(d_replaced, 0.01);
  EXPECT_GT(d_kept, 0.2);
}
