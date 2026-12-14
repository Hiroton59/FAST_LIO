// 地図固定モードのリセット（/fast_lio/initial_pose の 2 回目以降）で使う重力とバイアスを決める．
// ROS に依存しないので gtest から直接試せる．
//
// 重力：地図のメタデータ（.yaml の gravity_direction，map 座標系）× 大きさ．無ければ今の値（WARN を出す側で扱う）．
// バイアス：/localization/status が OK の間に一定間隔で取った控え（BiasSnapshotBuffer）から，
//           最初に OK でなくなった時刻のさらに lookback 秒前より前で最も新しいもの．無ければ IMU の初期化直後の値．
#pragma once
#include <deque>
#include <string>
#include <Eigen/Core>

struct BiasSnapshot
{
  double t = 0.0;  // lidar_end_time [s]
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
};

// OK の間，interval 秒ごとに ba・bg の控えを取り，最新から window 秒分を持つ．
class BiasSnapshotBuffer
{
public:
  BiasSnapshotBuffer(double interval = 1.0, double window = 30.0) : interval_(interval), window_(window) {}

  // 前の控えから interval 秒以上たっていれば取る．取ったら true．時刻が戻ったら（bag の巻き戻しなど）捨ててやり直す．
  bool maybePush(double t, const Eigen::Vector3d &bg, const Eigen::Vector3d &ba)
  {
    if (!buf_.empty() && t < buf_.back().t) buf_.clear();
    if (!buf_.empty() && t - buf_.back().t < interval_ - 1e-9) return false;
    BiasSnapshot s;
    s.t = t; s.bg = bg; s.ba = ba;
    buf_.push_back(s);
    while (!buf_.empty() && buf_.front().t < t - window_ - 1e-9) buf_.pop_front();
    return true;
  }

  // 時刻 t 以前で最も新しい控え．無ければ nullptr．
  const BiasSnapshot *latestAtOrBefore(double t) const
  {
    for (auto it = buf_.rbegin(); it != buf_.rend(); ++it)
      if (it->t <= t + 1e-9) return &(*it);
    return nullptr;
  }

  void clear() { buf_.clear(); }
  size_t size() const { return buf_.size(); }
  const std::deque<BiasSnapshot> &data() const { return buf_; }

private:
  double interval_, window_;
  std::deque<BiasSnapshot> buf_;
};

struct ResetValues
{
  Eigen::Vector3d grav = Eigen::Vector3d::Zero();  // map 座標系 [m/s²]
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
  bool grav_from_map = false;   // false：地図に重力が無く，今の値を使った
  bool bias_from_snapshot = false;  // false：控えが無く，IMU の初期化直後の値を使った
  double snapshot_t = 0.0;      // 使った控えの時刻
  double query_t = 0.0;         // 控えを探した時刻（悪化した時刻 − lookback）
};

// t_bad_valid：OK でなくなった時刻が分かっているか．分からなければ t_now − lookback で探す（OK のまま手動でリセットした場合など）．
inline ResetValues chooseResetValues(bool map_grav_valid, const Eigen::Vector3d &map_grav_dir, double g_norm,
                                     const Eigen::Vector3d &current_grav,
                                     const BiasSnapshotBuffer &buf, bool t_bad_valid, double t_bad, double t_now, double lookback,
                                     const Eigen::Vector3d &init_bg, const Eigen::Vector3d &init_ba)
{
  ResetValues r;
  if (map_grav_valid && map_grav_dir.norm() > 1e-9)
  {
    r.grav = map_grav_dir.normalized() * g_norm;
    r.grav_from_map = true;
  }
  else
    r.grav = current_grav;
  r.query_t = (t_bad_valid ? t_bad : t_now) - lookback;
  if (const BiasSnapshot *s = buf.latestAtOrBefore(r.query_t))
  {
    r.bg = s->bg;
    r.ba = s->ba;
    r.bias_from_snapshot = true;
    r.snapshot_t = s->t;
  }
  else
  {
    r.bg = init_bg;
    r.ba = init_ba;
  }
  return r;
}
