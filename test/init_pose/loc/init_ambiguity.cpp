// 初期化の曖昧さの評価：初期位置ごとに yaw を 8 方向（45° 刻み）から始めて
// 粗い NDT（2 m）→ 仕上げの NDT（1 m）をかけ，一致率を求める．
// 参考として，ノードと同じ initialAlign（±1 m，±30° の探索）も各方向から行う．
// 使い方: init_ambiguity map.pcd scan_odom.pcd  x y z qx qy qz qw(T_odom_base)  x0 y0 [x1 y1 ...]
#include <cstdio>
#include <cstdlib>
#include <pcl/io/pcd_io.h>
#include "guidedog_localization/registration.hpp"
using namespace guidedog_localization;

static double yawOf(const Eigen::Isometry3d & T)
{
  const Eigen::Vector3d x = T.linear().col(0);
  return std::atan2(x.y(), x.x());
}

int main(int argc, char ** argv)
{
  Cloud::Ptr map(new Cloud), scan_raw(new Cloud);
  pcl::io::loadPCDFile(argv[1], *map);
  pcl::io::loadPCDFile(argv[2], *scan_raw);
  Eigen::Isometry3d T_odom_base = Eigen::Isometry3d::Identity();
  T_odom_base.translation() << atof(argv[3]), atof(argv[4]), atof(argv[5]);
  T_odom_base.linear() = Eigen::Quaterniond(atof(argv[9]), atof(argv[6]), atof(argv[7]), atof(argv[8]))
    .normalized().toRotationMatrix();

  // params.yaml と同じ設定
  IcpParams icp; icp.max_iterations = 15; icp.max_corr_dist = 0.5; icp.huber_delta = 0.1; icp.degeneracy_ratio = 0.005;
  NdtParams ndt; ndt.max_iterations = 30; ndt.outlier_ratio = 0.55; ndt.min_points_per_voxel = 6; ndt.degeneracy_ratio = 0.02;
  MapMatcher m;
  m.configure(Method::NDT, icp, ndt, {2.0, 1.0});
  m.setMap(map, 0.6, 4);
  InitSearchParams sp; sp.coarse_scale = 2.0; sp.refine_scales = {2.0, 1.0};
  const double inlier_dist = 0.1;
  Cloud::Ptr scan = voxelDownsample(scan_raw, 0.25);
  printf("map %zu points, scan %zu points\n", map->size(), scan->size());
  printf("x0,y0,yaw0_deg,method,inlier,rmse,x,y,yaw_deg\n");
  for (int a = 10; a + 1 < argc; a += 2) {
    const double x0 = atof(argv[a]), y0 = atof(argv[a + 1]);
    for (int k = 0; k < 8; ++k) {
      const double yaw0 = (-180.0 + 45.0 * k) * M_PI / 180.0;
      Eigen::Isometry3d base_guess = Eigen::Isometry3d::Identity();
      base_guess.translation() << x0, y0, 0.0;
      base_guess.linear() = Eigen::AngleAxisd(yaw0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Isometry3d guess = base_guess * T_odom_base.inverse();
      // 粗い NDT → 仕上げの NDT
      IcpResult r = m.alignAt(*scan, guess, 2.0);
      r = m.alignAt(*scan, r.T, 1.0);
      Fitness f = m.evaluate(*scan, r.T, 0.5, inlier_dist);
      Eigen::Isometry3d Tb = r.T * T_odom_base;
      { const Eigen::Quaterniond q(Tb.linear()); fprintf(stderr, "Q,%.2f,%.2f,%.0f,%.9f,%.9f,%.9f,%.9f\n", x0, y0, yaw0 * 180 / M_PI, q.x(), q.y(), q.z(), q.w()); }
      printf("%.2f,%.2f,%.0f,ndt2+1,%.4f,%.4f,%.3f,%.3f,%.2f\n", x0, y0, yaw0 * 180 / M_PI,
             f.inlier_ratio, f.rmse, Tb.translation().x(), Tb.translation().y(), yawOf(Tb) * 180 / M_PI);
      // ノードと同じ探索
      IcpResult s = m.initialAlign(scan, guess, base_guess.translation(), sp, inlier_dist);
      Tb = s.T * T_odom_base;
      printf("%.2f,%.2f,%.0f,initialAlign,%.4f,%.4f,%.3f,%.3f,%.2f\n", x0, y0, yaw0 * 180 / M_PI,
             s.fitness.inlier_ratio, s.fitness.rmse, Tb.translation().x(), Tb.translation().y(), yawOf(Tb) * 180 / M_PI);
      fflush(stdout);
    }
  }
  return 0;
}
