// ノードの initialAlign を yaw の範囲だけ変えて (0,0,0) から 1 回かける．時間も測る．
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <pcl/io/pcd_io.h>
#include "guidedog_localization/registration.hpp"
using namespace guidedog_localization;
int main(int argc, char ** argv)
{
  Cloud::Ptr map(new Cloud), raw(new Cloud);
  pcl::io::loadPCDFile(argv[1], *map); pcl::io::loadPCDFile(argv[2], *raw);
  Eigen::Isometry3d Tob = Eigen::Isometry3d::Identity();
  Tob.translation() << atof(argv[3]), atof(argv[4]), atof(argv[5]);
  Tob.linear() = Eigen::Quaterniond(atof(argv[9]), atof(argv[6]), atof(argv[7]), atof(argv[8])).normalized().toRotationMatrix();
  IcpParams icp; icp.max_iterations = 15; icp.max_corr_dist = 0.5; icp.huber_delta = 0.1; icp.degeneracy_ratio = 0.005;
  NdtParams ndt; ndt.max_iterations = 30; ndt.outlier_ratio = 0.55; ndt.min_points_per_voxel = 6; ndt.degeneracy_ratio = 0.02;
  MapMatcher m; m.configure(Method::NDT, icp, ndt, {2.0, 1.0}); m.setMap(map, 0.6, 2);   // num_threads: 2（params.yaml）
  Cloud::Ptr scan = voxelDownsample(raw, 0.25);
  for (double range : {0.52, M_PI}) {
    InitSearchParams sp; sp.coarse_scale = 2.0; sp.refine_scales = {2.0, 1.0}; sp.yaw_range = range;
    for (double x0 : {0.0, -1.45}) {
      Eigen::Isometry3d g = Eigen::Isometry3d::Identity(); g.translation() << x0, (x0 == 0.0 ? 0.0 : -0.05), 0;
      if (x0 != 0.0) g.linear() = Eigen::AngleAxisd(-2.988, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const auto t0 = std::chrono::steady_clock::now();
      IcpResult r = m.initialAlign(scan, g * Tob.inverse(), g.translation(), sp, 0.1);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      const Eigen::Isometry3d Tb = r.T * Tob; const Eigen::Vector3d x = Tb.linear().col(0);
      printf("yaw_range %.2f start (%.2f) -> (%.2f, %.2f) yaw %.1f inlier %.3f  %.0f ms\n", range, x0,
             Tb.translation().x(), Tb.translation().y(), std::atan2(x.y(), x.x()) * 180 / M_PI, r.fitness.inlier_ratio, ms);
    }
  }
}
