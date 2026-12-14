# FAST-LIO の 1 スキャンごとの状態（/fast_lio/health）
std_msgs/Header header
int32 effct_feat_num      # 地図との照合に使えた点の数
float64 res_mean_last     # 残差の平均 [m]
int32 points_down         # 間引いた後の点の数
float64 speed             # IMU の速度の大きさ [m/s]
float64 proc_ms           # 1 スキャンの処理時間 [ms]
