# 試験の共通の環境（ROS のワークスペースとデータの場所）．試験スクリプトが source する．
# 環境変数で変えられる：
#   GUIDEDOG_DATA  bag と試験用の地図の置き場（既定 ~/guidedog_data）．bag 1・2 は $GUIDEDOG_DATA/bag/20261202/{1,2}
#   SLAM_WS        fast_lio のワークスペース（既定 ~/slam_ws）
#   GO2_WS         guide_dog_robot（guidedog_localization，guidedog_odometry，guidedog_bringup）と
#                  go2_trajectory_tracker のワークスペース（既定 ~/go2_mpc_ws）
#   GUIDEDOG_SRC   guidedog_localization のソース（既定 $GO2_WS/src/guide_dog_robot/guidedog_localization）
# source の順番は slam_ws を先に，go2_mpc_ws を後に（guidedog_localization は fast_lio のメッセージを使う）．
export GUIDEDOG_DATA=${GUIDEDOG_DATA:-$HOME/guidedog_data}
export SLAM_WS=${SLAM_WS:-$HOME/slam_ws} GO2_WS=${GO2_WS:-$HOME/go2_mpc_ws}
export GUIDEDOG_SRC=${GUIDEDOG_SRC:-$GO2_WS/src/guide_dog_robot/guidedog_localization}
source /opt/ros/humble/setup.bash
source $SLAM_WS/install/setup.bash
source $GO2_WS/install/setup.bash
