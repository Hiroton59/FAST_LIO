// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <atomic>
#include <math.h>
#include <thread>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <csignal>
#include <chrono>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include "gravity_check.h"
#include "reset_state.h"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <fast_lio/msg/health.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
bool    is_first_lidar = true;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

void SigHandle(int sig)
{
    flg_exit = true;
    std::cout << "catch sig %d" << sig << std::endl;
    sig_buffer.notify_all();
    rclcpp::shutdown();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;

// 座標系の名前（frames.world，frames.body）と，事前地図を固定した自己位置推定モード（localization.enable）
string world_frame = "camera_init", body_frame = "body";
bool   loc_mode = false;
V3D    grav_init_world = Zero3d;   // IMU の初期化直後の重力（world 座標系）．地図のメタデータに書く
bool   grav_init_valid = false;
bool   pcd_level_with_gravity = false;
// /Odometry の twist：角速度（IMU 座標系，そのスキャンの IMU の平均からジャイロのバイアスを引く）と，
// base_link の原点の IMU 座標系での位置 r（extrinsic.base_to_imu が有効なときだけ 0 以外）
V3D    odom_omega = Zero3d;
bool   tf_suppressed = false;   // localization.stop_tf_when_lost で LOST の間は world→body の TF を送らない
V3D    lever_r_ib = Zero3d;   // pcd_save.level_with_gravity：保存する地図を重力で水平にする
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

// 受信数と 1 スキャンの処理時間（終了時に表示する．1 倍速で結果が変わる原因の調査用）
std::atomic<long> stat_imu_recv{0}, stat_lidar_recv{0};
long stat_proc_num = 0; double stat_proc_sum = 0.0, stat_proc_max = 0.0;
vector<double> stat_map_pub_ms;   // map_publish_callback 1 回ごとの所要時間 [ms]
vector<double> stat_proc_ms;      // 1 スキャンごとの処理時間 [ms]

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::UniquePtr msg) 
{
    stat_lidar_recv++;
    double cur_time = get_time_sec(msg->header.stamp);
    double preprocess_start_time = omp_get_wtime();
    /* preprocess outside the lock so that imu_cbk is not blocked */
    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    double preprocess_time = omp_get_wtime() - preprocess_start_time;

    mtx_buffer.lock();
    scan_count ++;
    if (!is_first_lidar && cur_time < last_timestamp_lidar)
    {
        std::cerr << "lidar loop back, clear buffer" << std::endl;
        lidar_buffer.clear();
    }
    if (is_first_lidar)
    {
        is_first_lidar = false;
    }

    lidar_buffer.push_back(ptr);
    time_buffer.push_back(cur_time);
    last_timestamp_lidar = cur_time;
    s_plot11[scan_count] = preprocess_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg) 
{
    stat_lidar_recv++;
    double cur_time = get_time_sec(msg->header.stamp);
    double preprocess_start_time = omp_get_wtime();
    /* preprocess outside the lock so that imu_cbk is not blocked */
    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    double preprocess_time = omp_get_wtime() - preprocess_start_time;

    mtx_buffer.lock();
    scan_count ++;
    if (!is_first_lidar && cur_time < last_timestamp_lidar)
    {
        std::cerr << "lidar loop back, clear buffer" << std::endl;
        lidar_buffer.clear();
    }
    if(is_first_lidar)
    {
        is_first_lidar = false;
    }
    last_timestamp_lidar = cur_time;
    
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    
    s_plot11[scan_count] = preprocess_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::msg::Imu::UniquePtr msg_in)
{
    stat_imu_recv++;
    publish_count ++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
    

    msg->header.stamp = get_ros_time(get_time_sec(msg_in->header.stamp) - time_diff_lidar_to_imu);
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        rclcpp::Time(timediff_lidar_wrt_imu + get_time_sec(msg_in->header.stamp));
    }

    double timestamp = get_time_sec(msg->header.stamp);

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        std::cerr << "lidar loop back, clear buffer" << std::endl;
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();
        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            std::cerr << "Too few input point cloud!\n";
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = get_time_sec(imu_buffer.front()->header.stamp);
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = get_time_sec(imu_buffer.front()->header.stamp);
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    /* 0: skip, 1: add with downsample, 2: add without downsample */
    vector<uint8_t> add_flag(feats_down_size, 0);
    #ifdef MP_EN
        #pragma omp parallel for num_threads(MP_PROC_NUM) schedule(static)
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                add_flag[i] = 2;
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) add_flag[i] = 1;
        }
        else
        {
            add_flag[i] = 1;
        }
    }
    for (int i = 0; i < feats_down_size; i++)
    {
        if (add_flag[i] == 1)      PointToAdd.push_back(feats_down_world->points[i]);
        else if (add_flag[i] == 2) PointNoNeedDownsample.push_back(feats_down_world->points[i]);
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI());
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        #ifdef MP_EN
            #pragma omp parallel for num_threads(MP_PROC_NUM)
        #endif
        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = world_frame;
        pubLaserCloudFull->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    /*
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
    */
}

void publish_frame_body(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    #ifdef MP_EN
        #pragma omp parallel for num_threads(MP_PROC_NUM)
    #endif
    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = body_frame;
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    #ifdef MP_EN
        #pragma omp parallel for num_threads(MP_PROC_NUM)
    #endif
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = get_ros_time(lidar_end_time);
    laserCloudFullRes3.header.frame_id = world_frame;
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void publish_map(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap)
{
    PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
    int size = laserCloudFullRes->points.size();
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(size, 1));

    #ifdef MP_EN
        #pragma omp parallel for num_threads(MP_PROC_NUM)
    #endif
    for (int i = 0; i < size; i++)
    {
        RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                            &laserCloudWorld->points[i]);
    }
    *pcl_wait_pub += *laserCloudWorld;

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*pcl_wait_pub, laserCloudmsg);
    // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = world_frame;
    pubLaserCloudMap->publish(laserCloudmsg);

    // sensor_msgs::msg::PointCloud2 laserCloudMap;
    // pcl::toROSMsg(*featsFromMap, laserCloudMap);
    // laserCloudMap.header.stamp = get_ros_time(lidar_end_time);
    // laserCloudMap.header.frame_id = "camera_init";
    // pubLaserCloudMap->publish(laserCloudMap);
}

void save_to_pcd()
{
    pcl::PCDWriter pcd_writer;
    // pcd_save.level_with_gravity：保存する時点（走行の終わり）のフィルタの重力（grav の状態量．加速度のバイアスと
    // 切り分けた値）を -z に重ねる最小の回転で，原点のまわりに地図を回す．
    // IMU の初期化直後の重力（静止中の加速度の平均）はバイアスと傾きを区別できず，床・天井と 0.37° 食い違った（段階 3）
    const V3D g_end(state_point.grav[0], state_point.grav[1], state_point.grav[2]);
    const bool level = pcd_level_with_gravity && grav_init_valid;
    if (pcd_level_with_gravity && !grav_init_valid)
        std::cerr << "[WARN] pcd_save.level_with_gravity: gravity is not initialized; the map is saved without leveling" << std::endl;
    const M3D Rl = level ? levelingRotation(g_end) : Eye3d;
    if (level)
    {
        PointCloudXYZI out;
        pcl::transformPointCloud(*pcl_wait_pub, out, Eigen::Affine3f(Rl.cast<float>()));
        pcd_writer.writeBinary(map_file_path, out);
    }
    else
    {
        pcd_writer.writeBinary(map_file_path, *pcl_wait_pub);
    }

    // 地図のメタデータ（同じ場所の .yaml）：world 座標系での重力の向きなど．prepare_map が地図座標系に直す
    string meta = map_file_path;
    const size_t dot = meta.find_last_of('.');
    meta = (dot == string::npos ? meta : meta.substr(0, dot)) + ".yaml";
    std::ofstream f(meta);
    if (!f) return;
    auto vec = [](const V3D &v) { char b[128]; snprintf(b, sizeof(b), "[%.9f, %.9f, %.9f]", v.x(), v.y(), v.z()); return string(b); };
    const time_t now = time(nullptr);
    char tbuf[64]; strftime(tbuf, sizeof(tbuf), "%Y-%m-%dT%H:%M:%S%z", localtime(&now));
    f << "# 地図のメタデータ（FAST-LIO の map_save が出力）\n";
    f << "frame: " << world_frame << (level ? "   # leveled: 下の leveling_R を掛けた座標系" : "") << "\n";
    f << "# 重力の向き（この座標系での単位ベクトル，下向き）．IMU の初期化直後（静止中の加速度の平均）の値\n";
    if (level)
    {
        f << "# 走行の終わりのフィルタの重力（grav の状態量）で水平にした\n";
        f << "gravity_direction: " << vec(Rl * g_end.normalized()) << "\n";
        f << "gravity_direction_init: " << vec(Rl * grav_init_world.normalized()) << "   # IMU の初期化直後（静止中の加速度の平均），水平にした座標系\n";
        f << "# pcd_save.level_with_gravity：走行の終わりの重力（水平にする前 " << vec(g_end.normalized()) << "）を -z に重ねる回転を掛けた\n";
        f << "leveling_R: [" << vec(Rl.row(0).transpose()) << ", " << vec(Rl.row(1).transpose()) << ", " << vec(Rl.row(2).transpose()) << "]\n";
        f << "leveling_rotation_deg: " << Eigen::AngleAxisd(Rl).angle() * 180.0 / M_PI << "\n";
    }
    else
    {
        f << "gravity_direction: " << (grav_init_valid ? vec(grav_init_world.normalized()) : string("null")) << "\n";
    }
    f << "# 参考：保存した時点のフィルタの重力の推定（走行中に加速度のバイアスとともに動く）\n";
    f << "gravity_direction_at_save: " << vec(Rl * g_end.normalized()) << "\n";
    f << "accel_bias_mapping_end: " << vec(V3D(state_point.ba[0], state_point.ba[1], state_point.ba[2])) << "   # 走行の終わりの加速度のバイアス [m/s²]（IMU 座標系）\n";
    f << "gyro_bias_mapping_end: " << vec(V3D(state_point.bg[0], state_point.bg[1], state_point.bg[2])) << "\n";
    f << "gravity_source: " << (level ? "\"FAST-LIO grav state at the end of mapping (separated from the accelerometer bias)\""
                                      : "\"FAST-LIO IMU initialization (static mean acceleration)\"") << "\n";
    f << "init_pos: " << vec(p_imu->init_pos) << "\n";
    const V3D rpy = p_imu->init_rot.eulerAngles(2, 1, 0).reverse() * 180.0 / M_PI;
    f << "init_rpy_deg: " << vec(rpy) << "\n";
    f << "extrinsic_lidar_to_imu_T: " << vec(Lidar_T_wrt_IMU) << "\n";
    f << "source_bag: \"\"   # 分からないので空．必要なら手で書く\n";
    f << "created: \"" << tbuf << "\"\n";
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped, std::unique_ptr<tf2_ros::TransformBroadcaster> & tf_br)
{
    odomAftMapped.header.frame_id = world_frame;
    odomAftMapped.child_frame_id = body_frame;
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    // 共分散：状態の並び（use-ikfom.hpp）は pos 0〜2，rot 3〜5，…，vel 12〜14，bg 15〜17．
    // 以前は送った後に書き込み（1 スキャン遅れ，最初は 0），しかも pos と rot が入れ替わっていた．
    // rot の誤差は機体座標系の右からの摂動（SO3::boxplus は x·Exp(δ)）なので，R·Σ·Rᵀ で world の軸に直す．
    const auto P = kf.get_P();
    const M3D R = state_point.rot.toRotationMatrix();
    Eigen::Matrix<double, 6, 6> C;
    C.block<3, 3>(0, 0) = P.block<3, 3>(0, 0);
    C.block<3, 3>(0, 3) = P.block<3, 3>(0, 3) * R.transpose();
    C.block<3, 3>(3, 0) = C.block<3, 3>(0, 3).transpose();
    C.block<3, 3>(3, 3) = R * P.block<3, 3>(3, 3) * R.transpose();
    // twist（child_frame_id = body の軸）：linear = Rᵀ·v_imu + ω×r．r は base_link の原点の IMU 座標系での位置で，
    // extrinsic.base_to_imu が有効なら base_link の原点の速度（レバーアームの補正），無効なら r = 0 で IMU の速度．
    // angular = ω（そのスキャンの IMU の角速度の平均 − bg）
    const V3D v_body = R.transpose() * V3D(state_point.vel[0], state_point.vel[1], state_point.vel[2]);
    const V3D lin = v_body + odom_omega.cross(lever_r_ib);
    // twist の共分散：linear は Rᵀ·P_vv·R（ω×r の分は含めない），angular はジャイロのバイアスの分散（下限の目安）
    Eigen::Matrix<double, 6, 6> Ct = Eigen::Matrix<double, 6, 6>::Zero();
    Ct.block<3, 3>(0, 0) = R.transpose() * P.block<3, 3>(12, 12) * R;
    Ct.block<3, 3>(3, 3) = P.block<3, 3>(15, 15);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
        {
            odomAftMapped.pose.covariance[i * 6 + j] = C(i, j);
            odomAftMapped.twist.covariance[i * 6 + j] = Ct(i, j);
        }
    odomAftMapped.twist.twist.linear.x = lin.x();
    odomAftMapped.twist.twist.linear.y = lin.y();
    odomAftMapped.twist.twist.linear.z = lin.z();
    odomAftMapped.twist.twist.angular.x = odom_omega.x();
    odomAftMapped.twist.twist.angular.y = odom_omega.y();
    odomAftMapped.twist.twist.angular.z = odom_omega.z();
    pubOdomAftMapped->publish(odomAftMapped);

    geometry_msgs::msg::TransformStamped trans;
    trans.header.frame_id = world_frame;
    trans.child_frame_id = body_frame;
    trans.header.stamp = get_ros_time(lidar_end_time);
    trans.transform.translation.x = odomAftMapped.pose.pose.position.x;
    trans.transform.translation.y = odomAftMapped.pose.pose.position.y;
    trans.transform.translation.z = odomAftMapped.pose.pose.position.z;
    trans.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    trans.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    trans.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    trans.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    if (!tf_suppressed) tf_br->sendTransform(trans);
}

void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = get_ros_time(lidar_end_time); // ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = world_frame;
    path.header.frame_id = world_frame;   // frames.world はコンストラクタの途中で決まるので，送るたびに入れる

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        #pragma omp parallel for num_threads(MP_PROC_NUM) schedule(dynamic, 64)
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        std::cerr << "No Effective Points!" << std::endl;
        // ROS_WARN("No Effective Points! \n");
        return;
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    #ifdef MP_EN
        #pragma omp parallel for num_threads(MP_PROC_NUM)
    #endif
    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    solve_time += omp_get_wtime() - solve_start_;
}

class LaserMappingNode : public rclcpp::Node
{
public:
    LaserMappingNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : Node("laser_mapping", options)
    {
        this->declare_parameter<bool>("publish.path_en", true);
        this->declare_parameter<bool>("publish.effect_map_en", false);
        this->declare_parameter<bool>("publish.map_en", false);
        this->declare_parameter<bool>("publish.scan_publish_en", true);
        this->declare_parameter<bool>("publish.dense_publish_en", true);
        this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);
        this->declare_parameter<int>("max_iteration", 4);
        this->declare_parameter<string>("map_file_path", "");
        this->declare_parameter<string>("common.lid_topic", "/livox/lidar");
        this->declare_parameter<string>("common.imu_topic", "/livox/imu");
        this->declare_parameter<int>("common.imu_queue_depth", 200);  // 10 では 1 倍速の bag 再生で IMU を 4〜9 個取りこぼした
        this->declare_parameter<bool>("common.time_sync_en", false);
        this->declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
        this->declare_parameter<double>("filter_size_corner", 0.5);
        this->declare_parameter<double>("filter_size_surf", 0.5);
        this->declare_parameter<double>("filter_size_map", 0.5);
        this->declare_parameter<double>("cube_side_length", 200.);
        this->declare_parameter<float>("mapping.det_range", 300.);
        this->declare_parameter<double>("mapping.fov_degree", 180.);
        this->declare_parameter<double>("mapping.gyr_cov", 0.1);
        this->declare_parameter<double>("mapping.acc_cov", 0.1);
        this->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
        this->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
        this->declare_parameter<double>("preprocess.blind", 0.01);
        this->declare_parameter<int>("preprocess.lidar_type", AVIA);
        this->declare_parameter<int>("preprocess.scan_line", 16);
        this->declare_parameter<int>("preprocess.timestamp_unit", US);
        this->declare_parameter<int>("preprocess.scan_rate", 10);
        this->declare_parameter<int>("point_filter_num", 2);
        this->declare_parameter<bool>("feature_extract_enable", false);
        this->declare_parameter<bool>("runtime_pos_log_enable", false);
        this->declare_parameter<bool>("mapping.extrinsic_est_en", true);
        this->declare_parameter<bool>("pcd_save.pcd_save_en", false);
        this->declare_parameter<int>("pcd_save.interval", -1);
        this->declare_parameter<bool>("pcd_save.level_with_gravity", false);   // true で保存する地図を重力で水平にする
        this->declare_parameter<vector<double>>("mapping.extrinsic_T", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R", vector<double>());
        this->declare_parameter<vector<double>>("mapping.init_pos", vector<double>{0., 0., 0.});
        this->declare_parameter<vector<double>>("mapping.init_rpy_deg", vector<double>{0., 0., 0.});
        this->declare_parameter<bool>("mapping.init_rotate_gravity", true);
        this->declare_parameter<string>("frames.world", "");   // 空なら camera_init（localization.enable のときは map）
        this->declare_parameter<string>("frames.body", "body");
        this->declare_parameter<bool>("localization.enable", false);
        this->declare_parameter<string>("localization.prior_map_path", "");
        this->declare_parameter<double>("localization.map_voxel", 0.0);  // 既定 0：間引かない（段階 5 の判断）．負なら filter_size_map
        // 初期位置（map 座標系での base_link の姿勢 [x, y, z [m], roll, pitch, yaw [deg]]）．空なら /fast_lio/initial_pose を待つ
        this->declare_parameter<vector<double>>("localization.initial_pose", vector<double>());
        // 初期位置を待つ間に IMU が動きを検出したら WARN：|加速度| が静止中の平均の大きさから相対でこれを超えて外れる，
        // または角速度（ジャイロのバイアスを引いたもの）の大きさがこれ [rad/s] を超える．
        // 既定値は bag 1（2026/12/02）の静止中の最大（0.031，0.015 rad/s）の約 3 倍
        this->declare_parameter<double>("localization.wait_motion_acc_tol", 0.1);
        this->declare_parameter<double>("localization.wait_motion_gyr_tol", 0.1);
        // 初期位置を与えた後，effct_feat_num がこれ以上のスキャンが ref_scans 回続いたら，重力とバイアスを基準値として保存する
        this->declare_parameter<int>("localization.ref_scans", 50);
        // true なら最初の初期位置の roll・pitch を使わず，IMU の初期化中の加速度の平均と地図の重力（メタデータ．無ければ -z）から決める．
        // yaw と位置は受け取った値．リセット（2 回目以降）では受け取った roll・pitch を使う
        this->declare_parameter<bool>("localization.tilt_from_imu", false);
        this->declare_parameter<int>("localization.ref_min_effective", 100);
        // リセット（2 回目以降の初期位置）で使うバイアスの控え．/localization/status が OK の間 snapshot_interval 秒ごとに ba・bg を取り，
        // snapshot_window 秒分持つ．リセットでは，最初に OK でなくなった時刻の snapshot_lookback 秒前より前で最も新しい控えを使う
        this->declare_parameter<string>("localization.status_topic", "/localization/status");
        this->declare_parameter<double>("localization.reset.snapshot_interval", 1.0);
        this->declare_parameter<double>("localization.reset.snapshot_window", 30.0);
        this->declare_parameter<double>("localization.reset.snapshot_lookback", 5.0);
        // world→body の TF を止める status：none（既定．止めない）/ lost / degraded（DEGRADED と LOST）．/Odometry は送り続ける
        this->declare_parameter<string>("localization.stop_tf_on", "none");
        // 互換：true なら stop_tf_on: lost と同じ（stop_tf_on が none のとき）
        this->declare_parameter<bool>("localization.stop_tf_when_lost", false);
        // リセットのこの時間 [s] 後に，推定した重力と地図の重力の角度をログに出す
        this->declare_parameter<double>("localization.reset.gravity_log_delay", 5.0);
        // base_link→IMU の外部パラメータ（段階 0 の案 A）．既定は無効（従来どおり）
        this->declare_parameter<bool>("extrinsic.base_to_imu.enable", false);
        this->declare_parameter<vector<double>>("extrinsic.base_to_imu.xyz", vector<double>{0., 0., 0.});
        this->declare_parameter<vector<double>>("extrinsic.base_to_imu.rpy_deg", vector<double>{0., 0., 0.});
        // 静的 TF body→base_link（base_to_imu が有効なとき）と body→LiDAR（mapping.extrinsic_T/R）を出す．
        // 有効にするときは launch 側で同じ静的 TF を出さないこと（二重になる）
        this->declare_parameter<bool>("extrinsic.publish_static_tf", false);
        this->declare_parameter<string>("frames.base", "base_link");
        this->declare_parameter<string>("frames.lidar", "livox_frame");
        // 1 スキャンごとの記録（走行の開始からの秒数，処理時間，点の数など）を書くファイル．空なら書かない
        this->declare_parameter<string>("stats.scan_log_path", "");
        // 起動時の取り付け角の監視：静止中の加速度の平均から IMU の roll・pitch を求め，期待値から外れたら WARN．
        // 既定の期待値は 2026/12/02 の bag 1・2 の静止中の値（pitch 17.29°・16.99°，roll −0.22°・−0.76°）から決めた．
        this->declare_parameter<bool>("mount_check.enable", true);
        this->declare_parameter<double>("mount_check.expected_pitch_deg", 17.1);
        this->declare_parameter<double>("mount_check.expected_roll_deg", -0.49);
        this->declare_parameter<double>("mount_check.tolerance_deg", 1.0);

        this->get_parameter_or<bool>("publish.path_en", path_en, true);
        this->get_parameter_or<bool>("publish.effect_map_en", effect_pub_en, false);
        this->get_parameter_or<bool>("publish.map_en", map_pub_en, false);
        this->get_parameter_or<bool>("publish.scan_publish_en", scan_pub_en, true);
        this->get_parameter_or<bool>("publish.dense_publish_en", dense_pub_en, true);
        this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
        this->get_parameter_or<int>("max_iteration", NUM_MAX_ITERATIONS, 4);
        this->get_parameter_or<string>("map_file_path", map_file_path, "");
        this->get_parameter_or<string>("common.lid_topic", lid_topic, "/livox/lidar");
        this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");
        this->get_parameter_or<bool>("common.time_sync_en", time_sync_en, false);
        this->get_parameter_or<double>("common.time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
        this->get_parameter_or<double>("filter_size_corner",filter_size_corner_min,0.5);
        this->get_parameter_or<double>("filter_size_surf",filter_size_surf_min,0.5);
        this->get_parameter_or<double>("filter_size_map",filter_size_map_min,0.5);
        this->get_parameter_or<double>("cube_side_length",cube_len,200.f);
        this->get_parameter_or<float>("mapping.det_range",DET_RANGE,300.f);
        this->get_parameter_or<double>("mapping.fov_degree",fov_deg,180.f);
        this->get_parameter_or<double>("mapping.gyr_cov",gyr_cov,0.1);
        this->get_parameter_or<double>("mapping.acc_cov",acc_cov,0.1);
        this->get_parameter_or<double>("mapping.b_gyr_cov",b_gyr_cov,0.0001);
        this->get_parameter_or<double>("mapping.b_acc_cov",b_acc_cov,0.0001);
        this->get_parameter_or<double>("preprocess.blind", p_pre->blind, 0.01);
        this->get_parameter_or<int>("preprocess.lidar_type", p_pre->lidar_type, AVIA);
        this->get_parameter_or<int>("preprocess.scan_line", p_pre->N_SCANS, 16);
        this->get_parameter_or<int>("preprocess.timestamp_unit", p_pre->time_unit, US);
        this->get_parameter_or<int>("preprocess.scan_rate", p_pre->SCAN_RATE, 10);
        this->get_parameter_or<int>("point_filter_num", p_pre->point_filter_num, 2);
        this->get_parameter_or<bool>("feature_extract_enable", p_pre->feature_enabled, false);
        this->get_parameter_or<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
        this->get_parameter_or<bool>("mapping.extrinsic_est_en", extrinsic_est_en, true);
        this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);
        this->get_parameter_or<int>("pcd_save.interval", pcd_save_interval, -1);
        this->get_parameter_or<bool>("pcd_save.level_with_gravity", pcd_level_with_gravity, false);
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T", extrinT, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R", extrinR, vector<double>());

        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type %d", p_pre->lidar_type);

        path.header.stamp = this->get_clock()->now();
        path.header.frame_id =world_frame;

        // /*** variables definition ***/
        // int effect_feat_num = 0, frame_num = 0;
        // double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
        // bool flg_EKF_converged, EKF_stop_flg = 0;

        FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
        HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

        _featsArray.reset(new PointCloudXYZI());

        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));
        downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
        downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));

        {
            // 座標系の名前と，事前地図を固定した自己位置推定モード
            string wf, bf;
            this->get_parameter_or<string>("frames.world", wf, "");
            this->get_parameter_or<string>("frames.body", bf, "body");
            this->get_parameter_or<bool>("localization.enable", loc_mode, false);
            world_frame = !wf.empty() ? wf : (loc_mode ? "map" : "camera_init");
            body_frame = bf;
            RCLCPP_INFO(this->get_logger(), "frames: world '%s', body '%s'", world_frame.c_str(), body_frame.c_str());
            if (loc_mode) load_prior_map();
        }
        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
        p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
        {
            // 初期姿勢（camera_init での IMU の姿勢）．回転は tf2 の static_transform_publisher と
            // 同じく R = Rz(yaw) Ry(pitch) Rx(roll)．
            vector<double> ip, irpy;
            bool rot_grav = true;
            this->get_parameter_or<vector<double>>("mapping.init_pos", ip, vector<double>{0., 0., 0.});
            this->get_parameter_or<vector<double>>("mapping.init_rpy_deg", irpy, vector<double>{0., 0., 0.});
            this->get_parameter_or<bool>("mapping.init_rotate_gravity", rot_grav, true);
            if (ip.size() != 3 || irpy.size() != 3)
                throw std::runtime_error("mapping.init_pos / mapping.init_rpy_deg must have 3 elements");
            const double d2r = M_PI / 180.0;
            M3D R = (Eigen::AngleAxisd(irpy[2] * d2r, V3D::UnitZ()) *
                     Eigen::AngleAxisd(irpy[1] * d2r, V3D::UnitY()) *
                     Eigen::AngleAxisd(irpy[0] * d2r, V3D::UnitX())).toRotationMatrix();
            p_imu->init_rot = R;
            p_imu->init_pos = V3D(ip[0], ip[1], ip[2]);
            p_imu->init_rotate_grav = rot_grav;

            // base_link→IMU
            vector<double> bxyz, brpy;
            this->get_parameter_or<bool>("extrinsic.base_to_imu.enable", base_to_imu_en_, false);
            this->get_parameter_or<vector<double>>("extrinsic.base_to_imu.xyz", bxyz, vector<double>{0., 0., 0.});
            this->get_parameter_or<vector<double>>("extrinsic.base_to_imu.rpy_deg", brpy, vector<double>{0., 0., 0.});
            if (bxyz.size() != 3 || brpy.size() != 3)
                throw std::runtime_error("extrinsic.base_to_imu.xyz / rpy_deg must have 3 elements");
            const bool init_given = V3D(ip[0], ip[1], ip[2]).norm() > 0.0 || V3D(irpy[0], irpy[1], irpy[2]).norm() > 0.0;
            if (base_to_imu_en_)
            {
                R_base_imu_ = (Eigen::AngleAxisd(brpy[2] * d2r, V3D::UnitZ()) *
                               Eigen::AngleAxisd(brpy[1] * d2r, V3D::UnitY()) *
                               Eigen::AngleAxisd(brpy[0] * d2r, V3D::UnitX())).toRotationMatrix();
                t_base_imu_ = V3D(bxyz[0], bxyz[1], bxyz[2]);
                RCLCPP_INFO(this->get_logger(), "extrinsic.base_to_imu: xyz [%.4f %.4f %.4f], rpy [%.5f %.5f %.5f] deg",
                            bxyz[0], bxyz[1], bxyz[2], brpy[0], brpy[1], brpy[2]);
                if (init_given)
                {
                    RCLCPP_FATAL(this->get_logger(), "extrinsic.base_to_imu.enable and mapping.init_pos / init_rpy_deg are both set. Use only one.");
                    throw std::runtime_error("base_to_imu and init_pos/init_rpy_deg are both set");
                }
                if (!loc_mode)
                {
                    // 地図作成モード：world = 起動時の base_link（取り付けの傾きだけ補正）
                    p_imu->init_rot = R_base_imu_;
                    p_imu->init_pos = t_base_imu_;
                    RCLCPP_INFO(this->get_logger(), "mapping: initial IMU pose = extrinsic.base_to_imu (world = base_link at start)");
                }
            }
            if (loc_mode)
            {
                if (init_given)
                {
                    RCLCPP_FATAL(this->get_logger(), "localization.enable: give the initial pose by localization.initial_pose or /fast_lio/initial_pose, not mapping.init_pos / init_rpy_deg");
                    throw std::runtime_error("mapping.init_pos/init_rpy_deg are not used in localization mode");
                }
                if (!base_to_imu_en_)
                    RCLCPP_WARN(this->get_logger(), "localization.enable without extrinsic.base_to_imu: the initial pose is taken as the pose of '%s' (IMU)", body_frame.c_str());
                vector<double> lp;
                this->get_parameter_or<vector<double>>("localization.initial_pose", lp, vector<double>());
                if (!lp.empty())
                {
                    if (lp.size() != 6) throw std::runtime_error("localization.initial_pose must be [x, y, z, roll, pitch, yaw_deg]");
                    pending_R_ = (Eigen::AngleAxisd(lp[5] * d2r, V3D::UnitZ()) *
                                  Eigen::AngleAxisd(lp[4] * d2r, V3D::UnitY()) *
                                  Eigen::AngleAxisd(lp[3] * d2r, V3D::UnitX())).toRotationMatrix();
                    pending_t_ = V3D(lp[0], lp[1], lp[2]);
                    pose_pending_ = true;
                    RCLCPP_INFO(this->get_logger(), "localization.initial_pose: [%.4f %.4f %.4f], rpy [%.4f %.4f %.4f] deg (applied after IMU initialization)",
                                lp[0], lp[1], lp[2], lp[3], lp[4], lp[5]);
                }
                this->get_parameter_or<double>("localization.wait_motion_acc_tol", wait_acc_tol_, 0.1);
                this->get_parameter_or<double>("localization.wait_motion_gyr_tol", wait_gyr_tol_, 0.1);
                this->get_parameter_or<int>("localization.ref_scans", ref_scans_, 50);
                this->get_parameter_or<bool>("localization.tilt_from_imu", tilt_from_imu_, false);
                this->get_parameter_or<int>("localization.ref_min_effective", ref_min_eff_, 100);
                double si, sw;
                this->get_parameter_or<string>("localization.status_topic", status_topic_, string("/localization/status"));
                this->get_parameter_or<double>("localization.reset.snapshot_interval", si, 1.0);
                this->get_parameter_or<double>("localization.reset.snapshot_window", sw, 30.0);
                this->get_parameter_or<double>("localization.reset.snapshot_lookback", snap_lookback_, 5.0);
                bool stl = false;
                this->get_parameter_or<bool>("localization.stop_tf_when_lost", stl, false);
                this->get_parameter_or<string>("localization.stop_tf_on", stop_tf_on_, string("none"));
                if (stop_tf_on_ != "none" && stop_tf_on_ != "lost" && stop_tf_on_ != "degraded")
                {
                    RCLCPP_FATAL(this->get_logger(), "localization.stop_tf_on must be none, lost or degraded: %s", stop_tf_on_.c_str());
                    throw std::runtime_error("invalid localization.stop_tf_on");
                }
                if (stl && stop_tf_on_ == "none") stop_tf_on_ = "lost";
                this->get_parameter_or<double>("localization.reset.gravity_log_delay", grav_log_delay_, 5.0);
                snap_buf_ = BiasSnapshotBuffer(si, sw);
                RCLCPP_INFO(this->get_logger(), "reset: bias snapshots every %.2f s while %s is OK, kept %.1f s, used from %.1f s before the first non-OK; stop_tf_on %s",
                            si, status_topic_.c_str(), sw, snap_lookback_, stop_tf_on_.c_str());
            }
            RCLCPP_INFO(this->get_logger(), "initial state: pos [%.4f %.4f %.4f], rpy [%.3f %.3f %.3f] deg, rotate gravity: %s",
                        ip[0], ip[1], ip[2], irpy[0], irpy[1], irpy[2], rot_grav ? "true" : "false");
        }
        this->get_parameter_or<bool>("mount_check.enable", mount_check_en_, true);
        this->get_parameter_or<double>("mount_check.expected_pitch_deg", mount_pitch_ref_, 17.1);
        this->get_parameter_or<double>("mount_check.expected_roll_deg", mount_roll_ref_, -0.49);
        this->get_parameter_or<double>("mount_check.tolerance_deg", mount_tol_, 1.0);
        p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
        p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
        p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
        p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

        fill(epsi, epsi+23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

        /*** debug record ***/
        // FILE *fp;
        string pos_log_dir = root_dir + "/Log/pos_log.txt";
        fp = fopen(pos_log_dir.c_str(),"w");

        // ofstream fout_pre, fout_out, fout_dbg;
        fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
        fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
        fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
        if (fout_pre && fout_out)
            cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
        else
            cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

        /*** Callback groups: lidar preprocessing, imu input and the main LIO loop run on separate executor threads ***/
        cb_group_lidar_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        cb_group_imu_   = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        cb_group_main_  = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions lidar_sub_opt, imu_sub_opt;
        lidar_sub_opt.callback_group = cb_group_lidar_;
        imu_sub_opt.callback_group   = cb_group_imu_;

        /*** ROS subscribe initialization ***/
        if (p_pre->lidar_type == AVIA)
        {
            sub_pcl_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, 20, livox_pcl_cbk, lidar_sub_opt);
        }
        else
        {
            /* MID360 frames are large (~500KB): use reliable QoS so that a lost fragment does not drop the whole frame */
            rclcpp::QoS lidar_qos = (p_pre->lidar_type == MID360) ? rclcpp::QoS(20) : rclcpp::SensorDataQoS();
            sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, lidar_qos, standard_pcl_cbk, lidar_sub_opt);
        }
        int imu_queue_depth = 200;
        this->get_parameter_or<int>("common.imu_queue_depth", imu_queue_depth, 200);
        RCLCPP_INFO(this->get_logger(), "imu queue depth: %d", imu_queue_depth);
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, imu_queue_depth, imu_cbk, imu_sub_opt);
        pubLaserCloudFull_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 20);
        pubLaserCloudFull_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 20);
        pubLaserCloudEffect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 20);
        pubLaserCloudMap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 20);
        pubOdomAftMapped_ = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry", 20);
        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("/path", 20);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        {
            bool pub_static = false;
            string base_frame, lidar_frame, scan_log;
            this->get_parameter_or<bool>("extrinsic.publish_static_tf", pub_static, false);
            this->get_parameter_or<string>("frames.base", base_frame, "base_link");
            this->get_parameter_or<string>("frames.lidar", lidar_frame, "livox_frame");
            this->get_parameter_or<string>("stats.scan_log_path", scan_log, "");
            if (pub_static)
            {
                auto make_tf = [&](const string &parent, const string &child, const M3D &R, const V3D &t) {
                    geometry_msgs::msg::TransformStamped tf;
                    tf.header.stamp = this->get_clock()->now();
                    tf.header.frame_id = parent;
                    tf.child_frame_id = child;
                    const Eigen::Quaterniond q(R);
                    tf.transform.translation.x = t.x(); tf.transform.translation.y = t.y(); tf.transform.translation.z = t.z();
                    tf.transform.rotation.x = q.x(); tf.transform.rotation.y = q.y(); tf.transform.rotation.z = q.z(); tf.transform.rotation.w = q.w();
                    return tf;
                };
                vector<geometry_msgs::msg::TransformStamped> tfs;
                // body（IMU）→ LiDAR：点は p_imu = R_L_I·p_lidar + T_L_I
                tfs.push_back(make_tf(body_frame, lidar_frame, Lidar_R_wrt_IMU, Lidar_T_wrt_IMU));
                if (base_to_imu_en_)
                {
                    // body（IMU）→ base_link = (base_link→IMU)⁻¹
                    tfs.push_back(make_tf(body_frame, base_frame, R_base_imu_.transpose(), -R_base_imu_.transpose() * t_base_imu_));
                }
                else
                {
                    RCLCPP_WARN(this->get_logger(), "extrinsic.publish_static_tf without extrinsic.base_to_imu.enable: %s -> %s is not published", body_frame.c_str(), base_frame.c_str());
                }
                static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
                static_tf_broadcaster_->sendTransform(tfs);
                for (const auto &tf : tfs)
                    RCLCPP_INFO(this->get_logger(), "static TF %s -> %s: [%.4f %.4f %.4f]", tf.header.frame_id.c_str(), tf.child_frame_id.c_str(),
                                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
            }
            if (!scan_log.empty())
            {
                scan_log_.open(scan_log);
                scan_log_ << "# t_from_first_scan[s] proc_ms points_undistort points_down effct_feat_num\n";
                RCLCPP_INFO(this->get_logger(), "per-scan log: %s", scan_log.c_str());
            }
        }
        pub_health_ = this->create_publisher<fast_lio::msg::Health>("/fast_lio/health", 20);
        if (base_to_imu_en_) lever_r_ib = -R_base_imu_.transpose() * t_base_imu_;   // base_link の原点（IMU 座標系）
        if (loc_mode)
        {
            rclcpp::SubscriptionOptions main_opt;
            main_opt.callback_group = cb_group_main_;   // timer_callback と同じ排他グループ（状態を書き換えるため）
            sub_init_pose_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "/fast_lio/initial_pose", rclcpp::QoS(5),
                std::bind(&LaserMappingNode::initial_pose_callback, this, std::placeholders::_1), main_opt);
            pub_state_ = this->create_publisher<std_msgs::msg::String>("/fast_lio/state", rclcpp::QoS(1).transient_local());
            sub_status_ = this->create_subscription<std_msgs::msg::String>(
                status_topic_, rclcpp::QoS(10),
                std::bind(&LaserMappingNode::status_callback, this, std::placeholders::_1), main_opt);
            set_state("IMU_INIT");
        }

        //------------------------------------------------------------------------------------------------------
        auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 100.0));
        timer_ = rclcpp::create_timer(this, this->get_clock(), period_ms, std::bind(&LaserMappingNode::timer_callback, this), cb_group_main_);

        auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));
        map_pub_timer_ = rclcpp::create_timer(this, this->get_clock(), map_period_ms, std::bind(&LaserMappingNode::map_publish_callback, this), cb_group_main_);

        map_save_srv_ = this->create_service<std_srvs::srv::Trigger>("map_save",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req, std::shared_ptr<std_srvs::srv::Trigger::Response> res) -> void {this->map_save_callback(req, res);},
            rmw_qos_profile_services_default, cb_group_main_);

        RCLCPP_INFO(this->get_logger(), "Node init finished.");
    }

    ~LaserMappingNode()
    {
        fout_out.close();
        fout_pre.close();
        fclose(fp);
    }

private:
    bool grav_checked_ = false;
    bool mount_check_en_ = true;
    double mount_pitch_ref_ = 17.1, mount_roll_ref_ = -0.49, mount_tol_ = 1.0;   // [deg]

    void timer_callback()
    {
        mtx_buffer.lock();
        bool synced = sync_packages(Measures);
        mtx_buffer.unlock();
        if(synced)
        {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                return;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            if (!grav_checked_ && p_imu->init_done())
            {
                // 初期化の直後：姿勢と重力が静止中の加速度計と合っているか
                grav_checked_ = true;
                grav_init_world = V3D(state_point.grav[0], state_point.grav[1], state_point.grav[2]);
                grav_init_valid = true;
                if (loc_mode)
                {
                    // 初期位置を待つ間は毎スキャンこの状態（IMU の初期化直後）に戻す
                    x_base_ = kf.get_x();
                    P_base_ = kf.get_P();
                    set_state("WAITING_POSE");
                }
                const double err = gravityAlignmentErrorDeg(state_point.rot.toRotationMatrix(),
                                                            V3D(state_point.grav[0], state_point.grav[1], state_point.grav[2]),
                                                            p_imu->init_mean_acc());
                if (err > 0.5)
                    RCLCPP_ERROR(this->get_logger(), "gravity check: rot^T(-grav) differs from mean acc by %.2f deg (initial pose and gravity are inconsistent)", err);
                else
                    RCLCPP_INFO(this->get_logger(), "gravity check: %.3f deg", err);
                if (mount_check_en_)
                {
                    // 取り付け角：静止中の加速度の平均（上向き）から IMU の roll・pitch（静的 TF と同じ ZYX の定義）
                    const V3D a = p_imu->init_mean_acc();
                    const double roll = std::atan2(a.y(), a.z()) * 180.0 / M_PI;
                    const double pitch = std::atan2(-a.x(), std::hypot(a.y(), a.z())) * 180.0 / M_PI;
                    RCLCPP_INFO(this->get_logger(), "mount check: IMU roll %.3f deg, pitch %.3f deg (expected roll %.2f, pitch %.2f, tolerance %.2f)",
                                roll, pitch, mount_roll_ref_, mount_pitch_ref_, mount_tol_);
                    if (std::fabs(roll - mount_roll_ref_) > mount_tol_ || std::fabs(pitch - mount_pitch_ref_) > mount_tol_)
                        RCLCPP_WARN(this->get_logger(), "mount check: IMU roll %.3f / pitch %.3f deg differ from expected %.2f / %.2f by more than %.2f deg. "
                                    "Check the mounting, the posture of the robot and that it is standing still on level ground.",
                                    roll, pitch, mount_roll_ref_, mount_pitch_ref_, mount_tol_);
                }
            }
            if (loc_mode && p_imu->init_done())
            {
                if (pose_pending_)
                {
                    apply_initial_pose();
                    state_point = kf.get_x();
                }
                else if (!pose_applied_)
                {
                    check_wait_motion();
                    kf.change_x(x_base_);
                    kf.change_P(P_base_);
                    return;
                }
            }
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                return;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            if (!loc_mode) lasermap_fov_segment();   // 事前地図を固定するモードでは地図を削らない

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    #ifdef MP_EN
                        #pragma omp parallel for num_threads(MP_PROC_NUM)
                    #endif
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                }
                return;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                return;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            if (!Measures.imu.empty())
            {
                // ω：このスキャンの IMU（約 0.1 s 分）の角速度の平均 − bg．最後の 1 個だけだと歩行の振動がそのまま入り，
                // |ω×r| が 1.5 m/s まで振れた（段階 3 の確認，2026/12/14）
                V3D wsum = Zero3d;
                for (const auto &m : Measures.imu) wsum += V3D(m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z);
                odom_omega = wsum / double(Measures.imu.size()) - V3D(state_point.bg[0], state_point.bg[1], state_point.bg[2]);
            }
            publish_odometry(pubOdomAftMapped_, tf_broadcaster_);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            if (!loc_mode) map_incremental();        // 事前地図を固定するモードでは地図に足さない
            t5 = omp_get_wtime();
            stat_proc_num++; stat_proc_sum += t5 - t0; stat_proc_max = std::max(stat_proc_max, t5 - t0);
            stat_proc_ms.push_back(1000.0 * (t5 - t0));
            if (scan_log_.is_open())
                scan_log_ << std::fixed << std::setprecision(3) << Measures.lidar_beg_time - first_lidar_time << " " << 1000.0 * (t5 - t0) << " "
                          << feats_undistort->points.size() << " " << feats_down_size << " " << effct_feat_num << "\n";
            if (loc_mode && pose_applied_ && !ref_valid_) update_reference();
            if (loc_mode && grav_log_at_ > 0 && lidar_end_time >= grav_log_at_)
            {
                grav_log_at_ = -1.0;
                const V3D g(state_point.grav[0], state_point.grav[1], state_point.grav[2]);
                RCLCPP_INFO(this->get_logger(), "reset +%.1f s: estimated gravity vs map metadata %s deg, ba [%.4f %.4f %.4f]", grav_log_delay_,
                            map_grav_valid_ ? to_string_prec(vectorAngleDeg(g, map_grav_dir_)).c_str() : "(no map gravity)",
                            state_point.ba[0], state_point.ba[1], state_point.ba[2]);
            }
            if (loc_mode && pose_applied_ && loc_status_ == "OK")
                snap_buf_.maybePush(lidar_end_time, V3D(state_point.bg), V3D(state_point.ba));
            {
                fast_lio::msg::Health h;
                h.header.stamp = get_ros_time(lidar_end_time);
                h.header.frame_id = body_frame;
                h.effct_feat_num = effct_feat_num;
                h.res_mean_last = res_mean_last;
                h.points_down = feats_down_size;
                h.speed = V3D(state_point.vel[0], state_point.vel[1], state_point.vel[2]).norm();
                h.proc_ms = 1000.0 * (t5 - t0);
                pub_health_->publish(h);
            }
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath_);
            if (scan_pub_en)      publish_frame_world(pubLaserCloudFull_);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body_);
            if (effect_pub_en) publish_effect_world(pubLaserCloudEffect_);
            // if (map_pub_en) publish_map(pubLaserCloudMap_);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }
    }

    // /localization/status（OK / DEGRADED / LOST）．OK でなくなった最初の時刻（直前に処理したスキャンの lidar_end_time）を覚える．
    void status_callback(const std_msgs::msg::String::ConstSharedPtr msg)
    {
        const string &s = msg->data;
        if (s == loc_status_) return;
        if (s == "OK")
            t_bad_valid_ = false;
        else if (!t_bad_valid_)
        {
            t_bad_ = lidar_end_time;
            t_bad_valid_ = true;
        }
        const bool sup = (stop_tf_on_ == "lost" && s == "LOST") || (stop_tf_on_ == "degraded" && (s == "LOST" || s == "DEGRADED"));
        RCLCPP_INFO(this->get_logger(), "localization status %s -> %s at scan t %.3f%s%s", loc_status_.empty() ? "(none)" : loc_status_.c_str(),
                    s.c_str(), lidar_end_time, t_bad_valid_ ? (", first non-OK at " + to_string_prec(t_bad_)).c_str() : "",
                    sup != tf_suppressed ? (sup ? ", TF stopped" : ", TF resumed") : "");
        tf_suppressed = sup;
        loc_status_ = s;
    }

    void set_state(const string &s)
    {
        if (!pub_state_ || s == state_str_) return;
        state_str_ = s;
        std_msgs::msg::String m;
        m.data = s;
        pub_state_->publish(m);
        RCLCPP_INFO(this->get_logger(), "localization state: %s", s.c_str());
    }

    // /fast_lio/initial_pose：map 座標系での base_link の姿勢．次のスキャンで反映する
    void initial_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
    {
        if (!msg->header.frame_id.empty() && msg->header.frame_id != world_frame)
        {
            RCLCPP_WARN(this->get_logger(), "/fast_lio/initial_pose: frame '%s' is not '%s'; ignored", msg->header.frame_id.c_str(), world_frame.c_str());
            return;
        }
        const auto &p = msg->pose.pose;
        Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
        if (q.norm() < 1e-9)
        {
            RCLCPP_WARN(this->get_logger(), "/fast_lio/initial_pose: invalid quaternion; ignored");
            return;
        }
        pending_R_ = q.normalized().toRotationMatrix();
        pending_t_ = V3D(p.position.x, p.position.y, p.position.z);
        pose_pending_ = true;
        const V3D e = RotMtoEuler(pending_R_) * 180.0 / M_PI;
        RCLCPP_INFO(this->get_logger(), "/fast_lio/initial_pose received: [%.4f %.4f %.4f], rpy [%.3f %.3f %.3f] deg",
                    pending_t_.x(), pending_t_.y(), pending_t_.z(), e.x(), e.y(), e.z());
    }

    // 受け取った初期位置（base_link）を IMU の状態にする．
    // 最初：IMU の初期化直後の状態から rot・pos を置き換え，vel = 0，grav = R_map_imu·rot0ᵀ·grav0，バイアスはそのまま，共分散は初期値．
    // 2 回目以降（リセット）：grav は地図のメタデータの重力，バイアスは控え（chooseResetValues），vel = 0，共分散は初期値．
    // IMU の初期化はやり直さない．ref_*（50 スキャン後の値）は記録用でリセットには使わない．
    void apply_initial_pose()
    {
        if (tilt_from_imu_ && !pose_applied_)
        {
            // yaw（ZYX）だけ受け取った値を使い，roll・pitch は加速度計と地図の重力から
            const double yaw = std::atan2(pending_R_(1, 0), pending_R_(0, 0));
            const V3D up_base = R_base_imu_ * p_imu->init_mean_acc().normalized();
            const V3D up_map = map_grav_valid_ ? V3D(-map_grav_dir_) : V3D(0, 0, 1);
            const Eigen::Vector2d rp = rollPitchFromGravity(yaw, up_base, up_map);
            const V3D given = RotMtoEuler(pending_R_) * 180.0 / M_PI;
            pending_R_ = (Eigen::AngleAxisd(yaw, V3D::UnitZ()) * Eigen::AngleAxisd(rp[1], V3D::UnitY()) *
                          Eigen::AngleAxisd(rp[0], V3D::UnitX())).toRotationMatrix();
            RCLCPP_INFO(this->get_logger(), "localization.tilt_from_imu: roll %.3f pitch %.3f deg from the accelerometer (given %.3f %.3f deg, ignored), yaw %.3f deg",
                        rp[0] * 180.0 / M_PI, rp[1] * 180.0 / M_PI, given.x(), given.y(), yaw * 180.0 / M_PI);
        }
        const M3D R_mi = pending_R_ * R_base_imu_;
        const V3D p_mi = pending_R_ * t_base_imu_ + pending_t_;
        const M3D R0 = x_base_.rot.toRotationMatrix();
        const V3D g0(x_base_.grav[0], x_base_.grav[1], x_base_.grav[2]);
        const bool reset = pose_applied_;
        state_ikfom x = reset ? kf.get_x() : x_base_;
        ResetValues rv;
        if (reset)
        {
            rv = chooseResetValues(map_grav_valid_, map_grav_dir_, G_m_s2, V3D(x.grav[0], x.grav[1], x.grav[2]),
                                   snap_buf_, t_bad_valid_, t_bad_, lidar_end_time, snap_lookback_,
                                   V3D(x_base_.bg), V3D(x_base_.ba));
            const V3D bg_old(x.bg), ba_old(x.ba), g_old(x.grav[0], x.grav[1], x.grav[2]);
            x.grav = S2(rv.grav);
            x.bg = rv.bg;
            x.ba = rv.ba;
            if (!rv.grav_from_map)
                RCLCPP_WARN(this->get_logger(), "reset: no gravity in map metadata; the current gravity is kept");
            RCLCPP_INFO(this->get_logger(), "reset: gravity %s (changed %.3f deg); bias %s (query t %.3f, %.3f s before the first non-OK%s): "
                        "bg [%.5f %.5f %.5f] -> [%.5f %.5f %.5f], ba [%.4f %.4f %.4f] -> [%.4f %.4f %.4f]",
                        rv.grav_from_map ? "from map metadata" : "kept", vectorAngleDeg(g_old, rv.grav),
                        rv.bias_from_snapshot ? ("from snapshot at t " + to_string_prec(rv.snapshot_t)).c_str() : "from IMU initialization (no snapshot)",
                        rv.query_t, snap_lookback_, t_bad_valid_ ? "" : "; no non-OK status seen, counted from now",
                        bg_old.x(), bg_old.y(), bg_old.z(), rv.bg.x(), rv.bg.y(), rv.bg.z(),
                        ba_old.x(), ba_old.y(), ba_old.z(), rv.ba.x(), rv.ba.y(), rv.ba.z());
        }
        else
        {
            x.grav = S2(gravityForNewPose(R_mi, R0, g0));
            x.bg = x_base_.bg;
            x.ba = x_base_.ba;
        }
        x.rot = Eigen::Quaterniond(R_mi);
        x.pos = p_mi;
        x.vel.setZero();
        kf.change_x(x);
        kf.change_P(P_base_);
        pose_pending_ = false;
        pose_applied_ = true;
        ref_good_ = 0;
        const V3D g(x.grav[0], x.grav[1], x.grav[2]);
        const double err = gravityAlignmentErrorDeg(R_mi, g, p_imu->init_mean_acc());
        RCLCPP_INFO(this->get_logger(), "initial pose applied (%s): IMU pos [%.4f %.4f %.4f]; gravity check %.3f deg (vs mean acc at IMU init)%s",
                    reset ? "reset" : "first",
                    p_mi.x(), p_mi.y(), p_mi.z(), err,
                    map_grav_valid_ ? (", vs map metadata gravity " + to_string_prec(vectorAngleDeg(g, map_grav_dir_)) + " deg").c_str() : "");
        if (err > 0.5)
            RCLCPP_ERROR(this->get_logger(), "initial pose: gravity check %.2f deg (> 0.5)", err);
        if (reset) grav_log_at_ = lidar_end_time + grav_log_delay_;
        if (reset && !Measures.imu.empty())
        {
            // 走行中のリセット：初期化のときの加速度とは姿勢が違うので，このスキャンの加速度の平均とも比べる（歩行の加速度を含む）
            V3D acc = Zero3d;
            for (const auto &m : Measures.imu)
                acc += V3D(m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z);
            acc /= double(Measures.imu.size());
            RCLCPP_INFO(this->get_logger(), "reset: gravity check vs this scan's mean acc %.3f deg (%zu IMU samples, |acc| %.4f; while walking this includes walking accelerations)",
                        gravityAlignmentErrorDeg(R_mi, g, acc), Measures.imu.size(), acc.norm());
        }
        if (!reset)
            RCLCPP_INFO(this->get_logger(), "while waiting for the initial pose: motion warnings %ld, max |acc| deviation %.4f, max angular rate %.4f rad/s",
                        wait_motion_count_, wait_acc_max_, wait_gyr_max_);
        set_state("TRACKING");
    }

    static string to_string_prec(double v)
    {
        char b[32];
        snprintf(b, sizeof(b), "%.3f", v);
        return b;
    }

    // 初期位置を待つ間：IMU が動いていないか
    void check_wait_motion()
    {
        const double g = p_imu->init_mean_acc().norm();
        const V3D bg(x_base_.bg[0], x_base_.bg[1], x_base_.bg[2]);
        double acc_dev = 0.0, gyr = 0.0;
        for (const auto &m : Measures.imu)
        {
            const V3D a(m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z);
            const V3D w(m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z);
            acc_dev = std::max(acc_dev, std::fabs(a.norm() / g - 1.0));
            gyr = std::max(gyr, (w - bg).norm());
        }
        wait_acc_max_ = std::max(wait_acc_max_, acc_dev);
        wait_gyr_max_ = std::max(wait_gyr_max_, gyr);
        if (acc_dev > wait_acc_tol_ || gyr > wait_gyr_tol_)
        {
            wait_motion_count_++;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                 "waiting for the initial pose, but the IMU detects motion: |acc| deviation %.3f (tol %.3f), angular rate %.3f rad/s (tol %.3f). "
                                 "Keep the robot still until the initial pose is given.",
                                 acc_dev, wait_acc_tol_, gyr, wait_gyr_tol_);
        }
    }

    // 初期位置を与えた後，正常なスキャン（effct_feat_num >= ref_min_effective）が ref_scans 回続いたら重力とバイアスを基準値にする
    void update_reference()
    {
        ref_good_ = (effct_feat_num >= ref_min_eff_) ? ref_good_ + 1 : 0;
        if (ref_good_ < ref_scans_) return;
        ref_grav_ = V3D(state_point.grav[0], state_point.grav[1], state_point.grav[2]);
        ref_bg_ = state_point.bg;
        ref_ba_ = state_point.ba;
        ref_valid_ = true;
        RCLCPP_INFO(this->get_logger(), "reference saved after %d scans: gravity dir [%.6f %.6f %.6f]%s, bg [%.5f %.5f %.5f], ba [%.4f %.4f %.4f]",
                    ref_scans_, ref_grav_.normalized().x(), ref_grav_.normalized().y(), ref_grav_.normalized().z(),
                    map_grav_valid_ ? (" (vs map metadata " + to_string_prec(vectorAngleDeg(ref_grav_, map_grav_dir_)) + " deg)").c_str() : "",
                    ref_bg_.x(), ref_bg_.y(), ref_bg_.z(), ref_ba_.x(), ref_ba_.y(), ref_ba_.z());
    }

    // 地図の横のメタデータ（.yaml）から gravity_direction を読む
    void load_map_gravity(const string &pcd)
    {
        const string y = pcd.substr(0, pcd.find_last_of('.')) + ".yaml";
        std::ifstream f(y);
        string line;
        while (f && std::getline(f, line))
        {
            if (line.rfind("gravity_direction:", 0) != 0) continue;
            const auto a = line.find('['), b = line.find(']');
            if (a == string::npos || b == string::npos) break;
            std::stringstream ss(line.substr(a + 1, b - a - 1));
            double v[3]; char c;
            if (ss >> v[0] >> c >> v[1] >> c >> v[2])
            {
                map_grav_dir_ = V3D(v[0], v[1], v[2]).normalized();
                map_grav_valid_ = true;
                RCLCPP_INFO(this->get_logger(), "map metadata %s: gravity_direction [%.6f %.6f %.6f]", y.c_str(), v[0], v[1], v[2]);
            }
            break;
        }
        if (!map_grav_valid_)
            RCLCPP_WARN(this->get_logger(), "no gravity_direction in map metadata %s (gravity is not compared with the map)", y.c_str());
    }

    // 事前地図を読み込み，間引いて ikd-tree を作る．地図の更新（追加・削除）は timer_callback で止める．
    void load_prior_map()
    {
        string path;
        double voxel = -1.0;
        this->get_parameter_or<string>("localization.prior_map_path", path, "");
        this->get_parameter_or<double>("localization.map_voxel", voxel, 0.0);
        if (voxel < 0.0) voxel = filter_size_map_min;
        if (map_pub_en)
        {
            RCLCPP_WARN(this->get_logger(), "localization.enable: publish.map_en is forced to false (the map is fixed)");
            map_pub_en = false;
        }
        if (pcd_save_en)
        {
            RCLCPP_WARN(this->get_logger(), "localization.enable: pcd_save.pcd_save_en is forced to false (the map is fixed)");
            pcd_save_en = false;
        }
        PointCloudXYZI::Ptr raw(new PointCloudXYZI());
        if (path.empty() || pcl::io::loadPCDFile<PointType>(path, *raw) != 0 || raw->empty())
        {
            RCLCPP_FATAL(this->get_logger(), "localization.enable: cannot load localization.prior_map_path '%s'", path.c_str());
            throw std::runtime_error("cannot load prior map");
        }
        PointCloudXYZI::Ptr map(new PointCloudXYZI());
        if (voxel > 0.0)
        {
            pcl::VoxelGrid<PointType> vg;
            vg.setLeafSize(voxel, voxel, voxel);
            vg.setInputCloud(raw);
            vg.filter(*map);
        }
        else
        {
            *map = *raw;
        }
        ikdtree.set_downsample_param(filter_size_map_min);
        ikdtree.Build(map->points);
        load_map_gravity(path);
        RCLCPP_INFO(this->get_logger(), "localization: prior map '%s': %zu points, voxel %.2f m -> %zu points in ikd-tree (world frame '%s')",
                    path.c_str(), raw->size(), voxel, map->size(), world_frame.c_str());
    }

    void map_publish_callback()
    {
        if (!map_pub_en) return;
        const double t0 = omp_get_wtime();
        publish_map(pubLaserCloudMap_);
        stat_map_pub_ms.push_back(1000.0 * (omp_get_wtime() - t0));
    }

    void map_save_callback(std_srvs::srv::Trigger::Request::ConstSharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)
    {
        RCLCPP_INFO(this->get_logger(), "Saving map to %s...", map_file_path.c_str());
        if (pcd_save_en)
        {
            save_to_pcd();
            res->success = true;
            res->message = "Map saved.";
        }
        else
        {
            res->success = false;
            res->message = "Map save disabled.";
        }
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_init_pose_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status_;
    string status_topic_ = "/localization/status", loc_status_;
    BiasSnapshotBuffer snap_buf_;
    double snap_lookback_ = 5.0, t_bad_ = 0.0;
    bool t_bad_valid_ = false;
    string stop_tf_on_ = "none";
    double grav_log_delay_ = 5.0, grav_log_at_ = -1.0;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
    rclcpp::Publisher<fast_lio::msg::Health>::SharedPtr pub_health_;
    string state_str_;
    std::ofstream scan_log_;

    // base_link→IMU と，事前地図での初期位置
    bool base_to_imu_en_ = false;
    M3D  R_base_imu_ = Eye3d;
    V3D  t_base_imu_ = Zero3d;
    bool pose_pending_ = false, pose_applied_ = false, tilt_from_imu_ = false;
    M3D  pending_R_ = Eye3d;
    V3D  pending_t_ = Zero3d;
    state_ikfom x_base_;                                          // IMU の初期化直後の状態
    esekfom::esekf<state_ikfom, 12, input_ikfom>::cov P_base_;   // その共分散（初期値）
    double wait_acc_tol_ = 0.1, wait_gyr_tol_ = 0.1, wait_acc_max_ = 0.0, wait_gyr_max_ = 0.0;
    long wait_motion_count_ = 0;
    int  ref_scans_ = 50, ref_min_eff_ = 100, ref_good_ = 0;
    bool ref_valid_ = false;
    V3D  ref_grav_ = Zero3d, ref_bg_ = Zero3d, ref_ba_ = Zero3d;
    bool map_grav_valid_ = false;
    V3D  map_grav_dir_ = Zero3d;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr map_pub_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;
    rclcpp::CallbackGroup::SharedPtr cb_group_lidar_, cb_group_imu_, cb_group_main_;

    bool effect_pub_en = false, map_pub_en = false;
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    double epsi[23] = {0.001};

    FILE *fp;
    ofstream fout_pre, fout_out, fout_dbg;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    signal(SIGINT, SigHandle);

    /* one thread per callback group (lidar / imu / main) */
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    auto node = std::make_shared<LaserMappingNode>();
    executor.add_node(node);
    executor.spin();
    printf("[stats] imu received %ld, lidar received %ld, scans processed %ld, process time mean %.2f ms max %.2f ms\n",
           stat_imu_recv.load(), stat_lidar_recv.load(), stat_proc_num,
           stat_proc_num ? 1000.0 * stat_proc_sum / stat_proc_num : 0.0, 1000.0 * stat_proc_max);
    {
        // 処理時間の推移（前半と後半の平均）と，地図の送出 1 回の所要時間（最初と最後の 3 回）
        const size_t n = stat_proc_ms.size();
        double a = 0, b = 0;
        for (size_t i = 0; i < n / 2; ++i) a += stat_proc_ms[i];
        for (size_t i = n / 2; i < n; ++i) b += stat_proc_ms[i];
        printf("[stats] process time first half mean %.2f ms, second half mean %.2f ms\n", n ? a / (n / 2) : 0.0, n ? b / (n - n / 2) : 0.0);
        printf("[stats] map publish calls %zu, ms:", stat_map_pub_ms.size());
        for (size_t i = 0; i < stat_map_pub_ms.size(); ++i)
            if (i < 3 || i + 3 >= stat_map_pub_ms.size()) printf(" %.1f", stat_map_pub_ms[i]);
        printf("\n");
    }
    fflush(stdout);

    if (rclcpp::ok())
        rclcpp::shutdown();
    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
