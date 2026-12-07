#include "preprocess.h"

#include <algorithm>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#define RETURN0     0x00
#define RETURN0AND1 0x10

Preprocess::Preprocess()
        : lidar_type(AVIA), blind(0.01), point_filter_num(1) {
    inf_bound = 10;
    N_SCANS = 6;
    SCAN_RATE = 10;
    group_size = 8;
    disA = 0.01;
    disA = 0.1;
    p2l_ratio = 225;
    limit_maxmid = 6.25;
    limit_midmin = 6.25;
    limit_maxmin = 3.24;
    jump_up_limit = 170.0;
    jump_down_limit = 8.0;
    cos160 = 160.0;
    edgea = 2;
    edgeb = 0.1;
    smallp_intersect = 172.5;
    smallp_ratio = 1.2;
    given_offset_time = false;

    jump_up_limit = cos(jump_up_limit / 180 * M_PI);
    jump_down_limit = cos(jump_down_limit / 180 * M_PI);
    cos160 = cos(cos160 / 180 * M_PI);
    smallp_intersect = cos(smallp_intersect / 180 * M_PI);
}

Preprocess::~Preprocess() {}

void Preprocess::set(bool feat_en, int lid_type, double bld, int pfilt_num) {
    lidar_type = lid_type;
    blind = bld;
    point_filter_num = pfilt_num;
}


void Preprocess::process(const sensor_msgs::msg::PointCloud2::SharedPtr &msg, PointCloudXYZI::Ptr &pcl_out) {
    switch (time_unit) {
        case SEC:
            time_unit_scale = 1.e3f;
            break;
        case MS:
            time_unit_scale = 1.f;
            break;
        case US:
            time_unit_scale = 1.e-3f;
            break;
        case NS:
            time_unit_scale = 1.e-6f;
            break;
        default:
            time_unit_scale = 1.f;
            break;
    }

    switch (lidar_type) {
        // LOCAL PATCH P1:上游此处无 AVIA 分支
        case AVIA:
            livox_handler(msg);
            break;

        case OUST64:
            oust64_handler(msg);
            break;

        case VELO16:
            velodyne_handler(msg);
            break;

        case HESAIxt32:
            hesai_handler(msg);
            break;

        case UNILIDAR:
            unilidar_handler(msg);
            break;

        default:
            printf("Error LiDAR Type");
            break;
    }
    *pcl_out = pl_surf;
}


// ─── LOCAL PATCH P1
// 上游无此函数。作用是把每个点的**绝对时间**折成 point_lio 内部用的
// curvature(ms,相对帧首)—— 即官方 ROS1 avia_handler 的等价入口,没有它
// laserMapping 的逐点时间补偿就无从谈起。
//
// 驱动:Yancey2023/mid360_driver@4adf8df,发布 /livox/lidar =
//   sensor_msgs/PointCloud2,point_step = 24,字段表:
//     offset  0  x          float32
//     offset  4  y          float32
//     offset  8  z          float32
//     offset 12  intensity  float32
//     offset 16  timestamp  float64 = 绝对 Unix 秒
//   无 tag/line。这里按字段名读取,不依赖 offset 顺序;字段缺失时
//   PointCloud2ConstIterator 会抛 std::runtime_error,下面 catch 后打日志。
//
// 时间基准:header.stamp,不取首点。驱动保证 header.stamp = 本帧最早点
// 时刻;laserMapping.cpp 里 meas.lidar_beg_time = time_buffer.front() =
// header.stamp,P4 deskew 用 t_i = curvature/1000 + lidar_beg_time。
// 所以 curvature 必须相对 header.stamp,否则整帧点云会有系统性时间偏移。
// curvature 单位 ms:time_unit_scale 由 process() 按 timestamp_unit 算好
// (SEC -> 1e3,即秒 -> 毫秒)。
void Preprocess::livox_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    if (!msg) return;
    const size_t plsize = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    if (plsize == 0) return;

    try {
        // 构造迭代器时按字段名校验,字段缺失会抛 std::runtime_error
        sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
        sensor_msgs::PointCloud2ConstIterator<float> it_intensity(*msg, "intensity");
        sensor_msgs::PointCloud2ConstIterator<double> it_timestamp(*msg, "timestamp");

        const double time_head = rclcpp::Time(msg->header.stamp).seconds();

        pl_surf.reserve(plsize);
        pl_full.reserve(plsize);

        for (size_t i = 0; i < plsize;
             ++i, ++it_x, ++it_y, ++it_z, ++it_intensity, ++it_timestamp) {
            PointType added_pt;
            added_pt.normal_x = 0;
            added_pt.normal_y = 0;
            added_pt.normal_z = 0;
            added_pt.x = *it_x;
            added_pt.y = *it_y;
            added_pt.z = *it_z;
            added_pt.intensity = *it_intensity;
            // 绝对秒 -> 相对 header.stamp -> 按 timestamp_unit 缩放为 ms
            const double offset_ms =
                    (*it_timestamp - time_head) * static_cast<double>(time_unit_scale);
            added_pt.curvature = static_cast<float>(std::max(0.0, offset_ms));

            if (i % point_filter_num == 0) {
                if (added_pt.x * added_pt.x
                    + added_pt.y * added_pt.y
                    + added_pt.z * added_pt.z > (blind * blind)) {
                    pl_surf.points.push_back(added_pt);
                }
            }
        }
    } catch (const std::exception &e) {
        // 字段缺失/布局不符:明确报错并返回空点云(不崩溃、不静默)
        pl_surf.clear();
        RCLCPP_ERROR(rclcpp::get_logger("point_lio_preprocess"),
                     "livox_handler: invalid PointCloud2 layout: %s "
                     "(need x,y,z,intensity float32 + timestamp float64 seconds; "
                     "point_step=%u)",
                     e.what(), static_cast<unsigned>(msg->point_step));
        return;
    }
}

void Preprocess::oust64_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.size();
    pl_corn.reserve(plsize);
    pl_surf.reserve(plsize);


    double time_stamp = rclcpp::Time(msg->header.stamp).seconds();
    for (int i = 0; i < pl_orig.points.size(); i++) {
        if (i % point_filter_num != 0) continue;

        double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                       pl_orig.points[i].z * pl_orig.points[i].z;

        if (range < (blind * blind)) continue;

        Eigen::Vector3d pt_vec;
        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.curvature = pl_orig.points[i].t * time_unit_scale; // curvature unit: ms

        pl_surf.points.push_back(added_pt);
    }

}

void Preprocess::velodyne_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 0.361 * SCAN_RATE;       // scan angular velocity
    std::vector<bool> is_first(N_SCANS, true);
    std::vector<double> yaw_fp(N_SCANS, 0.0);      // yaw of first scan point
    std::vector<float> yaw_last(N_SCANS, 0.0);   // yaw of last scan point
    std::vector<float> time_last(N_SCANS, 0.0);  // last offset time
    /*****************************************************************/

    if (pl_orig.points[plsize - 1].time > 0) {
        given_offset_time = true;
    } else {
        given_offset_time = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--) {
            if (pl_orig.points[i].ring == layer_first) {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;

        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;

        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].time * time_unit_scale;  // curvature unit: ms
        if (!given_offset_time) {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.curvature = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.curvature;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num == 0) {
            if (added_pt.x * added_pt.x
                + added_pt.y * added_pt.y
                + added_pt.z * added_pt.z > (blind * blind))
            {
                pl_surf.points.push_back(added_pt);
            }
        }
    }

}

void Preprocess::unilidar_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg)
{
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<unilidar_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (plsize == 0) return;

    pl_surf.reserve(plsize);

    int countElimnated = 0;
    for (int i = 0; i < plsize; i++)
    {
      PointType added_pt;
      
      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;

      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      
      added_pt.intensity = pl_orig.points[i].intensity;

      added_pt.curvature = pl_orig.points[i].time * time_unit_scale; 

      if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind))
      {
        pl_surf.points.push_back(added_pt);
      }
      else
      {
        countElimnated++;
      }
    }

    
}

void Preprocess::hesai_handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<hesai_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (plsize == 0) return;
    pl_surf.reserve(plsize);

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 0.361 * SCAN_RATE;       // scan angular velocity
    std::vector<bool> is_first(N_SCANS, true);
    std::vector<double> yaw_fp(N_SCANS, 0.0);      // yaw of first scan point
    std::vector<float> yaw_last(N_SCANS, 0.0);   // yaw of last scan point
    std::vector<float> time_last(N_SCANS, 0.0);  // last offset time
    /*****************************************************************/

    if (pl_orig.points[plsize - 1].timestamp > 0) {
        given_offset_time = true;
    } else {
        given_offset_time = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--) {
            if (pl_orig.points[i].ring == layer_first) {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    double time_head = pl_orig.points[0].timestamp;

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;

        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = (pl_orig.points[i].timestamp - time_head) *
                             1000.f; // time_unit_scale;  // curvature unit: ms
        if (!given_offset_time) {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.curvature = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.curvature;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num == 0) {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind)) {
                pl_surf.points.push_back(added_pt);
            }
        }
    }

}

