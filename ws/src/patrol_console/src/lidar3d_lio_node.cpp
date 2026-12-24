// GICP + IMU 松耦合 LIO（3D LiDAR-Inertial Odometry）
//
// 输入：/lidar3d/points（PointCloud2，lidar3d_link 坐标系）与 /imu（6DoF IMU）
// 输出：/lidar3d/odom（map3d ← lidar3d_link 位姿）与 /lidar3d/map（体素融合点云）
//
// 算法：
//   1. 6DoF IMU 角速度积分得到旋转先验；重力补偿后的加速度积分得到平移先验；
//   2. PCL GeneralizedIterativeClosestPoint 将当前 3D 点云配准到局部体素子地图，
//      配准结果校正位姿并用位置差分更新速度（松耦合 LIO，GICP 做 scan-to-map）；
//   3. 配准点云按 0.05m 体素融合写入全局地图，定期重建 6m 局部子图作为配准目标；
//   4. 发布高度着色地图点云供控制台显示、离群点过滤与 TSDF/网格重建。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl_conversions/pcl_conversions.h>

namespace
{
constexpr int32_t kKeyOffset = 1 << 20;
constexpr int32_t kKeyBits = 21;

uint64_t pack_key(int32_t ix, int32_t iy, int32_t iz)
{
  const uint64_t ux = static_cast<uint64_t>(ix + kKeyOffset) & ((1ULL << kKeyBits) - 1);
  const uint64_t uy = static_cast<uint64_t>(iy + kKeyOffset) & ((1ULL << kKeyBits) - 1);
  const uint64_t uz = static_cast<uint64_t>(iz + kKeyOffset) & ((1ULL << kKeyBits) - 1);
  return (ux << (2 * kKeyBits)) | (uy << kKeyBits) | uz;
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

struct ImuSample
{
  double t = 0.0;
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();
};

struct VoxelAccum
{
  Eigen::Vector3f sum = Eigen::Vector3f::Zero();
  int count = 0;
};

struct StampedPose
{
  double t = 0.0;
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

Eigen::Quaterniond quat_from_rotvec(const Eigen::Vector3d & rv)
{
  const double angle = rv.norm();
  if (angle < 1e-9) {
    return Eigen::Quaterniond::Identity();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rv / angle));
}
}  // namespace

class Lidar3dLioNode : public rclcpp::Node
{
public:
  explicit Lidar3dLioNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("lidar3d_lio", options)
  {
    points_topic_ = declare_parameter<std::string>("points_topic", "/lidar3d/points");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/lidar3d/odom");
    map_topic_ = declare_parameter<std::string>("map_topic", "/lidar3d/map");
    map_frame_ = declare_parameter<std::string>("map_frame", "map3d");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    sensor_frame_ = declare_parameter<std::string>("sensor_frame", "lidar3d_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    scan_voxel_ = declare_parameter<double>("scan_voxel", 0.10);
    target_voxel_ = declare_parameter<double>("target_voxel", 0.12);
    map_voxel_ = declare_parameter<double>("map_voxel", 0.05);
    min_range_ = declare_parameter<double>("min_range", 0.35);
    max_range_ = declare_parameter<double>("max_range", 11.0);
    max_corr_ = declare_parameter<double>("max_correspondence", 0.45);
    local_radius_ = declare_parameter<double>("local_radius", 6.0);
    keyframe_dist_ = declare_parameter<double>("keyframe_distance", 0.15);
    keyframe_angle_ = declare_parameter<double>("keyframe_angle", 0.12);
    target_refresh_ = declare_parameter<double>("target_refresh", 0.35);
    max_voxels_ = declare_parameter<int>("max_voxels", 600000);
    map_publish_interval_ = declare_parameter<double>("map_publish_interval", 0.5);
    process_interval_ = declare_parameter<double>("process_interval", 0.12);

    R_sensor_imu_ = Eigen::Matrix3d::Identity();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cloud_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions imu_opts;
    imu_opts.callback_group = imu_group_;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&Lidar3dLioNode::imu_callback, this, std::placeholders::_1), imu_opts);

    rclcpp::SubscriptionOptions cloud_opts;
    cloud_opts.callback_group = cloud_group_;
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      points_topic_, rclcpp::SensorDataQoS(),
      std::bind(&Lidar3dLioNode::cloud_callback, this, std::placeholders::_1), cloud_opts);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(map_topic_, 2);

    gicp_.setMaximumIterations(6);
    gicp_.setMaxCorrespondenceDistance(max_corr_);
    gicp_.setTransformationEpsilon(1e-4);
    gicp_.setEuclideanFitnessEpsilon(1e-4);
    gicp_.setRotationEpsilon(5e-4);
    gicp_.setCorrespondenceRandomness(8);
    gicp_.setMaximumOptimizerIterations(6);
    gicp_.setRANSACIterations(0);

    target_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>());
    voxel_grid_.setLeafSize(
      static_cast<float>(scan_voxel_), static_cast<float>(scan_voxel_),
      static_cast<float>(scan_voxel_));

    RCLCPP_INFO(
      get_logger(),
      "3D LIO/GICP 启动：points=%s imu=%s frames=%s←%s voxel S/T/M=%.2f/%.2f/%.2f",
      points_topic_.c_str(), imu_topic_.c_str(), map_frame_.c_str(),
      sensor_frame_.c_str(), scan_voxel_, target_voxel_, map_voxel_);
  }

private:
  // ---------- IMU ----------
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    try {
      ImuSample sample;
      sample.t = stamp_seconds(msg->header.stamp);
      Eigen::Vector3d gyro(
        msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
      Eigen::Vector3d accel(
        msg->linear_acceleration.x, msg->linear_acceleration.y,
        msg->linear_acceleration.z);
      std::lock_guard<std::mutex> lock(imu_mutex_);
      if (extrinsic_ready_) {
        gyro = R_sensor_imu_ * gyro;
        accel = R_sensor_imu_ * accel;
      }
      sample.gyro = gyro;
      sample.accel = accel;
      imu_buffer_.push_back(sample);
      const double newest = sample.t;
      while (!imu_buffer_.empty() && imu_buffer_.front().t < newest - 2.0) {
        imu_buffer_.pop_front();
      }
    } catch (const std::exception & exc) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "IMU 回调异常：%s", exc.what());
    }
  }

  void update_extrinsics()
  {
    const auto now = get_clock()->now();
    try {
      auto tf = tf_buffer_->lookupTransform(
        sensor_frame_, imu_frame_, tf2::TimePointZero);
      Eigen::Quaterniond q(
        tf.transform.rotation.w, tf.transform.rotation.x,
        tf.transform.rotation.y, tf.transform.rotation.z);
      q.normalize();
      R_sensor_imu_ = q.toRotationMatrix();
      extrinsic_ready_ = true;
      RCLCPP_INFO(get_logger(), "IMU→传感器外参已加载（%s ← %s）",
        sensor_frame_.c_str(), imu_frame_.c_str());
    } catch (const std::exception &) {
      // 真机/仿真启动瞬间 TF 可能还没到，先用单位阵，下一帧再试
      if (last_extrinsic_warn_ < 0.0 ||
        (now.seconds() - last_extrinsic_warn_) > 2.0) {
        last_extrinsic_warn_ = now.seconds();
        RCLCPP_WARN(get_logger(),
          "等待 TF %s ← %s，暂用单位旋转（IMU 与传感器同向）",
          sensor_frame_.c_str(), imu_frame_.c_str());
      }
    }
  }

  std::vector<ImuSample> copy_imu_samples()
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    return std::vector<ImuSample>(imu_buffer_.begin(), imu_buffer_.end());
  }

  void integrate_imu(
    const ImuSample & sample, double dt, Eigen::Quaterniond & q,
    Eigen::Vector3d & p, Eigen::Vector3d & v)
  {
    if (dt <= 0.0 || dt > 0.25) {
      return;
    }
    const Eigen::Quaterniond dq = quat_from_rotvec(sample.gyro * dt);
    Eigen::Quaterniond q_next = q * dq;
    q_next.normalize();
    const Eigen::Quaterniond q_mid = q.slerp(0.5, q_next);
    const Eigen::Vector3d a_world = q_mid * sample.accel + gravity_;
    p += v * dt + 0.5 * a_world * dt * dt;
    v += a_world * dt;
    q = q_next;
  }

  // ---------- 3D 点云 ----------
  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!extrinsic_ready_) {
      update_extrinsics();
    }
    const double now = stamp_seconds(msg->header.stamp);
    if (initialized_ && process_interval_ > 0.0 &&
      (now - last_scan_t_) < process_interval_ - 1e-4)
    {
      return;  // 3D 雷达 10Hz，GICP 有效处理 5Hz 足够；留 CPU 给建图/仿真
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>());
    try {
      pcl::fromROSMsg(*msg, *raw);
    } catch (const std::exception & exc) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "点云解析失败：%s", exc.what());
      return;
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>());
    filtered->reserve(raw->size());
    for (const auto & pt : raw->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      const float r = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
      if (r < min_range_ || r > max_range_) {
        continue;
      }
      filtered->push_back(pt);
    }
    if (filtered->size() < 30) {
      return;
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
    voxel_grid_.setInputCloud(filtered);
    voxel_grid_.filter(*scan);
    if (scan->size() < 20) {
      return;
    }

    const std::vector<ImuSample> samples = copy_imu_samples();
    if (!initialized_) {
      if (!init_state(now, samples)) {
        return;
      }
      add_scan_to_map(filtered, p_, q_);
      rebuild_target(now, true);
      publish_all(now);
      last_scan_t_ = now;
      last_prop_t_ = now;
      last_map_pub_t_ = now;
      last_added_p_ = p_;
      last_added_q_ = q_;
      initialized_ = true;
      RCLCPP_INFO(
        get_logger(), "首个 3D 扫描入图：scan=%zu map=%zu 初始位姿 z=%.3f",
        scan->size(), voxel_map_.size(), p_.z());
      return;
    }

    if (now <= last_scan_t_ + 1e-4) {
      return;
    }

    // 1) IMU 传播到当前扫描时刻
    Eigen::Quaterniond q_pred = q_;
    Eigen::Vector3d p_pred = p_;
    Eigen::Vector3d v_pred = v_;
    double t_prev = last_prop_t_;
    const ImuSample * last_sample = samples.empty() ? nullptr : &samples.back();
    if (!samples.empty()) {
      for (const auto & sample : samples) {
        if (sample.t <= t_prev + 1e-6) {
          continue;
        }
        if (sample.t > now + 1e-6) {
          break;
        }
        double dt = sample.t - t_prev;
        if (dt > 0.08) {
          dt = 0.08;  // 极端掉帧时限制积分步长，防止一步积分爆炸
        }
        integrate_imu(sample, dt, q_pred, p_pred, v_pred);
        t_prev = sample.t;
        last_sample = &sample;
      }
    }
    if (last_sample != nullptr && t_prev < now - 1e-5) {
      const double dt = std::min(0.05, now - t_prev);
      integrate_imu(*last_sample, dt, q_pred, p_pred, v_pred);
      t_prev += dt;
    }
    last_prop_t_ = now;

    // 2) GICP 配准到局部子图
    Eigen::Matrix4d T_guess = Eigen::Matrix4d::Identity();
    T_guess.block<3, 3>(0, 0) = q_pred.toRotationMatrix();
    T_guess.block<3, 1>(0, 3) = p_pred;
    Eigen::Matrix4d T_final = T_guess;
    double fitness = -1.0;
    bool aligned_ok = false;
    if (target_cloud_ && target_cloud_->size() >= 50) {
      try {
        gicp_.setInputSource(scan);
        gicp_.setInputTarget(target_cloud_);
        pcl::PointCloud<pcl::PointXYZ>::Ptr aligned(new pcl::PointCloud<pcl::PointXYZ>());
        gicp_.align(*aligned, T_guess.cast<float>());
        if (gicp_.hasConverged()) {
          Eigen::Matrix4d T_candidate = gicp_.getFinalTransformation().cast<double>();
          if (is_valid_transform(T_candidate)) {
            const Eigen::Matrix4d delta = T_guess.inverse() * T_candidate;
            const double trans = delta.block<3, 1>(0, 3).norm();
            const double angle = Eigen::AngleAxisd(
              delta.block<3, 3>(0, 0)).angle();
            if (trans < 0.45 && angle < 0.45) {
              T_final = T_candidate;
              aligned_ok = true;
              fitness = gicp_.getFitnessScore(max_corr_);
            }
          }
        }
      } catch (const std::exception & exc) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "GICP 异常：%s", exc.what());
      }
    }
    if (!aligned_ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "GICP 未收敛/被拒，使用 IMU 预测位姿（target=%zu）", target_cloud_->size());
      T_final = T_guess;
    }

    const Eigen::Vector3d p_old = p_;
    p_ = T_final.block<3, 1>(0, 3);
    q_ = Eigen::Quaterniond(T_final.block<3, 3>(0, 0));
    q_.normalize();
    const double dt_scan = now - last_scan_t_;
    if (dt_scan > 0.02) {
      Eigen::Vector3d v_meas = (p_ - p_old) / dt_scan;
      if (v_meas.norm() < 2.0 && v_meas.allFinite()) {
        v_ = v_meas;
      }
    } else {
      v_ = v_pred;
    }
    last_scan_t_ = now;

    // 3) 入图 + 关键帧触发局部子图刷新（静止时不重复堆叠同一帧）
    bool map_updated = false;
    {
      const double moved = (p_ - last_added_p_).norm();
      const Eigen::Quaterniond dq_added = last_added_q_.inverse() * q_;
      const double da_added = 2.0 * std::acos(
        std::clamp(std::abs(dq_added.w()), 0.0, 1.0));
      if (moved > 0.015 || da_added > 0.015) {
        add_scan_to_map(filtered, p_, q_);
        last_added_p_ = p_;
        last_added_q_ = q_;
        map_updated = true;
      }
    }
    const Eigen::Vector3d dp = p_ - last_keyframe_p_;
    double da = 0.0;
    {
      const Eigen::Quaterniond dq = last_keyframe_q_.inverse() * q_;
      da = 2.0 * std::acos(std::clamp(std::abs(dq.w()), 0.0, 1.0));
    }
    const bool need_target = !has_target_ || (map_updated && (
      (dp.norm() > keyframe_dist_) || (da > keyframe_angle_) ||
      (now - last_target_t_ > target_refresh_)));
    if (need_target) {
      rebuild_target(now, false);
      last_keyframe_p_ = p_;
      last_keyframe_q_ = q_;
      last_target_t_ = now;
    }

    // 4) 发布 odom 与（节流）地图
    publish_odom(now, aligned_ok, fitness);
    if (now - last_map_pub_t_ >= map_publish_interval_) {
      publish_map(now);
      last_map_pub_t_ = now;
    }
    frame_count_++;
    if (frame_count_ % 20 == 0) {
      RCLCPP_INFO(
        get_logger(),
        "LIO f=%d scan=%zu map=%zu pose=(%.2f,%.2f,%.2f) ok=%d fit=%.3f",
        frame_count_, scan->size(), voxel_map_.size(), p_.x(), p_.y(), p_.z(),
        aligned_ok ? 1 : 0, fitness);
    }
  }

  bool init_state(double now, const std::vector<ImuSample> & samples)
  {
    p_.setZero();
    q_.setIdentity();
    v_.setZero();
    gravity_ = Eigen::Vector3d(0.0, 0.0, -9.80665);
    // 初始位姿尽量对齐 odom 坐标系（得到正确的离地高度与出生点）。
    // 节点刚启动时 TransformListener 可能还没收到第一帧 TF，先等几帧再初始化。
    try {
      auto tf = tf_buffer_->lookupTransform(
        odom_frame_, sensor_frame_, tf2::TimePointZero);
      const auto & tr = tf.transform.translation;
      p_ = Eigen::Vector3d(tr.x, tr.y, tr.z);
      const auto & rq = tf.transform.rotation;
      q_ = Eigen::Quaterniond(rq.w, rq.x, rq.y, rq.z);
      q_.normalize();
      RCLCPP_INFO(get_logger(),
        "初始位姿取自 TF %s←%s：(%.3f, %.3f, %.3f)",
        odom_frame_.c_str(), sensor_frame_.c_str(), p_.x(), p_.y(), p_.z());
    } catch (const std::exception &) {
      init_tf_attempts_++;
      if (init_tf_attempts_ < 25) {
        return false;
      }
      RCLCPP_WARN(get_logger(),
        "未查到初始 TF %s←%s，从原点开始（z 相对雷达安装高度）",
        odom_frame_.c_str(), sensor_frame_.c_str());
    }
    // 用起始时刻静止加速度均值估计世界重力，兼容 IMU 正负号约定
    Eigen::Vector3d mean_a = Eigen::Vector3d::Zero();
    int count = 0;
    for (const auto & sample : samples) {
      if (sample.t <= now + 0.05 && sample.t >= now - 1.0) {
        mean_a += sample.accel;
        count++;
      }
    }
    if (count >= 5) {
      mean_a /= static_cast<double>(count);
      if (mean_a.norm() > 5.0 && mean_a.norm() < 15.0) {
        gravity_ = -(q_ * mean_a);
        RCLCPP_INFO(get_logger(), "由 IMU 估计重力向量：(%.2f, %.2f, %.2f)",
          gravity_.x(), gravity_.y(), gravity_.z());
      }
    }
    return true;
  }

  static bool is_valid_transform(const Eigen::Matrix4d & T)
  {
    if (!T.allFinite()) {
      return false;
    }
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    return std::abs(R.determinant() - 1.0) < 1e-2;
  }

  void add_scan_to_map(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & scan,
    const Eigen::Vector3d & p, const Eigen::Quaterniond & q)
  {
    const Eigen::Matrix3d R = q.toRotationMatrix();
    for (const auto & pt : scan->points) {
      const Eigen::Vector3d pw = R * Eigen::Vector3d(pt.x, pt.y, pt.z) + p;
      if (!pw.allFinite() || pw.z() < -2.0 || pw.z() > 6.0) {
        continue;
      }
      const int32_t ix = static_cast<int32_t>(std::floor(pw.x() / map_voxel_));
      const int32_t iy = static_cast<int32_t>(std::floor(pw.y() / map_voxel_));
      const int32_t iz = static_cast<int32_t>(std::floor(pw.z() / map_voxel_));
      const uint64_t key = pack_key(ix, iy, iz);
      auto it = voxel_map_.find(key);
      if (it == voxel_map_.end()) {
        if (static_cast<int>(voxel_map_.size()) >= max_voxels_) {
          continue;
        }
        VoxelAccum acc;
        acc.sum = pw.cast<float>();
        acc.count = 1;
        voxel_map_.emplace(key, acc);
      } else {
        it->second.sum += pw.cast<float>();
        it->second.count += 1;
      }
    }
  }

  void rebuild_target(double now, bool force)
  {
    if (!force && has_target_ && (now - last_target_t_) < target_refresh_) {
      return;
    }
    auto local = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    local->reserve(voxel_map_.size());
    const float r2 = static_cast<float>(local_radius_ * local_radius_);
    const Eigen::Vector3f center = p_.cast<float>();
    for (const auto & kv : voxel_map_) {
      const auto & acc = kv.second;
      if (acc.count <= 0) {
        continue;
      }
      const Eigen::Vector3f pt = acc.sum / static_cast<float>(acc.count);
      if ((pt - center).squaredNorm() <= r2) {
        local->push_back(pcl::PointXYZ(pt.x(), pt.y(), pt.z()));
      }
    }
    if (local->size() < 50) {
      return;
    }
    // 目标子图再降采样，降低 GICP 协方差计算与 KD-tree 匹配开销
    pcl::VoxelGrid<pcl::PointXYZ> target_grid;
    target_grid.setLeafSize(
      static_cast<float>(target_voxel_), static_cast<float>(target_voxel_),
      static_cast<float>(target_voxel_));
    target_grid.setInputCloud(local);
    auto target = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    target_grid.filter(*target);
    if (target->size() < 50) {
      return;
    }
    target_cloud_ = target;
    has_target_ = true;
    gicp_.setInputTarget(target_cloud_);
  }

  // ---------- 发布 ----------
  void publish_odom(double now, bool aligned, double fitness)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = rclcpp::Time(static_cast<int64_t>(now * 1e9));
    odom.header.frame_id = map_frame_;
    odom.child_frame_id = sensor_frame_;
    odom.pose.pose.position.x = p_.x();
    odom.pose.pose.position.y = p_.y();
    odom.pose.pose.position.z = p_.z();
    odom.pose.pose.orientation.x = q_.x();
    odom.pose.pose.orientation.y = q_.y();
    odom.pose.pose.orientation.z = q_.z();
    odom.pose.pose.orientation.w = q_.w();
    for (int i = 0; i < 36; ++i) {
      odom.pose.covariance[i] = 0.0;
    }
    odom.pose.covariance[0] = 0.02 * 0.02;
    odom.pose.covariance[7] = 0.02 * 0.02;
    odom.pose.covariance[14] = 0.03 * 0.03;
    odom.pose.covariance[21] = 0.02 * 0.02;
    odom.pose.covariance[28] = 0.02 * 0.02;
    odom.pose.covariance[35] = 0.03 * 0.03;
    const Eigen::Vector3d v_sensor = q_.inverse() * v_;
    odom.twist.twist.linear.x = v_sensor.x();
    odom.twist.twist.linear.y = v_sensor.y();
    odom.twist.twist.linear.z = v_sensor.z();
    odom_pub_->publish(odom);
    last_aligned_ = aligned;
    last_fitness_ = fitness;
  }

  void publish_all(double now)
  {
    publish_odom(now, true, 0.0);
    publish_map(now);
  }

  void publish_map(double now)
  {
    if (voxel_map_.empty()) {
      return;
    }
    pcl::PointCloud<pcl::PointXYZRGB> colored;
    colored.reserve(voxel_map_.size());
    for (const auto & kv : voxel_map_) {
      const auto & acc = kv.second;
      if (acc.count <= 0) {
        continue;
      }
      const Eigen::Vector3f pt = acc.sum / static_cast<float>(acc.count);
      const float h = std::clamp((pt.z() + 0.1f) / 1.3f, 0.0f, 1.0f);
      pcl::PointXYZRGB p;
      p.x = pt.x();
      p.y = pt.y();
      p.z = pt.z();
      // PCL 的 rgb 把 R 放高字节，而平台 decode_cloud 按低字节=R 解包，
      // 发布前对调 r/b，控制台与保存的 PLY 就能得到预期的高度渐变配色。
      p.b = static_cast<uint8_t>(70.0f + 170.0f * h);
      p.g = static_cast<uint8_t>(95.0f + 115.0f * h);
      p.r = static_cast<uint8_t>(165.0f - 85.0f * h);
      colored.push_back(p);
    }
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(colored, cloud_msg);
    cloud_msg.header.frame_id = map_frame_;
    cloud_msg.header.stamp = rclcpp::Time(static_cast<int64_t>(now * 1e9));
    map_pub_->publish(cloud_msg);
  }

  // ---------- 参数/成员 ----------
  std::string points_topic_, imu_topic_, odom_topic_, map_topic_;
  std::string map_frame_, odom_frame_, sensor_frame_, imu_frame_;
  double scan_voxel_, target_voxel_, map_voxel_;
  double min_range_, max_range_, max_corr_, local_radius_;
  double keyframe_dist_, keyframe_angle_, target_refresh_;
  int max_voxels_;
  double map_publish_interval_;
  double process_interval_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr imu_group_, cloud_group_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;

  std::mutex imu_mutex_;
  std::deque<ImuSample> imu_buffer_;
  bool extrinsic_ready_ = false;
  double last_extrinsic_warn_ = -1.0;
  Eigen::Matrix3d R_sensor_imu_ = Eigen::Matrix3d::Identity();

  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp_;
  pcl::VoxelGrid<pcl::PointXYZ> voxel_grid_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr target_cloud_;
  std::unordered_map<uint64_t, VoxelAccum> voxel_map_;

  bool initialized_ = false;
  int init_tf_attempts_ = 0;
  bool has_target_ = false;
  double last_scan_t_ = -1.0;
  double last_prop_t_ = -1.0;
  double last_target_t_ = -1.0;
  double last_map_pub_t_ = -1.0;
  int frame_count_ = 0;
  bool last_aligned_ = false;
  double last_fitness_ = -1.0;

  Eigen::Vector3d p_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d v_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_ = Eigen::Vector3d(0.0, 0.0, -9.80665);
  Eigen::Vector3d last_keyframe_p_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_keyframe_q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d last_added_p_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_added_q_ = Eigen::Quaterniond::Identity();
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Lidar3dLioNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
