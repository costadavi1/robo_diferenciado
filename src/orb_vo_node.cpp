#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <Eigen/Geometry>
#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cmath>
#include <memory>
#include <vector>
#include <string>

#include "robo_diferenciado/orb_visual_odometry.hpp"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

namespace
{
/// URDF-style pose: translation xyz, rotation R = Rz(yaw) * Ry(pitch) * Rx(roll)
Eigen::Isometry3d poseFromXyzRpy(const std::vector<double> & xyz, const std::vector<double> & rpy)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.translation() = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
  return T;
}

Eigen::Matrix3d makeK(double fx, double fy, double cx, double cy)
{
  Eigen::Matrix3d K;
  K << fx, 0, cx, 0, fy, cy, 0, 0, 1;
  return K;
}
}  // namespace

class ORBVoNode : public rclcpp::Node
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ORBVoNode()
  : Node("orb_stereo_vo")
  {
    const auto left_topic = declare_parameter<std::string>("left_image_topic", "/stereo/left/image_raw");
    const auto right_topic = declare_parameter<std::string>("right_image_topic", "/stereo/right/image_raw");
    const auto left_info = declare_parameter<std::string>("left_info_topic", "/stereo/left/camera_info");
    const auto right_info = declare_parameter<std::string>("right_info_topic", "/stereo/right/camera_info");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    planar_output_ = declare_parameter<bool>("planar_output", false);
    {
      const auto xyz = declare_parameter<std::vector<double>>("extrinsics.xyz", {0.0, 0.0, 0.0});
      const auto rpy = declare_parameter<std::vector<double>>("extrinsics.rpy", {0.0, 0.0, 0.0});
      const bool gz_link = declare_parameter<bool>("extrinsics.camera_link_is_gazebo", true);
      if (xyz.size() == 3 && rpy.size() == 3) {
        T_bc_ = poseFromXyzRpy(xyz, rpy);   // base_link <- camera link
        if (gz_link) {
          // camera link (x fwd, y left, z up) -> optical frame (x right, y down, z fwd)
          T_bc_ = T_bc_ * poseFromXyzRpy({0.0, 0.0, 0.0}, {-M_PI / 2, 0.0, -M_PI / 2});
        }
        T_cb_ = T_bc_.inverse();
      } else {
        RCLCPP_ERROR(get_logger(), "extrinsics.xyz / extrinsics.rpy must have 3 values");
      }
    }
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    publish_debug_ = declare_parameter<bool>("publish_debug_image", true);
    max_path_len_ = declare_parameter<int>("max_path_length", 5000);
    baseline_override_ = declare_parameter<double>("baseline_override", 0.0);
    use_params_intrinsics_ = declare_parameter<bool>("use_param_intrinsics", false);

    orb_vo::StereoVoConfig c;
    c.n_features = declare_parameter<int>("orb.n_features", c.n_features);
    c.scale_factor = static_cast<float>(declare_parameter<double>("orb.scale_factor", c.scale_factor));
    c.n_levels = declare_parameter<int>("orb.n_levels", c.n_levels);
    c.fast_threshold = declare_parameter<int>("orb.fast_threshold", c.fast_threshold);
    c.max_row_diff_px = declare_parameter<double>("stereo.max_row_diff_px", c.max_row_diff_px);
    c.stereo_max_hamming = declare_parameter<int>("stereo.max_hamming", c.stereo_max_hamming);
    c.stereo_ratio = static_cast<float>(declare_parameter<double>("stereo.ratio", c.stereo_ratio));
    c.min_depth = declare_parameter<double>("stereo.min_depth", c.min_depth);
    c.max_depth = declare_parameter<double>("stereo.max_depth", c.max_depth);
    c.track_ratio = static_cast<float>(declare_parameter<double>("tracking.ratio", c.track_ratio));
    c.pnp_reproj_px = declare_parameter<double>("tracking.pnp_reproj_px", c.pnp_reproj_px);
    c.pnp_confidence = declare_parameter<double>("tracking.pnp_confidence", c.pnp_confidence);
    c.pnp_iterations = declare_parameter<int>("tracking.pnp_iterations", c.pnp_iterations);
    c.min_inliers = declare_parameter<int>("tracking.min_inliers", c.min_inliers);
    c.refine = declare_parameter<bool>("tracking.refine", c.refine);
    c.max_translation = declare_parameter<double>("tracking.max_translation", c.max_translation);
    c.max_rotation_deg = declare_parameter<double>("tracking.max_rotation_deg", c.max_rotation_deg);
    c.max_failed_frames = declare_parameter<int>("tracking.max_failed_frames", c.max_failed_frames);
    c.kf_min_translation = declare_parameter<double>("tracking.kf_min_translation", c.kf_min_translation);
    c.kf_min_rotation_deg = declare_parameter<double>("tracking.kf_min_rotation_deg", c.kf_min_rotation_deg);
    c.kf_min_inlier_ratio = declare_parameter<double>("tracking.kf_min_inlier_ratio", c.kf_min_inlier_ratio);
    vo_ = std::make_unique<orb_vo::ORBVisualOdometry>(c);

    if (use_params_intrinsics_) {
      const double fx = declare_parameter<double>("camera.fx", 525.0);
      const double fy = declare_parameter<double>("camera.fy", 525.0);
      const double cx = declare_parameter<double>("camera.cx", 320.0);
      const double cy = declare_parameter<double>("camera.cy", 240.0);
      vo_->setCamera(makeK(fx, fy, cx, cy), baseline_override_);
      if (!vo_->hasCamera()) {
        RCLCPP_ERROR(get_logger(), "use_param_intrinsics needs baseline_override > 0");
      }
    }

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("orb_vo/odometry", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("orb_vo/path", 10);
    debug_pub_ = create_publisher<Image>("orb_vo/debug_image", 1);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    path_.header.frame_id = odom_frame_;

    if (!use_params_intrinsics_) {
      left_info_sub_ = create_subscription<CameraInfo>(
        left_info, 10, [this](CameraInfo::ConstSharedPtr m) {left_info_ = m; tryInit();});
      right_info_sub_ = create_subscription<CameraInfo>(
        right_info, 10, [this](CameraInfo::ConstSharedPtr m) {right_info_ = m; tryInit();});
    }

    left_sub_.subscribe(this, left_topic, rmw_qos_profile_sensor_data);
    right_sub_.subscribe(this, right_topic, rmw_qos_profile_sensor_data);
    sync_ = std::make_shared<Sync>(SyncPolicy(10), left_sub_, right_sub_);
    sync_->registerCallback(
      std::bind(&ORBVoNode::stereoCb, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(), "Stereo ORB VO started (%s, %s)", left_topic.c_str(), right_topic.c_str());
  }

private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;
  using Sync = message_filters::Synchronizer<SyncPolicy>;

  void tryInit()
  {
    if (!left_info_ || !right_info_ || vo_->hasCamera()) {
      return;
    }
    // Rectified intrinsics come from P (fall back to K)
    double fx = left_info_->p[0], fy = left_info_->p[5], cx = left_info_->p[2], cy = left_info_->p[6];
    if (fx <= 0.0) {
      fx = left_info_->k[0]; fy = left_info_->k[4]; cx = left_info_->k[2]; cy = left_info_->k[5];
    }
    double baseline = baseline_override_;
    if (baseline <= 0.0 && right_info_->p[0] > 0.0 && right_info_->p[3] != 0.0) {
      baseline = -right_info_->p[3] / right_info_->p[0];   // P[0,3] = -fx * B
    }
    if (baseline <= 0.0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Baseline unknown: right camera_info P[3]=0. Set parameter baseline_override (metres).");
      return;
    }
    vo_->setCamera(makeK(fx, fy, cx, cy), baseline);
    RCLCPP_INFO(get_logger(), "Camera ready: fx=%.1f fy=%.1f cx=%.1f cy=%.1f baseline=%.4f m",
      fx, fy, cx, cy, baseline);
    left_info_sub_.reset();
    right_info_sub_.reset();
  }

  void stereoCb(const Image::ConstSharedPtr & l, const Image::ConstSharedPtr & r)
  {
    if (!vo_->hasCamera()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for camera intrinsics/baseline...");
      return;
    }
    cv_bridge::CvImageConstPtr lp, rp;
    try {
      lp = cv_bridge::toCvShare(l, "mono8");
      rp = cv_bridge::toCvShare(r, "mono8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge: %s", e.what());
      return;
    }

    const auto t0 = now();
    const auto res = vo_->process(lp->image, rp->image);
    const double ms = (now() - t0).seconds() * 1e3;
    if (!res.initialized) {
      return;
    }
    RCLCPP_DEBUG(get_logger(), "kp=%d landmarks=%d matches=%d inliers=%d tracked=%d (%.1f ms)",
      res.n_keypoints, res.n_landmarks, res.n_matches, res.n_inliers, res.tracked, ms);
    if (!res.tracked) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Tracking lost (matches=%d, landmarks=%d)", res.n_matches, res.n_landmarks);
    }

    publishPose(l->header.stamp);

    if (publish_debug_ && debug_pub_->get_subscription_count() > 0) {
      cv::Mat dbg = vo_->drawTracks(lp->image);
      cv::putText(dbg,
        "lm " + std::to_string(res.n_landmarks) + " m " + std::to_string(res.n_matches) +
        " in " + std::to_string(res.n_inliers) + (res.tracked ? " OK" : " LOST"),
        cv::Point(10, 20), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
      debug_pub_->publish(*cv_bridge::CvImage(l->header, "bgr8", dbg).toImageMsg());
    }
  }

  void publishPose(const builtin_interfaces::msg::Time & stamp)
  {
    // base_link pose relative to its initial pose: T_bc * T_c0_c * T_bc^-1
    Eigen::Isometry3d T = T_bc_ * vo_->pose() * T_cb_;
    if (planar_output_) {   // ground robot: keep x, y, yaw only
      const double yaw = std::atan2(T.linear()(1, 0), T.linear()(0, 0));
      Eigen::Isometry3d P = Eigen::Isometry3d::Identity();
      P.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      P.translation() = Eigen::Vector3d(T.translation().x(), T.translation().y(), 0.0);
      T = P;
    }
    const Eigen::Vector3d p = T.translation();
    const Eigen::Quaterniond q = Eigen::Quaterniond(T.linear()).normalized();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = p.x();
    odom.pose.pose.position.y = p.y();
    odom.pose.pose.position.z = p.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();

    // Twist expressed in the base frame, from consecutive poses
    const rclcpp::Time t(stamp);
    if (have_last_) {
      const double dt = (t - last_t_).seconds();
      if (dt > 1e-6) {
        const Eigen::Isometry3d rel = last_T_.inverse() * T;
        const Eigen::AngleAxisd aa(rel.linear());
        const Eigen::Vector3d v = rel.translation() / dt;
        const Eigen::Vector3d w = aa.axis() * aa.angle() / dt;
        odom.twist.twist.linear.x = v.x();
        odom.twist.twist.linear.y = v.y();
        odom.twist.twist.linear.z = v.z();
        odom.twist.twist.angular.x = w.x();
        odom.twist.twist.angular.y = w.y();
        odom.twist.twist.angular.z = w.z();
      }
    }
    last_T_ = T;
    last_t_ = t;
    have_last_ = true;
    odom_pub_->publish(odom);

    geometry_msgs::msg::PoseStamped ps;
    ps.header = odom.header;
    ps.pose = odom.pose.pose;
    path_.header.stamp = stamp;
    path_.poses.push_back(ps);
    if (static_cast<int>(path_.poses.size()) > max_path_len_) {
      path_.poses.erase(path_.poses.begin());
    }
    path_pub_->publish(path_);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = p.x();
      tf.transform.translation.y = p.y();
      tf.transform.translation.z = p.z();
      tf.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  std::unique_ptr<orb_vo::ORBVisualOdometry> vo_;
  std::string odom_frame_, base_frame_;
  bool planar_output_{false};
  Eigen::Isometry3d T_bc_ = Eigen::Isometry3d::Identity();   // base_link <- camera optical
  Eigen::Isometry3d T_cb_ = Eigen::Isometry3d::Identity();
  bool publish_tf_{true}, publish_debug_{true}, use_params_intrinsics_{false};
  int max_path_len_{5000};
  double baseline_override_{0.0};

  CameraInfo::ConstSharedPtr left_info_, right_info_;
  rclcpp::Subscription<CameraInfo>::SharedPtr left_info_sub_, right_info_sub_;
  message_filters::Subscriber<Image> left_sub_, right_sub_;
  std::shared_ptr<Sync> sync_;

  nav_msgs::msg::Path path_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<Image>::SharedPtr debug_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  bool have_last_{false};
  Eigen::Isometry3d last_T_ = Eigen::Isometry3d::Identity();
  rclcpp::Time last_t_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ORBVoNode>());
  rclcpp::shutdown();
  return 0;
}
