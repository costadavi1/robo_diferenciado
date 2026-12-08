#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <vector>

namespace orb_vo
{

struct StereoVoConfig
{
  // ORB
  int n_features = 2000;
  float scale_factor = 1.2f;
  int n_levels = 8;
  int fast_threshold = 20;

  // Left <-> right matching (rectified: same row)
  double max_row_diff_px = 1.5;
  int stereo_max_hamming = 60;
  float stereo_ratio = 0.8f;
  double min_depth = 0.3;     // m
  double max_depth = 40.0;    // m, far points have unreliable depth

  // Frame-to-frame tracking (previous landmarks -> current left image)
  float track_ratio = 0.8f;
  double pnp_reproj_px = 2.0;
  double pnp_confidence = 0.999;
  int pnp_iterations = 200;
  int min_inliers = 25;
  bool refine = true;         // Levenberg-Marquardt refinement on inliers

  // Motion sanity checks (per frame)
  double max_translation = 5.0;   // m
  double max_rotation_deg = 45.0;

  // Re-seed the reference frame after this many consecutive failures
  int max_failed_frames = 3;

  // Keyframe policy: poses are estimated against a reference (keyframe) that is kept until the
  // view has changed enough. This avoids accumulating tiny per-frame errors (rotation drift).
  double kf_min_translation = 0.10;   // m
  double kf_min_rotation_deg = 4.0;
  double kf_min_inlier_ratio = 0.3;   // new keyframe if inliers < ratio * keyframe landmarks
};

struct VoResult
{
  bool initialized = false;
  bool tracked = false;
  int n_keypoints = 0;   // left ORB keypoints
  int n_landmarks = 0;   // keypoints with valid stereo depth
  int n_matches = 0;     // previous landmarks matched in current left image
  int n_inliers = 0;     // PnP RANSAC inliers
  bool new_keyframe = false;
};

/// Stereo visual odometry on a rectified pair: ORB + stereo triangulation + PnP (metric scale).
class ORBVisualOdometry
{
public:
  explicit ORBVisualOdometry(const StereoVoConfig & cfg = StereoVoConfig());

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /// K: rectified left pinhole intrinsics (no distortion), baseline in metres.
  void setCamera(const Eigen::Matrix3d & K, double baseline);
  bool hasCamera() const {return has_camera_;}

  VoResult process(const cv::Mat & left, const cv::Mat & right);

  /// T_w_c: left camera optical frame in world (= first camera frame).
  Eigen::Isometry3d pose() const {return T_w_c_;}

  cv::Mat drawTracks(const cv::Mat & left) const;
  void reset();

private:
  struct Frame
  {
    std::vector<cv::Point3f> pts3d;   // landmarks in this left camera frame (m)
    std::vector<cv::Point2f> px;      // their left-image pixels
    cv::Mat desc;                     // ORB descriptors (N x 32)
  };

  Frame buildLandmarks(
    const std::vector<cv::KeyPoint> & kl, const cv::Mat & dl,
    const std::vector<cv::KeyPoint> & kr, const cv::Mat & dr, int rows) const;

  StereoVoConfig cfg_;
  cv::Ptr<cv::ORB> orb_l_, orb_r_;   // separate instances: detection runs in parallel
  cv::Ptr<cv::BFMatcher> matcher_;

  bool has_camera_ = false;
  Eigen::Matrix3d K_ = Eigen::Matrix3d::Identity();
  cv::Mat K_cv_;                      // same K for OpenCV calls
  double baseline_ = 0.0;

  bool has_prev_ = false;
  Frame prev_;
  int failed_frames_ = 0;

  Eigen::Isometry3d T_w_c_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_w_kf_ = Eigen::Isometry3d::Identity();
  std::vector<cv::Point2f> vis_prev_px_, vis_cur_px_;
};

}  // namespace orb_vo
