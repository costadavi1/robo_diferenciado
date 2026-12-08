#include "robo_diferenciado/orb_visual_odometry.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <future>

namespace orb_vo
{
namespace
{

// ORB descriptors are 32 bytes
inline int hamming32(const uchar * a, const uchar * b)
{
  uint64_t x[4], y[4];
  std::memcpy(x, a, 32);
  std::memcpy(y, b, 32);
  int d = 0;
  for (int i = 0; i < 4; ++i) {
    d += __builtin_popcountll(x[i] ^ y[i]);
  }
  return d;
}

cv::Mat toGray(const cv::Mat & img)
{
  if (img.channels() == 1) {
    return img;
  }
  cv::Mat g;
  cv::cvtColor(img, g, img.channels() == 4 ? cv::COLOR_BGRA2GRAY : cv::COLOR_BGR2GRAY);
  return g;
}

}  // namespace

ORBVisualOdometry::ORBVisualOdometry(const StereoVoConfig & cfg)
: cfg_(cfg)
{
  auto make = [&]() {
      return cv::ORB::create(
        cfg_.n_features, cfg_.scale_factor, cfg_.n_levels, 31, 0, 2,
        cv::ORB::HARRIS_SCORE, 31, cfg_.fast_threshold);
    };
  orb_l_ = make();
  orb_r_ = make();
  matcher_ = cv::BFMatcher::create(cv::NORM_HAMMING, false);
}

void ORBVisualOdometry::setCamera(const Eigen::Matrix3d & K, double baseline)
{
  K_ = K;
  cv::eigen2cv(K, K_cv_);
  baseline_ = baseline;
  has_camera_ = baseline > 0.0;
}

void ORBVisualOdometry::reset()
{
  has_prev_ = false;
  prev_ = Frame();
  failed_frames_ = 0;
  T_w_c_.setIdentity();
  T_w_kf_.setIdentity();
  vis_prev_px_.clear();
  vis_cur_px_.clear();
}

ORBVisualOdometry::Frame ORBVisualOdometry::buildLandmarks(
  const std::vector<cv::KeyPoint> & kl, const cv::Mat & dl,
  const std::vector<cv::KeyPoint> & kr, const cv::Mat & dr, int rows) const
{
  Frame f;
  if (dl.empty() || dr.empty()) {
    return f;
  }

  const double fx = K_(0, 0), fy = K_(1, 1), cx = K_(0, 2), cy = K_(1, 2);
  const double fb = fx * baseline_;
  const double min_disp = fb / cfg_.max_depth;
  const double max_disp = fb / cfg_.min_depth;
  const int tol = static_cast<int>(std::ceil(cfg_.max_row_diff_px));

  // Bucket right keypoints by image row for fast epipolar lookup
  std::vector<std::vector<int>> buckets(rows + 1);
  for (size_t j = 0; j < kr.size(); ++j) {
    const int r = std::clamp(static_cast<int>(std::lround(kr[j].pt.y)), 0, rows);
    buckets[r].push_back(static_cast<int>(j));
  }

  std::vector<int> idx;
  for (size_t i = 0; i < kl.size(); ++i) {
    const cv::Point2f pl = kl[i].pt;
    const int r0 = std::max(0, static_cast<int>(std::floor(pl.y)) - tol);
    const int r1 = std::min(rows, static_cast<int>(std::ceil(pl.y)) + tol);

    int best = INT_MAX, second = INT_MAX, bj = -1;
    for (int r = r0; r <= r1; ++r) {
      for (int j : buckets[r]) {
        const cv::Point2f pr = kr[j].pt;
        if (std::abs(pr.y - pl.y) > cfg_.max_row_diff_px) {continue;}
        const double disp = pl.x - pr.x;
        if (disp < min_disp || disp > max_disp) {continue;}
        if (std::abs(kl[i].octave - kr[j].octave) > 1) {continue;}
        const int d = hamming32(dl.ptr<uchar>(static_cast<int>(i)), dr.ptr<uchar>(j));
        if (d < best) {
          second = best;
          best = d;
          bj = j;
        } else if (d < second) {
          second = d;
        }
      }
    }
    if (bj < 0 || best > cfg_.stereo_max_hamming) {continue;}
    if (second != INT_MAX && best >= cfg_.stereo_ratio * second) {continue;}

    const double disp = pl.x - kr[bj].pt.x;
    const double Z = fb / disp;
    f.pts3d.emplace_back(
      static_cast<float>((pl.x - cx) * Z / fx),
      static_cast<float>((pl.y - cy) * Z / fy),
      static_cast<float>(Z));
    f.px.push_back(pl);
    idx.push_back(static_cast<int>(i));
  }

  f.desc.create(static_cast<int>(idx.size()), dl.cols, CV_8U);
  for (size_t k = 0; k < idx.size(); ++k) {
    dl.row(idx[k]).copyTo(f.desc.row(static_cast<int>(k)));
  }
  return f;
}

VoResult ORBVisualOdometry::process(const cv::Mat & left, const cv::Mat & right)
{
  VoResult res;
  if (!has_camera_ || left.empty() || right.empty() || left.size() != right.size()) {
    return res;
  }

  const cv::Mat gl = toGray(left), gr = toGray(right);

  // 1. ORB on both images (right in parallel)
  std::vector<cv::KeyPoint> kl, kr;
  cv::Mat dl, dr;
  auto fut = std::async(std::launch::async, [&]() {
      orb_r_->detectAndCompute(gr, cv::noArray(), kr, dr);
    });
  orb_l_->detectAndCompute(gl, cv::noArray(), kl, dl);
  fut.get();
  res.n_keypoints = static_cast<int>(kl.size());

  if (dl.empty() || kl.size() < 8) {
    res.initialized = has_prev_;
    return res;
  }

  // 2. Stereo matching + triangulation -> metric 3D landmarks of the current frame
  Frame cur = buildLandmarks(kl, dl, kr, dr, gl.rows);
  res.n_landmarks = static_cast<int>(cur.pts3d.size());
  const bool cur_usable = res.n_landmarks >= cfg_.min_inliers;

  if (!has_prev_) {
    if (cur_usable) {
      prev_ = std::move(cur);
      T_w_kf_ = T_w_c_;
      has_prev_ = true;
      res.initialized = true;
    }
    return res;
  }
  res.initialized = true;

  // 3. Match previous landmarks (descriptors) to current left keypoints
  std::vector<cv::Point3f> obj;
  std::vector<cv::Point2f> img;
  std::vector<int> prev_idx;
  if (prev_.desc.rows >= 2 && dl.rows >= 2) {
    std::vector<std::vector<cv::DMatch>> knn;
    matcher_->knnMatch(prev_.desc, dl, knn, 2);
    for (const auto & m : knn) {
      if (m.size() == 2 && m[0].distance < cfg_.track_ratio * m[1].distance) {
        obj.push_back(prev_.pts3d[m[0].queryIdx]);
        img.push_back(kl[m[0].trainIdx].pt);
        prev_idx.push_back(m[0].queryIdx);
      }
    }
  }
  res.n_matches = static_cast<int>(obj.size());

  // 4. PnP + RANSAC (3D previous landmarks -> 2D current pixels), metric pose
  bool ok = false;
  bool need_kf = false;
  if (res.n_matches >= cfg_.min_inliers) {
    const cv::Mat & Km = K_cv_;
    cv::Mat rvec, tvec;
    std::vector<int> inl;
    const bool solved = cv::solvePnPRansac(
      obj, img, Km, cv::noArray(), rvec, tvec, false, cfg_.pnp_iterations,
      static_cast<float>(cfg_.pnp_reproj_px), cfg_.pnp_confidence, inl, cv::SOLVEPNP_ITERATIVE);

    if (solved && static_cast<int>(inl.size()) >= cfg_.min_inliers) {
      std::vector<cv::Point3f> obj_in;
      std::vector<cv::Point2f> img_in;
      obj_in.reserve(inl.size());
      img_in.reserve(inl.size());
      for (int k : inl) {
        obj_in.push_back(obj[k]);
        img_in.push_back(img[k]);
      }
      if (cfg_.refine) {
        cv::solvePnPRefineLM(obj_in, img_in, Km, cv::noArray(), rvec, tvec);
      }

      // x_cur = R * x_kf + t   (rvec is an axis-angle vector; kf = reference landmark frame)
      const Eigen::Vector3d rv(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
      Eigen::Isometry3d T_cur_kf = Eigen::Isometry3d::Identity();
      if (rv.norm() > 1e-12) {
        T_cur_kf.linear() = Eigen::AngleAxisd(rv.norm(), rv.normalized()).toRotationMatrix();
      }
      T_cur_kf.translation() =
        Eigen::Vector3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));


      Eigen::Isometry3d T_new = T_w_kf_ * T_cur_kf.inverse();
      T_new.linear() = Eigen::Quaterniond(T_new.linear()).normalized().toRotationMatrix();

      // Per-frame sanity check against the last accepted pose (looser after failures)
      const Eigen::Isometry3d delta = T_w_c_.inverse() * T_new;
      const double scale = 1.0 + failed_frames_;
      const double d_trans = delta.translation().norm();
      const double d_rot_deg = std::abs(Eigen::AngleAxisd(delta.linear()).angle()) * 180.0 / CV_PI;
      if (d_trans <= cfg_.max_translation * scale && d_rot_deg <= cfg_.max_rotation_deg * scale) {
        T_w_c_ = T_new;
        res.n_inliers = static_cast<int>(inl.size());

        vis_prev_px_.clear();
        vis_cur_px_.clear();
        for (int k : inl) {
          vis_prev_px_.push_back(prev_.px[prev_idx[k]]);
          vis_cur_px_.push_back(img[k]);
        }

        // New keyframe when the view changed enough or tracking quality dropped
        const int inl_floor = std::max(
          2 * cfg_.min_inliers,
          static_cast<int>(cfg_.kf_min_inlier_ratio * static_cast<double>(prev_.pts3d.size())));
        need_kf = T_cur_kf.translation().norm() > cfg_.kf_min_translation ||
          rv.norm() * 180.0 / CV_PI > cfg_.kf_min_rotation_deg ||
          res.n_inliers < inl_floor;
        ok = true;
      }
    }
  }

  // 5. Update reference
  if (ok) {
    failed_frames_ = 0;
    if (need_kf && cur_usable) {
      prev_ = std::move(cur);
      T_w_kf_ = T_w_c_;
      res.new_keyframe = true;
    }
  } else {
    ++failed_frames_;
    if (failed_frames_ > cfg_.max_failed_frames && cur_usable) {
      prev_ = std::move(cur);   // re-seed: pose is held, assume the camera did not move
      T_w_kf_ = T_w_c_;
      res.new_keyframe = true;
      failed_frames_ = 0;
    }
  }
  res.tracked = ok;
  return res;
}

cv::Mat ORBVisualOdometry::drawTracks(const cv::Mat & left) const
{
  cv::Mat out;
  if (left.channels() == 1) {
    cv::cvtColor(left, out, cv::COLOR_GRAY2BGR);
  } else {
    out = left.clone();
  }
  for (size_t i = 0; i < vis_cur_px_.size(); ++i) {
    cv::line(out, vis_prev_px_[i], vis_cur_px_[i], cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
    cv::circle(out, vis_cur_px_[i], 2, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
  }
  return out;
}

}  // namespace orb_vo
