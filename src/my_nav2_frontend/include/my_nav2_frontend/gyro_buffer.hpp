#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Geometry>

namespace my_nav2_frontend
{

// 底盘系角速度。配准拒帧时仍需从上次成功帧重新积分，查询不消耗数据。
class GyroBuffer
{
public:
  void add(int64_t stamp_ns, const Eigen::Vector3d & rate)
  {
    if (!rate.allFinite() || (!samples_.empty() && stamp_ns <= samples_.back().stamp)) {
      return;
    }
    samples_.push_back({stamp_ns, rate});
    if (samples_.size() > 512) {samples_.pop_front();}
  }

  std::optional<Eigen::Matrix3d> rotation(int64_t start, int64_t end) const
  {
    // 200 Hz 下容忍少量丢包；雷达回调可能比同一时刻的 IMU 先到。
    constexpr int64_t max_gap_ns = 20'000'000;
    if (start >= end || samples_.size() < 2 || samples_.front().stamp > start ||
      samples_.back().stamp <= start || end - samples_.back().stamp > max_gap_ns)
    {
      return std::nullopt;
    }
    Eigen::Matrix3d result = Eigen::Matrix3d::Identity();
    for (size_t i = 1; i < samples_.size(); ++i) {
      const auto & left = samples_[i - 1];
      const auto & right = samples_[i];
      if (right.stamp <= start) {continue;}
      const auto gap = right.stamp - left.stamp;
      if (gap > max_gap_ns) {return std::nullopt;}
      const auto from = std::max(start, left.stamp);
      const auto to = std::min(end, right.stamp);
      // 取截断区间中点的线性插值，等价于对两端角速度做梯形积分。
      const double weight = ((from - left.stamp) + 0.5 * (to - from)) / gap;
      integrate(result, left.rate + weight * (right.rate - left.rate), to - from);
      if (to == end) {return result;}
    }
    integrate(result, samples_.back().rate, end - samples_.back().stamp);
    return result;
  }

private:
  static void integrate(Eigen::Matrix3d & result, const Eigen::Vector3d & rate, int64_t dt_ns)
  {
    const double speed = rate.norm();
    if (speed > 1e-12) {
      result *= Eigen::AngleAxisd(speed * dt_ns * 1e-9, rate / speed).toRotationMatrix();
    }
  }

  struct Sample
  {
    int64_t stamp;
    Eigen::Vector3d rate;
  };
  std::deque<Sample> samples_;
};

}  // namespace my_nav2_frontend
