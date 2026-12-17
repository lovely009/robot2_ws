#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace motor_hardware_interface {

// Retarget a jerk-limited S-curve profile (boxcar FIR convolution of a trapezoidal profile).
// Preserves exact position/velocity continuity across retargets, strict convexity (zero overshoot),
// finite-time exact settling, and zero heap allocations in the real-time update loop.
class PositionProfile {
public:
  static constexpr double kDefaultSmoothingTime = 0.015;

  PositionProfile(double velocity, double acceleration,
                  double smoothing_time = kDefaultSmoothingTime)
      : vmax_(velocity), amax_(acceleration), smoothing_time_(smoothing_time) {
    if (!std::isfinite(vmax_) || !std::isfinite(amax_) || vmax_ <= 0 || amax_ <= 0 ||
        !std::isfinite(smoothing_time_) || smoothing_time_ < 0.0) {
      throw std::invalid_argument("profile limits must be finite and positive");
    }
    reset(0.0);
  }

  void reset(double position) {
    raw_position_ = target_ = position_ = position;
    raw_velocity_ = velocity_ = acceleration_out_ = 0.0;
    remaining_.fill(0.0);
    acceleration_.fill(0.0);
    head_ = 0;
    count_ = 0;
    window_dt_ = 0.0;
    if (smoothing_time_ > 0.0) {
      push_segment(smoothing_time_, position, 0.0, 0.0);
    }
  }

  bool target(double position) {
    if (!std::isfinite(position)) return false;
    target_ = position;
    const double stopping = raw_position_ + raw_velocity_ * std::abs(raw_velocity_) / (2 * amax_);
    const double direction = target_ >= stopping ? 1.0 : -1.0;
    const double distance = direction * (target_ - raw_position_);
    const double speed = direction * raw_velocity_;
    const double peak = std::min(vmax_, std::sqrt(std::max(0.0,
      amax_ * distance + speed * speed / 2)));
    remaining_ = {std::max(0.0, (peak - speed) / amax_),
      std::max(0.0, (distance - (2 * peak * peak - speed * speed) / (2 * amax_)) / vmax_),
      peak / amax_};
    acceleration_ = {direction * amax_, 0.0, -direction * amax_};
    return true;
  }

  void advance(double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0.0) return;
    double rem_seconds = seconds;
    bool finished_all = true;
    for (std::size_t i = 0; i < remaining_.size(); ++i) {
      const double dt = std::min(rem_seconds, remaining_[i]);
      if (dt > 0.0) {
        const double p0 = raw_position_;
        const double v0 = raw_velocity_;
        const double a = acceleration_[i];
        raw_position_ += v0 * dt + a * dt * dt * 0.5;
        raw_velocity_ += a * dt;
        remaining_[i] -= dt;
        rem_seconds -= dt;
        if (smoothing_time_ > 0.0) {
          push_segment(dt, p0, v0, a);
        }
      }
      if (remaining_[i] > 0.0) {
        finished_all = false;
        break;
      }
    }
    if (finished_all) {
      raw_position_ = target_;
      raw_velocity_ = 0.0;
      if (rem_seconds > 0.0 && smoothing_time_ > 0.0) {
        push_segment(rem_seconds, target_, 0.0, 0.0);
      }
    }
    if (smoothing_time_ <= 0.0) {
      position_ = raw_position_;
      velocity_ = raw_velocity_;
      acceleration_out_ = finished_all ? 0.0 : current_raw_acceleration();
      return;
    }
    update_smoothed_outputs();
  }

  double position() const { return position_; }
  double velocity() const { return velocity_; }
  double raw_position() const { return raw_position_; }
  double raw_velocity() const { return raw_velocity_; }
  double acceleration() const { return acceleration_out_; }
  double smoothing_time() const { return smoothing_time_; }

private:
  struct Segment {
    double dt{0.0};
    double p0{0.0};
    double v0{0.0};
    double a{0.0};
  };

  static constexpr std::size_t kRingCapacity = 256;

  double current_raw_acceleration() const {
    for (std::size_t i = 0; i < remaining_.size(); ++i) {
      if (remaining_[i] > 0.0) return acceleration_[i];
    }
    return 0.0;
  }

  void push_segment(double dt, double p0, double v0, double a) {
    if (dt <= 0.0) return;
    if (dt >= smoothing_time_) {
      const double skip = dt - smoothing_time_;
      const double p_tail = p0 + v0 * skip + 0.5 * a * skip * skip;
      const double v_tail = v0 + a * skip;
      head_ = 0;
      count_ = 1;
      ring_[0] = Segment{smoothing_time_, p_tail, v_tail, a};
      window_dt_ = smoothing_time_;
      return;
    }
    if (count_ > 0) {
      Segment &back = ring_[(head_ + count_ - 1) % kRingCapacity];
      if (std::abs(back.a - a) <= 1e-12) {
        const double p_end = back.p0 + back.v0 * back.dt + 0.5 * back.a * back.dt * back.dt;
        const double v_end = back.v0 + back.a * back.dt;
        if (std::abs(p_end - p0) <= 1e-11 && std::abs(v_end - v0) <= 1e-11) {
          back.dt += dt;
          window_dt_ += dt;
          trim_window();
          return;
        }
      }
    }
    if (count_ == kRingCapacity) {
      window_dt_ -= ring_[head_].dt;
      head_ = (head_ + 1) % kRingCapacity;
      --count_;
    }
    ring_[(head_ + count_) % kRingCapacity] = Segment{dt, p0, v0, a};
    ++count_;
    window_dt_ += dt;
    trim_window();
  }

  void trim_window() {
    while (count_ > 1 && window_dt_ > smoothing_time_ + 1e-15) {
      const double excess = window_dt_ - smoothing_time_;
      Segment &front = ring_[head_];
      if (excess >= front.dt) {
        window_dt_ -= front.dt;
        head_ = (head_ + 1) % kRingCapacity;
        --count_;
      } else {
        front.p0 += front.v0 * excess + 0.5 * front.a * excess * excess;
        front.v0 += front.a * excess;
        front.dt -= excess;
        window_dt_ = smoothing_time_;
        break;
      }
    }
    if (count_ == 1 && window_dt_ > smoothing_time_ + 1e-15) {
      Segment &front = ring_[head_];
      const double excess = window_dt_ - smoothing_time_;
      front.p0 += front.v0 * excess + 0.5 * front.a * excess * excess;
      front.v0 += front.a * excess;
      front.dt = smoothing_time_;
      window_dt_ = smoothing_time_;
    }
  }

  void update_smoothed_outputs() {
    if (count_ == 0) {
      position_ = raw_position_;
      velocity_ = raw_velocity_;
      acceleration_out_ = 0.0;
      return;
    }
    if (count_ == 1) {
      const Segment &s = ring_[head_];
      if (s.v0 == 0.0 && s.a == 0.0) {
        position_ = s.p0;
        velocity_ = 0.0;
        acceleration_out_ = 0.0;
        return;
      }
    }
    double sum_p = 0.0;
    double sum_v = 0.0;
    double sum_a = 0.0;
    double sum_dt = 0.0;
    for (std::size_t k = 0; k < count_; ++k) {
      const Segment &s = ring_[(head_ + k) % kRingCapacity];
      const double d = s.dt;
      const double d2 = d * d;
      sum_p += s.p0 * d + 0.5 * s.v0 * d2 + (1.0 / 6.0) * s.a * d2 * d;
      sum_v += s.v0 * d + 0.5 * s.a * d2;
      sum_a += s.a * d;
      sum_dt += d;
    }
    if (sum_dt <= 0.0) {
      position_ = raw_position_;
      velocity_ = raw_velocity_;
      acceleration_out_ = 0.0;
      return;
    }
    position_ = sum_p / sum_dt;
    velocity_ = sum_v / sum_dt;
    acceleration_out_ = sum_a / sum_dt;
  }

  double vmax_, amax_, smoothing_time_;
  double raw_position_{0.0}, raw_velocity_{0.0}, target_{0.0};
  double position_{0.0}, velocity_{0.0}, acceleration_out_{0.0};
  std::array<double, 3> remaining_{}, acceleration_{};
  std::array<Segment, kRingCapacity> ring_{};
  std::size_t head_{0}, count_{0};
  double window_dt_{0.0};
};

}  // namespace motor_hardware_interface
