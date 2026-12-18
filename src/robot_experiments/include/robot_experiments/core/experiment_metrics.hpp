/**
 * @file experiment_metrics.hpp
 * @brief 实验窗口与指标聚合（纯算法层，不依赖 ROS）。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>

namespace robot_experiments
{

enum class ExperimentOutcome
{
  kActive,
  kSucceeded,
  kFailed,
  kCanceled,
  kUnknown,
};

inline std::string ExperimentOutcomeName(const ExperimentOutcome outcome)
{
  switch (outcome)
  {
  case ExperimentOutcome::kSucceeded:
    return "succeeded";
  case ExperimentOutcome::kFailed:
    return "failed";
  case ExperimentOutcome::kCanceled:
    return "canceled";
  case ExperimentOutcome::kUnknown:
    return "unknown";
  default:
    return "in_progress";
  }
}

struct TrackingSample
{
  double stamp_sec = 0.0;
  double lateral_error = 0.0;
  double heading_error = 0.0;
  double target_speed = 0.0;
  double actual_speed = 0.0;
  int nearest_path_index = -1;
  std::string controller_name;
};

struct ExperimentMetricsSnapshot
{
  std::string mission_id;
  std::string state = "not_started";
  std::string final_message;
  bool started = false;
  bool finished = false;
  double started_at_sec = 0.0;
  double finished_at_sec = 0.0;
  double run_duration_s = 0.0;
  std::size_t samples = 0U;
  double mean_abs_lateral_error = 0.0;
  double mean_abs_heading_error = 0.0;
  double sum_abs_lateral_error = 0.0;
  double sum_abs_heading_error = 0.0;
  double travelled_distance_m = 0.0;
  int last_nearest_path_index = -1;
  std::string last_controller_name = "unknown";
  int total_goals = 0;
  int succeeded_goals = 0;
  int failed_goals = 0;
  double success_rate = 0.0;
};

class ExperimentMetrics
{
public:
  explicit ExperimentMetrics(const double sample_timeout_s = 2.0)
  {
    SetSampleTimeout(sample_timeout_s);
  }

  void SetSampleTimeout(const double sample_timeout_s)
  {
    if (std::isfinite(sample_timeout_s) && sample_timeout_s > 0.0)
    {
      sample_timeout_s_ = sample_timeout_s;
    }
  }

  void Start(const std::string &mission_id, const double stamp_sec)
  {
    mission_id_ = mission_id;
    started_ = true;
    active_ = true;
    finished_ = false;
    outcome_ = ExperimentOutcome::kActive;
    started_at_sec_ = stamp_sec;
    finished_at_sec_ = 0.0;
    last_sample_stamp_sec_ = stamp_sec;
    final_message_.clear();
    samples_ = 0U;
    sum_abs_lateral_error_ = 0.0;
    sum_abs_heading_error_ = 0.0;
    travelled_distance_m_ = 0.0;
    has_odom_reference_ = false;
    last_odom_x_ = 0.0;
    last_odom_y_ = 0.0;
    last_nearest_path_index_ = -1;
    last_controller_name_ = "unknown";
  }

  void AdoptMissionIdIfEmpty(const std::string &mission_id)
  {
    if (active_ && mission_id_.empty() && !mission_id.empty())
    {
      mission_id_ = mission_id;
    }
  }

  void Finish(const ExperimentOutcome outcome, const double stamp_sec,
              const std::string &message = "")
  {
    if (!active_)
    {
      return;
    }
    active_ = false;
    finished_ = true;
    outcome_ = outcome == ExperimentOutcome::kActive ? ExperimentOutcome::kUnknown : outcome;
    finished_at_sec_ = stamp_sec;
    final_message_ = message;
  }

  void ObserveTracking(const TrackingSample &sample)
  {
    if (!active_)
    {
      return;
    }
    ++samples_;
    last_sample_stamp_sec_ = sample.stamp_sec;
    sum_abs_lateral_error_ += std::abs(sample.lateral_error);
    sum_abs_heading_error_ += std::abs(sample.heading_error);
    last_nearest_path_index_ = sample.nearest_path_index;
    if (!sample.controller_name.empty())
    {
      last_controller_name_ = sample.controller_name;
    }
  }

  void ObserveOdom(const double x, const double y)
  {
    if (!active_)
    {
      return;
    }
    if (has_odom_reference_)
    {
      travelled_distance_m_ += std::hypot(x - last_odom_x_, y - last_odom_y_);
    }
    last_odom_x_ = x;
    last_odom_y_ = y;
    has_odom_reference_ = true;
  }

  bool HasAutoFinishTimeout(const double current_stamp_sec) const
  {
    return active_ && samples_ > 0U &&
           (current_stamp_sec - last_sample_stamp_sec_) >= sample_timeout_s_;
  }

  bool Active() const
  {
    return active_;
  }

  bool Started() const
  {
    return started_;
  }

  bool Finished() const
  {
    return finished_;
  }

  const std::string &MissionId() const
  {
    return mission_id_;
  }

  ExperimentMetricsSnapshot Snapshot(const double current_stamp_sec) const
  {
    ExperimentMetricsSnapshot snapshot;
    snapshot.started = started_;
    snapshot.finished = finished_;
    snapshot.mission_id = mission_id_;
    snapshot.final_message = final_message_;
    snapshot.state = started_ ? ExperimentOutcomeName(outcome_) : "not_started";
    snapshot.started_at_sec = started_at_sec_;
    snapshot.finished_at_sec = finished_ ? finished_at_sec_ : 0.0;
    snapshot.run_duration_s =
        started_ ? std::max(0.0, (finished_ ? finished_at_sec_ : current_stamp_sec) -
                                     started_at_sec_)
                 : 0.0;
    snapshot.samples = samples_;
    snapshot.sum_abs_lateral_error = sum_abs_lateral_error_;
    snapshot.sum_abs_heading_error = sum_abs_heading_error_;
    snapshot.mean_abs_lateral_error =
        samples_ == 0U ? 0.0 : sum_abs_lateral_error_ / static_cast<double>(samples_);
    snapshot.mean_abs_heading_error =
        samples_ == 0U ? 0.0 : sum_abs_heading_error_ / static_cast<double>(samples_);
    snapshot.travelled_distance_m = travelled_distance_m_;
    snapshot.last_nearest_path_index = last_nearest_path_index_;
    snapshot.last_controller_name = last_controller_name_;
    snapshot.total_goals = started_ ? 1 : 0;
    snapshot.succeeded_goals = outcome_ == ExperimentOutcome::kSucceeded ? 1 : 0;
    snapshot.failed_goals =
        (outcome_ == ExperimentOutcome::kFailed || outcome_ == ExperimentOutcome::kCanceled) ? 1
                                                                                            : 0;
    snapshot.success_rate = snapshot.succeeded_goals == 0 ? 0.0 : 1.0;
    return snapshot;
  }

private:
  double sample_timeout_s_ = 2.0;
  std::string mission_id_;
  bool started_ = false;
  bool active_ = false;
  bool finished_ = false;
  ExperimentOutcome outcome_ = ExperimentOutcome::kUnknown;
  double started_at_sec_ = 0.0;
  double finished_at_sec_ = 0.0;
  double last_sample_stamp_sec_ = 0.0;
  std::string final_message_;
  std::size_t samples_ = 0U;
  double sum_abs_lateral_error_ = 0.0;
  double sum_abs_heading_error_ = 0.0;
  double travelled_distance_m_ = 0.0;
  bool has_odom_reference_ = false;
  double last_odom_x_ = 0.0;
  double last_odom_y_ = 0.0;
  int last_nearest_path_index_ = -1;
  std::string last_controller_name_ = "unknown";
};

}  // namespace robot_experiments
