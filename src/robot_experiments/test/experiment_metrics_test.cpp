#include "robot_experiments/core/experiment_metrics.hpp"

#include <gtest/gtest.h>

namespace
{
robot_experiments::TrackingSample Sample(const double stamp, const double lateral,
                                         const double heading)
{
  robot_experiments::TrackingSample sample;
  sample.stamp_sec = stamp;
  sample.lateral_error = lateral;
  sample.heading_error = heading;
  sample.nearest_path_index = 3;
  sample.controller_name = "pure_pursuit";
  return sample;
}
}  // namespace

TEST(ExperimentMetricsTest, NotStartedReportsNoGoalsOrSuccess)
{
  robot_experiments::ExperimentMetrics metrics;
  const auto snapshot = metrics.Snapshot(10.0);
  EXPECT_FALSE(snapshot.started);
  EXPECT_EQ(snapshot.total_goals, 0);
  EXPECT_EQ(snapshot.succeeded_goals, 0);
  EXPECT_EQ(snapshot.success_rate, 0.0);
  EXPECT_EQ(snapshot.state, "not_started");
}

TEST(ExperimentMetricsTest, TrackingWindowAggregatesSamplesAndFreezesAfterFinish)
{
  robot_experiments::ExperimentMetrics metrics(1.0);
  metrics.Start("", 100.0);
  metrics.ObserveTracking(Sample(100.2, -0.2, 0.1));
  metrics.ObserveTracking(Sample(100.3, 0.4, -0.3));
  metrics.ObserveOdom(0.0, 0.0);
  metrics.ObserveOdom(3.0, 4.0);
  EXPECT_TRUE(metrics.HasAutoFinishTimeout(101.4));
  metrics.Finish(robot_experiments::ExperimentOutcome::kUnknown, 101.5, "tracking sample timeout");
  metrics.ObserveTracking(Sample(102.0, 9.0, 9.0));
  metrics.ObserveOdom(100.0, 100.0);

  const auto snapshot = metrics.Snapshot(110.0);
  EXPECT_EQ(snapshot.state, "unknown");
  EXPECT_EQ(snapshot.samples, 2U);
  EXPECT_NEAR(snapshot.mean_abs_lateral_error, 0.3, 1e-9);
  EXPECT_NEAR(snapshot.mean_abs_heading_error, 0.2, 1e-9);
  EXPECT_NEAR(snapshot.travelled_distance_m, 5.0, 1e-9);
  EXPECT_DOUBLE_EQ(snapshot.run_duration_s, 1.5);
  EXPECT_EQ(snapshot.total_goals, 1);
  EXPECT_EQ(snapshot.succeeded_goals, 0);
  EXPECT_EQ(snapshot.success_rate, 0.0);
  EXPECT_EQ(snapshot.final_message, "tracking sample timeout");
}

TEST(ExperimentMetricsTest, MissionOutcomeControlsSuccessRate)
{
  robot_experiments::ExperimentMetrics metrics;
  metrics.Start("mission_1", 10.0);
  metrics.ObserveTracking(Sample(10.1, 0.1, 0.0));
  metrics.Finish(robot_experiments::ExperimentOutcome::kSucceeded, 20.0, "done");
  auto snapshot = metrics.Snapshot(30.0);
  EXPECT_EQ(snapshot.mission_id, "mission_1");
  EXPECT_EQ(snapshot.state, "succeeded");
  EXPECT_EQ(snapshot.total_goals, 1);
  EXPECT_EQ(snapshot.succeeded_goals, 1);
  EXPECT_EQ(snapshot.failed_goals, 0);
  EXPECT_DOUBLE_EQ(snapshot.success_rate, 1.0);

  metrics.Start("mission_2", 30.0);
  metrics.Finish(robot_experiments::ExperimentOutcome::kCanceled, 31.0, "cancelled");
  snapshot = metrics.Snapshot(32.0);
  EXPECT_EQ(snapshot.state, "canceled");
  EXPECT_EQ(snapshot.succeeded_goals, 0);
  EXPECT_EQ(snapshot.failed_goals, 1);
  EXPECT_DOUBLE_EQ(snapshot.success_rate, 0.0);
}

TEST(ExperimentMetricsTest, AutoFinishRequiresSamplesAndCanAdoptMissionId)
{
  robot_experiments::ExperimentMetrics metrics(2.0);
  metrics.Start("", 5.0);
  EXPECT_FALSE(metrics.HasAutoFinishTimeout(10.0));
  metrics.ObserveTracking(Sample(5.0, 0.0, 0.0));
  EXPECT_FALSE(metrics.HasAutoFinishTimeout(6.9));
  EXPECT_TRUE(metrics.HasAutoFinishTimeout(7.0));
  metrics.AdoptMissionIdIfEmpty("adopted_mission");
  EXPECT_EQ(metrics.MissionId(), "adopted_mission");
}
