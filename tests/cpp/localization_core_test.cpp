#include <cassert>
#include <cmath>
#include <string>

#include "go2_map_manager/localization_core.hpp"

using go2_map_manager::LocalizationState;
using go2_map_manager::LocalizationStateMachine;
using go2_map_manager::InitialEvidencePolicy;
using go2_map_manager::RegistrationMetrics;
using go2_map_manager::RegistrationThresholds;
using go2_map_manager::assess_registration;

RegistrationMetrics good_metrics()
{
  RegistrationMetrics metrics;
  metrics.converged = true;
  metrics.input_points = 1000;
  metrics.inlier_ratio = 0.62;
  metrics.fitness_mse = 0.035;
  metrics.hessian_min_eigenvalue = 0.1;
  metrics.hessian_condition = 100.0;
  metrics.correction_translation_m = 0.08;
  metrics.correction_rotation_deg = 1.2;
  metrics.input_age_s = 0.05;
  return metrics;
}

int main()
{
  const RegistrationThresholds thresholds;
  auto metrics = good_metrics();
  auto assessment = assess_registration(metrics, thresholds, true);
  assert(assessment.accepted);
  assert(assessment.confidence > 0.5);
  assert(assessment.reason == "accepted");

  metrics = good_metrics();
  metrics.correction_translation_m = 2.0;
  assessment = assess_registration(metrics, thresholds, true);
  assert(!assessment.accepted);
  assert(assessment.reason == "translation_jump");
  assert(assess_registration(metrics, thresholds, false).accepted);

  metrics = good_metrics();
  metrics.hessian_condition = 1.0e12;
  assessment = assess_registration(metrics, thresholds, true);
  assert(!assessment.accepted);
  assert(assessment.reason == "geometry_ill_conditioned");

  LocalizationStateMachine machine;
  machine.begin_search();
  assert(machine.state() == LocalizationState::kSearching);
  assert(machine.observe(true) == LocalizationState::kSearching);
  assert(machine.observe(true) == LocalizationState::kTracking);
  assert(machine.observe(false) == LocalizationState::kTracking);
  assert(machine.observe(false) == LocalizationState::kDegraded);
  assert(machine.observe(true) == LocalizationState::kDegraded);
  assert(machine.observe(true) == LocalizationState::kDegraded);
  assert(machine.observe(true) == LocalizationState::kTracking);
  assert(machine.observe(false) == LocalizationState::kTracking);
  assert(machine.observe(false) == LocalizationState::kDegraded);
  for (int i = 0; i < 4; ++i) {
    assert(machine.observe(false) == LocalizationState::kDegraded);
  }
  assert(machine.observe(false) == LocalizationState::kLost);
  machine.begin_search();
  assert(machine.state() == LocalizationState::kSearching);
  assert(machine.consecutive_good() == 0);
  assert(machine.consecutive_bad() == 0);
  machine.mark_lost();
  assert(machine.state() == LocalizationState::kLost);

  InitialEvidencePolicy evidence_policy;
  evidence_policy.min_samples = 8;
  evidence_policy.min_points = 500;
  evidence_policy.min_duration_s = 1.5;
  assert(!go2_map_manager::assess_initial_evidence(7, 1000, 2.0, evidence_policy).ready);
  assert(
    go2_map_manager::assess_initial_evidence(8, 1000, 1.0, evidence_policy).reason ==
    "waiting_initial_scan_duration");
  assert(!go2_map_manager::assess_initial_evidence(8, 499, 2.0, evidence_policy).ready);
  assert(go2_map_manager::assess_initial_evidence(8, 500, 2.0, evidence_policy).ready);

  // The physical initialization zone is expressed directly in map.  No
  // current odometry origin is accepted by this contract, so moving the dog
  // after boot cannot translate the global-search grid.
  const auto seed = go2_map_manager::initial_pose_seed(
    12.0, -4.0, 170.0 * 3.14159265358979323846 / 180.0,
    -2.0, 3.0, 30.0 * 3.14159265358979323846 / 180.0);
  assert(std::abs(seed.map_x - 10.0) < 1.0e-12);
  assert(std::abs(seed.map_y - -1.0) < 1.0e-12);
  assert(std::abs(seed.map_yaw_rad - (-160.0 * 3.14159265358979323846 / 180.0)) < 1.0e-12);
  return 0;
}
