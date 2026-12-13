// Copyright 2026 Ekumen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Non-ROS dependencies
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

// Project headers
#include "svdsim_server/models/mnc_tire_model.hpp"
#include "svdsim_server/models/single_track_drift_model.hpp"
#include "svdsim_server/models/single_track_kinematic_model.hpp"

namespace svdsim_server {
namespace {

// Representative platform parameters, close to the node defaults.
constexpr double kWheelbase = 0.3;
constexpr double kRearTrackWidth = 0.2;
constexpr double kTotalMass = 3.906;
constexpr double kYawInertia = 0.04712;
constexpr double kCenterOfMassForwardDistance = 0.15;
constexpr double kCenterOfMassHeight = 0.04684;
constexpr double kRollCenterHeight = 0.0325;
constexpr double kEffectiveWheelRadius = 0.05;
constexpr double kWheelInertia = 0.00056;
constexpr double kSteeringAngle = 0.3;
constexpr double kDt = 0.01;

/**
 * @brief Test helper class to access protected members of SingleTrackDriftModel
 */
class SingleTrackDriftModelTestHelper : public SingleTrackDriftModel {
 public:
  using SingleTrackDriftModel::SingleTrackDriftModel;
  using State = SingleTrackDriftModel::State;

  using SingleTrackDriftModel::dynamic_function;
  using SingleTrackDriftModel::dynamic_function_ks;
  using SingleTrackDriftModel::dynamic_function_std;

  [[nodiscard]] double vmin() const { return vmin_; }
  [[nodiscard]] double vmax() const { return vmax_; }

  static constexpr int kSteering = STATE_STEERING;
  static constexpr int kVelocity = STATE_VELOCITY;
  static constexpr int kYawRate = STATE_YAW_RATE;
  static constexpr int kSlipAngle = STATE_SLIP_ANGLE;
  static constexpr int kFrontWheelW = STATE_FRONT_WHEEL_W;
  static constexpr int kRearWheelW = STATE_REAR_WHEEL_W;
  static constexpr int kSize = STATE_SIZE;
};

[[nodiscard]] std::unique_ptr<TireModelInterface> make_tire_model() {
  TireModelParams params;
  params.longitudinal = PacejkaParams{1.0, 8.0, 2.1, 0.97};
  params.lateral = PacejkaParams{1.0, 0.1, 1.7, -1.6};
  params.effective_wheel_radius = kEffectiveWheelRadius;
  params.combined_slip = true;
  return std::make_unique<MNCTireModel>(params);
}

class SingleTrackDriftModelTest : public ::testing::Test {
 protected:
  void SetUp() override {
    SingleTrackDriftParams params{};
    params.wheelbase = kWheelbase;
    params.rear_track_width = kRearTrackWidth;
    params.total_mass = kTotalMass;
    params.yaw_inertia = kYawInertia;
    params.center_of_mass_forward_distance = kCenterOfMassForwardDistance;
    params.center_of_mass_height = kCenterOfMassHeight;
    params.roll_center_height = kRollCenterHeight;
    params.effective_wheel_radius = kEffectiveWheelRadius;
    params.wheel_inertia = kWheelInertia;
    model_ = std::make_unique<SingleTrackDriftModelTestHelper>(params, make_tire_model());
  }

  /**
   * @brief Build the kinematic steady-state cornering state for a given speed
   *
   * The wheel speeds and yaw rate satisfy the Ackermann relation, so the
   * kinematic and dynamic formulations differ at this state and the blend is
   * observable.
   */
  [[nodiscard]] SingleTrackDriftModelTestHelper::State cornering_state(double velocity) const {
    using Helper = SingleTrackDriftModelTestHelper;
    const double lr = kCenterOfMassForwardDistance;
    const double lf = kWheelbase - lr;
    const double beta = std::atan(std::tan(kSteeringAngle) * lr / kWheelbase);
    const double yaw_rate = velocity * std::cos(beta) * std::tan(kSteeringAngle) / kWheelbase;
    const double front_ground_speed = velocity * std::cos(beta) * std::cos(kSteeringAngle) +
                                      (velocity * std::sin(beta) + lf * yaw_rate) * std::sin(kSteeringAngle);
    const double rear_ground_speed = velocity * std::cos(beta);

    Helper::State state = Helper::State::Zero();
    state(Helper::kVelocity) = velocity;
    state(Helper::kSteering) = kSteeringAngle;
    state(Helper::kYawRate) = yaw_rate;
    state(Helper::kSlipAngle) = beta;
    state(Helper::kFrontWheelW) = front_ground_speed / kEffectiveWheelRadius;
    state(Helper::kRearWheelW) = rear_ground_speed / kEffectiveWheelRadius;
    return state;
  }

  static void expect_states_near(
      const SingleTrackDriftModelTestHelper::State& actual,
      const SingleTrackDriftModelTestHelper::State& expected,
      double tolerance) {
    for (int i = 0; i < SingleTrackDriftModelTestHelper::kSize; ++i) {
      EXPECT_NEAR(actual(i), expected(i), tolerance) << "state index " << i;
    }
  }

  std::unique_ptr<SingleTrackDriftModelTestHelper> model_;
};

// The transition region must return the raised-cosine blend of both formulations.
TEST_F(SingleTrackDriftModelTest, BlendsBothFormulationsInTransitionRegion) {
  const double velocity = 0.5 * (model_->vmin() + model_->vmax());
  const auto state = cornering_state(velocity);
  const ControlInput input = ControlInput::Zero();

  const auto blended = model_->dynamic_function(state, input, kDt);
  const auto kinematic = model_->dynamic_function_ks(state, input, kDt);
  const auto dynamic = model_->dynamic_function_std(state, input, kDt);

  const double delta = (velocity - model_->vmin()) / (model_->vmax() - model_->vmin());
  const double w_dynamic = 0.5 * (1.0 - std::cos(M_PI * delta));
  const double w_kinematic = 1.0 - w_dynamic;

  for (int i = 0; i < SingleTrackDriftModelTestHelper::kSize; ++i) {
    const double expected = w_kinematic * kinematic(i) + w_dynamic * dynamic(i);
    EXPECT_NEAR(blended(i), expected, 1e-12) << "state index " << i;
  }
}

// Crossing vmin must not create a jump in the state derivative.
TEST_F(SingleTrackDriftModelTest, IsContinuousAtKinematicBoundary) {
  constexpr double kEpsilon = 1e-6;
  const ControlInput input = ControlInput::Zero();

  const auto below = model_->dynamic_function(cornering_state(model_->vmin()), input, kDt);
  const auto above = model_->dynamic_function(cornering_state(model_->vmin() + kEpsilon), input, kDt);

  expect_states_near(above, below, 1e-4);
}

// Crossing vmax must not create a jump in the state derivative.
TEST_F(SingleTrackDriftModelTest, IsContinuousAtDynamicBoundary) {
  constexpr double kEpsilon = 1e-6;
  const ControlInput input = ControlInput::Zero();

  const auto below = model_->dynamic_function(cornering_state(model_->vmax() - kEpsilon), input, kDt);
  const auto above = model_->dynamic_function(cornering_state(model_->vmax()), input, kDt);

  expect_states_near(below, above, 1e-4);
}

// Outside the transition region the model must use the corresponding formulation exactly.
TEST_F(SingleTrackDriftModelTest, UsesKinematicFormulationAtLowSpeed) {
  const ControlInput input = ControlInput::Zero();
  const auto state = cornering_state(model_->vmin());

  expect_states_near(
      model_->dynamic_function(state, input, kDt), model_->dynamic_function_ks(state, input, kDt), 1e-12);
}

TEST_F(SingleTrackDriftModelTest, UsesDynamicFormulationAtHighSpeed) {
  const ControlInput input = ControlInput::Zero();
  const auto state = cornering_state(model_->vmax());

  expect_states_near(
      model_->dynamic_function(state, input, kDt), model_->dynamic_function_std(state, input, kDt), 1e-12);
}

// A drive command that points backwards must spin the wheels backwards instead of being clamped
// at zero wheel speed.
TEST_F(SingleTrackDriftModelTest, AppliesDriveTorqueInTheDirectionOfMotion) {
  using Helper = SingleTrackDriftModelTestHelper;
  constexpr double kReverseWheelSpeed = -1.0 / kEffectiveWheelRadius;

  Helper::State state = Helper::State::Zero();
  state(Helper::kVelocity) = -1.0;
  state(Helper::kFrontWheelW) = kReverseWheelSpeed;
  state(Helper::kRearWheelW) = kReverseWheelSpeed;

  ControlInput input = ControlInput::Zero();
  input(1) = -2.0;  // accelerate backwards

  const auto derivative = model_->dynamic_function_std(state, input, kDt);

  EXPECT_LT(derivative(Helper::kFrontWheelW), 0.0);
  EXPECT_LT(derivative(Helper::kRearWheelW), 0.0);
}

// A braking command must oppose the wheel rotation and lock the wheel at most; it must never spin
// the wheel against the direction of travel.
TEST_F(SingleTrackDriftModelTest, BrakesWithoutSpinningWheelsBackwards) {
  using Helper = SingleTrackDriftModelTestHelper;

  Helper::State state = Helper::State::Zero();
  state(Helper::kVelocity) = 1.0;
  // Wheels rolling 5 % slower than the ground, so the tires produce a braking force
  state(Helper::kFrontWheelW) = 0.95 / kEffectiveWheelRadius;
  state(Helper::kRearWheelW) = 0.95 / kEffectiveWheelRadius;

  ControlInput input = ControlInput::Zero();
  input(1) = -9.0;  // brake

  const auto derivative = model_->dynamic_function_std(state, input, kDt);

  EXPECT_LT(derivative(Helper::kVelocity), 0.0);
  EXPECT_LE(derivative(Helper::kRearWheelW), 0.0);
  EXPECT_GE(derivative(Helper::kRearWheelW), -state(Helper::kRearWheelW) / kDt);
  EXPECT_GE(derivative(Helper::kFrontWheelW), -state(Helper::kFrontWheelW) / kDt);
}

// In reverse the tire model must see the actual contact patch velocities. Clamping them at zero
// made every lateral slip look like a 90 degree slip angle and saturated the lateral force.
TEST_F(SingleTrackDriftModelTest, DoesNotSaturateLateralForceInReverse) {
  using Helper = SingleTrackDriftModelTestHelper;
  constexpr double kReverseWheelSpeed = -1.0 / kEffectiveWheelRadius;
  const ControlInput input = ControlInput::Zero();

  const auto slip_rate = [&](double slip_angle) {
    Helper::State state = Helper::State::Zero();
    state(Helper::kVelocity) = -1.0;
    state(Helper::kSlipAngle) = slip_angle;
    state(Helper::kFrontWheelW) = kReverseWheelSpeed;
    state(Helper::kRearWheelW) = kReverseWheelSpeed;
    return model_->dynamic_function_std(state, input, kDt)(Helper::kSlipAngle);
  };

  // In the linear tire regime the slip-angle rate is proportional to the slip angle.
  const auto small_slip_rate = slip_rate(0.01);
  const auto large_slip_rate = slip_rate(0.02);
  ASSERT_LT(small_slip_rate, 0.0);
  EXPECT_NEAR(large_slip_rate / small_slip_rate, 2.0, 0.2);
}

// Reverse motion must not stop at the kinematic/dynamic transition speed, and the virtual encoder
// must report it.
TEST_F(SingleTrackDriftModelTest, IntegratesReverseMotion) {
  constexpr double kRateDt = 0.001;  // 1 kHz
  constexpr int kSteps = 1000;       // 1 s

  model_->reset(Sophus::SE2d());
  ControlInput input = ControlInput::Zero();
  input(1) = -2.0;
  for (int i = 0; i < kSteps; ++i) {
    model_->integrate(input, kRateDt);
  }

  EXPECT_LT(model_->velocity().x(), -1.5);
  EXPECT_LT(model_->virtual_encoder_velocity(), -1.5);
  EXPECT_NEAR(model_->velocity().y(), 0.0, 1e-6);
}

// Forward motion must keep working after the reverse handling changes.
TEST_F(SingleTrackDriftModelTest, IntegratesForwardMotion) {
  constexpr double kRateDt = 0.001;  // 1 kHz
  constexpr int kSteps = 1000;       // 1 s

  model_->reset(Sophus::SE2d());
  ControlInput input = ControlInput::Zero();
  input(1) = 2.0;
  for (int i = 0; i < kSteps; ++i) {
    model_->integrate(input, kRateDt);
  }

  EXPECT_GT(model_->velocity().x(), 1.5);
  EXPECT_GT(model_->virtual_encoder_velocity(), 1.5);
}

// In the low-slip regime the drift model must follow the kinematic model through the same
// maneuvers, in both directions of travel. This is the sanity check that reverse motion is
// symmetric: the drift model used to be limited to the kinematic/dynamic transition speed.
TEST_F(SingleTrackDriftModelTest, MatchesKinematicModelAtLowSlip) {
  struct Maneuver {
    const char* name;
    double acceleration;   // [m/s^2]
    double steering_rate;  // [rad/s], applied during the ramp and then released
  };

  constexpr double kRateDt = 0.001;          // 1 kHz, the default physics rate
  constexpr double kDuration = 1.0;          // [s]
  constexpr double kSteeringRampTime = 0.4;  // [s] to reach 0.2 rad
  constexpr double kSteeringRate = 0.5;      // [rad/s]
  constexpr double kAcceleration = 2.0;      // [m/s^2], well below the tire limit
  constexpr double kRelativeTolerance = 0.15;

  const Maneuver maneuvers[] = {
      {"straight forward", kAcceleration, 0.0},
      {"straight reverse", -kAcceleration, 0.0},
      {"left turn", kAcceleration, kSteeringRate},
      {"right turn", kAcceleration, -kSteeringRate},
      {"reverse left turn", -kAcceleration, kSteeringRate},
      {"reverse right turn", -kAcceleration, -kSteeringRate},
  };

  SingleTrackKinematicParams kinematic_params{};
  kinematic_params.wheelbase = kWheelbase;
  kinematic_params.rear_track_width = kRearTrackWidth;
  kinematic_params.effective_wheel_radius = kEffectiveWheelRadius;
  kinematic_params.mass = kTotalMass;
  SingleTrackKinematicModel kinematic(kinematic_params);

  for (const auto& maneuver : maneuvers) {
    SCOPED_TRACE(maneuver.name);

    kinematic.reset(Sophus::SE2d());
    model_->reset(Sophus::SE2d());

    const int steps = static_cast<int>(kDuration / kRateDt);
    const int ramp_steps = static_cast<int>(kSteeringRampTime / kRateDt);
    for (int i = 0; i < steps; ++i) {
      ControlInput input = ControlInput::Zero();
      input(0) = (i < ramp_steps) ? maneuver.steering_rate : 0.0;
      input(1) = maneuver.acceleration;
      model_->integrate(input, kRateDt);
      kinematic.integrate(input, kRateDt);
    }

    // Both models are driven with the same steering input, so the angles must match exactly
    EXPECT_NEAR(model_->steering(), kinematic.steering(), 1e-12);

    const auto drift_pose = model_->pose();
    const auto kinematic_pose = kinematic.pose();
    const auto drift_position = drift_pose.translation();
    const auto kinematic_position = kinematic_pose.translation();
    const double drift_yaw = drift_pose.so2().log();
    const double kinematic_yaw = kinematic_pose.so2().log();

    // The same acceleration command produces a slightly lower vehicle acceleration in the
    // drift model because part of the axle torque spins up the wheel inertias, so the end
    // poses are compared relative to the kinematic reference.
    EXPECT_NEAR((drift_position - kinematic_position).norm(), 0.0, kRelativeTolerance * kinematic_position.norm())
        << "end position drift=(" << drift_position.x() << ", " << drift_position.y() << ") kinematic=("
        << kinematic_position.x() << ", " << kinematic_position.y() << ")";
    EXPECT_NEAR(drift_yaw, kinematic_yaw, kRelativeTolerance * std::abs(kinematic_yaw) + 1e-12)
        << "end yaw drift=" << drift_yaw << " kinematic=" << kinematic_yaw;

    // The path shape must agree much more closely than the pose: in low slip both models
    // trace the same curve, only at slightly different speed.
    if (maneuver.steering_rate != 0.0) {
      const auto drift_curvature = drift_yaw / drift_position.norm();
      const auto kinematic_curvature = kinematic_yaw / kinematic_position.norm();
      EXPECT_NEAR(drift_curvature, kinematic_curvature, 0.03 * std::abs(kinematic_curvature))
          << "curvature drift=" << drift_curvature << " kinematic=" << kinematic_curvature;
    }
  }
}

}  // namespace
}  // namespace svdsim_server

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
