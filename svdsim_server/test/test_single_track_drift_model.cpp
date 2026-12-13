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

#include <array>
#include <cmath>
#include <memory>
#include <ostream>
#include <vector>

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

// Parameters of the trajectory comparisons against the kinematic model.
constexpr double kComparisonDt = 0.001;         // [s], 1 kHz, the default physics rate
constexpr double kComparisonDuration = 1.0;     // [s]
constexpr double kSteeringRampTime = 0.4;       // [s] to reach 0.2 rad
constexpr double kSteeringRate = 0.5;           // [rad/s]
constexpr double kPoseTolerance = 0.15;         // relative to the kinematic model end pose
constexpr double kCurvatureTolerance = 0.03;    // relative to the kinematic model path curvature
constexpr double kHighSpeedAcceleration = 2.0;  // [m/s^2], well below the tire limit
constexpr double kLowSpeedAcceleration = 0.1;   // [m/s^2], stays below vmin for the whole maneuver

/**
 * @brief Steering and acceleration commands applied to both models during a comparison
 */
struct Maneuver {
  const char* name;
  double acceleration;   // [m/s^2], applied during the whole maneuver
  double steering_rate;  // [rad/s], applied during the steering ramp only
};

/**
 * @brief The six maneuvers every regime is compared through
 *
 * Straight and turning maneuvers, forwards and backwards, so that the comparison also covers the
 * symmetry of reverse motion.
 */
[[nodiscard]] std::array<Maneuver, 6> make_maneuvers(double acceleration, double steering_rate) {
  return {{
      {"straight forward", acceleration, 0.0},
      {"straight reverse", -acceleration, 0.0},
      {"left turn", acceleration, steering_rate},
      {"right turn", acceleration, -steering_rate},
      {"reverse left turn", -acceleration, steering_rate},
      {"reverse right turn", -acceleration, -steering_rate},
  }};
}

/**
 * @brief Formulation the drift model uses at a given speed
 *
 * The drift model is a state machine on its own speed: it uses the kinematic formulation up to
 * vmin, the raised-cosine blend of both formulations in between, and the force-based formulation
 * from vmax on.
 */
enum class DriftRegime { kKinematic, kTransition, kDynamic };

[[nodiscard]] DriftRegime drift_regime(double speed, double vmin, double vmax) {
  if (speed <= vmin) {
    return DriftRegime::kKinematic;
  }
  if (speed >= vmax) {
    return DriftRegime::kDynamic;
  }
  return DriftRegime::kTransition;
}

std::ostream& operator<<(std::ostream& os, DriftRegime regime) {
  switch (regime) {
    case DriftRegime::kKinematic:
      return os << "kinematic";
    case DriftRegime::kTransition:
      return os << "transition";
    case DriftRegime::kDynamic:
      return os << "dynamic";
  }
  return os << "unknown";
}

/**
 * @brief Phases of a trajectory comparison maneuver, in the order they happen
 *
 * Both models are accelerated with Maneuver::acceleration during the whole maneuver, so the phases
 * only differ in the steering command they apply and in what the maneuver waits for:
 *
 * - kAcceleratingToRegime: steering angle held at 0 rad. It lasts until the drift model enters the
 *   regime under test, which is immediate for the kinematic regime because it holds at rest.
 * - kRampingSteeringIn: steering angle ramped at Maneuver::steering_rate for kSteeringRampTime.
 * - kHoldingSteeringAngle: steering rate back to 0 rad/s, so the angle reached by the ramp is kept.
 *   It runs until kComparisonDuration.
 *
 * The transitions are:
 *
 *   kAcceleratingToRegime --(drift model enters the regime under test)--> kRampingSteeringIn
 *   kRampingSteeringIn    --(kSteeringRampTime worth of steering ramped in)--> kHoldingSteeringAngle
 */
enum class ManeuverPhase { kAcceleratingToRegime, kRampingSteeringIn, kHoldingSteeringAngle };

std::ostream& operator<<(std::ostream& os, ManeuverPhase phase) {
  switch (phase) {
    case ManeuverPhase::kAcceleratingToRegime:
      return os << "accelerating to regime";
    case ManeuverPhase::kRampingSteeringIn:
      return os << "ramping steering in";
    case ManeuverPhase::kHoldingSteeringAngle:
      return os << "holding steering angle";
  }
  return os << "unknown";
}

/**
 * @brief Steering rate commanded in a phase of the maneuver
 */
[[nodiscard]] double steering_rate_command(ManeuverPhase phase, const Maneuver& maneuver) {
  switch (phase) {
    case ManeuverPhase::kAcceleratingToRegime:
    case ManeuverPhase::kHoldingSteeringAngle:
      return 0.0;
    case ManeuverPhase::kRampingSteeringIn:
      return maneuver.steering_rate;
  }
  return 0.0;
}

/**
 * @brief Kinematic reference model parameterized like the drift model under test
 */
[[nodiscard]] std::unique_ptr<SingleTrackKinematicModel> make_kinematic_reference() {
  SingleTrackKinematicParams params{};
  params.wheelbase = kWheelbase;
  params.rear_track_width = kRearTrackWidth;
  params.effective_wheel_radius = kEffectiveWheelRadius;
  params.mass = kTotalMass;
  return std::make_unique<SingleTrackKinematicModel>(params);
}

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
  [[nodiscard]] double velocity_state() const { return state_(STATE_VELOCITY); }

  static constexpr int kSteering = STATE_STEERING;
  static constexpr int kVelocity = STATE_VELOCITY;
  static constexpr int kYawRate = STATE_YAW_RATE;
  static constexpr int kSlipAngle = STATE_SLIP_ANGLE;
  static constexpr int kFrontWheelW = STATE_FRONT_WHEEL_W;
  static constexpr int kRearWheelW = STATE_REAR_WHEEL_W;
  static constexpr int kSize = STATE_SIZE;

  static constexpr int kSteeringRateInput = INPUT_STEERING_VEL;
  static constexpr int kAccelerationInput = INPUT_ACCEL;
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
    drift_model_ = std::make_unique<SingleTrackDriftModelTestHelper>(params, make_tire_model());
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

  /**
   * @brief Formulation the drift model is using right now
   */
  [[nodiscard]] DriftRegime drift_model_regime() const {
    return drift_regime(std::abs(drift_model_->velocity_state()), drift_model_->vmin(), drift_model_->vmax());
  }

  /**
   * @brief Drive both models through one maneuver and compare the resulting trajectories
   *
   * Both models start at rest at the origin and are accelerated with Maneuver::acceleration for
   * kComparisonDuration. As soon as the drift model enters the regime under test, the steering
   * angle is ramped in and then held, and at the end of the maneuver the drift model trajectory is
   * compared against the kinematic reference one.
   *
   * Because the drift model is a state machine on its speed, this comparison is only meaningful if
   * the maneuver really ran in the regime under test. The guards after the loop check that before
   * anything is compared, so that a maneuver that silently stayed in a different regime fails
   * instead of passing a vacuous comparison.
   *
   * @param maneuver Acceleration and steering commands applied to both models
   * @param expected_regimes Regimes the drift model must visit, in order, during the maneuver
   */
  void expect_matches_kinematic_model(const Maneuver& maneuver, const std::vector<DriftRegime>& expected_regimes) {
    using Helper = SingleTrackDriftModelTestHelper;
    SCOPED_TRACE(maneuver.name);
    ASSERT_FALSE(expected_regimes.empty()) << "the maneuver must expect at least one regime";
    const DriftRegime regime_under_test = expected_regimes.back();

    const auto kinematic_model = make_kinematic_reference();
    drift_model_->reset(Sophus::SE2d());
    kinematic_model->reset(Sophus::SE2d());

    const int total_steps = static_cast<int>(kComparisonDuration / kComparisonDt);
    const int ramp_steps = static_cast<int>(kSteeringRampTime / kComparisonDt);

    // What the drift model did during the maneuver, recorded step by step so that the guards below
    // can tell whether the comparison actually exercised the regime under test.
    std::vector<DriftRegime> regimes_visited;  // without repeats, so any oscillation is visible
    int steps_with_steering_ramp = 0;
    int steps_with_steering_ramp_in_regime_under_test = 0;

    ManeuverPhase phase = ManeuverPhase::kAcceleratingToRegime;
    int steering_ramp_steps_left = 0;

    for (int step = 0; step < total_steps; ++step) {
      // 1. Observe the regime the drift model is in, before this step changes its state.
      const DriftRegime regime = drift_model_regime();
      if (regimes_visited.empty() || regimes_visited.back() != regime) {
        regimes_visited.push_back(regime);
      }

      // 2. Take the transitions, evaluated on the state left by the previous step.
      switch (phase) {
        case ManeuverPhase::kAcceleratingToRegime:
          if (regime == regime_under_test) {
            phase = ManeuverPhase::kRampingSteeringIn;
            steering_ramp_steps_left = ramp_steps;
          }
          break;
        case ManeuverPhase::kRampingSteeringIn:
          if (steering_ramp_steps_left == 0) {
            phase = ManeuverPhase::kHoldingSteeringAngle;
          }
          break;
        case ManeuverPhase::kHoldingSteeringAngle:
          break;  // terminal phase, it lasts until the end of the maneuver
      }

      // 3. Apply the command of the current phase to both models.
      ControlInput input = ControlInput::Zero();
      input(Helper::kSteeringRateInput) = steering_rate_command(phase, maneuver);
      input(Helper::kAccelerationInput) = maneuver.acceleration;
      drift_model_->integrate(input, kComparisonDt);
      kinematic_model->integrate(input, kComparisonDt);

      // 4. Bookkeep what this step applied, for the guards below.
      if (phase == ManeuverPhase::kRampingSteeringIn) {
        ++steps_with_steering_ramp;
        if (regime == regime_under_test) {
          ++steps_with_steering_ramp_in_regime_under_test;
        }
        --steering_ramp_steps_left;
      }
    }

    // Guards. They must all hold before the trajectories are worth comparing: the drift model must
    // have walked up to the regime under test, without oscillating between formulations, and the
    // whole steering ramp must have been applied while running that regime.
    ASSERT_EQ(phase, ManeuverPhase::kHoldingSteeringAngle)
        << "the maneuver ended before the steering ramp completed in the regime under test";
    ASSERT_EQ(steps_with_steering_ramp, ramp_steps) << "the steering ramp must run for its whole duration";
    ASSERT_EQ(steps_with_steering_ramp_in_regime_under_test, steps_with_steering_ramp)
        << "the drift model must stay in the " << regime_under_test << " regime while the steering is ramped in";
    ASSERT_EQ(regimes_visited, expected_regimes)
        << "the drift model must visit these regimes, in this order, without oscillating between them";

    // Both models are driven with the same steering input, so the angles must match exactly
    EXPECT_NEAR(drift_model_->steering(), kinematic_model->steering(), 1e-12);
    // The ramp above is supposed to be the only source of steering, so the angle reached is known
    EXPECT_NEAR(drift_model_->steering(), maneuver.steering_rate * kSteeringRampTime, 1e-9);

    const auto drift_pose = drift_model_->pose();
    const auto kinematic_pose = kinematic_model->pose();
    const auto drift_position = drift_pose.translation();
    const auto kinematic_position = kinematic_pose.translation();
    const double drift_yaw = drift_pose.so2().log();
    const double kinematic_yaw = kinematic_pose.so2().log();

    // The same acceleration command produces a slightly different vehicle acceleration in the
    // drift model, because part of the axle torque spins up the wheel inertias, so the end poses
    // are compared relative to the kinematic reference.
    EXPECT_NEAR((drift_position - kinematic_position).norm(), 0.0, kPoseTolerance * kinematic_position.norm())
        << "end position drift model=(" << drift_position.x() << ", " << drift_position.y() << ") kinematic model=("
        << kinematic_position.x() << ", " << kinematic_position.y() << ")";
    EXPECT_NEAR(drift_yaw, kinematic_yaw, kPoseTolerance * std::abs(kinematic_yaw) + 1e-12)
        << "end yaw drift model=" << drift_yaw << " kinematic model=" << kinematic_yaw;

    // The path shape must agree much more closely than the pose: in low slip both models trace
    // the same curve, only at slightly different speed.
    if (maneuver.steering_rate != 0.0) {
      const auto drift_curvature = drift_yaw / drift_position.norm();
      const auto kinematic_curvature = kinematic_yaw / kinematic_position.norm();
      EXPECT_NEAR(drift_curvature, kinematic_curvature, kCurvatureTolerance * std::abs(kinematic_curvature))
          << "curvature drift model=" << drift_curvature << " kinematic model=" << kinematic_curvature;
    }
  }

  std::unique_ptr<SingleTrackDriftModelTestHelper> drift_model_;
};

// The transition region must return the raised-cosine blend of both formulations.
TEST_F(SingleTrackDriftModelTest, BlendsBothFormulationsInTransitionRegion) {
  const double velocity = 0.5 * (drift_model_->vmin() + drift_model_->vmax());
  const auto state = cornering_state(velocity);
  const ControlInput input = ControlInput::Zero();

  const auto blended_derivative = drift_model_->dynamic_function(state, input, kDt);
  const auto kinematic_derivative = drift_model_->dynamic_function_ks(state, input, kDt);
  const auto dynamic_derivative = drift_model_->dynamic_function_std(state, input, kDt);

  const double delta = (velocity - drift_model_->vmin()) / (drift_model_->vmax() - drift_model_->vmin());
  const double w_dynamic = 0.5 * (1.0 - std::cos(M_PI * delta));
  const double w_kinematic = 1.0 - w_dynamic;

  for (int i = 0; i < SingleTrackDriftModelTestHelper::kSize; ++i) {
    const double expected = w_kinematic * kinematic_derivative(i) + w_dynamic * dynamic_derivative(i);
    EXPECT_NEAR(blended_derivative(i), expected, 1e-12) << "state index " << i;
  }
}

// Crossing vmin must not create a jump in the state derivative.
TEST_F(SingleTrackDriftModelTest, IsContinuousAtKinematicBoundary) {
  constexpr double kEpsilon = 1e-6;
  const ControlInput input = ControlInput::Zero();

  const auto below = drift_model_->dynamic_function(cornering_state(drift_model_->vmin()), input, kDt);
  const auto above = drift_model_->dynamic_function(cornering_state(drift_model_->vmin() + kEpsilon), input, kDt);

  expect_states_near(above, below, 1e-4);
}

// Crossing vmax must not create a jump in the state derivative.
TEST_F(SingleTrackDriftModelTest, IsContinuousAtDynamicBoundary) {
  constexpr double kEpsilon = 1e-6;
  const ControlInput input = ControlInput::Zero();

  const auto below = drift_model_->dynamic_function(cornering_state(drift_model_->vmax() - kEpsilon), input, kDt);
  const auto above = drift_model_->dynamic_function(cornering_state(drift_model_->vmax()), input, kDt);

  expect_states_near(below, above, 1e-4);
}

// Outside the transition region the model must use the corresponding formulation exactly.
TEST_F(SingleTrackDriftModelTest, UsesKinematicFormulationAtLowSpeed) {
  const ControlInput input = ControlInput::Zero();
  const auto state = cornering_state(drift_model_->vmin());

  expect_states_near(
      drift_model_->dynamic_function(state, input, kDt), drift_model_->dynamic_function_ks(state, input, kDt), 1e-12);
}

TEST_F(SingleTrackDriftModelTest, UsesDynamicFormulationAtHighSpeed) {
  const ControlInput input = ControlInput::Zero();
  const auto state = cornering_state(drift_model_->vmax());

  expect_states_near(
      drift_model_->dynamic_function(state, input, kDt), drift_model_->dynamic_function_std(state, input, kDt), 1e-12);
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

  const auto derivative = drift_model_->dynamic_function_std(state, input, kDt);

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

  const auto derivative = drift_model_->dynamic_function_std(state, input, kDt);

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
    return drift_model_->dynamic_function_std(state, input, kDt)(Helper::kSlipAngle);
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

  drift_model_->reset(Sophus::SE2d());
  ControlInput input = ControlInput::Zero();
  input(1) = -2.0;
  for (int i = 0; i < kSteps; ++i) {
    drift_model_->integrate(input, kRateDt);
  }

  EXPECT_LT(drift_model_->velocity().x(), -1.5);
  EXPECT_LT(drift_model_->virtual_encoder_velocity(), -1.5);
  EXPECT_NEAR(drift_model_->velocity().y(), 0.0, 1e-6);
}

// Forward motion must keep working after the reverse handling changes.
TEST_F(SingleTrackDriftModelTest, IntegratesForwardMotion) {
  constexpr double kRateDt = 0.001;  // 1 kHz
  constexpr int kSteps = 1000;       // 1 s

  drift_model_->reset(Sophus::SE2d());
  ControlInput input = ControlInput::Zero();
  input(1) = 2.0;
  for (int i = 0; i < kSteps; ++i) {
    drift_model_->integrate(input, kRateDt);
  }

  EXPECT_GT(drift_model_->velocity().x(), 1.5);
  EXPECT_GT(drift_model_->virtual_encoder_velocity(), 1.5);
}

// In the low-speed regime the drift model must reproduce the kinematic model's trajectory through
// the same maneuvers, in both directions of travel. The model is already in that regime at rest, so
// the whole maneuver runs there. This is the sanity check that reverse motion is symmetric: the
// drift model used to be limited to the kinematic/dynamic transition speed.
TEST_F(SingleTrackDriftModelTest, MatchesKinematicModelInKinematicRegime) {
  for (const auto& maneuver : make_maneuvers(kLowSpeedAcceleration, kSteeringRate)) {
    expect_matches_kinematic_model(maneuver, {DriftRegime::kKinematic});
  }
}

// In the high-speed regime the drift model uses tire forces. Starting from rest, the maneuver must
// walk the model through its kinematic and transition regimes into the dynamic one before steering
// starts, and the resulting trajectory must still follow the kinematic model, in both directions of
// travel.
TEST_F(SingleTrackDriftModelTest, MatchesKinematicModelInDynamicRegime) {
  for (const auto& maneuver : make_maneuvers(kHighSpeedAcceleration, kSteeringRate)) {
    expect_matches_kinematic_model(
        maneuver, {DriftRegime::kKinematic, DriftRegime::kTransition, DriftRegime::kDynamic});
  }
}

}  // namespace
}  // namespace svdsim_server

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
