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

}  // namespace
}  // namespace svdsim_server

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
