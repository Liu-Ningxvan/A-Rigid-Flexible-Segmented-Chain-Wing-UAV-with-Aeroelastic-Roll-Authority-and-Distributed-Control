// [Chainwing Xin2] 估计器测试｜对照高度与伪位置观测前后的状态，验证 EKF 姿态隔离边界。
/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"

namespace
{
constexpr unsigned z = State::pos.idx + 2;

float attitudeCorrection(const StateSample &after, const StateSample &before)
{
	return matrix::Vector<float, 4>(after.quat_nominal - before.quat_nominal).norm();
}

void expectPositiveSemidefinite(const matrix::SquareMatrix<float, State::size> &covariance)
{
	matrix::SquareMatrix<double, State::size> residual;

	for (unsigned i = 0; i < State::size; ++i) {
		for (unsigned j = 0; j < State::size; ++j) {
			ASSERT_TRUE(std::isfinite(covariance(i, j)));
			ASSERT_EQ(covariance(i, j), covariance(j, i));
			residual(i, j) = static_cast<double>(covariance(i, j));
		}
	}

	// LDL decomposition with diagonal pivoting also handles the exact zero modes
	// of disabled states. A negative pivot disproves positive semidefiniteness.
	for (unsigned i = 0; i < State::size; ++i) {
		unsigned pivot_index = i;

		for (unsigned j = i + 1; j < State::size; ++j) {
			if (residual(j, j) > residual(pivot_index, pivot_index)) {
				pivot_index = j;
			}
		}

		if (pivot_index != i) {
			for (unsigned j = 0; j < State::size; ++j) {
				std::swap(residual(i, j), residual(pivot_index, j));
			}

			for (unsigned j = 0; j < State::size; ++j) {
				std::swap(residual(j, i), residual(j, pivot_index));
			}
		}

		const double pivot = residual(i, i);
		ASSERT_GE(pivot, 0.0);

		if (pivot <= 0.0) {
			for (unsigned j = i; j < State::size; ++j) {
				for (unsigned k = i; k < State::size; ++k) {
					ASSERT_EQ(residual(j, k), 0.0);
				}
			}

			return;
		}

		for (unsigned j = i + 1; j < State::size; ++j) {
			for (unsigned k = j; k < State::size; ++k) {
				residual(k, j) -= residual(k, i) * residual(j, i) / pivot;
				residual(j, k) = residual(k, j);
			}
		}
	}
}

class EkfHeightAttitudeIsolation : public ::testing::Test
{
protected:
	std::shared_ptr<Ekf> _ekf{std::make_shared<Ekf>()};
	SensorSimulator _sensors{_ekf};

	void SetUp() override
	{
		_ekf->init(0);
		_sensors.runSeconds(2.f);
		_sensors.stopBaro();
		_ekf->set_in_air_status(true);
		_ekf->set_vehicle_at_rest(false);
		_sensors._imu.setGyroData(Vector3f(0.3f, -0.2f, 0.1f));
		_sensors._imu.setAccelData(Vector3f(2.f, 3.f, -9.f));
		_sensors.runSeconds(0.8f);
	}

	void updatePosition(float observation, float observation_variance, bool use_jacobian)
	{
		const float innovation = _ekf->state().pos(2) - observation;
		const float innovation_variance = _ekf->stateCovariance(z, z) + observation_variance;

		if (use_jacobian) {
			Ekf::VectorState H;
			H(z) = 1.f;
			Ekf::VectorState K = _ekf->covariances() * H / innovation_variance;
			_ekf->measurementUpdate(K, H, observation_variance, innovation, true);

		} else {
			_ekf->fuseDirectStateMeasurement(innovation, innovation_variance, observation_variance, z);
		}
	}
};

TEST_F(EkfHeightAttitudeIsolation, LimitsHeightUpdatesToPositionVelocity)
{
	_ekf->getParamHandle()->wing_att_iso = 1;

	// The delayed z state is negative global altitude. Inject the observation
	// disturbances relative to the established altitude, not the local origin.
	const float reference_altitude = _ekf->state().pos(2);

	// Check exact zero increments relative to each pre-measurement IMU state.
	for (unsigned sample = 0; sample < 220; ++sample) {
		SCOPED_TRACE(sample);
		_sensors.runMicroseconds(20000);
		const StateSample before = _ekf->state();
		const auto covariance_before = _ekf->covariances();
		const float disturbance = sample < 2 ? (sample == 0 ? 50.f : -50.f) :
					  (sample < 70 ? 4.f : 5.f * sinf(0.65f * static_cast<float>(sample)));
		updatePosition(reference_altitude + disturbance, sample < 70 ? 4.f : 1.f, sample % 2 == 0);

		EXPECT_EQ(attitudeCorrection(_ekf->state(), before), 0.f);
		EXPECT_EQ(Vector3f(_ekf->state().gyro_bias - before.gyro_bias).norm(), 0.f);
		EXPECT_EQ(Vector3f(_ekf->state().accel_bias - before.accel_bias).norm(), 0.f);
		EXPECT_EQ(_ekf->stateCovariance(State::quat_nominal.idx, State::quat_nominal.idx),
			  covariance_before(State::quat_nominal.idx, State::quat_nominal.idx));
		EXPECT_LT(fabsf(_ekf->state().pos(2) - reference_altitude), 65.f);
		EXPECT_LT(fabsf(_ekf->state().vel(2)), 35.f);
		expectPositiveSemidefinite(_ekf->covariances());
	}

	EXPECT_LT(fabsf(_ekf->state().pos(2) - reference_altitude), 8.f);
	EXPECT_LT(fabsf(_ekf->state().vel(2)), 8.f);
}

TEST_F(EkfHeightAttitudeIsolation, FakeHorizontalPositionUsesTheSameRestriction)
{
	_ekf->getParamHandle()->wing_att_iso = 1;
	const StateSample before = _ekf->state();
	const unsigned x = State::pos.idx;
	const float R = 1.f;
	_ekf->fuseDirectStateMeasurement(5.f, _ekf->stateCovariance(x, x) + R, R, x, true);

	EXPECT_EQ(attitudeCorrection(_ekf->state(), before), 0.f);
	EXPECT_EQ(Vector3f(_ekf->state().gyro_bias - before.gyro_bias).norm(), 0.f);
	EXPECT_EQ(Vector3f(_ekf->state().accel_bias - before.accel_bias).norm(), 0.f);
	EXPECT_GT(Vector3f(_ekf->state().vel - before.vel).norm(), 1.e-5f);
	expectPositiveSemidefinite(_ekf->covariances());
}

TEST_F(EkfHeightAttitudeIsolation, DisabledUsesExistingHeightCorrections)
{
	EXPECT_EQ(_ekf->getParamHandle()->wing_att_iso, 0);
	const StateSample before = _ekf->state();
	updatePosition(12.f, 4.f, false);
	EXPECT_GT(attitudeCorrection(_ekf->state(), before), 1.e-7f);
	expectPositiveSemidefinite(_ekf->covariances());
}

TEST_F(EkfHeightAttitudeIsolation, EnabledOnGroundUsesExistingHeightCorrections)
{
	_ekf->getParamHandle()->wing_att_iso = 1;
	_ekf->set_in_air_status(false);
	const StateSample before = _ekf->state();
	updatePosition(12.f, 4.f, false);
	EXPECT_GT(attitudeCorrection(_ekf->state(), before), 1.e-7f);
	expectPositiveSemidefinite(_ekf->covariances());
}

class EkfAttitudeLockHeight : public EkfHeightAttitudeIsolation, public ::testing::WithParamInterface<int>
{
};

TEST_P(EkfAttitudeLockHeight, ArmedGroundGainProjectionSelectsOnlyBitTwo)
{
	_ekf->getParamHandle()->attitude_lock = GetParam();
	_ekf->set_vehicle_armed(true);
	_ekf->set_in_air_status(false);
	const bool projected = (GetParam() & 4) != 0;
	const float reference_altitude = _ekf->state().pos(2);

	// Exercise direct, Jacobian and fake horizontal position corrections in mixed order.
	for (unsigned sample = 0; sample < 90; ++sample) {
		SCOPED_TRACE(sample);
		_sensors.runMicroseconds(20000);
		const StateSample before = _ekf->state();
		const float variance = sample % 2 == 0 ? 1.f : 4.f;
		const float disturbance = sample < 2 ? (sample == 0 ? 50.f : -50.f) : 5.f * sinf(0.65f * sample);

		if (sample % 3 == 2) {
			constexpr unsigned x = State::pos.idx;
			_ekf->fuseDirectStateMeasurement(disturbance, _ekf->stateCovariance(x, x) + variance, variance, x, true);

		} else {
			updatePosition(reference_altitude + disturbance, variance, sample % 3 == 0);
		}

		if (projected) {
			EXPECT_EQ(attitudeCorrection(_ekf->state(), before), 0.f);
			EXPECT_EQ(Vector3f(_ekf->state().gyro_bias - before.gyro_bias).norm(), 0.f);
			EXPECT_EQ(Vector3f(_ekf->state().accel_bias - before.accel_bias).norm(), 0.f);

		} else if (sample == 0) {
			EXPECT_GT(attitudeCorrection(_ekf->state(), before), 1e-7f);
		}

		expectPositiveSemidefinite(_ekf->covariances());
	}
}

TEST_F(EkfHeightAttitudeIsolation, ArmedProjectionCoexistsWithLegacyInAirSwitch)
{
	_ekf->getParamHandle()->wing_att_iso = 1;
	_ekf->set_vehicle_armed(true);
	_ekf->set_in_air_status(false);
	const StateSample before_legacy = _ekf->state();
	updatePosition(_ekf->state().pos(2) + 12.f, 4.f, false);
	EXPECT_GT(attitudeCorrection(_ekf->state(), before_legacy), 1e-7f);

	_ekf->getParamHandle()->attitude_lock = 4;
	const StateSample before_armed = _ekf->state();
	updatePosition(_ekf->state().pos(2) + 12.f, 4.f, false);
	EXPECT_EQ(attitudeCorrection(_ekf->state(), before_armed), 0.f);

	_ekf->set_vehicle_armed(false);
	_ekf->set_in_air_status(true);
	_ekf->getParamHandle()->wing_att_iso = 0;
	const StateSample before_airborne = _ekf->state();
	updatePosition(_ekf->state().pos(2) + 12.f, 4.f, false);
	EXPECT_EQ(attitudeCorrection(_ekf->state(), before_airborne), 0.f);

	_ekf->set_in_air_status(false);
	const StateSample before_disarmed = _ekf->state();
	updatePosition(_ekf->state().pos(2) + 12.f, 4.f, false);
	EXPECT_GT(attitudeCorrection(_ekf->state(), before_disarmed), 1e-7f);
	expectPositiveSemidefinite(_ekf->covariances());
}

INSTANTIATE_TEST_SUITE_P(AttLock, EkfAttitudeLockHeight, ::testing::Values(0, 1, 2, 3, 4, 7));

class EkfAttitudeLockStationary : public ::testing::TestWithParam<int>
{
protected:
	Ekf _ekf{};
	uint64_t _time_us{1000000};

	void SetUp() override
	{
		_ekf.init(0);
		_ekf.set_in_air_status(false);
		_ekf.set_vehicle_at_rest(true);
		_ekf.getParamHandle()->attitude_lock = GetParam();
		_ekf.getParamHandle()->imu_ctrl = static_cast<int32_t>(ImuCtrl::GyroBias);
		injectImu(2.f);
		ASSERT_TRUE(_ekf.attitude_valid());
	}

	void injectImu(float seconds, float forward_accel = 0.f, float pitch_rate = 0.f)
	{
		constexpr uint64_t step_us = 10000;
		constexpr float dt = 0.01f;
		const uint64_t end = _time_us + static_cast<uint64_t>(seconds * 1e6f);

		for (; _time_us < end; _time_us += step_us) {
			imuSample imu{};
			imu.time_us = _time_us;
			imu.delta_ang(1) = pitch_rate * dt;
			imu.delta_ang_dt = dt;
			imu.delta_vel(0) = forward_accel * dt;
			imu.delta_vel(2) = -CONSTANTS_ONE_G * dt;
			imu.delta_vel_dt = dt;
			_ekf.setIMUData(imu);
			_ekf.update();
		}
	}
};

TEST_P(EkfAttitudeLockStationary, ArmedForwardAccelerationRejectsFalseStationaryVelocity)
{
	_ekf.set_vehicle_armed(true);
	const StateSample before = _ekf.state();
	injectImu(2.f, 3.5f);
	ASSERT_TRUE(_ekf.control_status_flags().vehicle_at_rest);
	ASSERT_FALSE(_ekf.control_status_flags().in_air);
	const float pitch_drift = fabsf(matrix::Eulerf(_ekf.state().quat_nominal).theta()
				       - matrix::Eulerf(before.quat_nominal).theta());
	const float pitch_bias_change = fabsf(_ekf.state().gyro_bias(1) - before.gyro_bias(1));

	if ((GetParam() & 2) != 0) {
		EXPECT_GT(_ekf.state().vel(0), 5.f);
		EXPECT_NEAR(pitch_drift, 0.f, 1e-6f);
		EXPECT_NEAR(pitch_bias_change, 0.f, 1e-6f);

	} else {
		EXPECT_LT(_ekf.state().vel(0), 2.f);
		EXPECT_GT(pitch_drift, 1e-3f);
		EXPECT_GT(pitch_bias_change, 1e-4f);
	}
}

TEST_P(EkfAttitudeLockStationary, ArmedGyroLearningStopsAndResumesWhenDisarmed)
{
	constexpr float test_rate = 0.012f;
	_ekf.set_vehicle_armed(true);
	const float bias_before_motion = _ekf.state().gyro_bias(1);
	injectImu(2.f, 0.f, test_rate);
	const float bias_armed = _ekf.state().gyro_bias(1);

	if ((GetParam() & 2) != 0) {
		EXPECT_NEAR(bias_armed, bias_before_motion, 1e-6f);

	} else {
		EXPECT_GT(bias_armed, bias_before_motion + 0.001f);
	}

	_ekf.set_vehicle_armed(false);
	injectImu(3.f, 0.f, test_rate);
	EXPECT_GT(_ekf.state().gyro_bias(1), bias_before_motion + 0.001f);
	EXPECT_NEAR(_ekf.state().vel(0), 0.f, 0.25f);
}

#if defined(CONFIG_EKF2_GRAVITY_FUSION)
TEST_P(EkfAttitudeLockStationary, GravityUsesIndependentArmingAndGroundPermission)
{
	_ekf.getParamHandle()->imu_ctrl = static_cast<int32_t>(ImuCtrl::GravityVector);
	_ekf.setGroundGravityWindow(_time_us, _time_us + 10000000);
	injectImu(0.5f);
	ASSERT_TRUE(_ekf.control_status_flags().gravity_vector);

	// A previously open window cannot allow gravity fusion immediately after arming.
	_ekf.set_vehicle_armed(true);
	injectImu(0.1f);
	EXPECT_EQ(_ekf.control_status_flags().gravity_vector, (GetParam() & 1) == 0);

	_ekf.set_vehicle_armed(false);
	_ekf.setGroundGravityWindow(0, 0);
	injectImu(0.1f);
	EXPECT_EQ(_ekf.control_status_flags().gravity_vector, (GetParam() & 1) == 0);

	_ekf.setGroundGravityWindow(_time_us, _time_us + 10000000);
	injectImu(0.1f);
	EXPECT_TRUE(_ekf.control_status_flags().gravity_vector);
}
#endif // CONFIG_EKF2_GRAVITY_FUSION

INSTANTIATE_TEST_SUITE_P(AttLock, EkfAttitudeLockStationary, ::testing::Values(0, 1, 2, 3, 4, 7));
} // namespace
