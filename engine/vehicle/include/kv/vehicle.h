// The vehicle: rigid body, four corners, and the fixed-rate solver that ties the
// suspension, tire, powertrain and aero models together.
//
// Wheel order is fixed everywhere in the core: 0 = front-left, 1 = front-right,
// 2 = rear-left, 3 = rear-right.
#pragma once

#include "kv/aero.h"
#include "kv/ground.h"
#include "kv/math.h"
#include "kv/powertrain.h"
#include "kv/suspension.h"
#include "kv/tire.h"

#include <array>
#include <string>

namespace kv {

constexpr int WHEEL_COUNT = 4;
enum WheelIndex { FL = 0, FR = 1, RL = 2, RR = 3 };

struct BrakeConfig {
	real maxTorque = 9000.0; // N.m total across all four corners at full pedal
	real bias = 0.62;        // fraction to the front axle
	real handbrakeTorque = 3200.0; // N.m across the rear axle
};

struct SteeringConfig {
	real maxAngle = 32.0 * DEG2RAD; // road-wheel angle at full lock
	real ackermann = 0.7;           // 0 = parallel steer, 1 = full Ackermann
	real wheelbase = 2.70;
	real trackWidth = 1.62;
	// Full lock is reduced with speed so a controller stick stays usable at pace.
	real speedReduction = 0.55; // fraction of lock removed by `speedReductionAt`
	real speedReductionAt = 70.0; // m/s
	real rackSpeed = 6.0;         // rad/s slew limit on the rack
};

struct DriverAids {
	bool abs = true;
	real absTargetSlip = 0.12;  // |kappa| the modulator holds under braking
	// Release has to outrun the wheel it is chasing: a locking wheel goes from
	// peak slip to stopped in a few tens of milliseconds, so a modulator that
	// needs longer than that to dump pressure never catches it.
	real absReleaseRate = 60.0; // 1/s, how fast pressure is dumped
	real absApplyRate = 22.0;   // 1/s, how fast it is restored
	// Pressure is never dumped completely. With the line empty the wheel spins
	// back up past synchronous under the tire's own restoring torque and makes
	// forward force in the middle of a stop, which costs real distance.
	real absMinPressure = 0.25;
	real absMinSpeed = 2.5;     // m/s below which ABS stops intervening

	bool tractionControl = true;
	real tcTargetSlip = 0.14;
	real tcRate = 14.0;
};

struct VehicleConfig {
	std::string name = "default";

	real mass = 1280.0;               // kg, total including unsprung
	Vec3 inertia{620.0, 1720.0, 1900.0}; // kg.m^2 about body X, Y, Z
	real cogHeight = 0.28;            // m above the ground at static ride height

	std::array<SuspensionConfig, WHEEL_COUNT> corners{};
	std::array<TireCoeffs, WHEEL_COUNT> tires{};
	AeroConfig aero;
	PowertrainConfig powertrain;
	BrakeConfig brakes;
	SteeringConfig steering;
	DriverAids aids;

	real substepRate = 1000.0; // Hz of the internal fixed step

	// Fills `corners` with a symmetric four-corner layout from wheelbase, track,
	// and front/rear rate splits. Called by the config loader and by the defaults.
	void buildSymmetricCorners(real wheelbase, real track, real frontWeightFraction);

	static VehicleConfig defaultGT();
};

struct WheelState {
	real compression = 0.0;     // suspension travel, m
	real compressionVel = 0.0;  // m/s, + compressing
	real tireDeflection = 0.0;  // m of vertical tire squash
	real omega = 0.0;           // rad/s
	real steerAngle = 0.0;      // rad at the road wheel, + = left
	real camber = 0.0;          // rad, ISO inclination against the contact plane
	real effRadius = 0.33;

	real Fz = 0.0, Fx = 0.0, Fy = 0.0, Mz = 0.0;
	real slipRatio = 0.0, slipAngle = 0.0;
	real utilisation = 0.0;
	real brakeTorque = 0.0;
	real driveTorque = 0.0;
	real externalTorque = 0.0; // tire + rolling resistance torque about the spin axis
	real absPressure = 1.0; // 0..1 modulator state

	bool grounded = false;
	real surfaceMu = 1.0;
	Vec3 contactPoint;
	Vec3 contactNormal{0, 0, 1};
	Vec3 forwardWorld{1, 0, 0};
	Vec3 lateralWorld{0, 1, 0};

	TireState tire;
};

struct VehicleState {
	Vec3 position;         // world, CoG
	Vec3 velocity;         // world, m/s
	Quat orientation;
	Vec3 angularVelocity;  // body frame, rad/s

	std::array<WheelState, WHEEL_COUNT> wheels{};
	PowertrainState powertrain;

	real steerRack = 0.0;     // current road-wheel angle after slew limiting
	real throttleApplied = 0.0; // after traction control
	real tcAuthority = 1.0;   // traction-control throttle multiplier, 1 = no cut
	Vec3 accelerationBody;    // body frame, m/s^2, for telemetry and FFB
};

struct DriverInput {
	real throttle = 0.0;   // 0..1
	real brake = 0.0;      // 0..1
	real steer = 0.0;      // -1 (right) .. +1 (left)
	real handbrake = 0.0;  // 0..1
	real clutch = 0.0;     // 0..1, 1 = disengaged
	int gear = 0;          // target gear when `gearRequest` is set
	bool gearRequest = false;
};

struct Telemetry {
	real time = 0.0;
	real speed = 0.0;        // m/s
	real speedKph = 0.0;
	real gLong = 0.0, gLat = 0.0, gVert = 0.0; // g
	real yawRate = 0.0;      // rad/s
	real bodySlip = 0.0;     // rad
	real rpm = 0.0;
	int gear = 0;
	real engineTorque = 0.0;
	real clutchSlip = 0.0;
	real drag = 0.0;
	real downforce = 0.0;
	real rideHeightFront = 0.0, rideHeightRear = 0.0;
	real steerAngle = 0.0;
	real steeringTorque = 0.0;  // sum of front Mz, for force feedback
	real throttleApplied = 0.0; // throttle after traction control
	real tcAuthority = 1.0;     // 1.0 = TC not intervening
	std::array<real, WHEEL_COUNT> wheelLoad{};
	std::array<real, WHEEL_COUNT> wheelSlipRatio{};
	std::array<real, WHEEL_COUNT> wheelSlipAngle{};
	std::array<real, WHEEL_COUNT> wheelOmega{};
	std::array<real, WHEEL_COUNT> wheelUtilisation{};
	std::array<real, WHEEL_COUNT> wheelCompression{};
};

class Vehicle {
public:
	void configure(const VehicleConfig &cfg);

	// Place the car on the ground at `position` with the given heading, then let
	// the suspension settle so a scenario starts from equilibrium rather than
	// from a drop.
	void reset(const Vec3 &position, real headingRad, const GroundProvider &ground);

	// Advances by `dt`, internally subdividing to the configured substep rate.
	void step(const DriverInput &input, const GroundProvider &ground, real dt);

	const VehicleState &state() const { return state_; }
	VehicleState &mutableState() { return state_; }
	const VehicleConfig &config() const { return cfg_; }
	Telemetry telemetry() const;

	real time() const { return time_; }

	// True once the solver has produced a non-finite value. The step is rejected
	// and the state held, so a bad tune shows up as a frozen car in the harness
	// rather than a NaN spreading through the scene graph.
	bool diverged() const { return diverged_; }

private:
	void substep(const DriverInput &input, const GroundProvider &ground, real dt);
	void updateSteering(const DriverInput &input, real dt);
	void solveSuspension(const GroundProvider &ground, real dt);
	void solveTires(real dt);
	void solveDriveline(const DriverInput &input, real dt);
	void integrateBody(real dt);

	VehicleConfig cfg_;
	VehicleState state_;
	// Suspension travel at rest, captured on reset. Ride-height changes are
	// measured against this, which is what "ride height" means to a race engineer.
	std::array<real, WHEEL_COUNT> staticCompression_{};
	AeroOutput aero_;
	PowertrainOutput ptOut_;
	real time_ = 0.0;
	bool diverged_ = false;
};

} // namespace kv
