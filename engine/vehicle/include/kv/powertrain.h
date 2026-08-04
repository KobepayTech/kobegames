// Engine, clutch, gearbox and differentials.
//
// The engine and the driven wheels are coupled through a torque-capacity-limited
// clutch solved with a "lock torque" formulation: work out the torque that would
// exactly equalise the two accelerations over this step, then clamp it to what
// the friction surface can actually transmit. Below the clamp the clutch is
// locked and behaves as a rigid connection with no numerical stiffness; above it,
// it slips with the correct torque. The same solve drives the differentials, so
// a spool, an LSD and an open diff are one code path with different clamps.
#pragma once

#include "kv/curve.h"
#include "kv/math.h"

#include <vector>

namespace kv {

struct EngineConfig {
	Curve torqueCurve;      // rpm -> Nm at wide-open throttle
	real idleRpm = 1100.0;
	real limiterRpm = 8200.0;
	real maxRpm = 8600.0;   // hard ceiling; the state is never integrated past it
	real stallRpm = 400.0;
	real inertia = 0.22;    // kg.m^2, crank + flywheel

	// Internal friction and pumping losses: T = frictionConst + frictionLinear * w
	real frictionConst = 12.0;
	real frictionLinear = 0.022;

	real limiterCutTime = 0.06; // s of fuel cut once the limiter trips
	real idleGovernorGain = 0.0016; // throttle per rpm of idle error
};

struct EngineState {
	real omega = 0.0;      // rad/s
	real cutTimer = 0.0;   // remaining fuel-cut time

	real rpm() const { return omega * 60.0 / (2.0 * PI); }
};

struct ClutchConfig {
	real maxTorque = 1400.0;   // N.m the friction surface can hold when fully clamped
	// The auto clutch closes on *driveline* speed, not engine speed: at a standstill
	// the gearbox input is stopped, so the clutch is open and the engine cannot
	// stall, and it feeds in as the car starts to roll.
	real autoEngageRpm = 1400.0; // gearbox-input rpm at which the clamp is full
	real autoReleaseRpm = 250.0;
	// Fraction of clamp the throttle alone commands, so a standing start can bite
	// instead of waiting for a driveline speed that will never arrive.
	real launchAuthority = 0.35;
};

struct GearboxConfig {
	std::vector<real> forwardRatios{2.90, 2.05, 1.60, 1.31, 1.10, 0.95};
	real reverseRatio = -2.85;
	real finalDrive = 3.90;
	real inertia = 0.05;     // referred to the gearbox input
	real efficiency = 0.94;
	real shiftTime = 0.06;   // s of torque cut through a shift
};

struct GearboxState {
	int gear = 0;          // -1 reverse, 0 neutral, 1..N forward
	int pendingGear = 0;
	real shiftTimer = 0.0;
};

struct DiffConfig {
	enum class Type { Open, LSD, Spool, Viscous };

	Type type = Type::LSD;
	real preload = 60.0;     // N.m of locking torque with no input torque
	real powerRamp = 0.45;   // locking torque as a fraction of drive torque
	real coastRamp = 0.25;   // ditto on overrun
	real viscousCoef = 15.0; // N.m per rad/s of cross-axle speed difference
	real friction = 4.0;     // N.m of internal drag
};

enum class DriveLayout { RWD, FWD, AWD };

struct PowertrainConfig {
	EngineConfig engine;
	ClutchConfig clutch;
	GearboxConfig gearbox;
	DiffConfig frontDiff;
	DiffConfig rearDiff;
	DriveLayout layout = DriveLayout::RWD;
	real frontTorqueSplit = 0.0; // AWD only: fraction of drive torque to the front

	bool autoClutch = true;
	bool autoShift = false;
	// Requested shift points. Both are held inside the engine's own rev range at
	// use time, so a setup that lowers the limiter does not have to remember to
	// lower these too. Set autoShiftUpRpm to 0 to always shift at the limiter.
	real autoShiftUpRpm = 8000.0;
	real autoShiftDownRpm = 4200.0;

	real totalRatio(int gear) const {
		if (gear == 0) return 0.0;
		if (gear < 0) return gearbox.reverseRatio * finalDriveSigned();
		const size_t idx = static_cast<size_t>(gear - 1);
		if (idx >= gearbox.forwardRatios.size()) return 0.0;
		return gearbox.forwardRatios[idx] * finalDriveSigned();
	}
	real finalDriveSigned() const { return gearbox.finalDrive; }
	int topGear() const { return static_cast<int>(gearbox.forwardRatios.size()); }
};

// One driven corner as the driveline sees it.
struct DrivenWheel {
	real omega = 0.0;       // rad/s
	real inertia = 1.35;    // kg.m^2
	real externalTorque = 0.0; // N.m from the tire and rolling resistance
	real driveTorque = 0.0;    // N.m written back by the solver
};

struct PowertrainInput {
	real throttle = 0.0;  // 0..1
	real clutchPedal = 0.0; // 0..1, 1 == fully disengaged
	real dt = 0.001;
	int requestedGear = 0;
	bool gearRequestPending = false;
};

struct PowertrainOutput {
	real engineRpm = 0.0;
	real engineTorque = 0.0;
	real clutchTorque = 0.0;
	real clutchSlip = 0.0;   // rad/s across the clutch
	int gear = 0;
	bool shifting = false;
};

struct PowertrainState {
	EngineState engine;
	GearboxState gearbox;
};

// Wide-open-throttle torque less internal friction, before the limiter.
real engineTorqueAt(const EngineConfig &cfg, real omega, real throttle);

// Advance engine, gearbox and differentials by dt, writing `driveTorque` into
// each driven wheel. `frontWheels` and `rearWheels` are the corners of each axle
// in left-then-right order; pass an empty span for an undriven axle.
PowertrainOutput powertrainStep(const PowertrainConfig &cfg, PowertrainState &state,
								const PowertrainInput &in, DrivenWheel *frontWheels,
								DrivenWheel *rearWheels);

} // namespace kv
