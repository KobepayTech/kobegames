#include "kv/powertrain.h"

#include <algorithm>
#include <cmath>

namespace kv {
namespace {

real smoothstep(real edge0, real edge1, real x) {
	if (edge1 - edge0 < EPS) return x >= edge1 ? 1.0 : 0.0;
	const real t = clampr((x - edge0) / (edge1 - edge0), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

real rpmToRad(real rpm) { return rpm * 2.0 * PI / 60.0; }
real radToRpm(real w) { return w * 60.0 / (2.0 * PI); }

// Lock-torque solve shared by the clutch and every differential: the torque that
// would make two inertias reach the same speed at the end of the step, signed so
// that it is *added* to A and *subtracted* from B. Callers must pass the side
// they add to first.
real lockTorque(real omegaA, real omegaB, real accelAFree, real accelBFree, real inertiaA,
				real inertiaB, real dt) {
	const real invSum = 1.0 / std::max(inertiaA, 1e-6) + 1.0 / std::max(inertiaB, 1e-6);
	if (invSum < EPS || dt < EPS) return 0.0;
	return ((omegaB - omegaA) / dt + accelBFree - accelAFree) / invSum;
}

// Splits `axleTorque` across one axle's two wheels according to the diff type.
void solveAxle(const DiffConfig &diff, DrivenWheel &left, DrivenWheel &right, real axleTorque,
			   real dt) {
	const real half = axleTorque * 0.5;
	const real aL = (left.externalTorque + half) / std::max(left.inertia, 1e-6);
	const real aR = (right.externalTorque + half) / std::max(right.inertia, 1e-6);

	// Positive `tLock` is added to the left wheel and removed from the right.
	const real tLock = lockTorque(left.omega, right.omega, aL, aR, left.inertia, right.inertia, dt);

	const real deltaOmega = left.omega - right.omega;
	real capacity = diff.friction;
	switch (diff.type) {
		case DiffConfig::Type::Open:
			break;
		case DiffConfig::Type::LSD: {
			// Ramp angles give different lock on power and on overrun, which is the
			// single most important handling knob on a rear-drive racer.
			const real ramp = axleTorque >= 0.0 ? diff.powerRamp : diff.coastRamp;
			capacity += diff.preload + ramp * std::fabs(axleTorque) +
						std::fabs(diff.viscousCoef * deltaOmega);
			break;
		}
		case DiffConfig::Type::Viscous:
			capacity += std::fabs(diff.viscousCoef * deltaOmega);
			break;
		case DiffConfig::Type::Spool:
			capacity = 1e9;
			break;
	}

	const real applied = clampr(tLock, -capacity, capacity);
	left.driveTorque = half + applied;
	right.driveTorque = half - applied;
}

} // namespace

real engineTorqueAt(const EngineConfig &cfg, real omega, real throttle) {
	const real rpm = radToRpm(omega);
	const real wot = cfg.torqueCurve.empty() ? 0.0 : cfg.torqueCurve.sample(rpm);
	const real friction = cfg.frictionConst + cfg.frictionLinear * std::fabs(omega);
	// Blending through (wot + friction) means throttle == 1 reproduces the measured
	// curve exactly while throttle == 0 gives pure engine braking.
	return clampr(throttle, 0.0, 1.0) * (wot + friction) - friction;
}

PowertrainOutput powertrainStep(const PowertrainConfig &cfg, PowertrainState &state,
								const PowertrainInput &in, DrivenWheel *frontWheels,
								DrivenWheel *rearWheels) {
	PowertrainOutput out;
	const real dt = std::max(in.dt, 1e-6);
	EngineState &eng = state.engine;
	GearboxState &gb = state.gearbox;

	// --- Gear selection ----------------------------------------------------------
	if (gb.shiftTimer > 0.0) {
		gb.shiftTimer -= dt;
		if (gb.shiftTimer <= 0.0) {
			gb.shiftTimer = 0.0;
			gb.gear = gb.pendingGear;
		}
	} else {
		int target = gb.gear;
		if (in.gearRequestPending) {
			target = in.requestedGear;
		} else if (cfg.autoShift && gb.gear >= 1) {
			// Shift points are held inside the engine's own range. Left absolute they
			// silently do nothing on an engine that revs lower than the default,
			// which strands the car in first gear against the limiter.
			const real ceiling = cfg.engine.limiterRpm * 0.96;
			const real upRpm = cfg.autoShiftUpRpm > 0.0 ? std::min(cfg.autoShiftUpRpm, ceiling)
													    : ceiling;
			const real downRpm = std::min(cfg.autoShiftDownRpm, upRpm * 0.55);
			const real rpm = eng.rpm();
			if (rpm > upRpm && gb.gear < cfg.topGear()) target = gb.gear + 1;
			else if (rpm < downRpm && gb.gear > 1) target = gb.gear - 1;
		}
		target = std::max(-1, std::min(target, cfg.topGear()));
		if (target != gb.gear) {
			gb.pendingGear = target;
			gb.shiftTimer = cfg.gearbox.shiftTime;
		}
	}
	const bool shifting = gb.shiftTimer > 0.0;

	// --- Engine torque -----------------------------------------------------------
	const real idleError = cfg.engine.idleRpm - eng.rpm();
	const real idleThrottle = clampr(idleError * cfg.engine.idleGovernorGain, 0.0, 0.35);
	real throttle = std::max(clampr(in.throttle, 0.0, 1.0), idleThrottle);

	if (eng.cutTimer > 0.0) {
		eng.cutTimer -= dt;
		throttle = 0.0;
	} else if (eng.rpm() >= cfg.engine.limiterRpm) {
		eng.cutTimer = cfg.engine.limiterCutTime;
		throttle = 0.0;
	}

	const real engineTorque = engineTorqueAt(cfg.engine, eng.omega, throttle);
	const real Je = std::max(cfg.engine.inertia, 1e-4);

	const real ratio = cfg.totalRatio(gb.gear);

	// --- Gather the driven corners ----------------------------------------------
	DrivenWheel *driven[4] = {nullptr, nullptr, nullptr, nullptr};
	int drivenCount = 0;
	const bool driveFront = cfg.layout == DriveLayout::FWD || cfg.layout == DriveLayout::AWD;
	const bool driveRear = cfg.layout == DriveLayout::RWD || cfg.layout == DriveLayout::AWD;
	if (driveFront && frontWheels) {
		driven[drivenCount++] = &frontWheels[0];
		driven[drivenCount++] = &frontWheels[1];
	}
	if (driveRear && rearWheels) {
		driven[drivenCount++] = &rearWheels[0];
		driven[drivenCount++] = &rearWheels[1];
	}
	for (int i = 0; i < drivenCount; ++i) driven[i]->driveTorque = 0.0;

	real omegaWheelSum = 0.0;
	real inertiaSum = 0.0;
	real externalSum = 0.0;
	for (int i = 0; i < drivenCount; ++i) {
		omegaWheelSum += driven[i]->omega;
		inertiaSum += driven[i]->inertia;
		externalSum += driven[i]->externalTorque;
	}
	const real omegaWheel = drivenCount > 0 ? omegaWheelSum / drivenCount : 0.0;
	const real omegaDrive = ratio * omegaWheel;

	// --- Clutch capacity ---------------------------------------------------------
	// Engagement follows the *gearbox input* speed rather than the engine's. At a
	// standstill the input is stopped, so the clutch is open and the engine cannot
	// be dragged down; it feeds in as the car rolls. The throttle term is what lets
	// a standing start bite at all, and it is also the launch aggression knob.
	real engagement = 1.0 - clampr(in.clutchPedal, 0.0, 1.0);
	if (cfg.autoClutch) {
		const real inputRpm = std::fabs(radToRpm(omegaDrive));
		const real fromSpeed =
				smoothstep(cfg.clutch.autoReleaseRpm, cfg.clutch.autoEngageRpm, inputRpm);
		const real fromThrottle = clampr(in.throttle, 0.0, 1.0) * cfg.clutch.launchAuthority;
		engagement *= std::max(fromSpeed, fromThrottle);
	}
	if (shifting || gb.gear == 0) engagement = 0.0;
	const real capacity = std::max(cfg.clutch.maxTorque * engagement, 0.0);

	real clutchTorque = 0.0;

	if (std::fabs(ratio) > EPS && capacity > EPS && drivenCount > 0) {
		// Refer the axle to the gearbox input: speeds multiply by the ratio,
		// inertias by its square, torques divide by it.
		const real Jd = inertiaSum / (ratio * ratio) + std::max(cfg.gearbox.inertia, 1e-5);
		const real externalRef = externalSum / ratio;

		const real aEngineFree = engineTorque / Je;
		const real aDriveFree = externalRef / Jd;

		// The driveline is the side the clutch torque is added to and the engine is
		// the side it is taken from, so the driveline goes first.
		const real tLock =
				lockTorque(omegaDrive, eng.omega, aDriveFree, aEngineFree, Jd, Je, dt);
		clutchTorque = clampr(tLock, -capacity, capacity);

		// Delivered to the axles. Efficiency is applied to the magnitude in both
		// directions: a gearbox loses torque driving and on overrun alike.
		const real axleTotal = clutchTorque * ratio * clampr(cfg.gearbox.efficiency, 0.1, 1.0);

		real frontShare = 0.0;
		if (cfg.layout == DriveLayout::FWD) frontShare = 1.0;
		else if (cfg.layout == DriveLayout::AWD) frontShare = clampr(cfg.frontTorqueSplit, 0.0, 1.0);

		if (driveFront && frontWheels) {
			solveAxle(cfg.frontDiff, frontWheels[0], frontWheels[1], axleTotal * frontShare, dt);
		}
		if (driveRear && rearWheels) {
			solveAxle(cfg.rearDiff, rearWheels[0], rearWheels[1], axleTotal * (1.0 - frontShare), dt);
		}

		out.clutchSlip = eng.omega - omegaDrive;
	} else if (drivenCount > 0) {
		// Clutch open or in neutral: the wheels still see their diff, which keeps an
		// LSD's preload and viscous coupling working on the overrun.
		if (driveFront && frontWheels) solveAxle(cfg.frontDiff, frontWheels[0], frontWheels[1], 0.0, dt);
		if (driveRear && rearWheels) solveAxle(cfg.rearDiff, rearWheels[0], rearWheels[1], 0.0, dt);
	}

	// --- Integrate the crank -----------------------------------------------------
	eng.omega += (engineTorque - clutchTorque) / Je * dt;
	// The ECU is assumed to hold the engine alive; this is a racer, not a stall sim.
	eng.omega = clampr(eng.omega, rpmToRad(cfg.engine.stallRpm), rpmToRad(cfg.engine.maxRpm));

	out.engineRpm = eng.rpm();
	out.engineTorque = engineTorque;
	out.clutchTorque = clutchTorque;
	out.gear = gb.gear;
	out.shifting = shifting;
	return out;
}

} // namespace kv
