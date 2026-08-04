// Per-corner suspension: strut geometry, spring, digressive damper, bump stops,
// anti-roll bar coupling and the camber/toe curves.
//
// The strut is modelled as a single sliding axis rather than a full linkage. For
// a racer that is the right trade: it captures load transfer, roll stiffness
// distribution and camber gain — everything that changes how the car handles —
// without a constraint solver in the inner loop. Kinematics that a linkage would
// give for free (bump steer, roll centre migration) are supplied as explicit
// curves instead, which is also how a vehicle dynamicist would hand them over.
#pragma once

#include "kv/math.h"

namespace kv {

// Bilinear "digressive" damper: a steep low-speed slope for body control and a
// shallower high-speed slope so kerbs and bumps do not spike the contact patch.
// Bump and rebound are independent, as they are on a real adjustable damper.
struct DamperCurve {
	real bumpSlow = 4500.0;    // N/(m/s) below the knee
	real bumpFast = 1800.0;    // N/(m/s) above the knee
	real bumpKnee = 0.12;      // m/s
	real reboundSlow = 7000.0;
	real reboundFast = 2600.0;
	real reboundKnee = 0.10;

	real force(real vel) const {
		if (vel >= 0.0) {
			return vel <= bumpKnee ? bumpSlow * vel
								   : bumpSlow * bumpKnee + bumpFast * (vel - bumpKnee);
		}
		const real v = -vel;
		const real f = v <= reboundKnee ? reboundSlow * v
										: reboundSlow * reboundKnee + reboundFast * (v - reboundKnee);
		return -f;
	}
};

struct SuspensionConfig {
	// Strut top attachment in body frame (+X fwd, +Y left, +Z up), metres.
	Vec3 hardpoint{1.35, 0.78, 0.10};

	real restLength = 0.32;   // strut length at zero compression (full droop)
	real maxTravel = 0.16;    // usable travel before the bump stop is fully stacked
	real springRate = 90000.0; // N/m
	real preload = 0.0;        // N of spring force already present at zero travel

	// Progressive bump stop engaging over the last `bumpStopGap` of travel.
	real bumpStopGap = 0.035;
	real bumpStopRate = 900000.0;
	// Droop stop, resisting the wheel dropping off the bottom of its travel.
	real droopStopRate = 300000.0;

	DamperCurve damper;

	// Anti-roll bar rate for this axle, N/m of differential travel. Set on both
	// corners of the axle; the solver reads it from the left corner.
	real antiRollRate = 22000.0;

	// Alignment. Camber gain is per metre of compression, negative meaning the
	// wheel gains negative camber as it compresses — the usual double-wishbone sign.
	real staticCamber = -3.5 * DEG2RAD;
	real camberGain = -0.45;
	real staticToe = 0.10 * DEG2RAD; // + is toe-in on the left wheel
	real bumpSteer = 0.0;            // rad per metre of compression

	// Which side of the car: +1 left, -1 right. Mirrors toe and camber signs.
	real side = 1.0;

	bool steerable = false;
	real steerGain = 1.0;   // fraction of the rack angle this corner receives
	bool driven = false;
	// Per-corner scale on the brake torque this axle already gets from the bias
	// setting. 1.0 is the symmetric default; it exists for asymmetric setups.
	real brakeShare = 1.0;
	real handbrakeShare = 0.0; // fraction of total handbrake torque

	// Unsprung corner.
	real wheelRadius = 0.33;
	real wheelInertia = 1.35; // kg.m^2 including brake disc and hub
	// Carried for the setup sheet and for the planned unsprung-mass model; the
	// current solver treats the whole corner as sprung.
	real unsprungMass = 38.0; // kg
};

// Spring + bump/droop stop force for a given compression, N along the strut.
inline real springForce(const SuspensionConfig &s, real compression) {
	real f = s.preload + s.springRate * compression;

	const real bumpStart = s.maxTravel - s.bumpStopGap;
	if (compression > bumpStart) {
		const real into = compression - bumpStart;
		// Quadratic rise: a bump stop gets dramatically stiffer as it is crushed.
		f += s.bumpStopRate * into * into / std::max(s.bumpStopGap, 1e-4);
	}
	if (compression < 0.0) {
		// Below zero the wheel is hanging past full droop; the strut top-out pulls
		// it back rather than letting the ray drift.
		f += s.droopStopRate * compression;
	}
	return f;
}

} // namespace kv
