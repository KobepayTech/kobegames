#include "kv/aero.h"

#include <algorithm>

namespace kv {
namespace {

// Downforce multiplier from ride height. Closing the gap to the ground raises
// downforce up to the point where the floor stalls, after which it collapses —
// the mechanism behind porpoising and behind a car going light over a crest.
real groundEffect(const AeroConfig &cfg, real rideHeight) {
	const real href = std::max(cfg.refRideHeight, 1e-3);
	const real h = std::max(rideHeight, 0.0);
	if (h < cfg.stallHeight) {
		const real t = clampr(h / std::max(cfg.stallHeight, 1e-4), 0.0, 1.0);
		const real peak = 1.0 + cfg.heightSensitivity * (1.0 - cfg.stallHeight / href);
		return lerp(1.0, peak, t);
	}
	return clampr(1.0 + cfg.heightSensitivity * (1.0 - h / href), 0.15, 2.5);
}

} // namespace

AeroOutput aeroForces(const AeroConfig &cfg, const Vec3 &velocityBody, real rideHeightFront,
					  real rideHeightRear) {
	AeroOutput out;

	const real speedSq = velocityBody.lengthSq();
	if (speedSq < 1e-6) return out;

	const real q = 0.5 * cfg.airDensity * speedSq; // dynamic pressure

	// Drag opposes the airflow, not the car's nose: a car in a slide presents more
	// area and sheds speed faster, which is the correct behaviour.
	out.drag = q * cfg.dragArea;
	out.force = -velocityBody.normalized() * out.drag;

	// Downforce only responds to the component of airflow along the car.
	const real axial = std::fabs(velocityBody.x);
	const real qAxial = 0.5 * cfg.airDensity * axial * axial;
	const real slipAngle = std::atan2(std::fabs(velocityBody.y), std::max(axial, 1e-3));
	const real yawLoss = clampr(1.0 - cfg.yawSensitivity * (slipAngle / (PI * 0.5)), 0.0, 1.0);

	out.frontDownforce = qAxial * cfg.frontLiftArea * groundEffect(cfg, rideHeightFront) * yawLoss;
	out.rearDownforce = qAxial * cfg.rearLiftArea * groundEffect(cfg, rideHeightRear) * yawLoss;

	out.force.z -= out.frontDownforce + out.rearDownforce;

	// Downforce applied fore and aft of the CoG produces the aero pitch couple.
	// Positive pitch torque here is nose-down, so a front wing loads the nose.
	out.torque.y += out.frontDownforce * cfg.frontCopX + out.rearDownforce * cfg.rearCopX;

	// The drag vector acts at `copHeight` above the CoG. Its longitudinal part
	// pitches the nose up; its lateral part (present whenever the car is sliding)
	// adds a roll couple. No yaw term: the pressure centre is taken at the CoG in
	// plan view, so aerodynamic yaw stiffness is not modelled.
	const Vec3 r{0.0, 0.0, cfg.copHeight};
	out.torque.x += r.y * out.force.z - r.z * out.force.y;
	out.torque.y += r.z * out.force.x - r.x * out.force.z;

	return out;
}

} // namespace kv
