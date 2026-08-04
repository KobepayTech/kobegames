#include "kv/vehicle.h"

#include <algorithm>

namespace kv {
namespace {

constexpr real RAY_MARGIN = 0.02; // m of slack so a wheel at full droop still finds ground

bool axleIsFront(int i) { return i < 2; }

} // namespace

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

void VehicleConfig::buildSymmetricCorners(real wheelbase, real track, real frontWeightFraction) {
	steering.wheelbase = wheelbase;
	steering.trackWidth = track;

	const real frac = clampr(frontWeightFraction, 0.2, 0.8);
	// CoG sits at the origin of the body frame; the axles straddle it in the ratio
	// that produces the requested static weight distribution.
	const real frontX = wheelbase * (1.0 - frac);
	const real rearX = -wheelbase * frac;
	const real halfTrack = track * 0.5;

	// Ride frequencies, the parameter a vehicle dynamicist actually specifies.
	// A rear slightly stiffer than the front keeps the car from pitching into a
	// bobbing mode over undulations.
	const real freqFront = 3.15; // Hz
	const real freqRear = 3.45;

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		SuspensionConfig &s = corners[i];
		const bool front = axleIsFront(i);
		const bool left = (i == FL || i == RL);

		s.side = left ? 1.0 : -1.0;
		s.steerable = front;
		s.steerGain = front ? 1.0 : 0.0;

		const real axleFrac = front ? frac : (1.0 - frac);
		const real cornerMass = mass * axleFrac * 0.5;
		const real omegaN = 2.0 * PI * (front ? freqFront : freqRear);
		s.springRate = omegaN * omegaN * cornerMass;

		// Damping ratios: firm in bump for platform control, firmer still in
		// rebound so the car settles rather than rebounds off a kerb.
		const real cCritical = 2.0 * std::sqrt(s.springRate * cornerMass);
		s.damper.bumpSlow = 0.36 * cCritical;
		s.damper.bumpFast = 0.15 * cCritical;
		s.damper.reboundSlow = 0.60 * cCritical;
		s.damper.reboundFast = 0.23 * cCritical;
		s.damper.bumpKnee = 0.12;
		s.damper.reboundKnee = 0.10;

		s.antiRollRate = s.springRate * (front ? 0.38 : 0.30);
		s.restLength = 0.32;
		s.maxTravel = 0.14;
		s.preload = 0.0;

		s.staticCamber = front ? -3.6 * DEG2RAD : -2.4 * DEG2RAD;
		s.camberGain = front ? -0.55 : -0.40;
		s.staticToe = front ? -0.08 * DEG2RAD : 0.15 * DEG2RAD; // toe-out front, toe-in rear
		s.driven = false;

		s.wheelRadius = front ? 0.325 : 0.340;
		s.wheelInertia = front ? 1.25 : 1.45;
		s.unsprungMass = front ? 36.0 : 40.0;
		s.handbrakeShare = front ? 0.0 : 0.5;

		// Place the strut top so that at static ride height the body origin — which
		// is the centre of gravity — sits exactly `cogHeight` above the ground.
		// Without this the CoG height is an accident of the strut geometry, and it
		// is the single number that sets how much load the car transfers.
		const real staticTravel = cornerMass * GRAVITY / std::max(s.springRate, 1.0);
		s.hardpoint = Vec3{front ? frontX : rearX, s.side * halfTrack,
						   s.wheelRadius + s.restLength - staticTravel - cogHeight};
	}

	// Aero pressure centres follow the axles unless overridden afterwards.
	aero.frontCopX = frontX * 0.95;
	aero.rearCopX = rearX * 1.00;
}

VehicleConfig VehicleConfig::defaultGT() {
	VehicleConfig c;
	c.name = "gt-reference";
	c.mass = 1280.0;
	c.inertia = Vec3{620.0, 1720.0, 1900.0};
	c.cogHeight = 0.28;
	c.substepRate = 1000.0;

	c.buildSymmetricCorners(2.70, 1.62, 0.45);

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		TireCoeffs &t = c.tires[i];
		// Rear tires are wider, so they carry a higher nominal load and make a
		// little more peak grip.
		t.FNOMIN = axleIsFront(i) ? 3800.0 : 4400.0;
		t.PDY1 = axleIsFront(i) ? 1.24 : 1.28;
		t.PDX1 = axleIsFront(i) ? 1.28 : 1.34;
	}

	// Aero: roughly 520 kg of downforce at 200 km/h with a rear-biased balance.
	c.aero.dragArea = 1.05;
	c.aero.frontLiftArea = 1.05;
	c.aero.rearLiftArea = 1.65;
	c.aero.copHeight = 0.22;

	c.brakes.maxTorque = 8000.0;
	c.brakes.bias = 0.62;
	c.brakes.handbrakeTorque = 3200.0;

	c.steering.maxAngle = 30.0 * DEG2RAD;
	c.steering.ackermann = 0.65;

	EngineConfig &e = c.powertrain.engine;
	e.torqueCurve = Curve{};
	e.torqueCurve.add(1000, 320);
	e.torqueCurve.add(2000, 400);
	e.torqueCurve.add(3000, 450);
	e.torqueCurve.add(4000, 490);
	e.torqueCurve.add(5000, 510);
	e.torqueCurve.add(6000, 520);
	e.torqueCurve.add(6500, 515);
	e.torqueCurve.add(7000, 500);
	e.torqueCurve.add(7500, 470);
	e.torqueCurve.add(8000, 430);
	e.torqueCurve.add(8600, 370);
	e.idleRpm = 1150.0;
	e.limiterRpm = 8200.0;
	e.maxRpm = 8600.0;
	e.inertia = 0.24;

	c.powertrain.gearbox.forwardRatios = {2.90, 2.10, 1.65, 1.36, 1.10, 0.88};
	c.powertrain.gearbox.finalDrive = 3.90;
	c.powertrain.gearbox.shiftTime = 0.05;
	c.powertrain.layout = DriveLayout::RWD;
	c.powertrain.rearDiff.type = DiffConfig::Type::LSD;
	c.powertrain.rearDiff.preload = 80.0;
	c.powertrain.rearDiff.powerRamp = 0.45;
	c.powertrain.rearDiff.coastRamp = 0.25;
	c.powertrain.clutch.maxTorque = 1600.0;

	c.corners[RL].driven = true;
	c.corners[RR].driven = true;

	return c;
}

// -----------------------------------------------------------------------------
// Lifecycle
// -----------------------------------------------------------------------------

void Vehicle::configure(const VehicleConfig &cfg) {
	cfg_ = cfg;
	state_ = VehicleState{};
	aero_ = AeroOutput{};
	ptOut_ = PowertrainOutput{};
	time_ = 0.0;
	diverged_ = false;

	// A first estimate of static travel from the geometric weight split, replaced
	// by the measured value once reset() has settled the car.
	const real frontX = (cfg_.corners[FL].hardpoint.x + cfg_.corners[FR].hardpoint.x) * 0.5;
	const real rearX = (cfg_.corners[RL].hardpoint.x + cfg_.corners[RR].hardpoint.x) * 0.5;
	const real wheelbase = std::max(frontX - rearX, 0.5);
	const real frontFrac = clampr(-rearX / wheelbase, 0.1, 0.9);

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		const real frac = axleIsFront(i) ? frontFrac : (1.0 - frontFrac);
		const real load = cfg_.mass * GRAVITY * frac * 0.5;
		staticCompression_[i] = load / std::max(cfg_.corners[i].springRate, 1.0);
		state_.wheels[i].effRadius = cfg_.corners[i].wheelRadius;
		state_.wheels[i].compression = staticCompression_[i];
	}
	state_.powertrain.engine.omega = cfg_.powertrain.engine.idleRpm * 2.0 * PI / 60.0;
}

void Vehicle::reset(const Vec3 &position, real headingRad, const GroundProvider &ground) {
	configure(cfg_);

	state_.orientation = Quat::fromAxisAngle({0, 0, 1}, headingRad);
	state_.position = position;
	state_.velocity = Vec3{};
	state_.angularVelocity = Vec3{};
	state_.powertrain.gearbox.gear = 0;
	state_.powertrain.gearbox.pendingGear = 0;

	// Drop the car onto the surface: find the ground under the CoG and sit the
	// body at its nominal ride height above it.
	const GroundHit probe = ground.raycast(position + Vec3{0, 0, 5.0}, Vec3{0, 0, -1}, 50.0);
	if (probe.hit) {
		state_.position.z = probe.point.z + cfg_.corners[FL].restLength +
							cfg_.corners[FL].wheelRadius - staticCompression_[FL];
	}

	// Let the springs settle. The brakes go on for the same reason they would in
	// reality: with the wheels free, a limited-slip diff's preload has nothing to
	// react against and slowly winds the axle up against the tires.
	DriverInput idle;
	idle.brake = 1.0;
	idle.handbrake = 1.0;

	const real dt = 1.0 / std::max(cfg_.substepRate, 60.0);
	const int settleSteps = static_cast<int>(3.0 / dt);
	for (int i = 0; i < settleSteps; ++i) {
		substep(idle, ground, dt);
		// Bleed body motion so the settle converges instead of ringing at the ride
		// frequency for the whole window. Light enough that the car still has to
		// reach a real force balance rather than being frozen wherever it started.
		state_.velocity *= 0.995;
		state_.angularVelocity *= 0.995;
	}

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		if (state_.wheels[i].grounded) staticCompression_[i] = state_.wheels[i].compression;
		state_.wheels[i].tire.reset();
		state_.wheels[i].omega = 0.0;
	}
	state_.velocity = Vec3{};
	state_.angularVelocity = Vec3{};
	time_ = 0.0;
	diverged_ = false;
}

void Vehicle::step(const DriverInput &input, const GroundProvider &ground, real dt) {
	if (diverged_ || dt <= 0.0) return;

	const real maxStep = 1.0 / std::max(cfg_.substepRate, 60.0);
	// Cap the work done for one frame; a stalled frame must not turn into a
	// thousand-substep spiral that stalls the next one too.
	const real clamped = std::min(dt, 0.25);
	const int steps = std::max(1, static_cast<int>(std::ceil(clamped / maxStep)));
	const real h = clamped / steps;

	DriverInput in = input;
	for (int i = 0; i < steps; ++i) {
		substep(in, ground, h);
		// A gear request is an edge, not a level: consume it on the first substep
		// so one button press does not queue several shifts.
		in.gearRequest = false;
		if (diverged_) break;
	}
}

void Vehicle::substep(const DriverInput &input, const GroundProvider &ground, real dt) {
	updateSteering(input, dt);
	solveSuspension(ground, dt);
	solveTires(dt);
	solveDriveline(input, dt);
	integrateBody(dt);
	time_ += dt;

	if (!state_.position.finite() || !state_.velocity.finite() ||
		!state_.angularVelocity.finite() || !std::isfinite(state_.orientation.w)) {
		diverged_ = true;
	}
}

// -----------------------------------------------------------------------------
// Steering
// -----------------------------------------------------------------------------

void Vehicle::updateSteering(const DriverInput &input, real dt) {
	const SteeringConfig &st = cfg_.steering;

	const real speed = state_.velocity.length();
	const real reduction =
			clampr(st.speedReduction * (speed / std::max(st.speedReductionAt, 1.0)), 0.0,
				   clampr(st.speedReduction, 0.0, 0.9));
	const real maxAngle = st.maxAngle * (1.0 - reduction);

	const real target = clampr(input.steer, -1.0, 1.0) * maxAngle;
	const real maxDelta = st.rackSpeed * dt;
	state_.steerRack += clampr(target - state_.steerRack, -maxDelta, maxDelta);

	const real rack = state_.steerRack;
	const real absRack = std::fabs(rack);
	const real sign = sgn(rack);

	// Ackermann: the inside wheel turns more, because it traces a tighter arc
	// around the same centre.
	real inner = absRack;
	real outer = absRack;
	if (absRack > 1e-4 && st.ackermann > 0.0) {
		const real turnRadius = st.wheelbase / std::tan(absRack);
		const real halfTrack = st.trackWidth * 0.5;
		const real innerRadius = std::max(turnRadius - halfTrack, 0.2);
		const real outerRadius = turnRadius + halfTrack;
		inner = lerp(absRack, std::atan(st.wheelbase / innerRadius), st.ackermann);
		outer = lerp(absRack, std::atan(st.wheelbase / outerRadius), st.ackermann);
	}

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		const SuspensionConfig &s = cfg_.corners[i];
		WheelState &w = state_.wheels[i];

		real angle = 0.0;
		if (s.steerable && s.steerGain > 0.0) {
			// A positive rack is a left turn, so the left wheel is the inner one.
			const bool isInner = (sign > 0.0) == (s.side > 0.0);
			angle = sign * (isInner ? inner : outer) * s.steerGain;
		}
		// Toe-in points the wheel toward the car's centreline on both sides.
		angle += -s.side * (s.staticToe + s.bumpSteer * w.compression);
		w.steerAngle = angle;
	}
}

// -----------------------------------------------------------------------------
// Suspension
// -----------------------------------------------------------------------------

void Vehicle::solveSuspension(const GroundProvider &ground, real dt) {
	(void)dt;
	const Basis b = state_.orientation.toBasis();
	const Vec3 up = b.up();
	const Vec3 down = -up;
	const Vec3 omegaWorld = b.xform(state_.angularVelocity);

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		const SuspensionConfig &s = cfg_.corners[i];
		WheelState &w = state_.wheels[i];

		const Vec3 hardpoint = state_.position + b.xform(s.hardpoint);
		const Vec3 vHardpoint = state_.velocity + omegaWorld.cross(hardpoint - state_.position);
		// Rate at which the gap between strut top and ground is closing.
		w.compressionVel = vHardpoint.dot(down);

		const real rayLength = s.restLength + s.wheelRadius;
		const GroundHit hit = ground.raycast(hardpoint, down, rayLength + RAY_MARGIN);

		if (!hit.hit || hit.distance > rayLength) {
			w.grounded = false;
			w.compression = 0.0;
			w.Fz = 0.0;
			w.tireDeflection = 0.0;
			w.effRadius = s.wheelRadius;
			w.contactNormal = up;
			w.contactPoint = hardpoint + down * rayLength;
			continue;
		}

		w.grounded = true;
		w.contactPoint = hit.point;
		w.contactNormal = hit.normal;
		w.surfaceMu = hit.surfaceMu;

		// All of the corner's squash is taken by the spring. The sidewall is not
		// modelled as a second spring in series here: solving a massless series
		// spring quasi-statically is unstable whenever the strut plus anti-roll
		// bar is stiffer than the tire, which is exactly where a race setup lives,
		// and it shows up as a wheel lifting at a standstill. The physically right
		// fix is a real unsprung-mass state per corner rather than a stiffer
		// iteration; until then the sidewall contributes only to rolling radius.
		const real gap = rayLength - hit.distance;
		w.compression = clampr(gap, 0.0, s.maxTravel + s.bumpStopGap);
	}

	// Anti-roll bars couple the two corners of an axle. Read the rate from the
	// left corner so an axle has one bar, not two.
	real antiRoll[WHEEL_COUNT] = {0, 0, 0, 0};
	for (int axle = 0; axle < 2; ++axle) {
		const int l = axle == 0 ? FL : RL;
		const int r = axle == 0 ? FR : RR;
		const real rate = cfg_.corners[l].antiRollRate;
		// A bar with a wheel in the air has nothing to react against.
		if (rate <= 0.0 || !state_.wheels[l].grounded || !state_.wheels[r].grounded) continue;
		const real torsion = rate * (state_.wheels[l].compression - state_.wheels[r].compression);
		antiRoll[l] = torsion;
		antiRoll[r] = -torsion;
	}

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		const SuspensionConfig &s = cfg_.corners[i];
		WheelState &w = state_.wheels[i];
		if (!w.grounded) continue;

		const real force = springForce(s, w.compression) + s.damper.force(w.compressionVel) +
						   antiRoll[i];
		// A strut can push the body up but cannot pull the ground; once the load
		// reaches zero the wheel has lifted.
		w.Fz = std::max(force, 0.0);

		const real tireStiffness = std::max(cfg_.tires[i].verticalStiffness, 1.0);
		w.tireDeflection = clampr(w.Fz / tireStiffness, 0.0, 0.06);
		// Effective rolling radius sinks by roughly a third of the static
		// deflection, the usual radial-tire approximation.
		w.effRadius = std::max(s.wheelRadius - w.tireDeflection / 3.0, 0.05);

		if (w.Fz <= 0.0) w.grounded = false;
	}
}

// -----------------------------------------------------------------------------
// Tires
// -----------------------------------------------------------------------------

void Vehicle::solveTires(real dt) {
	const Basis b = state_.orientation.toBasis();
	const Vec3 omegaWorld = b.xform(state_.angularVelocity);

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		WheelState &w = state_.wheels[i];
		const SuspensionConfig &s = cfg_.corners[i];

		const real d = w.steerAngle;
		// Wheel plane in body coordinates: +X rotated toward +Y by the steer angle.
		const Vec3 fwdBody{std::cos(d), std::sin(d), 0.0};
		const Vec3 spinAxisBody{-std::sin(d), std::cos(d), 0.0};
		const Vec3 fwdWorld = b.xform(fwdBody);
		const Vec3 spinAxisWorld = b.xform(spinAxisBody);

		if (!w.grounded) {
			w.Fx = w.Fy = w.Mz = 0.0;
			w.slipRatio = w.slipAngle = 0.0;
			w.utilisation = 0.0;
			w.externalTorque = 0.0;
			w.forwardWorld = fwdWorld;
			w.lateralWorld = spinAxisWorld;
			TireInput idle;
			idle.dt = dt;
			tireSolve(cfg_.tires[i], w.tire, idle); // decays the carcass toward neutral
			continue;
		}

		const Vec3 n = w.contactNormal;
		Vec3 fwd = fwdWorld - n * fwdWorld.dot(n);
		if (fwd.lengthSq() < 1e-8) fwd = b.forward(); // degenerate only on a wall
		fwd = fwd.normalized();
		const Vec3 lat = n.cross(fwd); // right-handed: +Z x +X = +Y, so this is "left"

		w.forwardWorld = fwd;
		w.lateralWorld = lat;

		// Inclination against the contact plane, plus the alignment the suspension
		// geometry adds on top of it.
		const real geometric = -std::asin(clampr(spinAxisWorld.dot(n), -1.0, 1.0));
		w.camber = geometric + s.side * (s.staticCamber + s.camberGain * w.compression);

		const Vec3 r = w.contactPoint - state_.position;
		const Vec3 vContact = state_.velocity + omegaWorld.cross(r);

		TireInput ti;
		ti.Fz = w.Fz;
		ti.Vcx = vContact.dot(fwd);
		ti.Vcy = vContact.dot(lat);
		ti.omega = w.omega;
		ti.effRadius = w.effRadius;
		ti.camber = w.camber;
		ti.surfaceMu = w.surfaceMu;
		ti.dt = dt;

		const TireOutput to = tireSolve(cfg_.tires[i], w.tire, ti);
		w.Fx = to.Fx;
		w.Fy = to.Fy;
		w.Mz = to.Mz;
		w.slipRatio = to.kappa;
		w.slipAngle = to.alpha;
		w.utilisation = to.utilisation;
		// Reaction on the wheel: traction at the contact patch slows the wheel down.
		w.externalTorque = -to.Fx * w.effRadius + to.Mroll;
	}
}

// -----------------------------------------------------------------------------
// Driveline, brakes and driver aids
// -----------------------------------------------------------------------------

void Vehicle::solveDriveline(const DriverInput &input, real dt) {
	const DriverAids &aids = cfg_.aids;
	const real speed = state_.velocity.length();

	// --- Traction control --------------------------------------------------------
	real throttle = clampr(input.throttle, 0.0, 1.0);
	if (aids.tractionControl) {
		real worstSlip = 0.0;
		for (int i = 0; i < WHEEL_COUNT; ++i) {
			if (cfg_.corners[i].driven) worstSlip = std::max(worstSlip, state_.wheels[i].slipRatio);
		}
		const real excess = std::max(worstSlip - aids.tcTargetSlip, 0.0);
		const real desired = clampr(1.0 - excess * 6.0, 0.0, 1.0);
		state_.tcAuthority += (desired - state_.tcAuthority) * clampr(aids.tcRate * dt, 0.0, 1.0);
		throttle *= clampr(state_.tcAuthority, 0.0, 1.0);
	} else {
		state_.tcAuthority = 1.0;
	}
	state_.throttleApplied = throttle;

	// --- ABS modulation ----------------------------------------------------------
	for (int i = 0; i < WHEEL_COUNT; ++i) {
		WheelState &w = state_.wheels[i];
		if (!aids.abs || speed < aids.absMinSpeed || input.brake <= 0.0) {
			w.absPressure = std::min(w.absPressure + aids.absApplyRate * dt, 1.0);
			if (!aids.abs) w.absPressure = 1.0;
			continue;
		}
		// Braking drives the slip ratio negative; the modulator holds it just short
		// of the peak of the mu-slip curve rather than letting the wheel lock.
		// Release is proportional to how far past target the wheel has gone, so a
		// small excursion gets a small correction instead of the whole line being
		// dumped and the wheel overshooting back the other way.
		const real lockSlip = -w.slipRatio;
		const real excess = lockSlip - aids.absTargetSlip;
		if (excess > 0.0) {
			const real severity = excess / std::max(aids.absTargetSlip, 1e-3);
			w.absPressure -= aids.absReleaseRate * std::min(severity, 3.0) * dt;
		} else {
			w.absPressure += aids.absApplyRate * dt;
		}
		w.absPressure = clampr(w.absPressure, clampr(aids.absMinPressure, 0.0, 1.0), 1.0);
	}

	// --- Brake torque ------------------------------------------------------------
	const real bias = clampr(cfg_.brakes.bias, 0.05, 0.95);
	for (int i = 0; i < WHEEL_COUNT; ++i) {
		WheelState &w = state_.wheels[i];
		const SuspensionConfig &s = cfg_.corners[i];
		const real axleShare = (axleIsFront(i) ? bias : (1.0 - bias)) * 0.5;
		w.brakeTorque = clampr(input.brake, 0.0, 1.0) * cfg_.brakes.maxTorque * axleShare *
								s.brakeShare * w.absPressure +
						clampr(input.handbrake, 0.0, 1.0) * cfg_.brakes.handbrakeTorque *
								s.handbrakeShare;
	}

	// --- Engine, clutch, gearbox, diffs -----------------------------------------
	DrivenWheel front[2];
	DrivenWheel rear[2];
	const int frontIdx[2] = {FL, FR};
	const int rearIdx[2] = {RL, RR};
	for (int k = 0; k < 2; ++k) {
		front[k].omega = state_.wheels[frontIdx[k]].omega;
		front[k].inertia = cfg_.corners[frontIdx[k]].wheelInertia;
		front[k].externalTorque = state_.wheels[frontIdx[k]].externalTorque;
		rear[k].omega = state_.wheels[rearIdx[k]].omega;
		rear[k].inertia = cfg_.corners[rearIdx[k]].wheelInertia;
		rear[k].externalTorque = state_.wheels[rearIdx[k]].externalTorque;
	}

	PowertrainInput pin;
	pin.throttle = throttle;
	pin.clutchPedal = clampr(input.clutch, 0.0, 1.0);
	pin.dt = dt;
	pin.requestedGear = input.gear;
	pin.gearRequestPending = input.gearRequest;

	ptOut_ = powertrainStep(cfg_.powertrain, state_.powertrain, pin, front, rear);

	for (int k = 0; k < 2; ++k) {
		state_.wheels[frontIdx[k]].driveTorque = front[k].driveTorque;
		state_.wheels[rearIdx[k]].driveTorque = rear[k].driveTorque;
	}

	// --- Wheel spin --------------------------------------------------------------
	for (int i = 0; i < WHEEL_COUNT; ++i) {
		WheelState &w = state_.wheels[i];
		const real inertia = std::max(cfg_.corners[i].wheelInertia, 1e-4);
		const real applied = w.driveTorque + w.externalTorque;

		real omega = w.omega + applied / inertia * dt;

		// Brakes are handled as a torque that cannot itself reverse the wheel.
		// Without this clamp a locked wheel chatters between forward and reverse
		// rotation once per step, and the tire model faithfully renders it as noise.
		const real brakeDelta = w.brakeTorque / inertia * dt;
		if (std::fabs(omega) <= brakeDelta) {
			const real residual = std::fabs(applied) - w.brakeTorque;
			omega = residual > 0.0 ? sgn(applied) * residual / inertia * dt : 0.0;
		} else {
			omega -= sgn(omega) * brakeDelta;
		}

		w.omega = std::isfinite(omega) ? omega : 0.0;
	}
}

// -----------------------------------------------------------------------------
// Rigid body
// -----------------------------------------------------------------------------

void Vehicle::integrateBody(real dt) {
	const Basis b = state_.orientation.toBasis();

	Vec3 forceWorld{0.0, 0.0, -cfg_.mass * GRAVITY};
	Vec3 torqueBody{};

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		const WheelState &w = state_.wheels[i];
		if (!w.grounded) continue;

		// Suspension load along the contact normal, tire forces in the contact plane.
		const Vec3 F = w.contactNormal * w.Fz + w.forwardWorld * w.Fx + w.lateralWorld * w.Fy;
		forceWorld += F;

		const Vec3 r = w.contactPoint - state_.position;
		torqueBody += b.xformInv(r.cross(F));
		torqueBody += b.xformInv(w.contactNormal * w.Mz);
	}

	// Ride heights are reported as changes from the settled attitude, which is what
	// a ride-height setting means and what the aero map is keyed on.
	auto axleRideHeight = [&](int l, int r) {
		const WheelState &wl = state_.wheels[l];
		const WheelState &wr = state_.wheels[r];
		real total = 0.0;
		int count = 0;
		if (wl.grounded) { total += staticCompression_[l] - wl.compression; ++count; }
		if (wr.grounded) { total += staticCompression_[r] - wr.compression; ++count; }
		const real delta = count > 0 ? total / count : 0.0;
		return std::max(cfg_.aero.refRideHeight + delta, 0.0);
	};

	const Vec3 velocityBody = b.xformInv(state_.velocity);
	aero_ = aeroForces(cfg_.aero, velocityBody, axleRideHeight(FL, FR), axleRideHeight(RL, RR));
	forceWorld += b.xform(aero_.force);
	torqueBody += aero_.torque;

	const Vec3 accelWorld = forceWorld / std::max(cfg_.mass, 1.0);
	state_.velocity += accelWorld * dt;
	state_.position += state_.velocity * dt;

	// Specific force, i.e. what an accelerometer bolted to the car would read.
	state_.accelerationBody = b.xformInv(accelWorld + Vec3{0.0, 0.0, GRAVITY});

	// Euler's equations about the principal axes: I*w' = tau - w x (I*w).
	const Vec3 I = cfg_.inertia;
	const Vec3 &omega = state_.angularVelocity;
	const Vec3 Iomega{I.x * omega.x, I.y * omega.y, I.z * omega.z};
	const Vec3 gyroscopic = omega.cross(Iomega);
	const Vec3 alpha{(torqueBody.x - gyroscopic.x) / std::max(I.x, 1e-3),
					 (torqueBody.y - gyroscopic.y) / std::max(I.y, 1e-3),
					 (torqueBody.z - gyroscopic.z) / std::max(I.z, 1e-3)};

	state_.angularVelocity += alpha * dt;
	state_.orientation = state_.orientation.integrated(state_.angularVelocity, dt);
}

// -----------------------------------------------------------------------------
// Telemetry
// -----------------------------------------------------------------------------

Telemetry Vehicle::telemetry() const {
	Telemetry t;
	const Basis b = state_.orientation.toBasis();
	const Vec3 vBody = b.xformInv(state_.velocity);

	t.time = time_;
	t.speed = state_.velocity.length();
	t.speedKph = t.speed * 3.6;
	t.gLong = state_.accelerationBody.x / GRAVITY;
	t.gLat = state_.accelerationBody.y / GRAVITY;
	t.gVert = state_.accelerationBody.z / GRAVITY;
	t.yawRate = state_.angularVelocity.z;
	t.bodySlip = std::atan2(vBody.y, guard(std::fabs(vBody.x), 0.1));
	t.rpm = ptOut_.engineRpm;
	t.gear = ptOut_.gear;
	t.engineTorque = ptOut_.engineTorque;
	t.clutchSlip = ptOut_.clutchSlip;
	t.drag = aero_.drag;
	t.downforce = aero_.frontDownforce + aero_.rearDownforce;
	t.steerAngle = state_.steerRack;
	t.steeringTorque = state_.wheels[FL].Mz + state_.wheels[FR].Mz;
	t.throttleApplied = state_.throttleApplied;
	t.tcAuthority = state_.tcAuthority;

	real frontDelta = 0.0, rearDelta = 0.0;
	for (int i = 0; i < WHEEL_COUNT; ++i) {
		const WheelState &w = state_.wheels[i];
		t.wheelLoad[i] = w.Fz;
		t.wheelSlipRatio[i] = w.slipRatio;
		t.wheelSlipAngle[i] = w.slipAngle;
		t.wheelOmega[i] = w.omega;
		t.wheelUtilisation[i] = w.utilisation;
		t.wheelCompression[i] = w.compression;
		const real delta = staticCompression_[i] - w.compression;
		if (axleIsFront(i)) frontDelta += delta * 0.5;
		else rearDelta += delta * 0.5;
	}
	t.rideHeightFront = std::max(cfg_.aero.refRideHeight + frontDelta, 0.0);
	t.rideHeightRear = std::max(cfg_.aero.refRideHeight + rearDelta, 0.0);
	return t;
}

} // namespace kv
