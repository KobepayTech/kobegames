// Assertion suite for the vehicle core.
//
// These check properties that must hold for any sane setup — signs, symmetry,
// conservation, saturation — rather than specific lap-time numbers, so retuning
// the reference car does not turn the tests red.

#include "kv/config.h"
#include "kv/ground.h"
#include "kv/powertrain.h"
#include "kv/suspension.h"
#include "kv/tire.h"
#include "kv/vehicle.h"

#include <cmath>
#include <cstdio>
#include <string>

using namespace kv;

namespace {

int g_failures = 0;
int g_checks = 0;
const char *g_section = "";

void section(const char *name) {
	g_section = name;
	std::printf("\n-- %s\n", name);
}

void check(bool condition, const std::string &what) {
	++g_checks;
	if (condition) {
		std::printf("   ok   %s\n", what.c_str());
	} else {
		++g_failures;
		std::printf("   FAIL %s  [%s]\n", what.c_str(), g_section);
	}
}

void checkNear(real actual, real expected, real tolerance, const std::string &what) {
	const bool pass = std::fabs(actual - expected) <= tolerance;
	++g_checks;
	if (pass) {
		std::printf("   ok   %s (%.6g)\n", what.c_str(), actual);
	} else {
		++g_failures;
		std::printf("   FAIL %s: got %.6g, expected %.6g +/- %.3g  [%s]\n", what.c_str(), actual,
					expected, tolerance, g_section);
	}
}

// -----------------------------------------------------------------------------

void testMath() {
	section("math");

	const Quat q = Quat::fromEuler(0.3, -0.2, 1.1);
	const Basis b = q.toBasis();
	checkNear(b.col0.length(), 1.0, 1e-12, "basis column 0 is unit length");
	checkNear(b.col0.dot(b.col1), 0.0, 1e-12, "basis columns 0 and 1 are orthogonal");
	checkNear(b.col1.dot(b.col2), 0.0, 1e-12, "basis columns 1 and 2 are orthogonal");
	checkNear(b.col0.cross(b.col1).dot(b.col2), 1.0, 1e-12, "basis is right-handed");

	const Vec3 v{1.3, -2.7, 0.4};
	const Vec3 roundTrip = b.xformInv(b.xform(v));
	checkNear((roundTrip - v).length(), 0.0, 1e-12, "xform then xformInv is the identity");

	// A yaw-only rotation must leave +Z alone and take +X toward +Y.
	const Quat yaw = Quat::fromAxisAngle({0, 0, 1}, PI * 0.5);
	const Vec3 rotated = yaw.rotate({1, 0, 0});
	checkNear(rotated.y, 1.0, 1e-12, "90 degree yaw takes +X to +Y");
	checkNear(rotated.z, 0.0, 1e-12, "yaw leaves the Z component alone");

	// Integrating a constant body rate for a full turn returns to the start.
	Quat spin;
	const real dt = 1e-4;
	for (int i = 0; i < 20000; ++i) spin = spin.integrated({0, 0, PI}, dt);
	const Vec3 back = spin.rotate({1, 0, 0});
	checkNear(back.x, 1.0, 1e-3, "integrating one full revolution returns to identity");

	Curve c;
	c.add(1000, 300);
	c.add(2000, 400);
	checkNear(c.sample(1500), 350.0, 1e-9, "curve interpolates linearly");
	checkNear(c.sample(0), 300.0, 1e-9, "curve clamps below its first point");
	checkNear(c.sample(9999), 400.0, 1e-9, "curve clamps above its last point");

	Rng a(42), b2(42);
	check(a.next() == b2.next(), "the RNG is reproducible from a seed");
}

void testTire() {
	section("tire");

	TireCoeffs t;
	const real Fz = t.FNOMIN;

	check(mfPureFx(t, 0.0, 0.2, 0.0, 1.0) == 0.0, "an unloaded tire makes no longitudinal force");
	check(mfPureFy(t, 0.0, 0.2, 0.0, 1.0) == 0.0, "an unloaded tire makes no lateral force");
	checkNear(mfPureFx(t, Fz, 0.0, 0.0, 1.0), 0.0, 1.0, "zero slip ratio gives zero Fx");

	check(mfPureFx(t, Fz, 0.1, 0.0, 1.0) > 0.0, "positive slip ratio drives the car forward");
	check(mfPureFy(t, Fz, 0.1, 0.0, 1.0) > 0.0, "positive slip angle makes force toward +Y");
	checkNear(mfPureFy(t, Fz, -0.1, 0.0, 1.0), -mfPureFy(t, Fz, 0.1, 0.0, 1.0), 1.0,
			  "lateral force is odd in slip angle");

	// Peak grip should land near the D coefficient, which is what PDX1/PDY1 mean.
	real peakX = 0.0, peakY = 0.0;
	for (int i = 1; i <= 400; ++i) {
		peakX = std::max(peakX, mfPureFx(t, Fz, i / 400.0 * 0.5, 0.0, 1.0) / Fz);
		peakY = std::max(peakY, mfPureFy(t, Fz, i / 400.0 * 0.4, 0.0, 1.0) / Fz);
	}
	checkNear(peakX, t.PDX1, 0.05, "peak longitudinal mu matches PDX1");
	checkNear(peakY, t.PDY1, 0.05, "peak lateral mu matches PDY1");

	// The reported peak slip must actually be where the curve peaks.
	const real kPeak = mfPeakKappa(t, Fz, 0.0, 1.0);
	const real aPeak = mfPeakAlpha(t, Fz, 0.0, 1.0);
	check(mfPureFx(t, Fz, kPeak, 0.0, 1.0) >= mfPureFx(t, Fz, kPeak * 0.5, 0.0, 1.0),
		  "Fx at the reported peak beats half that slip");
	check(mfPureFx(t, Fz, kPeak, 0.0, 1.0) >= mfPureFx(t, Fz, kPeak * 2.0, 0.0, 1.0),
		  "Fx at the reported peak beats twice that slip");
	check(mfPureFy(t, Fz, aPeak, 0.0, 1.0) >= mfPureFy(t, Fz, aPeak * 0.5, 0.0, 1.0),
		  "Fy at the reported peak beats half that angle");
	check(mfPureFy(t, Fz, aPeak, 0.0, 1.0) >= mfPureFy(t, Fz, aPeak * 2.0, 0.0, 1.0),
		  "Fy at the reported peak beats twice that angle");
	check(kPeak > 0.02 && kPeak < 0.30, "peak slip ratio is in a plausible range");
	check(aPeak > 2.0 * DEG2RAD && aPeak < 15.0 * DEG2RAD,
		  "peak slip angle is in a plausible range");

	// Load sensitivity: a tire at double load must make less than double the force.
	const real forceNominal = mfPureFy(t, Fz, aPeak, 0.0, 1.0);
	const real forceDouble = mfPureFy(t, 2.0 * Fz, mfPeakAlpha(t, 2.0 * Fz, 0.0, 1.0), 0.0, 1.0);
	check(forceDouble < 2.0 * forceNominal, "peak grip falls with load");
	check(forceDouble > forceNominal, "peak force still rises with load");

	// Surface mu scales grip proportionally. Compared peak to peak, because a
	// lower-grip surface also peaks at a smaller slip angle.
	auto peakFy = [&](real mu) {
		real best = 0.0;
		for (int i = 1; i <= 600; ++i)
			best = std::max(best, mfPureFy(t, Fz, i / 600.0 * 0.4, 0.0, mu));
		return best;
	};
	checkNear(peakFy(0.5) / peakFy(1.0), 0.5, 0.02, "halving surface mu halves peak force");

	section("tire combined slip");
	{
		// Combined slip must stay inside the friction ellipse: asking for full
		// traction and full cornering at once cannot produce both.
		TireState state;
		TireInput in;
		in.Fz = Fz;
		in.Vcx = 30.0;
		in.dt = 1.0 / 1000.0;
		in.effRadius = 0.33;

		// Pure lateral: hold a steady slip angle by rolling free and sliding sideways.
		in.omega = in.Vcx / in.effRadius;
		in.Vcy = in.Vcx * std::tan(aPeak);
		TireOutput pureLat;
		for (int i = 0; i < 4000; ++i) pureLat = tireSolve(t, state, in);
		const real pureFy = std::fabs(pureLat.Fy);
		check(pureFy > 0.8 * t.PDY1 * Fz, "steady pure-lateral force reaches near peak");

		// Now add a large slip ratio on top and watch the lateral force give way.
		state.reset();
		in.omega = in.Vcx / in.effRadius * 1.3;
		TireOutput combined;
		for (int i = 0; i < 4000; ++i) combined = tireSolve(t, state, in);
		check(std::fabs(combined.Fy) < pureFy,
			  "adding wheelspin reduces the lateral force available");
		const real magnitude = std::sqrt(sqr(combined.Fx) + sqr(combined.Fy));
		check(magnitude < 1.25 * std::max(t.PDX1, t.PDY1) * Fz,
			  "combined force stays inside the friction circle");
		check(combined.Fx > 0.0, "spinning the wheel faster than the road drives forward");
	}

	section("tire transient");
	{
		// A step in slip angle must build force over roughly the relaxation length,
		// not instantly. That lag is what makes the car feel like it has tires.
		TireState state;
		TireInput in;
		in.Fz = Fz;
		in.Vcx = 20.0;
		in.effRadius = 0.33;
		in.omega = in.Vcx / in.effRadius;
		in.dt = 1.0 / 1000.0;
		in.Vcy = in.Vcx * std::tan(3.0 * DEG2RAD);

		const real firstStep = std::fabs(tireSolve(t, state, in).Fy);
		real settled = 0.0;
		for (int i = 0; i < 3000; ++i) settled = std::fabs(tireSolve(t, state, in).Fy);
		check(firstStep < 0.25 * settled, "lateral force lags a step input");
		check(settled > 0.0, "lateral force does eventually build");

		// Time to reach 63% of steady state should be about sigma/V.
		state.reset();
		const real expectedTau = t.sigmaY / in.Vcx;
		real elapsed = 0.0;
		for (int i = 0; i < 20000; ++i) {
			const real f = std::fabs(tireSolve(t, state, in).Fy);
			elapsed += in.dt;
			if (f >= 0.63 * settled) break;
		}
		checkNear(elapsed, expectedTau, expectedTau * 0.9, "relaxation time is near sigma/V");
	}

	section("tire at rest");
	{
		// A stationary, loaded wheel must not invent force out of nothing.
		TireState state;
		TireInput in;
		in.Fz = Fz;
		in.Vcx = 0.0;
		in.Vcy = 0.0;
		in.omega = 0.0;
		in.dt = 1.0 / 1000.0;
		TireOutput out;
		for (int i = 0; i < 5000; ++i) out = tireSolve(t, state, in);
		checkNear(out.Fx, 0.0, 1.0, "a parked wheel makes no longitudinal force");
		checkNear(out.Fy, 0.0, 1.0, "a parked wheel makes no lateral force");
	}
}

void testSuspension() {
	section("suspension");

	SuspensionConfig s;
	s.springRate = 100000.0;
	s.maxTravel = 0.15;
	s.bumpStopGap = 0.03;

	checkNear(springForce(s, 0.0), 0.0, 1e-9, "no force at zero compression");
	checkNear(springForce(s, 0.05), 5000.0, 1e-6, "linear rate below the bump stop");
	check(springForce(s, 0.149) > springForce(s, 0.13) + 100000.0 * 0.019,
		  "the bump stop adds force beyond the linear rate");
	check(springForce(s, -0.01) < 0.0, "the droop stop pulls back past full extension");

	DamperCurve d;
	check(d.force(0.5) > 0.0, "bump velocity gives a positive force");
	check(d.force(-0.5) < 0.0, "rebound velocity gives a negative force");
	checkNear(d.force(0.0), 0.0, 1e-12, "no damper force at zero velocity");
	check(std::fabs(d.force(-0.5)) > std::fabs(d.force(0.5)),
		  "rebound is stiffer than bump on the default curve");
	// Digressive: the slope above the knee is lower than below it.
	const real slopeBelow = d.force(d.bumpKnee) / d.bumpKnee;
	const real slopeAbove = (d.force(d.bumpKnee * 4.0) - d.force(d.bumpKnee)) / (d.bumpKnee * 3.0);
	check(slopeAbove < slopeBelow, "the damper is digressive above the knee");
}

void testPowertrain() {
	section("powertrain");

	PowertrainConfig cfg;
	cfg.engine.torqueCurve.add(1000, 300);
	cfg.engine.torqueCurve.add(6000, 400);

	const real omega6000 = 6000 * 2.0 * PI / 60.0;
	checkNear(engineTorqueAt(cfg.engine, omega6000, 1.0), 400.0, 1e-6,
			  "full throttle reproduces the measured curve");
	check(engineTorqueAt(cfg.engine, omega6000, 0.0) < 0.0, "closed throttle gives engine braking");
	check(engineTorqueAt(cfg.engine, omega6000, 0.5) <
				  engineTorqueAt(cfg.engine, omega6000, 1.0),
		  "torque rises with throttle");

	// A spool must equalise wheel speeds; an open diff must not.
	auto runDiff = [&](DiffConfig::Type type, real dragOnLeft) {
		PowertrainConfig c = cfg;
		c.rearDiff.type = type;
		c.rearDiff.preload = type == DiffConfig::Type::Open ? 0.0 : c.rearDiff.preload;
		c.rearDiff.friction = 0.0;
		PowertrainState state;
		state.engine.omega = 4000 * 2.0 * PI / 60.0;
		state.gearbox.gear = 3;

		DrivenWheel rear[2];
		rear[0].omega = rear[1].omega = 40.0;
		DrivenWheel front[2];

		PowertrainInput in;
		in.throttle = 1.0;
		in.dt = 1.0 / 1000.0;
		for (int i = 0; i < 2000; ++i) {
			rear[0].externalTorque = -dragOnLeft;
			rear[1].externalTorque = -400.0;
			powertrainStep(c, state, in, front, rear);
			rear[0].omega += (rear[0].driveTorque + rear[0].externalTorque) / rear[0].inertia * in.dt;
			rear[1].omega += (rear[1].driveTorque + rear[1].externalTorque) / rear[1].inertia * in.dt;
		}
		return std::fabs(rear[0].omega - rear[1].omega);
	};

	const real openSplit = runDiff(DiffConfig::Type::Open, 40.0);
	const real spoolSplit = runDiff(DiffConfig::Type::Spool, 40.0);
	const real lsdSplit = runDiff(DiffConfig::Type::LSD, 40.0);
	check(spoolSplit < 1e-3, "a spool holds both wheels at the same speed");
	check(openSplit > spoolSplit, "an open diff lets the wheels separate");
	check(lsdSplit < openSplit, "an LSD limits the speed difference an open diff allows");

	// Clutch: the engine and driveline should converge to the same speed once the
	// clutch has had time to lock.
	{
		PowertrainConfig c = cfg;
		PowertrainState state;
		state.engine.omega = 500.0;
		state.gearbox.gear = 4;

		DrivenWheel rear[2];
		rear[0].omega = rear[1].omega = 30.0;
		DrivenWheel front[2];

		PowertrainInput in;
		in.throttle = 0.3;
		in.dt = 1.0 / 1000.0;
		PowertrainOutput out;
		for (int i = 0; i < 4000; ++i) {
			rear[0].externalTorque = rear[1].externalTorque = -50.0;
			out = powertrainStep(c, state, in, front, rear);
			rear[0].omega += (rear[0].driveTorque + rear[0].externalTorque) / rear[0].inertia * in.dt;
			rear[1].omega += (rear[1].driveTorque + rear[1].externalTorque) / rear[1].inertia * in.dt;
		}
		const real ratio = c.totalRatio(4);
		const real drivelineOmega = ratio * (rear[0].omega + rear[1].omega) * 0.5;
		checkNear(out.engineRpm - drivelineOmega * 60.0 / (2.0 * PI), 0.0, 25.0,
				  "the clutch locks engine and driveline together");
	}

	// A gear change must cut torque for the configured shift time.
	{
		PowertrainConfig c = cfg;
		c.gearbox.shiftTime = 0.1;
		PowertrainState state;
		state.engine.omega = 500.0;
		state.gearbox.gear = 2;

		DrivenWheel rear[2];
		rear[0].omega = rear[1].omega = 40.0;
		DrivenWheel front[2];

		PowertrainInput in;
		in.throttle = 1.0;
		in.dt = 1.0 / 1000.0;
		in.requestedGear = 3;
		in.gearRequestPending = true;

		PowertrainOutput out = powertrainStep(c, state, in, front, rear);
		check(out.shifting, "requesting a gear starts a shift");
		checkNear(out.clutchTorque, 0.0, 1e-9, "torque is cut during the shift");

		in.gearRequestPending = false;
		for (int i = 0; i < 120; ++i) out = powertrainStep(c, state, in, front, rear);
		check(!out.shifting, "the shift completes");
		check(out.gear == 3, "the new gear is engaged");
	}
}

void testVehicleStatics() {
	section("vehicle statics");

	VehicleConfig cfg = VehicleConfig::defaultGT();
	FlatGround ground;
	Vehicle car;
	car.configure(cfg);
	car.reset(Vec3{0, 0, 0}, 0.0, ground);

	real total = 0.0;
	for (int i = 0; i < WHEEL_COUNT; ++i) total += car.state().wheels[i].Fz;
	checkNear(total, cfg.mass * GRAVITY, cfg.mass * GRAVITY * 0.02,
			  "static wheel loads carry the car's weight");

	const real front = car.state().wheels[FL].Fz + car.state().wheels[FR].Fz;
	checkNear(front / total, 0.45, 0.02, "static weight distribution matches the geometry");
	checkNear(car.state().wheels[FL].Fz, car.state().wheels[FR].Fz, 1.0,
			  "the car sits level side to side");

	// A parked car must stay parked, with and without the brakes.
	DriverInput idle;
	for (int i = 0; i < 600; ++i) car.step(idle, ground, 1.0 / 120.0);
	check(car.state().velocity.length() < 0.02, "a parked car does not creep on the flat");
	check(!car.diverged(), "the solver stays finite while parked");

	// And on a slope, held on the brakes.
	FlatGround hill(10.0 * DEG2RAD, 0.0, 1.0);
	Vehicle onHill;
	onHill.configure(cfg);
	onHill.reset(Vec3{0, 0, 0}, 0.0, hill);
	const Vec3 start = onHill.state().position;
	DriverInput braked;
	braked.brake = 1.0;
	braked.handbrake = 1.0;
	for (int i = 0; i < 1200; ++i) onHill.step(braked, hill, 1.0 / 120.0);
	check((onHill.state().position - start).length() < 0.10,
		  "a braked car holds station on a 10 degree slope");
}

void testVehicleDynamics() {
	section("vehicle dynamics");

	VehicleConfig cfg = VehicleConfig::defaultGT();
	FlatGround ground;

	// Steering left and steering right must mirror each other.
	auto steerRun = [&](real steer) {
		Vehicle car;
		car.configure(cfg);
		car.reset(Vec3{0, 0, 0}, 0.0, ground);
		VehicleState &s = car.mutableState();
		s.velocity = Vec3{35.0, 0, 0};
		for (int i = 0; i < WHEEL_COUNT; ++i) s.wheels[i].omega = 35.0 / s.wheels[i].effRadius;
		s.powertrain.gearbox.gear = 4;
		s.powertrain.engine.omega = std::fabs(cfg.powertrain.totalRatio(4)) * 35.0 / 0.33;

		DriverInput in;
		in.steer = steer;
		in.throttle = 0.2;
		for (int i = 0; i < 400; ++i) car.step(in, ground, 1.0 / 240.0);
		return car.telemetry();
	};

	const Telemetry left = steerRun(0.35);
	const Telemetry right = steerRun(-0.35);
	check(left.yawRate > 0.0, "steering left yaws the car to the left");
	check(right.yawRate < 0.0, "steering right yaws the car to the right");
	checkNear(left.yawRate, -right.yawRate, std::fabs(left.yawRate) * 0.03,
			  "left and right responses are mirror images");
	checkNear(left.gLat, -right.gLat, std::fabs(left.gLat) * 0.05,
			  "lateral acceleration mirrors too");

	// Load transfer: braking must move load onto the front axle.
	{
		Vehicle car;
		car.configure(cfg);
		car.reset(Vec3{0, 0, 0}, 0.0, ground);
		VehicleState &s = car.mutableState();
		s.velocity = Vec3{50.0, 0, 0};
		for (int i = 0; i < WHEEL_COUNT; ++i) s.wheels[i].omega = 50.0 / s.wheels[i].effRadius;

		const real frontStatic = car.state().wheels[FL].Fz + car.state().wheels[FR].Fz;
		DriverInput in;
		in.brake = 1.0;
		for (int i = 0; i < 60; ++i) car.step(in, ground, 1.0 / 240.0);
		const real frontBraking = car.state().wheels[FL].Fz + car.state().wheels[FR].Fz;
		check(frontBraking > frontStatic * 1.1, "braking transfers load to the front axle");
		check(car.telemetry().gLong < -0.5, "the car actually decelerates");
	}

	// Downforce must add load with speed.
	{
		auto loadAtSpeed = [&](real speed) {
			Vehicle car;
			car.configure(cfg);
			car.reset(Vec3{0, 0, 0}, 0.0, ground);
			VehicleState &s = car.mutableState();
			s.velocity = Vec3{speed, 0, 0};
			for (int i = 0; i < WHEEL_COUNT; ++i) s.wheels[i].omega = speed / s.wheels[i].effRadius;
			DriverInput in;
			for (int i = 0; i < 480; ++i) car.step(in, ground, 1.0 / 240.0);
			real total = 0.0;
			for (int i = 0; i < WHEEL_COUNT; ++i) total += car.state().wheels[i].Fz;
			return total;
		};
		const real slow = loadAtSpeed(10.0);
		const real fast = loadAtSpeed(70.0);
		check(fast > slow * 1.3, "downforce loads the tires at speed");
	}
}

void testStability() {
	section("stability");

	VehicleConfig cfg = VehicleConfig::defaultGT();
	cfg.powertrain.autoShift = true;
	UndulatingGround ground(0.06, 12.0, 20.0, 1.0);

	Vehicle car;
	car.configure(cfg);
	car.reset(Vec3{0, 0, 0}, 0.0, ground);

	Rng rng(7);
	DriverInput in;
	in.gear = 1;
	in.gearRequest = true;

	real hold = 0.0;
	const real dt = 1.0 / 120.0;
	for (int i = 0; i < 7200; ++i) { // 60 seconds
		hold -= dt;
		if (hold <= 0.0) {
			hold = rng.range(0.2, 1.2);
			in.throttle = rng.range(0.0, 1.0);
			in.brake = rng.uniform() < 0.25 ? rng.range(0.0, 1.0) : 0.0;
			in.steer = rng.range(-1.0, 1.0);
		}
		car.step(in, ground, dt);
		in.gearRequest = false;
		if (car.diverged()) break;
	}
	check(!car.diverged(), "60 seconds of random input over bumps stays finite");
	check(car.state().position.finite(), "position remains finite");
	check(std::fabs(car.state().angularVelocity.length()) < 100.0,
		  "angular velocity stays bounded");

	// Same seed, same result.
	auto snapshot = [&](unsigned long long seed) {
		Vehicle c2;
		c2.configure(cfg);
		UndulatingGround g2(0.06, 12.0, 20.0, 1.0);
		c2.reset(Vec3{0, 0, 0}, 0.0, g2);
		Rng r(seed);
		DriverInput input;
		input.gear = 1;
		input.gearRequest = true;
		real h = 0.0;
		for (int i = 0; i < 2400; ++i) {
			h -= dt;
			if (h <= 0.0) {
				h = r.range(0.2, 1.2);
				input.throttle = r.range(0.0, 1.0);
				input.steer = r.range(-1.0, 1.0);
			}
			c2.step(input, g2, dt);
			input.gearRequest = false;
		}
		return c2.state().position;
	};
	const Vec3 a = snapshot(99);
	const Vec3 b = snapshot(99);
	check((a - b).lengthSq() == 0.0, "identical seeds produce identical trajectories");
}

void testConfig() {
	section("config");

	VehicleConfig cfg = VehicleConfig::defaultGT();
	std::string err;

	check(setVehicleParam(cfg, "mass", "1400", err), "mass can be set");
	checkNear(cfg.mass, 1400.0, 1e-9, "mass took the new value");

	check(setVehicleParam(cfg, "susp.front.springRate", "150000", err),
		  "an axle-scoped suspension key can be set");
	checkNear(cfg.corners[FL].springRate, 150000.0, 1e-9, "front-left spring rate updated");
	checkNear(cfg.corners[FR].springRate, 150000.0, 1e-9, "front-right spring rate updated");
	check(cfg.corners[RL].springRate != 150000.0, "the rear axle was left alone");

	check(setVehicleParam(cfg, "susp.rl.camber", "-4.5", err), "a single corner can be addressed");
	checkNear(cfg.corners[RL].staticCamber, -4.5 * DEG2RAD, 1e-9, "camber is read in degrees");

	check(setVehicleParam(cfg, "tire.rear.PDY1", "1.55", err), "tire coefficients can be set");
	checkNear(cfg.tires[RR].PDY1, 1.55, 1e-9, "rear tire peak mu updated");

	check(setVehicleParam(cfg, "engine.torque", "1000:200, 5000:450", err),
		  "a torque curve parses");
	checkNear(cfg.powertrain.engine.torqueCurve.sample(3000), 325.0, 1e-6,
			  "the parsed curve interpolates");

	check(setVehicleParam(cfg, "gearbox.ratios", "3.1, 2.2, 1.7", err), "gear ratios parse");
	check(cfg.powertrain.gearbox.forwardRatios.size() == 3, "all three ratios were stored");

	check(setVehicleParam(cfg, "drive.layout", "awd", err), "the drive layout can be changed");
	check(cfg.corners[FL].driven && cfg.corners[RR].driven, "AWD marks all four corners driven");

	check(setVehicleParam(cfg, "diff.rear.type", "spool", err), "a diff type parses");
	check(cfg.powertrain.rearDiff.type == DiffConfig::Type::Spool, "the diff type was applied");

	check(!setVehicleParam(cfg, "nonsense.key", "1", err), "an unknown key is rejected");
	check(!err.empty(), "the rejection explains itself");
	check(!setVehicleParam(cfg, "mass", "heavy", err), "a non-numeric value is rejected");

	check(!vehicleParamKeys().empty(), "the parameter list is populated");
}

} // namespace

int main() {
	std::printf("kv_vehicle test suite\n");

	testMath();
	testTire();
	testSuspension();
	testPowertrain();
	testVehicleStatics();
	testVehicleDynamics();
	testStability();
	testConfig();

	std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}
