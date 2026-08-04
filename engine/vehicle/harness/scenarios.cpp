#include "scenarios.h"

#include "kv/ground.h"
#include "kv/tire.h"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace kvh {

using namespace kv;

// -----------------------------------------------------------------------------
// Small utilities
// -----------------------------------------------------------------------------

void ScenarioResult::add(const std::string &label, real value, const char *unit, int decimals) {
	std::ostringstream ss;
	ss << std::fixed << std::setprecision(decimals) << value;
	if (unit && *unit) ss << ' ' << unit;
	metrics.push_back({label, ss.str()});
}

void ScenarioResult::addText(const std::string &label, const std::string &value) {
	metrics.push_back({label, value});
}

namespace {

class Csv {
public:
	explicit Csv(const std::string &path) {
		if (!path.empty()) {
			file_.open(path);
			open_ = file_.is_open();
		}
	}

	bool active() const { return open_; }

	void header(const std::vector<std::string> &columns) {
		if (!open_) return;
		for (size_t i = 0; i < columns.size(); ++i) file_ << (i ? "," : "") << columns[i];
		file_ << '\n';
	}

	void row(const std::vector<real> &values) {
		if (!open_) return;
		file_ << std::fixed << std::setprecision(6);
		for (size_t i = 0; i < values.size(); ++i) file_ << (i ? "," : "") << values[i];
		file_ << '\n';
	}

private:
	std::ofstream file_;
	bool open_ = false;
};

const std::vector<std::string> &standardColumns() {
	static const std::vector<std::string> cols{
			"t", "x", "y", "z", "speed_kph", "g_long", "g_lat", "yaw_rate", "body_slip_deg",
			"rpm", "gear", "throttle", "brake", "steer_deg", "ride_front", "ride_rear",
			"Fz_fl", "Fz_fr", "Fz_rl", "Fz_rr", "sr_fl", "sr_fr", "sr_rl", "sr_rr",
			"sa_fl_deg", "sa_fr_deg", "sa_rl_deg", "sa_rr_deg", "util_fl", "util_fr",
			"util_rl", "util_rr"};
	return cols;
}

void logRow(Csv &csv, const Vehicle &car, const DriverInput &in) {
	if (!csv.active()) return;
	const Telemetry t = car.telemetry();
	const VehicleState &s = car.state();
	csv.row({t.time, s.position.x, s.position.y, s.position.z, t.speedKph, t.gLong, t.gLat,
			 t.yawRate, t.bodySlip * RAD2DEG, t.rpm, static_cast<real>(t.gear), in.throttle,
			 in.brake, t.steerAngle * RAD2DEG, t.rideHeightFront, t.rideHeightRear,
			 t.wheelLoad[FL], t.wheelLoad[FR], t.wheelLoad[RL], t.wheelLoad[RR],
			 t.wheelSlipRatio[FL], t.wheelSlipRatio[FR], t.wheelSlipRatio[RL], t.wheelSlipRatio[RR],
			 t.wheelSlipAngle[FL] * RAD2DEG, t.wheelSlipAngle[FR] * RAD2DEG,
			 t.wheelSlipAngle[RL] * RAD2DEG, t.wheelSlipAngle[RR] * RAD2DEG,
			 t.wheelUtilisation[FL], t.wheelUtilisation[FR], t.wheelUtilisation[RL],
			 t.wheelUtilisation[RR]});
}

// Proportional-integral controller with clamping and integral anti-windup, used
// by the scenarios that need a synthetic driver.
struct Pi {
	real kp = 1.0;
	real ki = 0.0;
	real integral = 0.0;
	real minOut = -1.0;
	real maxOut = 1.0;

	real update(real error, real dt) {
		const real unclamped = kp * error + ki * (integral + error * dt);
		const real out = clampr(unclamped, minOut, maxOut);
		// Only accumulate while the output is inside its limits.
		if (out == unclamped) integral += error * dt;
		return out;
	}
	void reset() { integral = 0.0; }
};

// Picks the gear whose engine speed at `speed` sits in the usable band.
int selectGear(const PowertrainConfig &pt, real speed, real wheelRadius) {
	const real wheelOmega = speed / std::max(wheelRadius, 0.05);
	const real upper = pt.engine.limiterRpm * 0.92;
	const real lower = pt.engine.idleRpm * 1.6;
	int best = 1;
	for (int g = pt.topGear(); g >= 1; --g) {
		const real rpm = std::fabs(pt.totalRatio(g)) * wheelOmega * 60.0 / (2.0 * PI);
		if (rpm <= upper) {
			best = g;
			if (rpm >= lower) return g;
		}
	}
	return best;
}

// Places the car already travelling, with wheels and engine spun up to match, so
// a scenario measures the manoeuvre rather than the launch that precedes it.
void launchRolling(Vehicle &car, const GroundProvider &ground, const Vec3 &position, real heading,
				   real speed) {
	car.reset(position, heading, ground);
	VehicleState &s = car.mutableState();

	const Basis b = s.orientation.toBasis();
	s.velocity = b.forward() * speed;

	real radius = 0.33;
	for (int i = 0; i < WHEEL_COUNT; ++i) {
		radius = car.state().wheels[i].effRadius;
		s.wheels[i].omega = speed / std::max(radius, 0.05);
	}

	const int gear = selectGear(car.config().powertrain, speed, radius);
	s.powertrain.gearbox.gear = gear;
	s.powertrain.gearbox.pendingGear = gear;
	s.powertrain.gearbox.shiftTimer = 0.0;
	// Sync the crank to the driveline so the clutch is not asked to absorb a step.
	s.powertrain.engine.omega = std::fabs(car.config().powertrain.totalRatio(gear)) * speed /
								std::max(radius, 0.05);
}

real defaultDuration(const ScenarioOptions &o, real fallback) {
	return o.duration > 0.0 ? o.duration : fallback;
}

real defaultSpeed(const ScenarioOptions &o, real fallback) {
	return o.speed > 0.0 ? o.speed : fallback;
}

// Linear least-squares slope of y against x.
real fitSlope(const std::vector<real> &x, const std::vector<real> &y) {
	const size_t n = std::min(x.size(), y.size());
	if (n < 2) return 0.0;
	real sx = 0, sy = 0, sxx = 0, sxy = 0;
	for (size_t i = 0; i < n; ++i) {
		sx += x[i]; sy += y[i]; sxx += x[i] * x[i]; sxy += x[i] * y[i];
	}
	const real denom = n * sxx - sx * sx;
	if (std::fabs(denom) < 1e-12) return 0.0;
	return (n * sxy - sx * sy) / denom;
}

// -----------------------------------------------------------------------------
// Scenario: setup summary
// -----------------------------------------------------------------------------

ScenarioResult runSetup(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "setup";

	FlatGround ground(0.0, 0.0, opts.surfaceMu);
	Vehicle car;
	car.configure(cfg);
	car.reset(Vec3{0, 0, 0}, 0.0, ground);

	const VehicleState &s = car.state();
	real total = 0.0;
	for (int i = 0; i < WHEEL_COUNT; ++i) total += s.wheels[i].Fz;

	const real front = s.wheels[FL].Fz + s.wheels[FR].Fz;
	r.addText("name", cfg.name);
	r.add("mass", cfg.mass, "kg", 1);
	r.add("static load total", total, "N", 1);
	r.add("weight distribution front", total > 0.0 ? front / total * 100.0 : 0.0, "%", 2);
	r.add("wheelbase", cfg.steering.wheelbase, "m", 3);
	r.add("track", cfg.steering.trackWidth, "m", 3);

	for (int i = 0; i < WHEEL_COUNT; ++i) {
		static const char *names[] = {"FL", "FR", "RL", "RR"};
		r.add(std::string("static load ") + names[i], s.wheels[i].Fz, "N", 1);
		r.add(std::string("static travel ") + names[i], s.wheels[i].compression * 1000.0, "mm", 2);
		r.add(std::string("spring rate ") + names[i], cfg.corners[i].springRate / 1000.0, "kN/m", 2);
	}

	// Ride frequency from the settled corner load and its spring, the number a
	// setup sheet actually quotes.
	for (int axle = 0; axle < 2; ++axle) {
		const int idx = axle == 0 ? FL : RL;
		const real cornerMass = s.wheels[idx].Fz / GRAVITY;
		const real freq = cornerMass > 1.0
								  ? std::sqrt(cfg.corners[idx].springRate / cornerMass) / (2.0 * PI)
								  : 0.0;
		r.add(axle == 0 ? "ride frequency front" : "ride frequency rear", freq, "Hz", 2);
	}

	const real peakPower = [&] {
		real best = 0.0;
		const Curve &c = cfg.powertrain.engine.torqueCurve;
		for (const Curve::Point &p : c.points) best = std::max(best, p.y * p.x * 2.0 * PI / 60.0);
		return best;
	}();
	r.add("peak torque", cfg.powertrain.engine.torqueCurve.maxY(), "Nm", 1);
	r.add("peak power", peakPower / 1000.0, "kW", 1);
	r.add("power to weight", peakPower / 1000.0 / cfg.mass * 1000.0, "kW/tonne", 1);

	const real downforce200 = [&] {
		const real v = 200.0 / 3.6;
		return 0.5 * cfg.aero.airDensity * v * v * (cfg.aero.frontLiftArea + cfg.aero.rearLiftArea);
	}();
	r.add("downforce at 200 kph", downforce200 / GRAVITY, "kg", 1);
	r.add("drag at 200 kph",
		  0.5 * cfg.aero.airDensity * sqr(200.0 / 3.6) * cfg.aero.dragArea, "N", 1);

	r.ok = !car.diverged();
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: tire curves
// -----------------------------------------------------------------------------

ScenarioResult runTireCurve(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "tirecurve";

	const TireCoeffs &t = cfg.tires[RL];
	Csv csv(opts.csvPath);
	csv.header({"Fz", "kappa", "Fx", "alpha_deg", "Fy", "mu_x", "mu_y"});

	const real loads[] = {0.5, 1.0, 1.5, 2.0};
	real bestMuX = 0.0, bestMuY = 0.0;
	real peakKappa = 0.0, peakAlpha = 0.0;

	for (const real scale : loads) {
		const real Fz = t.FNOMIN * scale;
		real localBestX = 0.0, localBestY = 0.0;
		for (int i = -120; i <= 120; ++i) {
			const real kappa = i / 120.0 * 0.6;
			const real alpha = i / 120.0 * 25.0 * DEG2RAD;
			const real Fx = mfPureFx(t, Fz, kappa, 0.0, opts.surfaceMu);
			const real Fy = mfPureFy(t, Fz, alpha, 0.0, opts.surfaceMu);
			csv.row({Fz, kappa, Fx, alpha * RAD2DEG, Fy, Fx / Fz, Fy / Fz});
			localBestX = std::max(localBestX, std::fabs(Fx) / Fz);
			localBestY = std::max(localBestY, std::fabs(Fy) / Fz);
		}
		if (scale == 1.0) {
			bestMuX = localBestX;
			bestMuY = localBestY;
			peakKappa = mfPeakKappa(t, Fz, 0.0, opts.surfaceMu);
			peakAlpha = mfPeakAlpha(t, Fz, 0.0, opts.surfaceMu);
		}
		r.add("peak mu_y at " + std::to_string(static_cast<int>(scale * 100)) + "% load",
			  localBestY, "", 3);
	}

	r.add("peak mu_x at nominal load", bestMuX, "", 3);
	r.add("peak mu_y at nominal load", bestMuY, "", 3);
	r.add("slip ratio at peak", peakKappa, "", 4);
	r.add("slip angle at peak", peakAlpha * RAD2DEG, "deg", 2);
	r.add("nominal load", t.FNOMIN, "N", 0);

	// Load sensitivity: peak mu should fall as load rises. If it does not, the
	// car will not transfer weight correctly and every balance tool downstream
	// of this — springs, bars, diff — will be fighting the tire.
	const real muLow = [&] {
		real best = 0.0;
		for (int i = 0; i <= 120; ++i)
			best = std::max(best, mfPureFy(t, t.FNOMIN * 0.5, i / 120.0 * 25.0 * DEG2RAD, 0.0,
										   opts.surfaceMu) / (t.FNOMIN * 0.5));
		return best;
	}();
	const real muHigh = [&] {
		real best = 0.0;
		for (int i = 0; i <= 120; ++i)
			best = std::max(best, mfPureFy(t, t.FNOMIN * 2.0, i / 120.0 * 25.0 * DEG2RAD, 0.0,
										   opts.surfaceMu) / (t.FNOMIN * 2.0));
		return best;
	}();
	r.add("load sensitivity (mu at 2x / mu at 0.5x)", muLow > 0.0 ? muHigh / muLow : 0.0, "", 4);
	r.ok = muHigh < muLow;
	if (!r.ok) r.notes.push_back("peak mu does not fall with load; check PDY2/PDX2");
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: standing-start acceleration
// -----------------------------------------------------------------------------

ScenarioResult runAccel(const VehicleConfig &baseCfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "accel";

	VehicleConfig cfg = baseCfg;
	cfg.powertrain.autoShift = true;

	FlatGround ground(opts.slope, 0.0, opts.surfaceMu);
	Vehicle car;
	car.configure(cfg);
	car.reset(Vec3{0, 0, 0}, 0.0, ground);

	Csv csv(opts.csvPath);
	csv.header(standardColumns());

	const real duration = defaultDuration(opts, 45.0);
	const real dt = opts.frameDt;

	real t100 = -1.0, t200 = -1.0, t300 = -1.0;
	real quarterMileTime = -1.0, quarterMileSpeed = 0.0;
	real topSpeed = 0.0;
	real peakG = 0.0;
	const real startX = car.state().position.x;

	DriverInput in;
	in.throttle = 1.0;
	in.gear = 1;
	in.gearRequest = true;

	for (real time = 0.0; time < duration; time += dt) {
		car.step(in, ground, dt);
		in.gearRequest = false;
		logRow(csv, car, in);

		const Telemetry tel = car.telemetry();
		topSpeed = std::max(topSpeed, tel.speedKph);
		peakG = std::max(peakG, tel.gLong);

		if (t100 < 0.0 && tel.speedKph >= 100.0) t100 = tel.time;
		if (t200 < 0.0 && tel.speedKph >= 200.0) t200 = tel.time;
		if (t300 < 0.0 && tel.speedKph >= 300.0) t300 = tel.time;

		const real distance = car.state().position.x - startX;
		if (quarterMileTime < 0.0 && distance >= 402.336) {
			quarterMileTime = tel.time;
			quarterMileSpeed = tel.speedKph;
		}
		if (car.diverged()) break;
	}

	r.ok = !car.diverged();
	if (t100 > 0.0) r.add("0-100 kph", t100, "s", 2); else r.addText("0-100 kph", "not reached");
	if (t200 > 0.0) r.add("0-200 kph", t200, "s", 2); else r.addText("0-200 kph", "not reached");
	if (t300 > 0.0) r.add("0-300 kph", t300, "s", 2); else r.addText("0-300 kph", "not reached");
	if (quarterMileTime > 0.0) {
		r.add("quarter mile", quarterMileTime, "s", 2);
		r.add("trap speed", quarterMileSpeed, "kph", 1);
	} else {
		r.addText("quarter mile", "not reached");
	}
	r.add("top speed reached", topSpeed, "kph", 1);
	r.add("peak longitudinal g", peakG, "g", 3);
	r.add("final gear", static_cast<real>(car.telemetry().gear), "", 0);
	if (!r.ok) r.notes.push_back("solver diverged");
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: braking
// -----------------------------------------------------------------------------

ScenarioResult runBraking(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "braking";

	const real entrySpeed = defaultSpeed(opts, 100.0 / 3.6);
	FlatGround ground(opts.slope, 0.0, opts.surfaceMu);
	Vehicle car;
	car.configure(cfg);
	launchRolling(car, ground, Vec3{0, 0, 0}, 0.0, entrySpeed);

	Csv csv(opts.csvPath);
	csv.header(standardColumns());

	const real dt = opts.frameDt;
	DriverInput in;

	// A second of steady running so the tires and suspension are settled before
	// the pedal goes down; braking from a disturbed platform is not a measurement.
	Pi speedPi;
	speedPi.kp = 0.6;
	speedPi.ki = 0.4;
	for (real t = 0.0; t < 1.0; t += dt) {
		const real cmd = speedPi.update(entrySpeed - car.telemetry().speed, dt);
		in.throttle = clampr(cmd, 0.0, 1.0);
		in.brake = clampr(-cmd, 0.0, 1.0);
		car.step(in, ground, dt);
		logRow(csv, car, in);
	}

	const real startX = car.state().position.x;
	const real startTime = car.telemetry().time;
	const real startSpeed = car.telemetry().speed;

	in.throttle = 0.0;
	in.brake = 1.0;
	in.gear = 0;
	in.gearRequest = true;

	real peakDecel = 0.0;
	real stopTime = -1.0;
	real distance = 0.0;
	real minWheelSpeedRatio = 1.0;

	for (real t = 0.0; t < defaultDuration(opts, 12.0); t += dt) {
		car.step(in, ground, dt);
		in.gearRequest = false;
		logRow(csv, car, in);

		const Telemetry tel = car.telemetry();
		peakDecel = std::max(peakDecel, -tel.gLong);
		distance = car.state().position.x - startX;

		// How close the slowest wheel came to locking, i.e. whether ABS held it.
		// Only sampled while ABS is actually authorised to intervene; below its
		// cutout speed a locked wheel is the intended behaviour, not a fault.
		if (tel.speed > cfg.aids.absMinSpeed * 3.0) {
			for (int i = 0; i < WHEEL_COUNT; ++i) {
				const real rolling = tel.wheelOmega[i] * car.state().wheels[i].effRadius;
				minWheelSpeedRatio = std::min(minWheelSpeedRatio, rolling / tel.speed);
			}
		}

		if (tel.speed < 0.4) {
			stopTime = tel.time - startTime;
			break;
		}
		if (car.diverged()) break;
	}

	r.ok = !car.diverged() && stopTime > 0.0;
	r.add("entry speed", startSpeed * 3.6, "kph", 1);
	r.add("stopping distance", distance, "m", 2);
	if (stopTime > 0.0) r.add("stopping time", stopTime, "s", 2);
	else r.addText("stopping time", "did not stop");
	r.add("peak deceleration", peakDecel, "g", 3);
	r.add("average deceleration", distance > 0.1 ? sqr(startSpeed) / (2.0 * distance * GRAVITY) : 0.0,
		  "g", 3);
	r.add("min wheel speed / car speed", minWheelSpeedRatio, "", 3);
	if (minWheelSpeedRatio < 0.5) r.notes.push_back("a wheel came close to locking");
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: coastdown
// -----------------------------------------------------------------------------

ScenarioResult runCoastdown(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "coastdown";

	const real entrySpeed = defaultSpeed(opts, 250.0 / 3.6);
	FlatGround ground(0.0, 0.0, opts.surfaceMu);
	Vehicle car;
	car.configure(cfg);
	launchRolling(car, ground, Vec3{0, 0, 0}, 0.0, entrySpeed);

	Csv csv(opts.csvPath);
	csv.header(standardColumns());

	DriverInput in;
	in.gear = 0;
	in.gearRequest = true;
	in.clutch = 1.0;

	const real dt = opts.frameDt;
	real timeAt200 = -1.0, timeAt100 = -1.0;
	const real dragAtEntry = car.telemetry().drag;

	for (real t = 0.0; t < defaultDuration(opts, 90.0); t += dt) {
		car.step(in, ground, dt);
		in.gearRequest = false;
		logRow(csv, car, in);
		const Telemetry tel = car.telemetry();
		if (timeAt200 < 0.0 && tel.speedKph <= 200.0) timeAt200 = tel.time;
		if (timeAt100 < 0.0 && tel.speedKph <= 100.0) timeAt100 = tel.time;
		if (tel.speedKph < 30.0 || car.diverged()) break;
	}

	r.ok = !car.diverged();
	r.add("entry speed", entrySpeed * 3.6, "kph", 1);
	r.add("drag at entry", dragAtEntry, "N", 1);
	if (timeAt200 > 0.0 && timeAt100 > 0.0) r.add("200 to 100 kph", timeAt100 - timeAt200, "s", 2);
	else r.addText("200 to 100 kph", "not measured");
	r.add("final speed", car.telemetry().speedKph, "kph", 1);
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: constant-radius skidpad
// -----------------------------------------------------------------------------

ScenarioResult runSkidpad(const VehicleConfig &baseCfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "skidpad";

	VehicleConfig cfg = baseCfg;
	const real radius = std::max(opts.radius, 8.0);

	Csv csv(opts.csvPath);
	csv.header({"target_g", "speed_kph", "achieved_g", "steer_deg", "body_slip_deg", "yaw_rate",
				"understeer_rad_per_g", "held"});

	std::vector<real> lateralG;
	std::vector<real> steerAngles;
	real maxHeldG = 0.0;
	real maxHeldSpeed = 0.0;
	bool diverged = false;

	FlatGround ground(0.0, 0.0, opts.surfaceMu);

	for (int stepIndex = 1; stepIndex <= 18; ++stepIndex) {
		const real targetG = stepIndex * 0.15;
		const real speed = std::sqrt(targetG * GRAVITY * radius);
		if (speed > 110.0) break;

		Vehicle car;
		car.configure(cfg);
		// Start on the circle already travelling tangentially, turning left.
		launchRolling(car, ground, Vec3{radius, 0.0, 0.0}, PI * 0.5, speed);
		car.mutableState().angularVelocity.z = speed / radius;

		// Steer on radius error alone so the integrator has a single objective and
		// drives the car onto the exact circle; a rate term on how fast the radius
		// is changing supplies the damping that would otherwise make it hunt.
		Pi steerPi;
		steerPi.kp = 5.0;
		steerPi.ki = 2.5;
		Pi speedPi;
		speedPi.kp = 0.35;
		speedPi.ki = 0.30;

		DriverInput in;
		const real dt = opts.frameDt;
		const real settleTime = 20.0;
		const real sampleTime = 5.0;

		real sumG = 0.0, sumSteer = 0.0, sumSlip = 0.0, sumYaw = 0.0;
		int samples = 0;
		real radiusErrorPeak = 0.0;
		bool spun = false;

		// Geometric steer for this radius, so the controller only has to trim.
		const real feedForward = cfg.steering.wheelbase / radius / cfg.steering.maxAngle;

		for (real t = 0.0; t < settleTime + sampleTime; t += dt) {
			const Telemetry tel = car.telemetry();
			const Vec3 &p = car.state().position;

			const real currentRadius = std::sqrt(p.x * p.x + p.y * p.y);
			const real radiusError = (currentRadius - radius) / radius; // + = running wide
			const Vec3 radial = Vec3{p.x, p.y, 0.0}.normalized();
			const real radialSpeed = car.state().velocity.dot(radial); // + = drifting out

			in.steer = clampr(feedForward + steerPi.update(radiusError, dt) + 0.20 * radialSpeed,
							  -1.0, 1.0);

			const real throttleCmd = speedPi.update(speed - tel.speed, dt);
			in.throttle = clampr(throttleCmd, 0.0, 1.0);
			in.brake = clampr(-throttleCmd, 0.0, 1.0);

			car.step(in, ground, dt);
			if (car.diverged()) { diverged = true; break; }
			if (std::fabs(car.telemetry().bodySlip) > 45.0 * DEG2RAD) { spun = true; break; }

			if (t > settleTime) {
				const Telemetry s = car.telemetry();
				sumG += s.gLat;
				sumSteer += s.steerAngle;
				sumSlip += s.bodySlip;
				sumYaw += s.yawRate;
				++samples;
				radiusErrorPeak = std::max(radiusErrorPeak, std::fabs(radiusError));
			}
		}
		if (diverged) break;
		if (spun || samples == 0) {
			if (maxHeldG > 0.0) break;
			continue;
		}

		const real achievedG = sumG / samples;
		const real steerAngle = sumSteer / samples;
		const real bodySlip = sumSlip / samples;
		const real yawRate = sumYaw / samples;

		// Held means the controller kept the car on the circle. Once it cannot, the
		// tires are saturated and the previous point was the limit.
		const bool held = radiusErrorPeak < 0.03;

		// Understeer gradient: steer angle in excess of the pure geometric
		// (Ackermann) angle, per g of lateral acceleration. Positive = understeer.
		const real ackermannAngle = cfg.steering.wheelbase / radius;
		const real understeer =
				std::fabs(achievedG) > 0.05 ? (std::fabs(steerAngle) - ackermannAngle) / std::fabs(achievedG)
											: 0.0;

		csv.row({targetG, speed * 3.6, achievedG, steerAngle * RAD2DEG, bodySlip * RAD2DEG, yawRate,
				 understeer, held ? 1.0 : 0.0});

		if (held) {
			maxHeldG = std::max(maxHeldG, std::fabs(achievedG));
			maxHeldSpeed = std::max(maxHeldSpeed, speed * 3.6);
			// Only the linear range belongs in the gradient fit.
			if (std::fabs(achievedG) < 0.75) {
				lateralG.push_back(std::fabs(achievedG));
				steerAngles.push_back(std::fabs(steerAngle));
			}
		} else if (maxHeldG > 0.0) {
			break; // past the limit; nothing above this will hold either
		}
	}

	const real gradient = fitSlope(lateralG, steerAngles);
	r.ok = !diverged && maxHeldG > 0.2;
	r.add("radius", radius, "m", 1);
	r.add("max sustained lateral", maxHeldG, "g", 3);
	r.add("speed at limit", maxHeldSpeed, "kph", 1);
	r.add("understeer gradient", gradient * RAD2DEG, "deg/g", 3);
	r.addText("balance", gradient > 0.02 ? "understeer" : (gradient < -0.02 ? "oversteer" : "neutral"));
	if (diverged) r.notes.push_back("solver diverged");
	if (lateralG.size() < 2) r.notes.push_back("too few linear-range points to fit a gradient");
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: step steer (transient yaw response)
// -----------------------------------------------------------------------------

ScenarioResult runStepSteer(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "stepsteer";

	const real speed = defaultSpeed(opts, 40.0);
	FlatGround ground(0.0, 0.0, opts.surfaceMu);
	Vehicle car;
	car.configure(cfg);
	launchRolling(car, ground, Vec3{0, 0, 0}, 0.0, speed);

	Csv csv(opts.csvPath);
	csv.header(standardColumns());

	const real dt = opts.frameDt;
	Pi speedPi;
	speedPi.kp = 0.5;
	speedPi.ki = 0.35;

	DriverInput in;
	auto holdSpeed = [&] {
		const real cmd = speedPi.update(speed - car.telemetry().speed, dt);
		in.throttle = clampr(cmd, 0.0, 1.0);
		in.brake = clampr(-cmd, 0.0, 1.0);
	};

	for (real t = 0.0; t < 2.0; t += dt) {
		holdSpeed();
		car.step(in, ground, dt);
		logRow(csv, car, in);
	}

	const real stepTime = car.telemetry().time;
	in.steer = clampr(opts.steer, -1.0, 1.0);

	std::vector<real> yawTrace;
	std::vector<real> latTrace;
	real peakYaw = 0.0;
	real peakLat = 0.0;
	const real window = defaultDuration(opts, 4.0);

	for (real t = 0.0; t < window; t += dt) {
		holdSpeed();
		car.step(in, ground, dt);
		logRow(csv, car, in);
		const Telemetry tel = car.telemetry();
		yawTrace.push_back(tel.yawRate);
		latTrace.push_back(tel.gLat);
		peakYaw = std::max(peakYaw, std::fabs(tel.yawRate));
		peakLat = std::max(peakLat, std::fabs(tel.gLat));
		if (car.diverged()) break;
	}

	// Steady state is the mean of the last half second of the window.
	const size_t tail = std::min<size_t>(yawTrace.size(), static_cast<size_t>(0.5 / dt));
	real steadyYaw = 0.0;
	for (size_t i = yawTrace.size() - tail; i < yawTrace.size(); ++i) steadyYaw += yawTrace[i];
	steadyYaw = tail > 0 ? steadyYaw / tail : 0.0;

	// 10-90% rise time, and the overshoot past steady state that follows it.
	real riseStart = -1.0, riseEnd = -1.0;
	for (size_t i = 0; i < yawTrace.size(); ++i) {
		const real value = std::fabs(yawTrace[i]);
		const real target = std::fabs(steadyYaw);
		if (target < 1e-4) break;
		if (riseStart < 0.0 && value >= 0.1 * target) riseStart = i * dt;
		if (riseEnd < 0.0 && value >= 0.9 * target) { riseEnd = i * dt; break; }
	}

	const real overshoot =
			std::fabs(steadyYaw) > 1e-4 ? (peakYaw / std::fabs(steadyYaw) - 1.0) * 100.0 : 0.0;

	r.ok = !car.diverged() && std::fabs(steadyYaw) > 1e-4;
	r.add("speed", speed * 3.6, "kph", 1);
	r.add("step magnitude", car.state().steerRack * RAD2DEG, "deg", 2);
	r.add("steady yaw rate", steadyYaw, "rad/s", 4);
	r.add("peak yaw rate", peakYaw, "rad/s", 4);
	r.add("yaw overshoot", overshoot, "%", 1);
	if (riseStart >= 0.0 && riseEnd >= 0.0) r.add("yaw rise time (10-90%)", riseEnd - riseStart, "s", 3);
	else r.addText("yaw rise time (10-90%)", "not resolved");
	real steadyLat = 0.0;
	for (size_t i = latTrace.size() - tail; i < latTrace.size(); ++i) steadyLat += latTrace[i];
	steadyLat = tail > 0 ? steadyLat / tail : 0.0;

	r.add("steady lateral", std::fabs(steadyLat), "g", 3);
	r.add("peak lateral", peakLat, "g", 3);
	r.add("yaw rate gain", steadyYaw / std::max(std::fabs(car.state().steerRack), 1e-4), "1/s", 3);
	(void)stepTime;
	if (std::fabs(steadyLat) > 1.0) {
		r.notes.push_back("the step saturated the tires; rise time and overshoot only "
						  "describe the linear range, so use a smaller --steer");
	} else if (overshoot > 40.0) {
		r.notes.push_back("large yaw overshoot in the linear range; check rear damping "
						  "and the diff coast ramp");
	}
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: stability soak
// -----------------------------------------------------------------------------

ScenarioResult runSoak(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "soak";

	UndulatingGround ground(opts.bumpAmplitude, 14.0, 25.0, opts.surfaceMu);

	VehicleConfig autoCfg = cfg;
	autoCfg.powertrain.autoShift = true; // nobody is here to change gear
	Vehicle car;
	car.configure(autoCfg);
	car.reset(Vec3{0, 0, 0}, 0.0, ground);

	Csv csv(opts.csvPath);
	csv.header(standardColumns());

	Rng rng(opts.seed);
	DriverInput in;
	in.gear = 1;
	in.gearRequest = true;

	const real dt = opts.frameDt;
	const real duration = defaultDuration(opts, 120.0);

	real maxLoad = 0.0;
	real maxSpeed = 0.0;
	real maxYawRate = 0.0;
	int airborneFrames = 0;
	int totalFrames = 0;
	real holdTimer = 0.0;

	for (real t = 0.0; t < duration; t += dt) {
		// New random control targets a few times a second, held in between, so the
		// car sees step inputs rather than white noise.
		holdTimer -= dt;
		if (holdTimer <= 0.0) {
			holdTimer = rng.range(0.25, 1.4);
			in.throttle = rng.uniform() < 0.65 ? rng.range(0.3, 1.0) : 0.0;
			in.brake = rng.uniform() < 0.25 ? rng.range(0.2, 1.0) : 0.0;
			in.steer = rng.range(-1.0, 1.0);
			in.handbrake = rng.uniform() < 0.05 ? 1.0 : 0.0;
		}

		car.step(in, ground, dt);
		in.gearRequest = false;
		logRow(csv, car, in);
		++totalFrames;

		const Telemetry tel = car.telemetry();
		maxSpeed = std::max(maxSpeed, tel.speedKph);
		maxYawRate = std::max(maxYawRate, std::fabs(tel.yawRate));
		bool anyGrounded = false;
		for (int i = 0; i < WHEEL_COUNT; ++i) {
			maxLoad = std::max(maxLoad, tel.wheelLoad[i]);
			anyGrounded = anyGrounded || car.state().wheels[i].grounded;
		}
		if (!anyGrounded) ++airborneFrames;

		if (car.diverged()) break;
	}

	r.ok = !car.diverged();
	r.add("simulated", static_cast<real>(totalFrames) * dt, "s", 1);
	r.add("max speed", maxSpeed, "kph", 1);
	r.add("max wheel load", maxLoad, "N", 1);
	r.add("max yaw rate", maxYawRate, "rad/s", 3);
	r.add("fully airborne", totalFrames ? 100.0 * airborneFrames / totalFrames : 0.0, "%", 2);
	r.addText("state", car.diverged() ? "DIVERGED" : "finite throughout");
	if (car.diverged()) r.notes.push_back("solver produced a non-finite state");
	if (maxLoad > cfg.mass * GRAVITY * 4.0)
		r.notes.push_back("wheel load exceeded 4x static; bump stops may be too harsh");
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: hill hold
// -----------------------------------------------------------------------------

ScenarioResult runHillHold(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "hillhold";

	const real slope = opts.slope != 0.0 ? opts.slope : 12.0 * DEG2RAD;
	FlatGround ground(slope, 0.0, opts.surfaceMu);
	Vehicle car;
	car.configure(cfg);
	car.reset(Vec3{0, 0, 0}, 0.0, ground);

	Csv csv(opts.csvPath);
	csv.header(standardColumns());

	DriverInput in;
	in.brake = 1.0;
	in.handbrake = 1.0;

	const Vec3 start = car.state().position;
	const real dt = opts.frameDt;
	real maxSpeed = 0.0;

	for (real t = 0.0; t < defaultDuration(opts, 20.0); t += dt) {
		car.step(in, ground, dt);
		logRow(csv, car, in);
		maxSpeed = std::max(maxSpeed, car.telemetry().speed);
		if (car.diverged()) break;
	}

	const real drift = (car.state().position - start).length();
	r.ok = !car.diverged() && drift < 0.10;
	r.add("slope", slope * RAD2DEG, "deg", 2);
	r.add("drift over hold", drift * 1000.0, "mm", 1);
	r.add("peak speed while held", maxSpeed * 1000.0, "mm/s", 2);
	r.addText("verdict", r.ok ? "held" : "crept");
	if (!r.ok) r.notes.push_back("the car did not stay put on the brakes; check the tire "
								 "relaxation model and the brake anti-reversal clamp");
	return r;
}

// -----------------------------------------------------------------------------
// Scenario: determinism
// -----------------------------------------------------------------------------

ScenarioResult runDeterminism(const VehicleConfig &cfg, const ScenarioOptions &opts) {
	ScenarioResult r;
	r.name = "determinism";

	auto runOnce = [&](unsigned long long seed) {
		UndulatingGround ground(0.04, 12.0, 20.0, opts.surfaceMu);
		Vehicle car;
		VehicleConfig c = cfg;
		c.powertrain.autoShift = true;
		car.configure(c);
		car.reset(Vec3{0, 0, 0}, 0.0, ground);

		Rng rng(seed);
		DriverInput in;
		in.gear = 1;
		in.gearRequest = true;
		real hold = 0.0;
		const real dt = opts.frameDt;
		for (real t = 0.0; t < defaultDuration(opts, 25.0); t += dt) {
			hold -= dt;
			if (hold <= 0.0) {
				hold = rng.range(0.2, 1.0);
				in.throttle = rng.range(0.0, 1.0);
				in.brake = rng.uniform() < 0.2 ? rng.range(0.0, 1.0) : 0.0;
				in.steer = rng.range(-0.8, 0.8);
			}
			car.step(in, ground, dt);
			in.gearRequest = false;
		}
		return car.state();
	};

	const VehicleState a = runOnce(opts.seed);
	const VehicleState b = runOnce(opts.seed);

	const real positionDelta = (a.position - b.position).length();
	const real velocityDelta = (a.velocity - b.velocity).length();

	r.ok = positionDelta == 0.0 && velocityDelta == 0.0;
	r.add("position difference", positionDelta, "m", 12);
	r.add("velocity difference", velocityDelta, "m/s", 12);
	r.addText("verdict", r.ok ? "bit-identical" : "DIVERGED between runs");
	r.notes.push_back("determinism holds for one build; cross-platform bit equality is not claimed");
	return r;
}

const std::vector<ScenarioEntry> REGISTRY = {
		{"setup", "resolved setup summary: corner loads, ride frequencies, power", runSetup},
		{"tirecurve", "pure-slip Fx and Fy sweeps at four loads", runTireCurve},
		{"accel", "standing start: 0-100, quarter mile, top speed", runAccel},
		{"braking", "full-pedal stop from speed, with ABS behaviour", runBraking},
		{"coastdown", "neutral coastdown, validates drag and rolling resistance", runCoastdown},
		{"skidpad", "constant-radius sweep: peak lateral g and understeer gradient", runSkidpad},
		{"stepsteer", "transient yaw response: rise time, overshoot, gain", runStepSteer},
		{"hillhold", "car on the brakes on a slope; must not creep", runHillHold},
		{"soak", "long random-input run over rough ground; must stay finite", runSoak},
		{"determinism", "same seed twice; states must match exactly", runDeterminism},
};

} // namespace

const std::vector<ScenarioEntry> &scenarioRegistry() { return REGISTRY; }

const ScenarioEntry *findScenario(const std::string &name) {
	for (const ScenarioEntry &e : REGISTRY) {
		if (name == e.name) return &e;
	}
	return nullptr;
}

} // namespace kvh
