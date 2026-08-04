#include "kv/config.h"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace kv {
namespace {

std::string trim(const std::string &s) {
	const auto begin = s.find_first_not_of(" \t\r\n");
	if (begin == std::string::npos) return {};
	const auto end = s.find_last_not_of(" \t\r\n");
	return s.substr(begin, end - begin + 1);
}

std::string lower(std::string s) {
	std::transform(s.begin(), s.end(), s.begin(),
				   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return s;
}

bool parseReal(const std::string &text, real &out) {
	try {
		size_t consumed = 0;
		const real v = std::stod(text, &consumed);
		if (trim(text.substr(consumed)).empty()) {
			out = v;
			return true;
		}
	} catch (...) {
	}
	return false;
}

bool parseBool(const std::string &text, bool &out) {
	const std::string v = lower(trim(text));
	if (v == "1" || v == "true" || v == "yes" || v == "on") { out = true; return true; }
	if (v == "0" || v == "false" || v == "no" || v == "off") { out = false; return true; }
	return false;
}

std::vector<std::string> split(const std::string &text, char sep) {
	std::vector<std::string> parts;
	std::string item;
	std::istringstream stream(text);
	while (std::getline(stream, item, sep)) {
		const std::string t = trim(item);
		if (!t.empty()) parts.push_back(t);
	}
	return parts;
}

// "1000:320, 2000:400" -> a torque curve.
bool parseCurve(const std::string &text, Curve &out, std::string &error) {
	Curve curve;
	for (const std::string &pair : split(text, ',')) {
		const auto colon = pair.find(':');
		if (colon == std::string::npos) {
			error = "curve entry '" + pair + "' is not x:y";
			return false;
		}
		real x = 0.0, y = 0.0;
		if (!parseReal(trim(pair.substr(0, colon)), x) ||
			!parseReal(trim(pair.substr(colon + 1)), y)) {
			error = "curve entry '" + pair + "' has a non-numeric value";
			return false;
		}
		curve.add(x, y);
	}
	if (curve.empty()) {
		error = "curve is empty";
		return false;
	}
	out = curve;
	return true;
}

bool parseDiffType(const std::string &text, DiffConfig::Type &out) {
	const std::string v = lower(trim(text));
	if (v == "open") { out = DiffConfig::Type::Open; return true; }
	if (v == "lsd" || v == "clutch") { out = DiffConfig::Type::LSD; return true; }
	if (v == "spool" || v == "locked") { out = DiffConfig::Type::Spool; return true; }
	if (v == "viscous") { out = DiffConfig::Type::Viscous; return true; }
	return false;
}

// The key tables. Each entry names a field and how to reach it, which keeps the
// list of tunables in one place instead of scattered through a parser.
struct RealField {
	const char *key;
	real SuspensionConfig::*member;
	bool degrees;
};

const RealField SUSPENSION_FIELDS[] = {
		{"springRate", &SuspensionConfig::springRate, false},
		{"preload", &SuspensionConfig::preload, false},
		{"restLength", &SuspensionConfig::restLength, false},
		{"maxTravel", &SuspensionConfig::maxTravel, false},
		{"bumpStopGap", &SuspensionConfig::bumpStopGap, false},
		{"bumpStopRate", &SuspensionConfig::bumpStopRate, false},
		{"droopStopRate", &SuspensionConfig::droopStopRate, false},
		{"antiRoll", &SuspensionConfig::antiRollRate, false},
		{"camber", &SuspensionConfig::staticCamber, true},
		{"camberGain", &SuspensionConfig::camberGain, false},
		{"toe", &SuspensionConfig::staticToe, true},
		{"bumpSteer", &SuspensionConfig::bumpSteer, false},
		{"wheelRadius", &SuspensionConfig::wheelRadius, false},
		{"wheelInertia", &SuspensionConfig::wheelInertia, false},
		{"unsprungMass", &SuspensionConfig::unsprungMass, false},
		{"brakeShare", &SuspensionConfig::brakeShare, false},
		{"handbrakeShare", &SuspensionConfig::handbrakeShare, false},
};

struct DamperField {
	const char *key;
	real DamperCurve::*member;
};

const DamperField DAMPER_FIELDS[] = {
		{"bumpSlow", &DamperCurve::bumpSlow},   {"bumpFast", &DamperCurve::bumpFast},
		{"bumpKnee", &DamperCurve::bumpKnee},   {"reboundSlow", &DamperCurve::reboundSlow},
		{"reboundFast", &DamperCurve::reboundFast}, {"reboundKnee", &DamperCurve::reboundKnee},
};

struct TireField {
	const char *key;
	real TireCoeffs::*member;
};

const TireField TIRE_FIELDS[] = {
		{"FNOMIN", &TireCoeffs::FNOMIN},
		{"verticalStiffness", &TireCoeffs::verticalStiffness},
		{"sigmaX", &TireCoeffs::sigmaX},
		{"sigmaY", &TireCoeffs::sigmaY},
		{"carcassDampX", &TireCoeffs::carcassDampX},
		{"carcassDampY", &TireCoeffs::carcassDampY},
		{"rr0", &TireCoeffs::rr0},
		{"rr1", &TireCoeffs::rr1},
		{"rr2", &TireCoeffs::rr2},
		{"PCX1", &TireCoeffs::PCX1},
		{"PDX1", &TireCoeffs::PDX1},
		{"PDX2", &TireCoeffs::PDX2},
		{"PDX3", &TireCoeffs::PDX3},
		{"PEX1", &TireCoeffs::PEX1},
		{"PEX2", &TireCoeffs::PEX2},
		{"PEX3", &TireCoeffs::PEX3},
		{"PEX4", &TireCoeffs::PEX4},
		{"PKX1", &TireCoeffs::PKX1},
		{"PKX2", &TireCoeffs::PKX2},
		{"PKX3", &TireCoeffs::PKX3},
		{"PHX1", &TireCoeffs::PHX1},
		{"PHX2", &TireCoeffs::PHX2},
		{"PVX1", &TireCoeffs::PVX1},
		{"PVX2", &TireCoeffs::PVX2},
		{"PCY1", &TireCoeffs::PCY1},
		{"PDY1", &TireCoeffs::PDY1},
		{"PDY2", &TireCoeffs::PDY2},
		{"PDY3", &TireCoeffs::PDY3},
		{"PEY1", &TireCoeffs::PEY1},
		{"PEY2", &TireCoeffs::PEY2},
		{"PEY3", &TireCoeffs::PEY3},
		{"PEY4", &TireCoeffs::PEY4},
		{"PKY1", &TireCoeffs::PKY1},
		{"PKY2", &TireCoeffs::PKY2},
		{"PKY3", &TireCoeffs::PKY3},
		{"PHY1", &TireCoeffs::PHY1},
		{"PHY2", &TireCoeffs::PHY2},
		{"PHY3", &TireCoeffs::PHY3},
		{"PVY1", &TireCoeffs::PVY1},
		{"PVY2", &TireCoeffs::PVY2},
		{"PVY3", &TireCoeffs::PVY3},
		{"PVY4", &TireCoeffs::PVY4},
		{"trailNominal", &TireCoeffs::trailNominal},
		{"trailLoadGain", &TireCoeffs::trailLoadGain},
		{"trailFalloff", &TireCoeffs::trailFalloff},
		{"gripScale", &TireCoeffs::gripScale},
		{"LMUX", &TireCoeffs::LMUX},
		{"LMUY", &TireCoeffs::LMUY},
		{"LKX", &TireCoeffs::LKX},
		{"LKY", &TireCoeffs::LKY},
		{"LCX", &TireCoeffs::LCX},
		{"LCY", &TireCoeffs::LCY},
		{"LEX", &TireCoeffs::LEX},
		{"LEY", &TireCoeffs::LEY},
};

// Which corners a `front.` / `rear.` / `fl.` prefix selects.
bool resolveCorners(const std::string &axle, int (&out)[2], int &count) {
	count = 0;
	if (axle == "front") { out[count++] = FL; out[count++] = FR; return true; }
	if (axle == "rear") { out[count++] = RL; out[count++] = RR; return true; }
	if (axle == "fl") { out[count++] = FL; return true; }
	if (axle == "fr") { out[count++] = FR; return true; }
	if (axle == "rl") { out[count++] = RL; return true; }
	if (axle == "rr") { out[count++] = RR; return true; }
	return false;
}

bool startsWith(const std::string &s, const char *prefix) {
	const std::string p(prefix);
	return s.size() >= p.size() && s.compare(0, p.size(), p) == 0;
}

} // namespace

bool setVehicleParam(VehicleConfig &cfg, const std::string &rawKey, const std::string &rawValue,
					 std::string &error) {
	const std::string key = trim(rawKey);
	const std::string value = trim(rawValue);

	if (key == "name") {
		cfg.name = value;
		return true;
	}

	// --- Suspension and tire, addressed per axle or per corner -------------------
	const auto dot = key.find('.');
	if (dot != std::string::npos) {
		const std::string head = lower(key.substr(0, dot));
		const std::string tail = key.substr(dot + 1);
		const auto dot2 = tail.find('.');

		if ((head == "susp" || head == "tire" || head == "damper") && dot2 != std::string::npos) {
			const std::string axle = lower(tail.substr(0, dot2));
			const std::string field = tail.substr(dot2 + 1);
			int corners[2];
			int count = 0;
			if (!resolveCorners(axle, corners, count)) {
				error = "unknown axle or corner '" + axle + "'";
				return false;
			}
			real v = 0.0;
			if (!parseReal(value, v)) {
				error = "'" + value + "' is not a number";
				return false;
			}
			if (head == "susp") {
				for (const RealField &f : SUSPENSION_FIELDS) {
					if (field == f.key) {
						for (int i = 0; i < count; ++i)
							cfg.corners[corners[i]].*(f.member) = f.degrees ? v * DEG2RAD : v;
						return true;
					}
				}
			} else if (head == "damper") {
				for (const DamperField &f : DAMPER_FIELDS) {
					if (field == f.key) {
						for (int i = 0; i < count; ++i) cfg.corners[corners[i]].damper.*(f.member) = v;
						return true;
					}
				}
			} else {
				for (const TireField &f : TIRE_FIELDS) {
					if (field == f.key) {
						for (int i = 0; i < count; ++i) cfg.tires[corners[i]].*(f.member) = v;
						return true;
					}
				}
			}
			error = "unknown field '" + field + "' for '" + head + "'";
			return false;
		}
	}

	// --- Scalars -----------------------------------------------------------------
	real v = 0.0;
	bool b = false;
	const bool numeric = parseReal(value, v);

	auto num = [&](const char *name, real &target) {
		if (key != name) return false;
		if (!numeric) { error = "'" + value + "' is not a number"; return true; }
		target = v;
		return true;
	};
	auto deg = [&](const char *name, real &target) {
		if (key != name) return false;
		if (!numeric) { error = "'" + value + "' is not a number"; return true; }
		target = v * DEG2RAD;
		return true;
	};
	auto flag = [&](const char *name, bool &target) {
		if (key != name) return false;
		if (!parseBool(value, b)) { error = "'" + value + "' is not a boolean"; return true; }
		target = b;
		return true;
	};

	error.clear();
	const bool handled =
			num("mass", cfg.mass) || num("inertiaX", cfg.inertia.x) ||
			num("inertiaY", cfg.inertia.y) || num("inertiaZ", cfg.inertia.z) ||
			num("cogHeight", cfg.cogHeight) || num("substepRate", cfg.substepRate) ||

			num("aero.airDensity", cfg.aero.airDensity) || num("aero.dragArea", cfg.aero.dragArea) ||
			num("aero.frontLiftArea", cfg.aero.frontLiftArea) ||
			num("aero.rearLiftArea", cfg.aero.rearLiftArea) ||
			num("aero.frontCopX", cfg.aero.frontCopX) || num("aero.rearCopX", cfg.aero.rearCopX) ||
			num("aero.copHeight", cfg.aero.copHeight) ||
			num("aero.refRideHeight", cfg.aero.refRideHeight) ||
			num("aero.heightSensitivity", cfg.aero.heightSensitivity) ||
			num("aero.stallHeight", cfg.aero.stallHeight) ||
			num("aero.yawSensitivity", cfg.aero.yawSensitivity) ||

			num("brakes.maxTorque", cfg.brakes.maxTorque) || num("brakes.bias", cfg.brakes.bias) ||
			num("brakes.handbrakeTorque", cfg.brakes.handbrakeTorque) ||

			deg("steering.maxAngle", cfg.steering.maxAngle) ||
			num("steering.ackermann", cfg.steering.ackermann) ||
			num("steering.wheelbase", cfg.steering.wheelbase) ||
			num("steering.trackWidth", cfg.steering.trackWidth) ||
			num("steering.speedReduction", cfg.steering.speedReduction) ||
			num("steering.speedReductionAt", cfg.steering.speedReductionAt) ||
			num("steering.rackSpeed", cfg.steering.rackSpeed) ||

			flag("aids.abs", cfg.aids.abs) || num("aids.absTargetSlip", cfg.aids.absTargetSlip) ||
			num("aids.absReleaseRate", cfg.aids.absReleaseRate) ||
			num("aids.absApplyRate", cfg.aids.absApplyRate) ||
			num("aids.absMinPressure", cfg.aids.absMinPressure) ||
			num("aids.absMinSpeed", cfg.aids.absMinSpeed) ||
			flag("aids.tractionControl", cfg.aids.tractionControl) ||
			num("aids.tcTargetSlip", cfg.aids.tcTargetSlip) || num("aids.tcRate", cfg.aids.tcRate) ||

			num("engine.idleRpm", cfg.powertrain.engine.idleRpm) ||
			num("engine.limiterRpm", cfg.powertrain.engine.limiterRpm) ||
			num("engine.maxRpm", cfg.powertrain.engine.maxRpm) ||
			num("engine.stallRpm", cfg.powertrain.engine.stallRpm) ||
			num("engine.inertia", cfg.powertrain.engine.inertia) ||
			num("engine.frictionConst", cfg.powertrain.engine.frictionConst) ||
			num("engine.frictionLinear", cfg.powertrain.engine.frictionLinear) ||
			num("engine.limiterCutTime", cfg.powertrain.engine.limiterCutTime) ||

			num("clutch.maxTorque", cfg.powertrain.clutch.maxTorque) ||
			num("clutch.autoEngageRpm", cfg.powertrain.clutch.autoEngageRpm) ||
			num("clutch.autoReleaseRpm", cfg.powertrain.clutch.autoReleaseRpm) ||

			num("gearbox.reverseRatio", cfg.powertrain.gearbox.reverseRatio) ||
			num("gearbox.finalDrive", cfg.powertrain.gearbox.finalDrive) ||
			num("gearbox.inertia", cfg.powertrain.gearbox.inertia) ||
			num("gearbox.efficiency", cfg.powertrain.gearbox.efficiency) ||
			num("gearbox.shiftTime", cfg.powertrain.gearbox.shiftTime) ||

			flag("drive.autoClutch", cfg.powertrain.autoClutch) ||
			flag("drive.autoShift", cfg.powertrain.autoShift) ||
			num("drive.autoShiftUpRpm", cfg.powertrain.autoShiftUpRpm) ||
			num("drive.autoShiftDownRpm", cfg.powertrain.autoShiftDownRpm) ||
			num("drive.frontSplit", cfg.powertrain.frontTorqueSplit) ||

			num("diff.front.preload", cfg.powertrain.frontDiff.preload) ||
			num("diff.front.powerRamp", cfg.powertrain.frontDiff.powerRamp) ||
			num("diff.front.coastRamp", cfg.powertrain.frontDiff.coastRamp) ||
			num("diff.front.viscous", cfg.powertrain.frontDiff.viscousCoef) ||
			num("diff.front.friction", cfg.powertrain.frontDiff.friction) ||
			num("diff.rear.preload", cfg.powertrain.rearDiff.preload) ||
			num("diff.rear.powerRamp", cfg.powertrain.rearDiff.powerRamp) ||
			num("diff.rear.coastRamp", cfg.powertrain.rearDiff.coastRamp) ||
			num("diff.rear.viscous", cfg.powertrain.rearDiff.viscousCoef) ||
			num("diff.rear.friction", cfg.powertrain.rearDiff.friction);

	if (handled) return error.empty();

	// --- Structured values -------------------------------------------------------
	if (key == "engine.torque") return parseCurve(value, cfg.powertrain.engine.torqueCurve, error);

	if (key == "gearbox.ratios") {
		std::vector<real> ratios;
		for (const std::string &item : split(value, ',')) {
			real r = 0.0;
			if (!parseReal(item, r) || r <= 0.0) {
				error = "gear ratio '" + item + "' must be a positive number";
				return false;
			}
			ratios.push_back(r);
		}
		if (ratios.empty()) {
			error = "gearbox.ratios is empty";
			return false;
		}
		cfg.powertrain.gearbox.forwardRatios = ratios;
		return true;
	}

	if (key == "drive.layout") {
		const std::string v2 = lower(value);
		if (v2 == "rwd") cfg.powertrain.layout = DriveLayout::RWD;
		else if (v2 == "fwd") cfg.powertrain.layout = DriveLayout::FWD;
		else if (v2 == "awd" || v2 == "4wd") cfg.powertrain.layout = DriveLayout::AWD;
		else { error = "drive.layout must be rwd, fwd or awd"; return false; }

		const bool front = cfg.powertrain.layout != DriveLayout::RWD;
		const bool rear = cfg.powertrain.layout != DriveLayout::FWD;
		cfg.corners[FL].driven = cfg.corners[FR].driven = front;
		cfg.corners[RL].driven = cfg.corners[RR].driven = rear;
		return true;
	}

	if (key == "diff.front.type") {
		if (!parseDiffType(value, cfg.powertrain.frontDiff.type)) {
			error = "unknown differential type '" + value + "'";
			return false;
		}
		return true;
	}
	if (key == "diff.rear.type") {
		if (!parseDiffType(value, cfg.powertrain.rearDiff.type)) {
			error = "unknown differential type '" + value + "'";
			return false;
		}
		return true;
	}

	if (startsWith(key, "geometry.")) {
		error = "geometry keys are applied together; set wheelbase, track and frontWeight";
		return false;
	}

	error = "unknown parameter '" + key + "'";
	return false;
}

bool loadVehicleConfig(const std::string &path, VehicleConfig &cfg, std::string &error) {
	std::ifstream file(path);
	if (!file) {
		error = "cannot open '" + path + "'";
		return false;
	}

	std::vector<std::pair<std::string, std::string>> assignments;
	real wheelbase = 0.0, track = 0.0, frontWeight = 0.0;
	bool haveGeometry = false;

	std::string line;
	int lineNo = 0;
	while (std::getline(file, line)) {
		++lineNo;
		const auto hash = line.find('#');
		if (hash != std::string::npos) line = line.substr(0, hash);
		line = trim(line);
		if (line.empty()) continue;

		const auto eq = line.find('=');
		if (eq == std::string::npos) {
			error = path + ":" + std::to_string(lineNo) + ": expected key = value";
			return false;
		}
		const std::string key = trim(line.substr(0, eq));
		const std::string value = trim(line.substr(eq + 1));

		if (key == "geometry.wheelbase") { parseReal(value, wheelbase); haveGeometry = true; continue; }
		if (key == "geometry.track") { parseReal(value, track); haveGeometry = true; continue; }
		if (key == "geometry.frontWeight") { parseReal(value, frontWeight); haveGeometry = true; continue; }
		// Mass feeds the spring-rate calculation and cogHeight sets the strut top
		// height, so both have to be in place before the corners are rebuilt. They
		// are still queued below so the normal path applies them too.
		if (key == "mass") {
			real m = 0.0;
			if (parseReal(value, m)) cfg.mass = m;
		} else if (key == "cogHeight") {
			real h = 0.0;
			if (parseReal(value, h)) cfg.cogHeight = h;
		}
		assignments.emplace_back(key, value);
	}

	if (haveGeometry) {
		if (wheelbase <= 0.0 || track <= 0.0 || frontWeight <= 0.0) {
			error = path + ": geometry needs wheelbase, track and frontWeight together";
			return false;
		}
		cfg.buildSymmetricCorners(wheelbase, track, frontWeight);
	}

	for (const auto &kv : assignments) {
		std::string err;
		if (!setVehicleParam(cfg, kv.first, kv.second, err)) {
			error = path + ": " + err;
			return false;
		}
	}
	return true;
}

bool applyOverrides(VehicleConfig &cfg, const std::vector<std::string> &assignments,
					std::string &error) {
	for (const std::string &item : assignments) {
		const auto eq = item.find('=');
		if (eq == std::string::npos) {
			error = "override '" + item + "' is not key=value";
			return false;
		}
		if (!setVehicleParam(cfg, item.substr(0, eq), item.substr(eq + 1), error)) return false;
	}
	return true;
}

std::vector<std::string> vehicleParamKeys() {
	std::vector<std::string> keys{
			"name", "mass", "inertiaX", "inertiaY", "inertiaZ", "cogHeight", "substepRate",
			"geometry.wheelbase", "geometry.track", "geometry.frontWeight",
			"aero.airDensity", "aero.dragArea", "aero.frontLiftArea", "aero.rearLiftArea",
			"aero.frontCopX", "aero.rearCopX", "aero.copHeight", "aero.refRideHeight",
			"aero.heightSensitivity", "aero.stallHeight", "aero.yawSensitivity",
			"brakes.maxTorque", "brakes.bias", "brakes.handbrakeTorque",
			"steering.maxAngle", "steering.ackermann", "steering.wheelbase",
			"steering.trackWidth", "steering.speedReduction", "steering.speedReductionAt",
			"steering.rackSpeed",
			"aids.abs", "aids.absTargetSlip", "aids.absReleaseRate", "aids.absApplyRate",
			"aids.absMinPressure", "aids.absMinSpeed", "aids.tractionControl", "aids.tcTargetSlip", "aids.tcRate",
			"engine.torque", "engine.idleRpm", "engine.limiterRpm", "engine.maxRpm",
			"engine.stallRpm", "engine.inertia", "engine.frictionConst",
			"engine.frictionLinear", "engine.limiterCutTime",
			"clutch.maxTorque", "clutch.autoEngageRpm", "clutch.autoReleaseRpm",
			"gearbox.ratios", "gearbox.reverseRatio", "gearbox.finalDrive", "gearbox.inertia",
			"gearbox.efficiency", "gearbox.shiftTime",
			"drive.layout", "drive.frontSplit", "drive.autoClutch", "drive.autoShift",
			"drive.autoShiftUpRpm", "drive.autoShiftDownRpm",
			"diff.front.type", "diff.front.preload", "diff.front.powerRamp",
			"diff.front.coastRamp", "diff.front.viscous", "diff.front.friction",
			"diff.rear.type", "diff.rear.preload", "diff.rear.powerRamp",
			"diff.rear.coastRamp", "diff.rear.viscous", "diff.rear.friction",
	};

	// Per-axle and per-corner keys are generated so the list cannot drift from the
	// tables the setter actually uses.
	const char *scopes[] = {"front", "rear", "fl", "fr", "rl", "rr"};
	for (const char *scope : scopes) {
		for (const RealField &f : SUSPENSION_FIELDS)
			keys.push_back(std::string("susp.") + scope + "." + f.key);
		for (const DamperField &f : DAMPER_FIELDS)
			keys.push_back(std::string("damper.") + scope + "." + f.key);
		for (const TireField &f : TIRE_FIELDS)
			keys.push_back(std::string("tire.") + scope + "." + f.key);
	}
	return keys;
}

} // namespace kv
