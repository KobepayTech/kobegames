// Headless test scenarios: the tuning loop for the vehicle core.
//
// Each scenario drives the car through a manoeuvre a vehicle dynamicist would
// recognise and prints the numbers that manoeuvre exists to measure, so a setup
// change can be judged against a figure instead of a feeling.
#pragma once

#include "kv/vehicle.h"

#include <string>
#include <vector>

namespace kvh {

struct ScenarioOptions {
	std::string csvPath;      // empty = no trace written
	kv::real frameDt = 1.0 / 240.0; // outer step; the core substeps internally
	kv::real duration = -1.0; // < 0 = scenario default
	kv::real speed = -1.0;    // m/s, meaning depends on the scenario
	kv::real radius = 45.0;   // m, skidpad
	// Step-steer amplitude. Small on purpose: rise time and overshoot only mean
	// anything while the tires are still in their linear range, and this car
	// saturates its front axle at around 3 degrees of lock at 40 m/s.
	kv::real steer = 0.08;
	kv::real slope = 0.0;     // rad, surface gradient for hill tests
	kv::real bumpAmplitude = 0.05; // m, soak surface
	kv::real surfaceMu = 1.0;
	unsigned long long seed = 1;
	bool quiet = false;
};

struct Metric {
	std::string label;
	std::string value;
};

struct ScenarioResult {
	bool ok = true;
	std::string name;
	std::vector<Metric> metrics;
	std::vector<std::string> notes;

	void add(const std::string &label, kv::real value, const char *unit = "", int decimals = 3);
	void addText(const std::string &label, const std::string &value);
};

using ScenarioFn = ScenarioResult (*)(const kv::VehicleConfig &, const ScenarioOptions &);

struct ScenarioEntry {
	const char *name;
	const char *description;
	ScenarioFn run;
};

const std::vector<ScenarioEntry> &scenarioRegistry();
const ScenarioEntry *findScenario(const std::string &name);

} // namespace kvh
