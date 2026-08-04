// kv-harness: run a vehicle setup through headless dynamics scenarios.
#include "scenarios.h"

#include "kv/config.h"

#include <cstring>
#include <iostream>
#include <string>
#include <vector>

using namespace kv;
using namespace kvh;

namespace {

void printUsage() {
	std::cout <<
			R"(kv-harness - headless vehicle dynamics test bench

usage:
  kv-harness <scenario> [options]
  kv-harness --list
  kv-harness --list-params

options:
  --car <path>          load a .car setup file (defaults to the built-in GT reference)
  --set key=value       override a parameter; repeatable, applied after --car
  --csv <path>          write the trace or sweep table to a CSV file
  --dt <seconds>        outer step, default 1/240
  --duration <seconds>  override the scenario's default run length
  --speed <m/s>         scenario entry or target speed
  --radius <m>          skidpad radius, default 45
  --steer <-1..1>       step-steer amplitude, default 0.08
  --slope <deg>         surface gradient for accel, braking and hillhold
  --mu <scale>          surface friction scale, default 1.0
  --bump <m>            soak surface bump amplitude, default 0.05
  --seed <n>            RNG seed for soak and determinism
  --all                 run every scenario in turn
  --quiet               print only the pass/fail line per scenario
)";
}

void printScenarios() {
	std::cout << "scenarios:\n";
	for (const ScenarioEntry &e : scenarioRegistry()) {
		std::cout << "  " << e.name;
		for (size_t i = std::strlen(e.name); i < 14; ++i) std::cout << ' ';
		std::cout << e.description << '\n';
	}
}

void report(const ScenarioResult &result, bool quiet) {
	std::cout << (result.ok ? "[ ok ] " : "[fail] ") << result.name << '\n';
	if (quiet) return;
	size_t width = 0;
	for (const Metric &m : result.metrics) width = std::max(width, m.label.size());
	for (const Metric &m : result.metrics) {
		std::cout << "       " << m.label;
		for (size_t i = m.label.size(); i < width; ++i) std::cout << ' ';
		std::cout << "  " << m.value << '\n';
	}
	for (const std::string &note : result.notes) std::cout << "       note: " << note << '\n';
	std::cout << '\n';
}

bool nextValue(int argc, char **argv, int &i, const char *flag, std::string &out) {
	if (i + 1 >= argc) {
		std::cerr << "error: " << flag << " needs a value\n";
		return false;
	}
	out = argv[++i];
	return true;
}

} // namespace

int main(int argc, char **argv) {
	if (argc < 2) {
		printUsage();
		return 1;
	}

	std::string scenarioName;
	std::string carPath;
	std::vector<std::string> overrides;
	ScenarioOptions opts;
	bool runAll = false;

	for (int i = 1; i < argc; ++i) {
		const std::string arg = argv[i];
		std::string value;

		if (arg == "--help" || arg == "-h") { printUsage(); return 0; }
		if (arg == "--list") { printScenarios(); return 0; }
		if (arg == "--list-params") {
			for (const std::string &k : vehicleParamKeys()) std::cout << k << '\n';
			return 0;
		}
		if (arg == "--all") { runAll = true; continue; }
		if (arg == "--quiet") { opts.quiet = true; continue; }

		if (arg == "--car") { if (!nextValue(argc, argv, i, "--car", carPath)) return 1; continue; }
		if (arg == "--set") {
			if (!nextValue(argc, argv, i, "--set", value)) return 1;
			overrides.push_back(value);
			continue;
		}
		if (arg == "--csv") { if (!nextValue(argc, argv, i, "--csv", opts.csvPath)) return 1; continue; }
		if (arg == "--dt") {
			if (!nextValue(argc, argv, i, "--dt", value)) return 1;
			opts.frameDt = std::stod(value);
			continue;
		}
		if (arg == "--duration") {
			if (!nextValue(argc, argv, i, "--duration", value)) return 1;
			opts.duration = std::stod(value);
			continue;
		}
		if (arg == "--speed") {
			if (!nextValue(argc, argv, i, "--speed", value)) return 1;
			opts.speed = std::stod(value);
			continue;
		}
		if (arg == "--radius") {
			if (!nextValue(argc, argv, i, "--radius", value)) return 1;
			opts.radius = std::stod(value);
			continue;
		}
		if (arg == "--steer") {
			if (!nextValue(argc, argv, i, "--steer", value)) return 1;
			opts.steer = std::stod(value);
			continue;
		}
		if (arg == "--slope") {
			if (!nextValue(argc, argv, i, "--slope", value)) return 1;
			opts.slope = std::stod(value) * DEG2RAD;
			continue;
		}
		if (arg == "--mu") {
			if (!nextValue(argc, argv, i, "--mu", value)) return 1;
			opts.surfaceMu = std::stod(value);
			continue;
		}
		if (arg == "--bump") {
			if (!nextValue(argc, argv, i, "--bump", value)) return 1;
			opts.bumpAmplitude = std::stod(value);
			continue;
		}
		if (arg == "--seed") {
			if (!nextValue(argc, argv, i, "--seed", value)) return 1;
			opts.seed = std::stoull(value);
			continue;
		}

		if (!arg.empty() && arg[0] == '-') {
			std::cerr << "error: unknown option '" << arg << "'\n";
			return 1;
		}
		scenarioName = arg;
	}

	if (opts.frameDt <= 0.0 || opts.frameDt > 0.1) {
		std::cerr << "error: --dt must be in (0, 0.1]\n";
		return 1;
	}

	VehicleConfig cfg = VehicleConfig::defaultGT();
	std::string error;
	if (!carPath.empty() && !loadVehicleConfig(carPath, cfg, error)) {
		std::cerr << "error: " << error << '\n';
		return 1;
	}
	if (!applyOverrides(cfg, overrides, error)) {
		std::cerr << "error: " << error << '\n';
		return 1;
	}

	if (runAll) {
		int failures = 0;
		for (const ScenarioEntry &e : scenarioRegistry()) {
			ScenarioOptions local = opts;
			local.csvPath.clear(); // one --csv path cannot serve ten scenarios
			const ScenarioResult result = e.run(cfg, local);
			report(result, opts.quiet);
			if (!result.ok) ++failures;
		}
		const size_t total = scenarioRegistry().size();
		if (failures) std::cout << failures << " of " << total << " scenarios failed\n";
		else std::cout << "all " << total << " scenarios ok\n";
		return failures ? 1 : 0;
	}

	if (scenarioName.empty()) {
		std::cerr << "error: no scenario given\n\n";
		printScenarios();
		return 1;
	}

	const ScenarioEntry *entry = findScenario(scenarioName);
	if (!entry) {
		std::cerr << "error: unknown scenario '" << scenarioName << "'\n\n";
		printScenarios();
		return 1;
	}

	const ScenarioResult result = entry->run(cfg, opts);
	report(result, opts.quiet);
	if (!opts.csvPath.empty()) std::cout << "trace written to " << opts.csvPath << '\n';
	return result.ok ? 0 : 1;
}
