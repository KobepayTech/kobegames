// Text-format loader for vehicle setups.
//
// Every tunable is reachable by a dotted key, and the same setter backs both the
// file loader and the harness's `--set key=value` override. That is what makes a
// parameter sweep a shell loop instead of a recompile.
#pragma once

#include "kv/vehicle.h"

#include <string>
#include <vector>

namespace kv {

// Applies one `section.key = value` assignment. Returns false and fills `error`
// on an unknown key or an unparseable value.
bool setVehicleParam(VehicleConfig &cfg, const std::string &key, const std::string &value,
					 std::string &error);

// Parses a .car file. Geometry keys are applied first so that per-corner
// overrides written later in the file win over the symmetric layout they rebuild.
bool loadVehicleConfig(const std::string &path, VehicleConfig &cfg, std::string &error);

// Parses `key=value` strings from the command line, applied after the file.
bool applyOverrides(VehicleConfig &cfg, const std::vector<std::string> &assignments,
					std::string &error);

// Every key the loader understands, for `--list-params`.
std::vector<std::string> vehicleParamKeys();

} // namespace kv
