// Aerodynamics: drag plus front/rear downforce with a ride-height sensitivity.
//
// Front and rear are separate coefficients rather than one number and a balance,
// because that is how a wind tunnel reports it and how a race engineer changes it.
#pragma once

#include "kv/math.h"

namespace kv {

struct AeroConfig {
	real airDensity = 1.225;   // kg/m^3
	real dragArea = 1.05;      // Cd * A, m^2
	real frontLiftArea = 1.30; // Cl * A, m^2, positive means downforce
	real rearLiftArea = 2.05;

	// Longitudinal application points in body frame (m from CoG, + forward).
	real frontCopX = 1.30;
	real rearCopX = -1.45;
	real copHeight = 0.20;     // m above CoG; sets the aero pitch couple

	// Ground effect: downforce multiplier as ride height changes from nominal.
	// Below `stallHeight` the floor stalls and the multiplier falls away again.
	real refRideHeight = 0.060;  // m
	real heightSensitivity = 0.9; // fractional downforce change per unit h/href
	real stallHeight = 0.020;

	// Yaw sensitivity: downforce lost when the car is sideways.
	real yawSensitivity = 0.55; // fraction lost at 90 degrees of slip
};

struct AeroOutput {
	Vec3 force;   // body frame, N
	Vec3 torque;  // body frame, N.m
	real frontDownforce = 0.0;
	real rearDownforce = 0.0;
	real drag = 0.0;
};

// `velocityBody` is the CoG velocity in body frame; `rideHeightFront/Rear` are the
// current floor clearances in metres.
AeroOutput aeroForces(const AeroConfig &cfg, const Vec3 &velocityBody, real rideHeightFront,
					  real rideHeightRear);

} // namespace kv
