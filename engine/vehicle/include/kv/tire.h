// Pacejka Magic Formula tire model with transient (relaxation-length) response.
//
// Pure-slip Fx0/Fy0 follow the MF 5.2 coefficient naming (PDX1, PKY2, ...) so a
// measured .tir dataset can be dropped in later without touching the equations.
// Combined slip uses the normalised-slip-vector method rather than MF's G-factor
// set: it needs no extra coefficients, produces a correct friction ellipse, and
// degrades gracefully instead of going non-physical when a coefficient is out of
// its fitted range. See docs/physics.md.
//
// Transient response is a contact-patch deflection model rather than a first-order
// lag on slip, which keeps it valid all the way down to zero forward speed — that
// is what lets a parked car sit still on a slope instead of creeping.
#pragma once

#include "kv/math.h"

namespace kv {

struct TireCoeffs {
	// Nominal load the coefficients were fitted at. Wheel radius is not repeated
	// here: SuspensionConfig::wheelRadius is the single source of truth for it.
	real FNOMIN = 4000.0;   // N
	// Sidewall rate. Currently used only to sink the effective rolling radius under
	// load; it becomes a real spring once each corner has an unsprung mass.
	real verticalStiffness = 250000.0; // N/m

	// Relaxation lengths (m). Longitudinal is normally the shorter of the two.
	real sigmaX = 0.20;
	real sigmaY = 0.45;
	// Carcass damping in parallel with the deflection spring, expressed per unit
	// of normalised load. Zero in steady state; only damps the transient.
	real carcassDampX = 250.0; // N/(m/s) at FNOMIN
	real carcassDampY = 250.0;

	// Rolling resistance: Mroll = Fz * (rr0 + rr1 * v + rr2 * v^2) * Re
	real rr0 = 0.012;
	real rr1 = 0.0;
	real rr2 = 1.0e-6;

	// --- Longitudinal pure slip ---
	real PCX1 = 1.65;
	real PDX1 = 1.30, PDX2 = -0.10, PDX3 = 0.0;
	real PEX1 = 0.20, PEX2 = 0.05, PEX3 = 0.0, PEX4 = 0.0;
	real PKX1 = 30.0, PKX2 = -0.5, PKX3 = 0.30;
	real PHX1 = 0.0, PHX2 = 0.0;
	real PVX1 = 0.0, PVX2 = 0.0;

	// --- Lateral pure slip ---
	real PCY1 = 1.40;
	real PDY1 = 1.25, PDY2 = -0.12, PDY3 = 0.50;
	// PEY3 makes the lateral curve asymmetric about zero slip even with no camber.
	// Left at zero so the default tire is symmetric; it exists for imported fits.
	real PEY1 = -1.0, PEY2 = -0.10, PEY3 = 0.0, PEY4 = 0.0;
	real PKY1 = 34.0, PKY2 = 2.2, PKY3 = 0.60;
	real PHY1 = 0.0, PHY2 = 0.0, PHY3 = 0.03;
	real PVY1 = 0.0, PVY2 = 0.0, PVY3 = 0.10, PVY4 = 0.0;

	// --- Aligning moment (simplified pneumatic trail) ---
	real trailNominal = 0.035; // m at zero slip, nominal load
	real trailLoadGain = 0.30; // trail growth with dfz
	real trailFalloff = 9.0;   // 1/rad; how fast trail collapses with slip angle

	// User scaling factors, the tuning knobs a handling designer actually turns.
	real LMUX = 1.0, LMUY = 1.0;
	real LKX = 1.0, LKY = 1.0;
	real LCX = 1.0, LCY = 1.0;
	real LEX = 1.0, LEY = 1.0;

	// Peak grip multiplier applied on top of surface mu; folded in by the caller
	// for tarmac/kerb/grass transitions.
	real gripScale = 1.0;
};

// Per-contact-patch transient state. Persists across steps.
struct TireState {
	real ux = 0.0; // longitudinal carcass deflection (m)
	real uy = 0.0; // lateral carcass deflection (m)

	void reset() { ux = uy = 0.0; }
};

struct TireInput {
	real Fz = 0.0;        // normal load (N), already clamped >= 0
	real Vcx = 0.0;       // contact patch longitudinal velocity (m/s, +forward)
	real Vcy = 0.0;       // contact patch lateral velocity (m/s, +left)
	real omega = 0.0;     // wheel spin rate (rad/s, + = rolling forward)
	real effRadius = 0.33;// effective rolling radius (m)
	real camber = 0.0;    // inclination angle (rad, ISO: + leans top to +Y)
	real surfaceMu = 1.0; // surface friction scale
	real dt = 0.001;
};

struct TireOutput {
	real Fx = 0.0;     // N, +forward, in wheel frame
	real Fy = 0.0;     // N, +left, in wheel frame
	real Mz = 0.0;     // N.m, self-aligning torque about +Z
	real Mroll = 0.0;  // N.m, rolling resistance opposing spin
	real kappa = 0.0;  // transient longitudinal slip ratio actually used
	real alpha = 0.0;  // transient slip angle actually used (rad)
	real utilisation = 0.0; // |F| / (mu*Fz), 1.0 == at the limit
};

// Steady-state pure-slip forces. Exposed for the tire-curve dump and for tests
// that check peak grip and load sensitivity directly.
real mfPureFx(const TireCoeffs &c, real Fz, real kappa, real camber, real mu);
real mfPureFy(const TireCoeffs &c, real Fz, real alpha, real camber, real mu);

// Slip values at which the pure-slip curves peak, for the given load. These set
// the normalisation of the combined-slip vector.
real mfPeakKappa(const TireCoeffs &c, real Fz, real camber, real mu);
real mfPeakAlpha(const TireCoeffs &c, real Fz, real camber, real mu);

// Advance the transient state by dt and return the resulting contact forces.
TireOutput tireSolve(const TireCoeffs &c, TireState &state, const TireInput &in);

} // namespace kv
