#include "kv/tire.h"

#include <algorithm>

namespace kv {
namespace {

// Intermediate MF terms for one axis, cached so combined slip does not recompute
// the whole coefficient chain twice.
struct MfBranch {
	real B = 0.0, C = 1.0, D = 0.0, E = 0.0, SH = 0.0, SV = 0.0;
};

real magicFormula(const MfBranch &m, real slip) {
	const real s = slip + m.SH;
	const real Bs = m.B * s;
	const real inner = Bs - m.E * (Bs - std::atan(Bs));
	return m.D * std::sin(m.C * std::atan(inner)) + m.SV;
}

// Argument `t = B*slip` at which D*sin(C*atan(t - E*(t - atan t))) peaks.
// Newton on  t - E*(t - atan t) = tan(pi/(2C)).
real peakArg(real C, real E) {
	const real Cc = clampr(C, 1.02, 1.98);
	const real target = std::tan(PI / (2.0 * Cc));
	const real Ec = clampr(E, -5.0, 0.999);
	real t = target;
	for (int i = 0; i < 6; ++i) {
		const real at = std::atan(t);
		const real f = t - Ec * (t - at) - target;
		const real df = 1.0 - Ec * (t * t) / (1.0 + t * t);
		if (std::fabs(df) < 1e-9) break;
		const real step = f / df;
		t -= step;
		if (std::fabs(step) < 1e-10) break;
	}
	return std::fabs(t) < 1e-6 ? target : std::fabs(t);
}

real normalisedLoadDelta(const TireCoeffs &c, real Fz) {
	const real Fz0 = std::max(c.FNOMIN, 1.0);
	return (Fz - Fz0) / Fz0;
}

MfBranch longitudinalBranch(const TireCoeffs &c, real Fz, real kappaSign, real camber, real mu) {
	const real dfz = normalisedLoadDelta(c, Fz);
	MfBranch m;
	m.C = c.PCX1 * c.LCX;
	const real muX = (c.PDX1 + c.PDX2 * dfz) * (1.0 - c.PDX3 * sqr(camber)) * c.LMUX * mu;
	m.D = std::max(muX, 0.0) * Fz;
	m.E = clampr((c.PEX1 + c.PEX2 * dfz + c.PEX3 * sqr(dfz)) * (1.0 - c.PEX4 * kappaSign) * c.LEX,
				 -10.0, 0.999);
	const real Kx = Fz * (c.PKX1 + c.PKX2 * dfz) * std::exp(c.PKX3 * dfz) * c.LKX;
	m.B = Kx / std::max(m.C * m.D, 1.0);
	m.SH = c.PHX1 + c.PHX2 * dfz;
	m.SV = Fz * (c.PVX1 + c.PVX2 * dfz) * c.LMUX;
	return m;
}

MfBranch lateralBranch(const TireCoeffs &c, real Fz, real alphaSign, real camber, real mu) {
	const real dfz = normalisedLoadDelta(c, Fz);
	const real Fz0 = std::max(c.FNOMIN, 1.0);
	MfBranch m;
	m.C = c.PCY1 * c.LCY;
	const real muY = (c.PDY1 + c.PDY2 * dfz) * (1.0 - c.PDY3 * sqr(camber)) * c.LMUY * mu;
	m.D = std::max(muY, 0.0) * Fz;
	m.E = clampr((c.PEY1 + c.PEY2 * dfz) * (1.0 - (c.PEY3 + c.PEY4 * camber) * alphaSign) * c.LEY,
				 -10.0, 0.999);
	const real Ky = c.PKY1 * Fz0 * std::sin(2.0 * std::atan(Fz / (c.PKY2 * Fz0))) *
					(1.0 - c.PKY3 * std::fabs(camber)) * c.LKY;
	m.B = Ky / std::max(m.C * m.D, 1.0);
	m.SH = c.PHY1 + c.PHY2 * dfz + c.PHY3 * camber;
	m.SV = Fz * ((c.PVY1 + c.PVY2 * dfz) + (c.PVY3 + c.PVY4 * dfz) * camber) * c.LMUY;
	return m;
}

} // namespace

real mfPureFx(const TireCoeffs &c, real Fz, real kappa, real camber, real mu) {
	if (Fz <= 0.0) return 0.0;
	return magicFormula(longitudinalBranch(c, Fz, sgn(kappa), camber, mu), kappa);
}

real mfPureFy(const TireCoeffs &c, real Fz, real alpha, real camber, real mu) {
	if (Fz <= 0.0) return 0.0;
	return magicFormula(lateralBranch(c, Fz, sgn(alpha), camber, mu), alpha);
}

real mfPeakKappa(const TireCoeffs &c, real Fz, real camber, real mu) {
	if (Fz <= 0.0) return 0.1;
	const MfBranch m = longitudinalBranch(c, Fz, 1.0, camber, mu);
	if (m.B < EPS) return 0.1;
	return std::max(peakArg(m.C, m.E) / m.B, 1e-4);
}

real mfPeakAlpha(const TireCoeffs &c, real Fz, real camber, real mu) {
	if (Fz <= 0.0) return 0.15;
	const MfBranch m = lateralBranch(c, Fz, 1.0, camber, mu);
	if (m.B < EPS) return 0.15;
	return std::max(peakArg(m.C, m.E) / m.B, 1e-4);
}

TireOutput tireSolve(const TireCoeffs &c, TireState &state, const TireInput &in) {
	TireOutput out;

	if (in.Fz <= 1.0 || in.dt <= 0.0) {
		// Wheel is airborne. Bleed the carcass back to neutral over the relaxation
		// time so it does not slam a stale force back in on touchdown.
		const real decay = std::exp(-in.dt / 0.05);
		state.ux *= decay;
		state.uy *= decay;
		return out;
	}

	const real mu = std::max(in.surfaceMu * c.gripScale, 0.0);

	// --- Transient contact patch -------------------------------------------------
	// Semi-implicit so it is unconditionally stable: u_{n+1} solves
	//   (u_{n+1} - u_n)/dt = Vs - |Vcx|/sigma * u_{n+1}
	const real absVcx = std::fabs(in.Vcx);
	const real Vsx = in.omega * in.effRadius - in.Vcx;
	const real Vsy = in.Vcy;

	const real sx = std::max(c.sigmaX, 1e-3);
	const real sy = std::max(c.sigmaY, 1e-3);

	const real uxPrev = state.ux;
	const real uyPrev = state.uy;
	state.ux = (uxPrev + Vsx * in.dt) / (1.0 + absVcx * in.dt / sx);
	state.uy = (uyPrev + Vsy * in.dt) / (1.0 + absVcx * in.dt / sy);

	// Deflection cannot exceed roughly a contact-patch length before the model
	// stops meaning anything; clamping here is what keeps a locked wheel or a
	// standing burnout bounded instead of ramping without limit.
	const real uxLimit = sx * 4.0;
	const real uyLimit = sy * 2.0;
	state.ux = clampr(state.ux, -uxLimit, uxLimit);
	state.uy = clampr(state.uy, -uyLimit, uyLimit);

	const real kappa = state.ux / sx;
	// Lateral sign: patch drifting to +Y is resisted by force toward -Y, which the
	// MF produces from a negative slip angle.
	const real alpha = -std::atan(state.uy / sy);

	out.kappa = kappa;
	out.alpha = alpha;

	// --- Combined slip via normalised slip vector --------------------------------
	const real kPeak = mfPeakKappa(c, in.Fz, in.camber, mu);
	const real aPeak = mfPeakAlpha(c, in.Fz, in.camber, mu);

	const real nsx = kappa / kPeak;
	const real nsy = std::tan(alpha) / std::max(std::tan(aPeak), 1e-4);
	const real rho = std::sqrt(nsx * nsx + nsy * nsy);

	real Fx = 0.0;
	real Fy = 0.0;
	if (rho > 1e-6) {
		// Evaluate each pure-slip curve at the *combined* slip magnitude, then take
		// the component along that axis. At rho = 1 this traces the friction
		// ellipse; below it the pure curves are recovered exactly on-axis.
		const real signX = nsx >= 0.0 ? 1.0 : -1.0;
		const real signY = nsy >= 0.0 ? 1.0 : -1.0;
		const real Fx0 = mfPureFx(c, in.Fz, signX * rho * kPeak, in.camber, mu);
		const real Fy0 = mfPureFy(c, in.Fz, signY * std::atan(rho * std::tan(aPeak)), in.camber, mu);
		Fx = std::fabs(nsx) / rho * Fx0;
		Fy = std::fabs(nsy) / rho * Fy0;
	} else {
		// Near zero slip both curves are linear; use them directly so the tire still
		// has its correct stiffness at the origin.
		Fx = mfPureFx(c, in.Fz, kappa, in.camber, mu);
		Fy = mfPureFy(c, in.Fz, alpha, in.camber, mu);
	}

	// --- Carcass damping ---------------------------------------------------------
	// This is the rate of the deflection state, so it vanishes in steady state and
	// only suppresses contact-patch ringing during transients and near standstill.
	const real loadRatio = in.Fz / std::max(c.FNOMIN, 1.0);
	const real uxRate = (state.ux - uxPrev) / in.dt;
	const real uyRate = (state.uy - uyPrev) / in.dt;
	Fx += c.carcassDampX * loadRatio * uxRate;
	Fy += c.carcassDampY * loadRatio * uyRate;

	// Nothing the carcass does can exceed what friction can hold. The headroom
	// leaves room for camber thrust and the SV offsets, which legitimately sit
	// slightly outside the nominal peak.
	const real Fpeak = mu * std::max(c.PDX1, c.PDY1) * in.Fz;
	const real Fmax = Fpeak * 1.15;
	real Fmag = std::sqrt(Fx * Fx + Fy * Fy);
	if (Fmag > Fmax && Fmag > EPS) {
		const real s = Fmax / Fmag;
		Fx *= s;
		Fy *= s;
		Fmag = Fmax;
	}

	out.Fx = Fx;
	out.Fy = Fy;
	out.utilisation = Fpeak > EPS ? Fmag / Fpeak : 0.0;

	// --- Self-aligning torque ----------------------------------------------------
	// Simplified pneumatic trail: grows with load, collapses as the slip angle
	// saturates. That collapse is the cue a driver feels through the wheel just
	// before the front axle lets go, so it is worth having even in this reduced form.
	const real dfz = normalisedLoadDelta(c, in.Fz);
	const real trail = c.trailNominal * (1.0 + c.trailLoadGain * dfz) /
					   (1.0 + sqr(c.trailFalloff * alpha));
	out.Mz = -trail * out.Fy;

	// --- Rolling resistance ------------------------------------------------------
	const real v = absVcx;
	const real crr = c.rr0 + c.rr1 * v + c.rr2 * v * v;
	out.Mroll = -sgn(in.omega) * crr * in.Fz * in.effRadius;

	if (!std::isfinite(out.Fx) || !std::isfinite(out.Fy)) {
		state.reset();
		out = TireOutput{};
	}
	return out;
}

} // namespace kv
