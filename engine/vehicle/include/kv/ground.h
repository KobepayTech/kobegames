// The seam that keeps the vehicle core independent of any host engine.
//
// The core never touches a physics world directly; it asks a GroundProvider for
// a ray result. The headless harness supplies analytic surfaces, and the engine
// binding supplies a real scene query. Nothing else in the core has to change to
// move between them.
#pragma once

#include "kv/math.h"

namespace kv {

struct GroundHit {
	bool hit = false;
	real distance = 0.0;
	Vec3 point;
	Vec3 normal{0, 0, 1};
	real surfaceMu = 1.0;   // tarmac 1.0, kerb ~0.85, grass ~0.5
	real rollingScale = 1.0; // extra rolling resistance off-line
};

class GroundProvider {
public:
	virtual ~GroundProvider() = default;

	// `dir` is unit length and points away from `origin`. Returns the nearest hit
	// within `maxDistance`, ignoring the querying vehicle's own bodies.
	virtual GroundHit raycast(const Vec3 &origin, const Vec3 &dir, real maxDistance) const = 0;
};

// Infinite plane through the origin with an optional constant slope and bank,
// used by the acceleration, braking and stability scenarios.
class FlatGround final : public GroundProvider {
public:
	FlatGround() = default;
	FlatGround(real slopeRad, real bankRad, real mu = 1.0)
		: slope_(slopeRad), bank_(bankRad), mu_(mu) {}

	GroundHit raycast(const Vec3 &origin, const Vec3 &dir, real maxDistance) const override;

	// Surface height at a world XY position.
	real heightAt(real x, real y) const { return x * std::tan(slope_) + y * std::tan(bank_); }
	Vec3 normal() const;

private:
	real slope_ = 0.0; // + = uphill in +X
	real bank_ = 0.0;  // + = surface rises toward +Y
	real mu_ = 1.0;
};

// Sinusoidal surface for suspension and stability soak tests: two crossed waves
// plus a flat run-in so a scenario can start from a settled car.
class UndulatingGround final : public GroundProvider {
public:
	UndulatingGround(real amplitude, real wavelength, real flatRunIn = 30.0, real mu = 1.0)
		: amp_(amplitude), lambda_(std::max(wavelength, 0.5)), flat_(flatRunIn), mu_(mu) {}

	GroundHit raycast(const Vec3 &origin, const Vec3 &dir, real maxDistance) const override;
	real heightAt(real x, real y) const;

private:
	real amp_ = 0.0;
	real lambda_ = 10.0;
	real flat_ = 30.0;
	real mu_ = 1.0;
};

} // namespace kv
