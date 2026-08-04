#include "kv/ground.h"

#include <algorithm>

namespace kv {
namespace {

// Iteratively walk a ray onto a height field. Two or three passes converge for
// the shallow gradients a track surface has, and unlike a closed-form plane
// solve it works for the undulating case too.
template <typename HeightFn>
GroundHit marchToSurface(const Vec3 &origin, const Vec3 &dir, real maxDistance, HeightFn height,
						 real mu) {
	GroundHit out;
	out.surfaceMu = mu;

	if (dir.z > -1e-4) return out; // not pointing downward at the surface

	real t = 0.0;
	for (int i = 0; i < 8; ++i) {
		const Vec3 p = origin + dir * t;
		const real h = height(p.x, p.y);
		const real gap = p.z - h;
		if (std::fabs(gap) < 1e-6) break;
		t += gap / (-dir.z);
		if (t < 0.0) { t = 0.0; break; }
		if (t > maxDistance) break;
	}

	if (t < 0.0 || t > maxDistance) return out;

	const Vec3 p = origin + dir * t;
	out.hit = true;
	out.distance = t;
	out.point = Vec3{p.x, p.y, height(p.x, p.y)};

	// Central-difference normal; the step is small next to a track's radii but
	// large enough to stay clear of floating-point noise.
	const real e = 0.05;
	const real dhdx = (height(p.x + e, p.y) - height(p.x - e, p.y)) / (2.0 * e);
	const real dhdy = (height(p.x, p.y + e) - height(p.x, p.y - e)) / (2.0 * e);
	out.normal = Vec3{-dhdx, -dhdy, 1.0}.normalized();
	return out;
}

} // namespace

Vec3 FlatGround::normal() const {
	return Vec3{-std::tan(slope_), -std::tan(bank_), 1.0}.normalized();
}

GroundHit FlatGround::raycast(const Vec3 &origin, const Vec3 &dir, real maxDistance) const {
	return marchToSurface(origin, dir, maxDistance,
						  [this](real x, real y) { return heightAt(x, y); }, mu_);
}

real UndulatingGround::heightAt(real x, real y) const {
	const real runIn = clampr((x - flat_) / 10.0, 0.0, 1.0);
	const real w = 2.0 * PI / lambda_;
	return amp_ * runIn * (std::sin(w * x) + 0.6 * std::sin(w * y * 1.7 + 1.1));
}

GroundHit UndulatingGround::raycast(const Vec3 &origin, const Vec3 &dir, real maxDistance) const {
	return marchToSurface(origin, dir, maxDistance,
						  [this](real x, real y) { return heightAt(x, y); }, mu_);
}

} // namespace kv
