// Minimal math types for the vehicle core.
//
// Deliberately self-contained: the vehicle core must build and run without the
// host engine, so it cannot lean on Godot's Vector3/Basis. The binding layer is
// responsible for converting at the boundary (see docs/physics.md for the frame
// mapping).
//
// Frame convention throughout the core is ISO 8855:
//   +X forward, +Y left, +Z up, right-handed.
#pragma once

#include <cmath>
#include <cstdint>

namespace kv {

using real = double;

constexpr real PI = 3.14159265358979323846;
constexpr real DEG2RAD = PI / 180.0;
constexpr real RAD2DEG = 180.0 / PI;
constexpr real GRAVITY = 9.80665;
constexpr real EPS = 1e-9;

inline real clampr(real v, real lo, real hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline real sgn(real v) { return v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0); }
inline real lerp(real a, real b, real t) { return a + (b - a) * t; }
inline real sqr(real v) { return v * v; }

// Magnitude-preserving guard: keeps a divisor away from zero without flipping
// its sign, which matters for slip denominators.
inline real guard(real v, real minMag) {
	if (v >= 0.0) return v < minMag ? minMag : v;
	return v > -minMag ? -minMag : v;
}

struct Vec3 {
	real x = 0.0, y = 0.0, z = 0.0;

	Vec3() = default;
	Vec3(real x_, real y_, real z_) : x(x_), y(y_), z(z_) {}

	Vec3 operator+(const Vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
	Vec3 operator-(const Vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
	Vec3 operator-() const { return {-x, -y, -z}; }
	Vec3 operator*(real s) const { return {x * s, y * s, z * s}; }
	Vec3 operator/(real s) const { return {x / s, y / s, z / s}; }
	Vec3 &operator+=(const Vec3 &o) { x += o.x; y += o.y; z += o.z; return *this; }
	Vec3 &operator-=(const Vec3 &o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
	Vec3 &operator*=(real s) { x *= s; y *= s; z *= s; return *this; }

	real dot(const Vec3 &o) const { return x * o.x + y * o.y + z * o.z; }
	Vec3 cross(const Vec3 &o) const {
		return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
	}
	real lengthSq() const { return x * x + y * y + z * z; }
	real length() const { return std::sqrt(lengthSq()); }
	Vec3 normalized() const {
		const real l = length();
		return l > EPS ? Vec3{x / l, y / l, z / l} : Vec3{};
	}
	bool finite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z); }
};

inline Vec3 operator*(real s, const Vec3 &v) { return v * s; }

// Column-major-ish 3x3 stored as three basis vectors. `col0` is the image of
// the local +X axis in the parent frame, and so on, so a body basis reads
// directly as (forward, left, up).
struct Basis {
	Vec3 col0{1, 0, 0};
	Vec3 col1{0, 1, 0};
	Vec3 col2{0, 0, 1};

	// local -> parent
	Vec3 xform(const Vec3 &v) const { return col0 * v.x + col1 * v.y + col2 * v.z; }
	// parent -> local (transpose; valid because the basis stays orthonormal)
	Vec3 xformInv(const Vec3 &v) const {
		return {col0.dot(v), col1.dot(v), col2.dot(v)};
	}
	Vec3 forward() const { return col0; }
	Vec3 left() const { return col1; }
	Vec3 up() const { return col2; }
};

struct Quat {
	real x = 0.0, y = 0.0, z = 0.0, w = 1.0;

	Quat() = default;
	Quat(real x_, real y_, real z_, real w_) : x(x_), y(y_), z(z_), w(w_) {}

	static Quat fromAxisAngle(const Vec3 &axis, real angle) {
		const Vec3 a = axis.normalized();
		const real h = angle * 0.5;
		const real s = std::sin(h);
		return {a.x * s, a.y * s, a.z * s, std::cos(h)};
	}

	// Yaw about +Z, then pitch about +Y, then roll about +X (intrinsic).
	static Quat fromEuler(real roll, real pitch, real yaw) {
		return fromAxisAngle({0, 0, 1}, yaw) * fromAxisAngle({0, 1, 0}, pitch) *
			   fromAxisAngle({1, 0, 0}, roll);
	}

	Quat operator*(const Quat &o) const {
		return {w * o.x + x * o.w + y * o.z - z * o.y,
				w * o.y - x * o.z + y * o.w + z * o.x,
				w * o.z + x * o.y - y * o.x + z * o.w,
				w * o.w - x * o.x - y * o.y - z * o.z};
	}

	Quat &normalize() {
		const real l = std::sqrt(x * x + y * y + z * z + w * w);
		if (l > EPS) { x /= l; y /= l; z /= l; w /= l; }
		else { x = y = z = 0.0; w = 1.0; }
		return *this;
	}

	Vec3 rotate(const Vec3 &v) const {
		const Vec3 u{x, y, z};
		const Vec3 t = u.cross(v) * 2.0;
		return v + t * w + u.cross(t);
	}

	Basis toBasis() const {
		Basis b;
		b.col0 = rotate({1, 0, 0});
		b.col1 = rotate({0, 1, 0});
		b.col2 = rotate({0, 0, 1});
		return b;
	}

	// Integrate by a body-frame angular velocity over dt. First-order in the
	// exponential map, renormalised each call; at the rates a car body reaches
	// this is well inside the error budget of the fixed 1 kHz substep.
	Quat integrated(const Vec3 &omegaBody, real dt) const {
		const Quat spin = (*this) * Quat{omegaBody.x * 0.5 * dt, omegaBody.y * 0.5 * dt,
										 omegaBody.z * 0.5 * dt, 0.0};
		Quat r{x + spin.x, y + spin.y, z + spin.z, w + spin.w};
		return r.normalize();
	}
};

// Deterministic RNG so soak scenarios replay identically from a seed. xorshift64*
// is used rather than <random>, whose engines are implementation-defined.
struct Rng {
	uint64_t s = 0x9E3779B97F4A7C15ull;

	explicit Rng(uint64_t seed = 12345) { s = seed ? seed : 0x9E3779B97F4A7C15ull; }

	uint64_t next() {
		s ^= s >> 12; s ^= s << 25; s ^= s >> 27;
		return s * 0x2545F4914F6CDD1Dull;
	}
	// Uniform in [0,1).
	real uniform() { return static_cast<real>(next() >> 11) * (1.0 / 9007199254740992.0); }
	real range(real lo, real hi) { return lo + (hi - lo) * uniform(); }
};

} // namespace kv
