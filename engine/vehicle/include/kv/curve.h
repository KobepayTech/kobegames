// Piecewise-linear lookup used for engine torque, camber gain and damper curves.
#pragma once

#include "kv/math.h"

#include <algorithm>
#include <vector>

namespace kv {

struct Curve {
	struct Point {
		real x = 0.0;
		real y = 0.0;
	};

	std::vector<Point> points;

	void add(real x, real y) {
		points.push_back({x, y});
		std::sort(points.begin(), points.end(),
				  [](const Point &a, const Point &b) { return a.x < b.x; });
	}

	bool empty() const { return points.empty(); }

	// Clamped at both ends: extrapolating a measured torque curve past its last
	// sample invents power that the engine does not make.
	real sample(real x) const {
		if (points.empty()) return 0.0;
		if (points.size() == 1) return points[0].y;
		if (x <= points.front().x) return points.front().y;
		if (x >= points.back().x) return points.back().y;

		size_t hi = 1;
		while (hi < points.size() && points[hi].x < x) ++hi;
		const Point &a = points[hi - 1];
		const Point &b = points[hi];
		const real span = b.x - a.x;
		if (span <= EPS) return b.y;
		return lerp(a.y, b.y, (x - a.x) / span);
	}

	real maxY() const {
		real m = 0.0;
		for (const Point &p : points) m = std::max(m, p.y);
		return m;
	}
};

} // namespace kv
