#include "hull.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Geometry/ConvexHullBuilder.h>

#include <algorithm>
#include <climits>
#include <cmath>
#include <tuple>

namespace physics {

namespace {

/**
 * How far a point may lie outside the hull, in metres.
 */
constexpr float HullTolerance = 0.0001f;

/**
 * Steps of a metre in which points that hold no volume are told apart.
 */
constexpr float SameSteps = 10000.0f;

std::vector<Corner> distinct(const std::vector<Corner>& points) {
	std::vector<std::tuple<long, long, long, size_t>> keys;
	keys.reserve(points.size());
	for (size_t index = 0; index != points.size(); ++index) {
		const Corner& point = points[index];
		keys.emplace_back(std::lround(point.x * SameSteps), std::lround(point.y * SameSteps), std::lround(point.z * SameSteps), index);
	}
	std::sort(keys.begin(), keys.end());
	std::vector<Corner> kept;
	for (size_t index = 0; index != keys.size(); ++index) {
		bool repeated = index != 0 && std::get<0>(keys[index]) == std::get<0>(keys[index - 1]) && std::get<1>(keys[index]) == std::get<1>(keys[index - 1]) && std::get<2>(keys[index]) == std::get<2>(keys[index - 1]);
		if (!repeated) {
			kept.push_back(points[std::get<3>(keys[index])]);
		}
	}
	return kept;
}

}

std::vector<Corner> convexHull(const std::vector<Corner>& points) {
	JPH::ConvexHullBuilder::Positions positions;
	positions.reserve(points.size());
	for (const Corner& point : points) {
		positions.push_back(JPH::Vec3(point.x, point.y, point.z));
	}
	JPH::ConvexHullBuilder builder(positions);
	const char* error = nullptr;
	JPH::ConvexHullBuilder::EResult result = builder.Initialize(INT_MAX, HullTolerance, error);
	if (result != JPH::ConvexHullBuilder::EResult::Success && result != JPH::ConvexHullBuilder::EResult::MaxVerticesReached) {
		return distinct(points);
	}
	std::vector<bool> used(points.size(), false);
	for (const JPH::ConvexHullBuilder::Face* face : builder.GetFaces()) {
		if (face->mRemoved) {
			continue;
		}
		const JPH::ConvexHullBuilder::Edge* edge = face->mFirstEdge;
		do {
			used[size_t(edge->mStartIdx)] = true;
			edge = edge->mNextEdge;
		} while (edge != face->mFirstEdge);
	}
	std::vector<Corner> hull;
	for (size_t index = 0; index != points.size(); ++index) {
		if (used[index]) {
			hull.push_back(points[index]);
		}
	}
	return hull;
}

}
