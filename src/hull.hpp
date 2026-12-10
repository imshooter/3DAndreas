#pragma once

#include "database.hpp"

#include <vector>

namespace physics {

/**
 * @brief      The corners of the convex hull of points, which reach as far as the points do in every
 *             direction, so they give the same box as the points under any rotation. Points that hold
 *             no volume, such as those of a flat sign, are all kept, once each.
 */
std::vector<Corner> convexHull(const std::vector<Corner>& points);

}
