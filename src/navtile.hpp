#pragma once

#include "database.hpp"

#include <cstdint>
#include <limits>
#include <vector>

namespace physics {

/**
 * @brief      The collision of a model as triangles, in the metres of the model. Their corners go
 *             clockwise seen from outside, as those of the game, and only from there can they be
 *             walked on.
 */
struct NavShape {
	std::vector<float> vertices;
	std::vector<int> triangles;
	float centre[3] = {};
	float radius = 0.0f;
};

/**
 * @brief      A shape where it stands on the map.
 */
struct NavPlaced {
	const NavShape* shape = nullptr;
	float rotation[9] = {};
	float position[3] = {};
	float centre[3] = {};
	float radius = 0.0f;
};

/**
 * @brief      How a navigation mesh is built, and for whom. Tiles of one mesh join only when all of
 *             them have the same cells and origin.
 */
struct NavSettings {
	float radius = 0.35f;
	float height = 1.8f;
	float climb = 0.45f;
	float slope = 45.0f;
	float cellSize = 0.2f;
	float cellHeight = 0.2f;
	float detailDistance = 4.0f;
	float detailError = 0.5f;
	float simplification = 2.0f;
	float edge = 24.0f;
	int region = 16;
	int tries = std::numeric_limits<int>::max();
	float originX = 0.0f;
	float originZ = 0.0f;
};

constexpr int NavTileCells = 192;

NavShape navShapeOf(const Model& model);

/**
 * @brief      A shape without triangles that has only the sphere round the model.
 */
NavShape navSphereOf(const Model& model);

void addNavBox(NavShape& shape, float minX, float minY, float minZ, float maxX, float maxY, float maxZ);

/**
 * @brief      Put a shape on the map, turned as a placement of the database is.
 */
NavPlaced placeNavShape(const NavShape& shape, const Placement& placement);

/**
 * @brief      How far past its edge a tile looks at what stands there.
 */
float navTileBorder(const NavSettings& settings);

/**
 * @brief      Build a tile from all that stands on it or within its border.
 *
 * @param      data      The tile for Detour.
 * @param      polygons  Its number of polygons.
 * @param      faults    How many of them are bent or have a false wall, after the best of a few tries.
 *
 * @return     - `true` the tile was built
 *             - `false` nobody can walk anywhere on it
 */
bool buildNavTile(const NavSettings& settings, int x, int y, const std::vector<const NavPlaced*>& placed, const std::vector<const Water*>& waters, std::vector<uint8_t>& data, int& polygons, int& faults);

}
