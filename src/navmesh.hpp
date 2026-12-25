#pragma once

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace physics {

/**
 * @brief      What a navigation mesh file holds before its tiles: the Detour parameters of the mesh and
 *             the size of the walker it was built for, in the metres of the game.
 *
 * Detour works with the Y axis up, so a point of the game `(x, y, z)` is `(x, z, -y)` in the mesh.
 */
struct NavmeshHeader {
	float origin[3] = {};
	float tileWidth = 0.0f;
	float tileHeight = 0.0f;
	uint32_t maxTiles = 0;
	uint32_t maxPolys = 0;
	float radius = 0.0f;
	float height = 0.0f;
	float climb = 0.0f;
	float cellSize = 0.0f;
	float cellHeight = 0.0f;
};

/**
 * @brief      The flag of a polygon that can be walked on.
 */
constexpr uint16_t WalkFlag = 1;

/**
 * @brief      The flag of a polygon that is flat or not convex, over which Detour can cast a ray that
 *             goes round for ever.
 */
constexpr uint16_t BentFlag = 2;

/**
 * @brief      A tile of a navigation mesh: where it is in the grid of tiles and its Detour data.
 */
struct NavmeshTile {
	int32_t x = 0;
	int32_t y = 0;
	std::vector<uint8_t> data;
};

/**
 * @brief      Reads a navigation mesh file one tile at a time, so each tile can go straight into the
 *             memory that keeps it.
 */
class NavmeshReader {
public:
	/**
	 * @brief      Open a file and read what it holds before its tiles.
	 *
	 * @return     - `true` the file was opened
	 *             - `false` it is missing, damaged or of an unknown version
	 */
	bool open(const std::string& path, NavmeshHeader& header);

	/**
	 * @brief      How many tiles the file says it holds.
	 */
	uint32_t count() const;

	/**
	 * @brief      Read the size of the data of the next tile, which `read` then takes.
	 *
	 * @return     - `true` a tile follows
	 *             - `false` the file is cut short
	 */
	bool next(uint32_t& size);

	/**
	 * @brief      Read the data of a tile, and look for what Detour cannot take in it.
	 *
	 * @return     - `true` the tile can be added to a mesh
	 *             - `false` the file is cut short or damaged
	 */
	bool read(void* data, uint32_t size);

private:
	std::ifstream file_;
	uint32_t count_ = 0;
};

/**
 * @brief      Give `BentFlag` to the polygons of a tile that need it.
 *
 * @return     How many they are.
 */
int markBent(void* data, uint32_t size);

/**
 * @brief      Write a navigation mesh file.
 *
 * @return     - `true` the file was written
 *             - `false` it could not be opened
 */
bool writeNavmesh(const std::string& path, const NavmeshHeader& header, const std::vector<NavmeshTile>& tiles);

}
