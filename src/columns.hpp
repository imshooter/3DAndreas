#pragma once

#include "database.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <thread>
#include <vector>

namespace physics {

/**
 * @brief      The map seen from above: the ground under any point without a ray through the whole
 *             world. The map is cut into square cells, and each cell keeps the triangles, boxes and
 *             spheres that rise above it, highest first, so the surface under a point is the first
 *             of them that the vertical through the point crosses. It answers what a downward ray
 *             of Jolt answers: triangles from either side, boxes and spheres only from outside.
 *
 * The cells are filled on a thread of its own once the server runs. Until they are, and outside
 * them, `highest` declines and the caller asks Jolt.
 */
class Columns {
public:
	/**
	 * @brief      A map object to index: its model, and where and how it is placed.
	 */
	struct Piece {
		const Model* model = nullptr;
		Placement placement;
	};

	Columns() = default;
	Columns(const Columns&) = delete;
	Columns& operator=(const Columns&) = delete;
	~Columns();

	/**
	 * @brief      Start filling the cells with the pieces, whose index is their placement.
	 */
	void build(std::vector<Piece> pieces);

	/**
	 * @brief      Stop filling and forget the cells.
	 */
	void clear();

	/**
	 * @brief      Whether the cells are filled.
	 */
	bool ready() const;

	/**
	 * @brief      When the cells began to be filled.
	 */
	std::chrono::steady_clock::time_point startedAt() const;

	/**
	 * @brief      When the cells were filled, once `ready` says so.
	 */
	std::chrono::steady_clock::time_point readyAt() const;

	/**
	 * @brief      The memory the cells take, once `ready` says so.
	 */
	size_t byteCount() const;

	/**
	 * @brief      The highest surface from `top` down to `bottom` under a point, among the pieces
	 *             `visible` accepts by placement.
	 *
	 * @return     Whether the cells could answer; `found` and `z` then tell what is there.
	 */
	template <typename Visible>
	bool highest(float x, float y, float top, float bottom, const Visible& visible, bool& found, float& z) const {
		float east = x - Origin;
		float north = y - Origin;
		if (!ready() || !(east >= 0.0f && east < Width && north >= 0.0f && north < Width)) {
			return false;
		}
		found = false;
		for (const Level& level : levels_) {
			float across = east / level.size;
			float along = north / level.size;
			size_t column = size_t(across);
			size_t row = size_t(along);
			int pointX = int((across - float(column)) * Steps);
			int pointY = int((along - float(row)) * Steps);
			size_t cell = row * level.cells + column;
			for (uint32_t index = level.starts[cell], end = level.starts[cell + 1]; index != end; ++index) {
				const Entry& entry = level.entries[index];
				float rise = float(entry.top) / Decimetres;
				if (rise < bottom || (found && rise <= z)) {
					break;
				}
				if (pointX < entry.minX || pointX > entry.maxX || pointY < entry.minY || pointY > entry.maxY) {
					continue;
				}
				float height;
				if (visible(placements_[entry.piece]) && crossed(entry, x, y, top, bottom, height) && (!found || height > z)) {
					found = true;
					z = height;
				}
			}
		}
		return true;
	}

private:
	static constexpr float Origin = -3072.0f;
	static constexpr float Width = -2.0f * Origin;
	static constexpr size_t Levels = 4;

	static constexpr float Decimetres = 10.0f;

	/**
	 * Steps across a cell in the outline each part keeps there, so that most parts a point misses
	 * are passed over without reading their model.
	 */
	static constexpr float Steps = 256.0f;

	/**
	 * @brief      A part of a piece in one cell: the height of its highest point in decimetres, and
	 *             its outline seen from above in steps of the cell, both rounded outwards.
	 */
	struct Entry {
		int16_t top;
		uint16_t piece;
		uint32_t part;
		uint8_t minX;
		uint8_t minY;
		uint8_t maxX;
		uint8_t maxY;
	};

	/**
	 * @brief      Cells of one size. Each part goes to the finest level where it covers two cells
	 *             across at most, so a large slope of the ground fills a few large cells rather
	 *             than many small ones.
	 */
	struct Level {
		float size = 0.0f;
		size_t cells = 0;
		std::vector<uint32_t> starts;
		std::vector<Entry> entries;
	};

	/**
	 * @brief      Where a piece stands: the axes of its model in the world, and its position.
	 */
	struct Frame {
		std::array<float, 9> axes{};
		std::array<float, 3> position{};
	};

	bool crossed(const Entry& entry, float x, float y, float top, float bottom, float& height) const;
	void fill(std::vector<Piece> pieces);

	/**
	 * @brief      The placement of each piece. Pieces are numbered in the order of their place on the
	 *             map, so the pieces one query reads lie near each other in memory.
	 */
	std::vector<uint32_t> placements_;

	/**
	 * @brief      Where the parts of the model of a piece begin in the copies below. The models are
	 *             copied in the order of the pieces, so a query reads them from one place.
	 */
	struct Shape {
		uint32_t vertex = 0;
		uint32_t face = 0;
		uint32_t box = 0;
		uint32_t sphere = 0;
	};

	std::vector<Shape> shapes_;
	std::vector<Vertex> vertices_;
	std::vector<Face> faces_;
	std::vector<Box> boxes_;
	std::vector<Sphere> spheres_;
	std::vector<Frame> frames_;
	std::array<Level, Levels> levels_;
	std::thread worker_;
	std::chrono::steady_clock::time_point startedAt_;
	std::atomic<bool> stopping_{ false };
	std::atomic<bool> built_{ false };
	std::atomic<std::chrono::steady_clock::rep> readyAt_{ 0 };
};

}
