#include "navmesh.hpp"
#include "navtile.hpp"

#include <DetourCommon.h>
#include <DetourNavMesh.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>

namespace physics {

namespace {

constexpr char Magic[4] = { 'A', '3', 'N', 'V' };
constexpr uint32_t Version = 1;
constexpr uint32_t LargestTile = 64u << 20;
constexpr float NarrowestTile = 1.0f;
constexpr float FarthestPoint = 1.0e6f;
constexpr int AnyBoundary = DT_DETAIL_EDGE_BOUNDARY | DT_DETAIL_EDGE_BOUNDARY << 2 | DT_DETAIL_EDGE_BOUNDARY << 4;

struct Point {
	float at[3];
};

struct Triangle {
	uint8_t corners[3];
	uint8_t edges;
};

struct Tile {
	dtMeshHeader* header;
	Point* vertices;
	dtPoly* polys;
	dtPolyDetail* details;
	Point* detailVertices;
	Triangle* triangles;
	dtBVNode* nodes;
};

/**
 * Takes the sections of a tile in the order `dtNavMesh::addTile` does.
 */
class Sections {
public:
	Sections(void* data, uint32_t size) :
		data_(static_cast<uint8_t*>(data)),
		left_(size) {
	}

	template <typename T>
	T* take(int count) {
		uint64_t size = (uint64_t(uint32_t(count)) * sizeof(T) + 3) & ~uint64_t(3);
		if (size > left_) {
			short_ = true;
			return nullptr;
		}
		T* section = reinterpret_cast<T*>(data_);
		data_ += size;
		left_ -= uint32_t(size);
		return section;
	}

	bool exact() const {
		return !short_ && left_ == 0;
	}

private:
	uint8_t* data_;
	uint32_t left_;
	bool short_ = false;
};

bool splitTile(void* data, uint32_t size, Tile& tile) {
	Sections sections(data, size);
	tile.header = sections.take<dtMeshHeader>(1);
	if (tile.header == nullptr || tile.header->magic != DT_NAVMESH_MAGIC || tile.header->version != DT_NAVMESH_VERSION) {
		return false;
	}
	tile.vertices = sections.take<Point>(tile.header->vertCount);
	tile.polys = sections.take<dtPoly>(tile.header->polyCount);
	sections.take<dtLink>(tile.header->maxLinkCount);
	tile.details = sections.take<dtPolyDetail>(tile.header->detailMeshCount);
	tile.detailVertices = sections.take<Point>(tile.header->detailVertCount);
	tile.triangles = sections.take<Triangle>(tile.header->detailTriCount);
	tile.nodes = sections.take<dtBVNode>(tile.header->bvNodeCount);
	return sections.exact();
}

bool placed(const float* point) {
	return std::abs(point[0]) <= FarthestPoint && std::abs(point[1]) <= FarthestPoint && std::abs(point[2]) <= FarthestPoint;
}

bool placed(const Point* points, int count) {
	return std::all_of(points, points + count, [](const Point& point) {
		return placed(point.at);
	});
}

bool soundPoly(const dtMeshHeader& header, const dtPoly& poly) {
	return poly.getType() == DT_POLYTYPE_GROUND && poly.vertCount >= 3 && poly.vertCount <= DT_VERTS_PER_POLYGON && std::all_of(poly.verts, poly.verts + poly.vertCount, [&header](int vertex) {
		return vertex < header.vertCount;
	});
}

bool hasEdge(const dtPoly& poly, int from, int to, int neighbour) {
	for (int edge = 0; edge != poly.vertCount; ++edge) {
		if (poly.neis[edge] == neighbour && poly.verts[edge] == from && poly.verts[(edge + 1) % poly.vertCount] == to) {
			return true;
		}
	}
	return false;
}

/**
 * A ray goes from polygon to neighbour, so two that do not agree could send it round for ever.
 */
bool soundEdges(const Tile& tile, int index) {
	const dtPoly& poly = tile.polys[index];
	for (int edge = 0; edge != poly.vertCount; ++edge) {
		int neighbour = poly.neis[edge];
		if (neighbour == 0 || (neighbour & DT_EXT_LINK) != 0) {
			continue;
		}
		if (neighbour > tile.header->polyCount || !hasEdge(tile.polys[neighbour - 1], poly.verts[(edge + 1) % poly.vertCount], poly.verts[edge], index + 1)) {
			return false;
		}
	}
	return true;
}

/**
 * Detour looks for the edge of a polygon among its triangles, so one of them must have it.
 */
bool soundDetail(const Tile& tile, const dtPoly& poly, const dtPolyDetail& detail) {
	if (uint64_t(detail.triBase) + detail.triCount > uint64_t(tile.header->detailTriCount)) {
		return false;
	}
	int edges = 0;
	for (int index = 0; index != detail.triCount; ++index) {
		const Triangle& triangle = tile.triangles[detail.triBase + index];
		for (int corner : triangle.corners) {
			if (corner >= poly.vertCount && uint64_t(detail.vertBase) + corner - poly.vertCount >= uint64_t(tile.header->detailVertCount)) {
				return false;
			}
		}
		edges |= triangle.edges;
	}
	return (edges & AnyBoundary) != 0;
}

/**
 * A node is the polygon of its index, or skips as many nodes as its index is below zero.
 */
bool soundNodes(const Tile& tile) {
	for (int index = 0; index != tile.header->bvNodeCount; ++index) {
		int node = tile.nodes[index].i;
		if (node >= tile.header->polyCount || int64_t(index) - node > tile.header->bvNodeCount) {
			return false;
		}
	}
	return true;
}

/**
 * Detour uses the numbers of a tile without a look at them, so a damaged one would crash the server.
 */
bool soundTile(void* data, uint32_t size) {
	Tile tile;
	if (!splitTile(data, size, tile)) {
		return false;
	}
	const dtMeshHeader& header = *tile.header;
	if (header.polyCount == 0 || header.maxLinkCount == 0 || header.detailMeshCount != header.polyCount || header.offMeshConCount != 0) {
		return false;
	}
	if (!std::all_of(tile.polys, tile.polys + header.polyCount, [&header](const dtPoly& poly) { return soundPoly(header, poly); })) {
		return false;
	}
	for (int index = 0; index != header.polyCount; ++index) {
		if (!soundEdges(tile, index) || !soundDetail(tile, tile.polys[index], tile.details[index])) {
			return false;
		}
	}
	return soundNodes(tile) && placed(tile.vertices, header.vertCount) && placed(tile.detailVertices, header.detailVertCount);
}

bool convex(const Tile& tile, const dtPoly& poly) {
	const Point* before = &tile.vertices[poly.verts[poly.vertCount - 2]];
	const Point* corner = &tile.vertices[poly.verts[poly.vertCount - 1]];
	for (int index = 0; index != poly.vertCount; ++index) {
		const Point* after = &tile.vertices[poly.verts[index]];
		if (!(dtTriArea2D(before->at, corner->at, after->at) > 0.0f)) {
			return false;
		}
		before = corner;
		corner = after;
	}
	return true;
}

}

bool NavmeshReader::open(const std::string& path, NavmeshHeader& header) {
	file_.open(path, std::ios::binary);
	char magic[4] = {};
	uint32_t version = 0;
	file_.read(magic, sizeof magic);
	file_.read(reinterpret_cast<char*>(&version), sizeof version);
	file_.read(reinterpret_cast<char*>(&header), sizeof header);
	file_.read(reinterpret_cast<char*>(&count_), sizeof count_);
	if (!file_ || std::memcmp(magic, Magic, sizeof Magic) != 0 || version != Version) {
		return false;
	}
	auto fits = [&header](float length) {
		return length > 0.0f && length <= header.tileWidth;
	};
	std::error_code error;
	uintmax_t size = std::filesystem::file_size(path, error);
	return !error && count_ <= size / sizeof(dtMeshHeader) && placed(header.origin) && header.tileWidth >= NarrowestTile && header.tileHeight >= NarrowestTile
		&& fits(header.radius) && fits(header.height) && fits(header.climb) && fits(header.cellHeight)
		&& std::abs(header.cellSize * NavTileCells - header.tileWidth) < header.tileWidth / 1000.0f;
}

uint32_t NavmeshReader::count() const {
	return count_;
}

bool NavmeshReader::next(uint32_t& size) {
	int32_t place[2];
	file_.read(reinterpret_cast<char*>(place), sizeof place);
	file_.read(reinterpret_cast<char*>(&size), sizeof size);
	return bool(file_) && size <= LargestTile;
}

bool NavmeshReader::read(void* data, uint32_t size) {
	file_.read(static_cast<char*>(data), size);
	return bool(file_) && soundTile(data, size);
}

int markBent(void* data, uint32_t size) {
	Tile tile;
	int count = 0;
	if (splitTile(data, size, tile)) {
		for (int index = 0; index != tile.header->polyCount; ++index) {
			if (!convex(tile, tile.polys[index])) {
				tile.polys[index].flags |= BentFlag;
				++count;
			}
		}
	}
	return count;
}

bool writeNavmesh(const std::string& path, const NavmeshHeader& header, const std::vector<NavmeshTile>& tiles) {
	std::ofstream file(path, std::ios::binary | std::ios::trunc);
	if (!file) {
		return false;
	}
	uint32_t count = uint32_t(tiles.size());
	file.write(Magic, sizeof Magic);
	file.write(reinterpret_cast<const char*>(&Version), sizeof Version);
	file.write(reinterpret_cast<const char*>(&header), sizeof header);
	file.write(reinterpret_cast<const char*>(&count), sizeof count);
	for (const NavmeshTile& tile : tiles) {
		uint32_t size = uint32_t(tile.data.size());
		file.write(reinterpret_cast<const char*>(&tile.x), sizeof tile.x);
		file.write(reinterpret_cast<const char*>(&tile.y), sizeof tile.y);
		file.write(reinterpret_cast<const char*>(&size), sizeof size);
		file.write(reinterpret_cast<const char*>(tile.data.data()), size);
	}
	return bool(file);
}

}
