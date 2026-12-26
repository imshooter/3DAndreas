#include "navtile.hpp"
#include "navmesh.hpp"

#include <DetourAlloc.h>
#include <DetourCommon.h>
#include <DetourNavMesh.h>
#include <DetourNavMeshBuilder.h>
#include <DetourNavMeshQuery.h>
#include <Recast.h>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstring>

namespace physics {

namespace {

constexpr float WaterDepth = 1.0f;
constexpr float SeaEdge = 3000.0f;
constexpr float FinestContour = 0.8f;
constexpr float BehindWall = 0.2f;

/**
 * Recast counts heights in 13 bits. A tile taller than that takes thicker cells, and then keeps what is
 * near the map.
 */
constexpr float ThickestCell = 0.2f;
constexpr float DeepestFloor = -200.0f;

float tallestTile(float cellHeight) {
	return RC_SPAN_MAX_HEIGHT * cellHeight - 4.0f;
}

void rotationOf(const Placement& placement, float matrix[9]) {
	float x = placement.qx;
	float y = placement.qy;
	float z = placement.qz;
	float w = -placement.qw;
	float length = std::sqrt(x * x + y * y + z * z + w * w);
	if (length > 0.0f) {
		x /= length;
		y /= length;
		z /= length;
		w /= length;
	}
	matrix[0] = 1.0f - 2.0f * (y * y + z * z);
	matrix[1] = 2.0f * (x * y - z * w);
	matrix[2] = 2.0f * (x * z + y * w);
	matrix[3] = 2.0f * (x * y + z * w);
	matrix[4] = 1.0f - 2.0f * (x * x + z * z);
	matrix[5] = 2.0f * (y * z - x * w);
	matrix[6] = 2.0f * (x * z - y * w);
	matrix[7] = 2.0f * (y * z + x * w);
	matrix[8] = 1.0f - 2.0f * (x * x + y * y);
}

void transform(const float matrix[9], const float position[3], const float* local, float* world) {
	world[0] = matrix[0] * local[0] + matrix[1] * local[1] + matrix[2] * local[2] + position[0];
	world[1] = matrix[3] * local[0] + matrix[4] * local[1] + matrix[5] * local[2] + position[1];
	world[2] = matrix[6] * local[0] + matrix[7] * local[1] + matrix[8] * local[2] + position[2];
}

bool overTriangle(const Water& water, int a, int b, int c, float x, float y, float& level) {
	float across = (water.y[b] - water.y[c]) * (water.x[a] - water.x[c]) + (water.x[c] - water.x[b]) * (water.y[a] - water.y[c]);
	if (std::abs(across) < 1e-5f) {
		return false;
	}
	float first = ((water.y[b] - water.y[c]) * (x - water.x[c]) + (water.x[c] - water.x[b]) * (y - water.y[c])) / across;
	float second = ((water.y[c] - water.y[a]) * (x - water.x[c]) + (water.x[a] - water.x[c]) * (y - water.y[c])) / across;
	float third = 1.0f - first - second;
	if (first < -1e-5f || second < -1e-5f || third < -1e-5f) {
		return false;
	}
	level = first * water.z[a] + second * water.z[b] + third * water.z[c];
	return true;
}

bool waterAt(const std::vector<const Water*>& waters, float x, float y, float& level) {
	bool found = false;
	level = -1e30f;
	for (const Water* water : waters) {
		float height;
		if (overTriangle(*water, 0, 1, 2, x, y, height) || (water->corners == 4 && overTriangle(*water, 1, 3, 2, x, y, height))) {
			level = std::max(level, height);
			found = true;
		}
	}
	if (!found && (std::abs(x) > SeaEdge || std::abs(y) > SeaEdge)) {
		level = 0.0f;
		found = true;
	}
	return found;
}

void drown(rcHeightfield& solid, const std::vector<const Water*>& waters) {
	std::vector<const Water*> nearby;
	float minX = solid.bmin[0];
	float maxX = solid.bmax[0];
	float minY = -solid.bmax[2];
	float maxY = -solid.bmin[2];
	for (const Water* water : waters) {
		float waterMinX = *std::min_element(water->x, water->x + water->corners);
		float waterMaxX = *std::max_element(water->x, water->x + water->corners);
		float waterMinY = *std::min_element(water->y, water->y + water->corners);
		float waterMaxY = *std::max_element(water->y, water->y + water->corners);
		if (waterMaxX >= minX && waterMinX <= maxX && waterMaxY >= minY && waterMinY <= maxY) {
			nearby.push_back(water);
		}
	}
	bool sea = minX < -SeaEdge || maxX > SeaEdge || minY < -SeaEdge || maxY > SeaEdge;
	if (nearby.empty() && !sea) {
		return;
	}
	for (int row = 0; row != solid.height; ++row) {
		for (int column = 0; column != solid.width; ++column) {
			float x = solid.bmin[0] + (column + 0.5f) * solid.cs;
			float y = -(solid.bmin[2] + (row + 0.5f) * solid.cs);
			float level;
			if (!waterAt(nearby, x, y, level)) {
				continue;
			}
			for (rcSpan* span = solid.spans[column + row * solid.width]; span != nullptr; span = span->next) {
				float top = solid.bmin[1] + span->smax * solid.ch;
				if (top < level - WaterDepth) {
					span->area = RC_NULL_AREA;
				}
			}
		}
	}
}

/**
 * Whether there is ground right behind an edge that is a wall, within a step up or down.
 */
bool groundBehind(const dtNavMeshQuery& query, const float* from, const float* to, float climb) {
	const float extents[3] = { 0.05f, climb, 0.05f };
	float length = dtVdist2D(from, to);
	dtQueryFilter filter;
	int found = 0;
	for (float share : { 0.25f, 0.5f, 0.75f }) {
		float at[3];
		float nearest[3];
		dtPolyRef ref = 0;
		dtVlerp(at, from, to, share);
		at[0] -= (to[2] - from[2]) / length * BehindWall;
		at[2] += (to[0] - from[0]) / length * BehindWall;
		query.findNearestPoly(at, extents, &filter, &ref, nearest);
		found += ref != 0 && dtVdist2D(at, nearest) < 0.02f ? 1 : 0;
	}
	return found > 1;
}

/**
 * A wall keeps the walker away on both sides, so one with ground right behind it is not there.
 */
int countFalseWalls(std::vector<uint8_t> data, float climb) {
	dtNavMesh mesh;
	dtNavMeshQuery query;
	dtMeshHeader* header = reinterpret_cast<dtMeshHeader*>(data.data());
	header->x = 0;
	header->y = 0;
	if (dtStatusFailed(mesh.init(data.data(), int(data.size()), 0)) || dtStatusFailed(query.init(&mesh, 1))) {
		return 0;
	}
	const dtMeshTile& tile = *static_cast<const dtNavMesh&>(mesh).getTile(0);
	int count = 0;
	for (int index = 0; index != header->polyCount; ++index) {
		const dtPoly& poly = tile.polys[index];
		for (int edge = 0; edge != poly.vertCount; ++edge) {
			const float* from = &tile.verts[poly.verts[edge] * 3];
			const float* to = &tile.verts[poly.verts[(edge + 1) % poly.vertCount] * 3];
			count += poly.neis[edge] == 0 && groundBehind(query, from, to, climb) ? 1 : 0;
		}
	}
	return count;
}

/**
 * Recast can cross the contour of a region with holes, which bends polygons and leaves walls where
 * there is none. Regions in strips have no holes, but make long and thin polygons.
 */
bool buildPolygons(rcContext& context, const rcConfig& config, const NavSettings& settings, rcCompactHeightfield& compact, bool strips, int x, int y, std::vector<uint8_t>& result) {
	bool split = strips ? rcBuildRegionsMonotone(&context, compact, config.borderSize, config.minRegionArea, config.mergeRegionArea) : rcBuildLayerRegions(&context, compact, config.borderSize, config.minRegionArea);
	if (!split) {
		return false;
	}
	rcContourSet* contours = rcAllocContourSet();
	rcPolyMesh* mesh = nullptr;
	rcPolyMeshDetail* detail = nullptr;
	auto release = [&]() {
		rcFreeContourSet(contours);
		rcFreePolyMesh(mesh);
		rcFreePolyMeshDetail(detail);
	};
	if (!rcBuildContours(&context, compact, config.maxSimplificationError, config.maxEdgeLen, *contours) || contours->nconts == 0) {
		release();
		return false;
	}
	mesh = rcAllocPolyMesh();
	if (!rcBuildPolyMesh(&context, *contours, config.maxVertsPerPoly, *mesh) || mesh->npolys == 0) {
		release();
		return false;
	}
	detail = rcAllocPolyMeshDetail();
	if (!rcBuildPolyMeshDetail(&context, *mesh, compact, config.detailSampleDist, config.detailSampleMaxError, *detail)) {
		release();
		return false;
	}
	for (int index = 0; index != mesh->npolys; ++index) {
		mesh->flags[index] = mesh->areas[index] == RC_WALKABLE_AREA ? WalkFlag : 0;
	}
	dtNavMeshCreateParams params;
	std::memset(&params, 0, sizeof params);
	params.verts = mesh->verts;
	params.vertCount = mesh->nverts;
	params.polys = mesh->polys;
	params.polyAreas = mesh->areas;
	params.polyFlags = mesh->flags;
	params.polyCount = mesh->npolys;
	params.nvp = mesh->nvp;
	params.detailMeshes = detail->meshes;
	params.detailVerts = detail->verts;
	params.detailVertsCount = detail->nverts;
	params.detailTris = detail->tris;
	params.detailTriCount = detail->ntris;
	params.walkableHeight = settings.height;
	params.walkableRadius = settings.radius;
	params.walkableClimb = settings.climb;
	params.tileX = x;
	params.tileY = y;
	params.tileLayer = 0;
	rcVcopy(params.bmin, mesh->bmin);
	rcVcopy(params.bmax, mesh->bmax);
	params.cs = config.cs;
	params.ch = config.ch;
	params.buildBvTree = true;
	unsigned char* data = nullptr;
	int size = 0;
	bool created = dtCreateNavMeshData(&params, &data, &size);
	release();
	if (!created) {
		return false;
	}
	result.assign(data, data + size);
	dtFree(data);
	return true;
}

}

void addNavBox(NavShape& mesh, float minX, float minY, float minZ, float maxX, float maxY, float maxZ) {
	int base = int(mesh.vertices.size() / 3);
	const float corners[8][3] = {
		{ minX, minY, minZ }, { maxX, minY, minZ }, { maxX, maxY, minZ }, { minX, maxY, minZ },
		{ minX, minY, maxZ }, { maxX, minY, maxZ }, { maxX, maxY, maxZ }, { minX, maxY, maxZ }
	};
	for (const auto& corner : corners) {
		mesh.vertices.insert(mesh.vertices.end(), { corner[0], corner[1], corner[2] });
	}
	const int faces[12][3] = {
		{ 0, 1, 2 }, { 0, 2, 3 }, { 4, 6, 5 }, { 4, 7, 6 }, { 0, 5, 1 }, { 0, 4, 5 },
		{ 1, 6, 2 }, { 1, 5, 6 }, { 2, 7, 3 }, { 2, 6, 7 }, { 3, 4, 0 }, { 3, 7, 4 }
	};
	for (const auto& face : faces) {
		mesh.triangles.insert(mesh.triangles.end(), { base + face[0], base + face[1], base + face[2] });
	}
}

NavShape navSphereOf(const Model& model) {
	Bounds bounds = model.bounds.radius > 0.0f ? model.bounds : measureModel(model);
	NavShape mesh;
	mesh.centre[0] = bounds.centreX;
	mesh.centre[1] = bounds.centreY;
	mesh.centre[2] = bounds.centreZ;
	mesh.radius = bounds.radius;
	return mesh;
}

NavShape navShapeOf(const Model& model) {
	NavShape mesh = navSphereOf(model);
	for (const Vertex& vertex : model.vertices) {
		mesh.vertices.insert(mesh.vertices.end(), { vertex.x / VertexScale, vertex.y / VertexScale, vertex.z / VertexScale });
	}
	for (const Face& face : model.faces) {
		mesh.triangles.insert(mesh.triangles.end(), { int(face.a), int(face.b), int(face.c) });
	}
	for (const Box& box : model.boxes) {
		addNavBox(mesh, box.minX, box.minY, box.minZ, box.maxX, box.maxY, box.maxZ);
	}
	for (const Sphere& sphere : model.spheres) {
		addNavBox(mesh, sphere.x - sphere.radius, sphere.y - sphere.radius, sphere.z - sphere.radius, sphere.x + sphere.radius, sphere.y + sphere.radius, sphere.z + sphere.radius);
	}
	return mesh;
}

NavPlaced placeNavShape(const NavShape& shape, const Placement& placement) {
	NavPlaced placed;
	placed.shape = &shape;
	rotationOf(placement, placed.rotation);
	placed.position[0] = placement.x;
	placed.position[1] = placement.y;
	placed.position[2] = placement.z;
	transform(placed.rotation, placed.position, shape.centre, placed.centre);
	placed.radius = shape.radius;
	return placed;
}

float navTileBorder(const NavSettings& settings) {
	return (settings.radius / settings.cellSize + 4.0f) * settings.cellSize;
}

bool buildNavTile(const NavSettings& settings, int x, int y, const std::vector<const NavPlaced*>& placed, const std::vector<const Water*>& waters, std::vector<uint8_t>& result, int& polygons, int& faults) {
	if (placed.empty()) {
		return false;
	}
	rcContext context(false);
	rcConfig config;
	std::memset(&config, 0, sizeof config);
	config.cs = settings.cellSize;
	config.walkableSlopeAngle = settings.slope;
	config.walkableRadius = int(std::ceil(settings.radius / settings.cellSize));
	config.maxEdgeLen = int(settings.edge / settings.cellSize);
	config.maxSimplificationError = settings.simplification;
	config.minRegionArea = settings.region * settings.region;
	config.mergeRegionArea = 20 * 20;
	config.maxVertsPerPoly = 6;
	config.tileSize = NavTileCells;
	config.borderSize = config.walkableRadius + 3;
	config.width = config.tileSize + config.borderSize * 2;
	config.height = config.tileSize + config.borderSize * 2;
	config.detailSampleDist = settings.detailDistance;
	config.detailSampleMaxError = settings.detailError;
	float cell = settings.cellSize;
	float tileSize = NavTileCells * cell;
	config.bmin[0] = settings.originX + x * tileSize - config.borderSize * cell;
	config.bmin[2] = settings.originZ + y * tileSize - config.borderSize * cell;
	config.bmax[0] = settings.originX + (x + 1) * tileSize + config.borderSize * cell;
	config.bmax[2] = settings.originZ + (y + 1) * tileSize + config.borderSize * cell;
	std::vector<float> vertices;
	std::vector<int> triangles;
	float low = 1e30f;
	float high = -1e30f;
	for (const NavPlaced* piece : placed) {
		int base = int(vertices.size() / 3);
		const std::vector<float>& local = piece->shape->vertices;
		for (size_t vertex = 0; vertex < local.size(); vertex += 3) {
			float world[3];
			transform(piece->rotation, piece->position, &local[vertex], world);
			vertices.insert(vertices.end(), { world[0], world[2], -world[1] });
			low = std::min(low, world[2]);
			high = std::max(high, world[2]);
		}
		const std::vector<int>& corners = piece->shape->triangles;
		for (size_t corner = 0; corner < corners.size(); corner += 3) {
			triangles.insert(triangles.end(), { base + corners[corner], base + corners[corner + 2], base + corners[corner + 1] });
		}
	}
	if (triangles.empty()) {
		return false;
	}
	config.ch = high - low > tallestTile(settings.cellHeight) ? ThickestCell : settings.cellHeight;
	low = std::max(low, std::min(DeepestFloor, high - tallestTile(config.ch)));
	high = std::min(high, low + tallestTile(config.ch));
	config.bmin[1] = low - 1.0f;
	config.bmax[1] = high + settings.height + 1.0f;
	config.walkableHeight = int(std::ceil(settings.height / config.ch - 0.01f));
	config.walkableClimb = int(settings.climb / config.ch + 0.01f);
	// Recast takes a slope for a ledge when two cells of it rise more than this.
	int ledge = std::max(config.walkableClimb, int(std::ceil(2.0f * cell * std::tan(settings.slope * RC_PI / 180.0f) / config.ch - 0.01f)));
	int vertexCount = int(vertices.size() / 3);
	int triangleCount = int(triangles.size() / 3);
	std::vector<unsigned char> areas(size_t(triangleCount), 0);
	rcHeightfield* solid = rcAllocHeightfield();
	rcCompactHeightfield* compact = nullptr;
	auto release = [&]() {
		rcFreeHeightField(solid);
		rcFreeCompactHeightfield(compact);
	};
	if (!rcCreateHeightfield(&context, *solid, config.width, config.height, config.bmin, config.bmax, config.cs, config.ch)) {
		release();
		return false;
	}
	rcMarkWalkableTriangles(&context, config.walkableSlopeAngle, vertices.data(), vertexCount, triangles.data(), triangleCount, areas.data());
	if (!rcRasterizeTriangles(&context, vertices.data(), vertexCount, triangles.data(), areas.data(), triangleCount, *solid, config.walkableClimb)) {
		release();
		return false;
	}
	rcFilterLowHangingWalkableObstacles(&context, config.walkableClimb, *solid);
	rcFilterLedgeSpans(&context, config.walkableHeight, ledge, *solid);
	rcFilterWalkableLowHeightSpans(&context, config.walkableHeight, *solid);
	drown(*solid, waters);
	compact = rcAllocCompactHeightfield();
	if (!rcBuildCompactHeightfield(&context, config.walkableHeight, config.walkableClimb, *solid, *compact)) {
		release();
		return false;
	}
	rcFreeHeightField(solid);
	solid = nullptr;
	if (!rcErodeWalkableArea(&context, config.walkableRadius, *compact)) {
		release();
		return false;
	}
	int fewest = INT_MAX;
	bool strips = false;
	for (int attempt = 0; attempt != settings.tries && fewest != 0 && config.maxSimplificationError >= FinestContour; ++attempt) {
		std::vector<uint8_t> data;
		if (!buildPolygons(context, config, settings, *compact, strips, x, y, data)) {
			break;
		}
		int count = markBent(data.data(), uint32_t(data.size())) + countFalseWalls(data, settings.climb);
		if (count < fewest) {
			fewest = count;
			result = std::move(data);
		}
		config.maxSimplificationError *= strips ? 0.9f : 1.0f;
		strips = !strips;
	}
	release();
	if (fewest == INT_MAX) {
		return false;
	}
	faults = fewest;
	polygons = reinterpret_cast<const dtMeshHeader*>(result.data())->polyCount;
	return true;
}

}
