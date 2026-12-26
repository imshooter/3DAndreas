#include "walkmesh.hpp"
#include "navmesh.hpp"

#include <DetourCommon.h>
#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>

namespace physics {

namespace {

static_assert(sizeof(dtPolyRef) == sizeof(uint64_t), "the navigation mesh needs 64 bit polygon references");

constexpr int MaxNodes = 8192;
constexpr int NearNodes = 4096;

/**
 * Room for tiles where the map has none, such as a base out at sea.
 */
constexpr uint32_t MostTiles = 1u << 17;

constexpr int MaxPolys = 2048;
constexpr float Snap = 3.0f;

/**
 * The nearest polygon is looked for this near first, then twice as far each time, and never farther
 * than from one end of the map to the other.
 */
constexpr float FirstLook = 4.0f;
constexpr float FarthestLook = 8192.0f;

constexpr float WalkStep = 0.5f;
constexpr float SamePlace = 0.001f;

/**
 * Two tiles join at a place when the ground of one is at most this far above that of the other: a step,
 * and what the heights of the mesh may be off.
 */
constexpr float LinkStep = 0.9f;
constexpr float LinkSpacing = 0.2f;

/**
 * How far from its edge towards its middle the height of a polygon is taken, as the edge itself may
 * count as outside.
 */
constexpr float LinkInset = 0.02f;
constexpr int RandomAttempts = 16;

void toMesh(const RoutePoint& point, float out[3]) {
	out[0] = point.x;
	out[1] = point.z;
	out[2] = -point.y;
}

RoutePoint fromMesh(const float* point) {
	return { point[0], -point[2], point[1] };
}

dtQueryFilter walkFilter() {
	dtQueryFilter filter;
	filter.setIncludeFlags(WalkFlag);
	filter.setExcludeFlags(0);
	return filter;
}

bool addTiles(NavmeshReader& reader, dtNavMesh& mesh, size_t& bytes) {
	for (uint32_t tile = 0; tile != reader.count(); ++tile) {
		uint32_t size;
		if (!reader.next(size)) {
			return false;
		}
		unsigned char* data = static_cast<unsigned char*>(dtAlloc(size, DT_ALLOC_PERM));
		if (data == nullptr || !reader.read(data, size)) {
			dtFree(data);
			return false;
		}
		markBent(data, size);
		if (dtStatusFailed(mesh.addTile(data, int(size), DT_TILE_FREE_DATA, 0, nullptr))) {
			dtFree(data);
			return false;
		}
		bytes += size;
	}
	return true;
}

}

WalkMesh::~WalkMesh() {
	clear();
}

void WalkMesh::clear() {
	if (worker_.joinable()) {
		worker_.join();
	}
	dtFreeNavMeshQuery(query_);
	query_ = nullptr;
	dtFreeNavMeshQuery(nearQuery_);
	nearQuery_ = nullptr;
	dtFreeNavMesh(mesh_);
	mesh_ = nullptr;
	tiles_ = 0;
	bytes_ = 0;
	started_ = false;
	damaged_ = false;
	done_.store(false);
	readyAt_.store(0);
}

void WalkMesh::load(const std::string& path) {
	clear();
	started_ = true;
	worker_ = std::thread([this, path]() {
		std::error_code error;
		damaged_ = !read(path) && std::filesystem::exists(path, error);
		readyAt_.store(std::chrono::steady_clock::now().time_since_epoch().count(), std::memory_order_relaxed);
		{
			std::lock_guard<std::mutex> lock(mutex_);
			done_.store(true, std::memory_order_release);
		}
		changed_.notify_all();
	});
}

bool WalkMesh::read(const std::string& path) {
	NavmeshHeader header;
	NavmeshReader reader;
	if (!reader.open(path, header)) {
		return false;
	}
	dtNavMeshParams params;
	std::memset(&params, 0, sizeof params);
	dtVcopy(params.orig, header.origin);
	params.tileWidth = header.tileWidth;
	params.tileHeight = header.tileHeight;
	params.maxTiles = int(std::max(reader.count(), std::min(header.maxTiles, MostTiles)));
	params.maxPolys = int(header.maxPolys);
	dtNavMesh* mesh = dtAllocNavMesh();
	dtNavMeshQuery* query = dtAllocNavMeshQuery();
	dtNavMeshQuery* nearQuery = dtAllocNavMeshQuery();
	size_t bytes = 0;
	if (mesh == nullptr || query == nullptr || nearQuery == nullptr || dtStatusFailed(mesh->init(&params)) || !addTiles(reader, *mesh, bytes) || dtStatusFailed(query->init(mesh, MaxNodes)) || dtStatusFailed(nearQuery->init(mesh, NearNodes))) {
		dtFreeNavMeshQuery(query);
		dtFreeNavMeshQuery(nearQuery);
		dtFreeNavMesh(mesh);
		return false;
	}
	mesh_ = mesh;
	query_ = query;
	nearQuery_ = nearQuery;
	header_ = header;
	tiles_ = reader.count();
	bytes_ = bytes;
	return true;
}

bool WalkMesh::ready() const {
	return done_.load(std::memory_order_acquire);
}

std::chrono::steady_clock::time_point WalkMesh::readyAt() const {
	return std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(readyAt_.load(std::memory_order_relaxed)));
}

bool WalkMesh::loaded() const {
	if (!done_.load(std::memory_order_acquire)) {
		if (!started_) {
			return false;
		}
		std::unique_lock<std::mutex> lock(mutex_);
		changed_.wait(lock, [this]() {
			return done_.load(std::memory_order_acquire);
		});
	}
	return mesh_ != nullptr;
}

bool WalkMesh::damaged() const {
	return ready() && damaged_;
}

const NavmeshHeader& WalkMesh::header() const {
	return header_;
}

void WalkMesh::replace(int x, int y, const std::vector<uint8_t>& data) {
	if (!loaded()) {
		return;
	}
	dtTileRef old = mesh_->getTileRefAt(x, y, 0);
	if (old != 0) {
		bytes_ -= size_t(mesh_->getTileByRef(old)->dataSize);
		--tiles_;
		mesh_->removeTile(old, nullptr, nullptr);
	}
	if (data.empty()) {
		return;
	}
	unsigned char* copy = static_cast<unsigned char*>(dtAlloc(int(data.size()), DT_ALLOC_PERM));
	if (copy == nullptr) {
		return;
	}
	std::memcpy(copy, data.data(), data.size());
	if (dtStatusFailed(mesh_->addTile(copy, int(data.size()), DT_TILE_FREE_DATA, 0, nullptr))) {
		dtFree(copy);
		return;
	}
	bytes_ += data.size();
	++tiles_;
	uint64_t tile = mesh_->getTileRefAt(x, y, 0);
	trimLinks(x, y, 0);
	trimLinks(x - 1, y, tile);
	trimLinks(x + 1, y, tile);
	trimLinks(x, y - 1, tile);
	trimLinks(x, y + 1, tile);
}

/**
 * Detour joins two tiles where the straight edges of their polygons come close or cross. A ramp along the
 * border crosses the floor over it, and people would walk from one to the other through the air. This
 * keeps the longest part of each link where the ground of both sides meets, and drops a link without
 * one. `with` picks the links to one tile, `0` those to all.
 */
void WalkMesh::trimLinks(int x, int y, uint64_t with) {
	dtMeshTile* tile = const_cast<dtMeshTile*>(mesh_->getTileAt(x, y, 0));
	if (tile == nullptr || tile->header == nullptr) {
		return;
	}
	auto middleOf = [](const dtMeshTile& of, const dtPoly& poly, float middle[3]) {
		dtVset(middle, 0.0f, 0.0f, 0.0f);
		for (int corner = 0; corner != poly.vertCount; ++corner) {
			dtVmad(middle, middle, &of.verts[poly.verts[corner] * 3], 1.0f / float(poly.vertCount));
		}
	};
	auto heightOf = [this](dtPolyRef ref, const float* middle, const float* at, float& height) {
		float inside[3];
		dtVlerp(inside, at, middle, LinkInset);
		return dtStatusSucceed(query_->getPolyHeight(ref, inside, &height));
	};
	dtPolyRef base = mesh_->getPolyRefBase(tile);
	for (int index = 0; index != tile->header->polyCount; ++index) {
		dtPoly& poly = tile->polys[index];
		dtPolyRef ref = base | dtPolyRef(index);
		float middle[3];
		middleOf(*tile, poly, middle);
		unsigned int before = DT_NULL_LINK;
		unsigned int next;
		for (unsigned int current = poly.firstLink; current != DT_NULL_LINK; current = next) {
			dtLink& link = tile->links[current];
			next = link.next;
			const dtMeshTile* otherTile;
			const dtPoly* other;
			// A link within the tile has no side.
			if (link.side == 0xff || (with != 0 && mesh_->decodePolyIdTile(link.ref) != mesh_->decodePolyIdTile(with)) || dtStatusFailed(mesh_->getTileAndPolyByRef(link.ref, &otherTile, &other))) {
				before = current;
				continue;
			}
			float otherMiddle[3];
			middleOf(*otherTile, *other, otherMiddle);
			const float* a = &tile->verts[poly.verts[link.edge] * 3];
			const float* b = &tile->verts[poly.verts[(link.edge + 1) % poly.vertCount] * 3];
			float first = float(link.bmin) / 255.0f;
			float size = float(link.bmax) / 255.0f - first;
			int parts = std::max(int(std::ceil(dtVdist2D(a, b) * size / LinkSpacing)), 1);
			int keptFrom = 0;
			int kept = 0;
			int run = 0;
			for (int part = 0; part != parts; ++part) {
				float at[3];
				float here;
				float there;
				dtVlerp(at, a, b, first + size * (float(part) + 0.5f) / float(parts));
				bool meets = !heightOf(ref, middle, at, here) || !heightOf(link.ref, otherMiddle, at, there) || std::abs(here - there) <= LinkStep;
				run = meets ? run + 1 : 0;
				if (run > kept) {
					kept = run;
					keptFrom = part + 1 - run;
				}
			}
			if (kept == 0) {
				if (before == DT_NULL_LINK) {
					poly.firstLink = next;
				} else {
					tile->links[before].next = next;
				}
				link.next = tile->linksFreeList;
				tile->linksFreeList = current;
				continue;
			}
			if (kept != parts) {
				link.bmin = static_cast<unsigned char>(255.0f * (first + size * float(keptFrom) / float(parts)));
				link.bmax = static_cast<unsigned char>(255.0f * (first + size * float(keptFrom + kept) / float(parts)));
			}
			before = current;
		}
	}
}

size_t WalkMesh::tileCount() const {
	return loaded() ? tiles_ : 0;
}

size_t WalkMesh::byteCount() const {
	return loaded() ? bytes_ : 0;
}

bool WalkMesh::place(const RoutePoint& at, float reach, uint64_t& ref, float point[3]) const {
	float centre[3];
	toMesh(at, centre);
	if (!dtVisfinite(centre)) {
		return false;
	}
	float extents[3] = { reach, reach * 2.0f, reach };
	dtQueryFilter filter = walkFilter();
	dtPolyRef found = 0;
	if (dtStatusFailed(query_->findNearestPoly(centre, extents, &filter, &found, point)) || found == 0) {
		return false;
	}
	ref = found;
	return true;
}

bool WalkMesh::nearest(const RoutePoint& at, float reach, RoutePoint& point) const {
	if (!loaded() || !(reach > 0.0f)) {
		return false;
	}
	float centre[3];
	toMesh(at, centre);
	float farthest = std::min(reach, FarthestLook);
	for (float look = std::min(FirstLook, farthest);; look = std::min(look * 2.0f, farthest)) {
		dtPolyRef ref;
		float found[3];
		bool any = place(at, look, ref, found);
		if (any && (look == farthest || dtVdistSqr(centre, found) <= look * look)) {
			point = fromMesh(found);
			return true;
		}
		if (look == farthest) {
			return false;
		}
	}
}

bool WalkMesh::random(const RoutePoint& at, float radius, float (*unit)(), RoutePoint& point) const {
	dtPolyRef start;
	float centre[3];
	if (!loaded() || !(radius > 0.0f) || !place(at, Snap, start, centre)) {
		return false;
	}
	dtQueryFilter filter = walkFilter();
	for (int attempt = 0; attempt != RandomAttempts; ++attempt) {
		dtPolyRef found = 0;
		float position[3];
		if (dtStatusFailed(query_->findRandomPointAroundCircle(start, centre, radius, &filter, unit, &found, position)) || found == 0) {
			return false;
		}
		if (dtVdist2DSqr(position, centre) <= radius * radius) {
			point = fromMesh(position);
			return true;
		}
	}
	return false;
}

struct WalkMesh::Corridor {
	std::vector<float> corners;
	std::vector<dtPolyRef> refs;
	int count = 0;
};

bool WalkMesh::corridor(const dtNavMeshQuery& query, const RoutePoint& from, const RoutePoint& to, bool partial, int options, Corridor& found) const {
	dtPolyRef startRef;
	dtPolyRef endRef;
	float start[3];
	float end[3];
	if (!loaded() || !place(from, Snap, startRef, start) || !place(to, Snap, endRef, end)) {
		return false;
	}
	dtQueryFilter filter = walkFilter();
	dtPolyRef polys[MaxPolys];
	int count = 0;
	dtStatus status = query.findPath(startRef, endRef, start, end, &filter, polys, &count, MaxPolys);
	if (dtStatusFailed(status) || count == 0) {
		return false;
	}
	if (dtStatusDetail(status, DT_PARTIAL_RESULT) || polys[count - 1] != endRef) {
		float target[3];
		dtVcopy(target, end);
		if (!partial || dtStatusFailed(query_->closestPointOnPoly(polys[count - 1], target, end, nullptr))) {
			return false;
		}
	}
	found.corners.resize(size_t(MaxPolys) * 3);
	found.refs.resize(MaxPolys);
	return !dtStatusFailed(query_->findStraightPath(start, end, polys, count, found.corners.data(), nullptr, found.refs.data(), &found.count, MaxPolys, options)) && found.count != 0;
}

bool WalkMesh::path(const RoutePoint& from, const RoutePoint& to, std::vector<RoutePoint>& points, float& length, bool partial) const {
	Corridor found;
	if (!loaded() || !corridor(*query_, from, to, partial, 0, found)) {
		return false;
	}
	points.clear();
	length = 0.0f;
	for (int index = 0; index != found.count; ++index) {
		RoutePoint point = fromMesh(&found.corners[size_t(index) * 3]);
		if (!points.empty()) {
			const RoutePoint& last = points.back();
			length += std::sqrt((point.x - last.x) * (point.x - last.x) + (point.y - last.y) * (point.y - last.y) + (point.z - last.z) * (point.z - last.z));
		}
		points.push_back(point);
	}
	return true;
}

bool WalkMesh::walk(const RoutePoint& from, const RoutePoint& to, std::vector<RoutePoint>& points, bool partial) const {
	Corridor found;
	if (!loaded() || !corridor(*nearQuery_, from, to, partial, DT_STRAIGHTPATH_ALL_CROSSINGS, found)) {
		return false;
	}
	points.clear();
	// A corner has the height of the straight edge it lies on, which can be metres off where the edge
	// runs along stairs, so each point takes the height of the polygon walked there.
	auto add = [&](float* point, dtPolyRef ref) {
		float height;
		if (dtStatusSucceed(query_->getPolyHeight(ref, point, &height))) {
			point[1] = height;
		}
		points.push_back(fromMesh(point));
	};
	float point[3];
	dtVcopy(point, found.corners.data());
	add(point, found.refs[0]);
	for (int index = 1; index < found.count; ++index) {
		const float* a = &found.corners[size_t(index - 1) * 3];
		const float* b = &found.corners[size_t(index) * 3];
		float length = dtVdist2D(a, b);
		if (length < SamePlace) {
			continue;
		}
		int steps = int(std::ceil(length / WalkStep));
		for (int step = 1; step <= steps; ++step) {
			dtVlerp(point, a, b, float(step) / float(steps));
			add(point, found.refs[size_t(index - 1)]);
		}
	}
	return true;
}

bool WalkMesh::raycast(const RoutePoint& from, const RoutePoint& to, RoutePoint& hit) const {
	dtPolyRef startRef;
	float start[3];
	if (!loaded() || !place(from, Snap, startRef, start)) {
		hit = from;
		return true;
	}
	float end[3];
	toMesh(to, end);
	dtQueryFilter filter = walkFilter();
	filter.setExcludeFlags(BentFlag);
	float t = 0.0f;
	float normal[3];
	dtPolyRef polys[MaxPolys];
	int count = 0;
	if (dtStatusFailed(query_->raycast(startRef, start, end, &filter, &t, normal, polys, &count, MaxPolys))) {
		hit = from;
		return true;
	}
	if (t > 1.0f) {
		return false;
	}
	float position[3];
	dtVlerp(position, start, end, t);
	float height = position[1];
	if (count > 0 && dtStatusSucceed(query_->getPolyHeight(polys[count - 1], position, &height))) {
		position[1] = height;
	}
	hit = fromMesh(position);
	return true;
}

}
