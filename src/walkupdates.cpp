#include "physics.hpp"

#include <algorithm>
#include <cmath>

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace physics {

namespace {

/**
 * How long a changed tile waits, so that a map or a door that opens is built once rather than for every
 * object of it.
 */
constexpr std::chrono::milliseconds SettleTime(1000);

/**
 * What a tick spends at most on taking in changes, and again on putting tiles in the mesh.
 */
constexpr std::chrono::microseconds TickBudget(1000);

/**
 * How the tiles round the objects of scripts are built. What players build has higher steps, narrower
 * gaps, steeper stairs and smaller floors than the map, and players walk all of them. The second try
 * mends most of the faults that can be mended, and more of them would double the time after a start.
 */
NavSettings builtSettings() {
	NavSettings settings;
	settings.radius = 0.2f;
	settings.climb = 0.65f;
	settings.slope = 60.0f;
	settings.region = 6;
	settings.simplification = 1.3f;
	settings.tries = 2;
	return settings;
}

constexpr size_t JobsPerThread = 4;
constexpr int TriangleBatch = 64;

uint64_t keyOf(int x, int y) {
	return (uint64_t(uint32_t(y)) << 32) | uint32_t(x);
}

int columnOf(uint64_t tile) {
	return int(uint32_t(tile));
}

int rowOf(uint64_t tile) {
	return int(uint32_t(tile >> 32));
}

void lowerPriority() {
#ifdef _WIN32
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_LOWEST);
#else
	setpriority(PRIO_PROCESS, id_t(syscall(SYS_gettid)), 19);
#endif
}

bool stands(int index) {
	const State& s = state();
	const Body* body = findBody(index);
	return body != nullptr && body->kind == Kind::Static && body->world <= 0 && body->interior <= 0
		&& std::find(s.travelling.begin(), s.travelling.end(), index) == s.travelling.end();
}

/**
 * The triangles of a body without a model, such as a box.
 */
std::shared_ptr<const NavShape> trianglesOf(const JPH::Shape& shape) {
	auto mesh = std::make_shared<NavShape>();
	JPH::Shape::GetTrianglesContext context;
	JPH::Float3 corners[TriangleBatch * 3];
	shape.GetTrianglesStart(context, JPH::AABox::sBiggest(), shape.GetCenterOfMass(), JPH::Quat::sIdentity(), JPH::Vec3::sOne());
	while (int count = shape.GetTrianglesNext(context, TriangleBatch, corners)) {
		for (int corner = 0; corner != count * 3; ++corner) {
			mesh->triangles.push_back(int(mesh->vertices.size() / 3));
			mesh->vertices.insert(mesh->vertices.end(), { corners[corner].x, corners[corner].y, corners[corner].z });
		}
	}
	return mesh;
}

}

WalkUpdates::~WalkUpdates() {
	clear();
}

void WalkUpdates::start(int threads) {
	clear();
	const State& s = state();
	placementModels_.reserve(s.placements.size());
	for (const Placement& placement : s.placements) {
		auto model = s.models.find(placement.modelid);
		placementModels_.push_back(model == s.models.end() ? nullptr : &model->second);
	}
	gone_.reset(new std::atomic<uint8_t>[s.placements.size()]());
	for (const Water& water : s.waters) {
		waters_.push_back(&water);
	}
	indexed_ = new std::once_flag();
	started_ = true;
	for (int worker = 0; worker < std::max(threads, 1); ++worker) {
		workers_.emplace_back([this]() {
			lowerPriority();
			work();
		});
	}
}

void WalkUpdates::clear() {
	{
		std::lock_guard<std::mutex> lock(mutex_);
		stopping_ = true;
	}
	wake_.notify_all();
	for (std::thread& worker : workers_) {
		worker.join();
	}
	workers_.clear();
	delete indexed_;
	indexed_ = nullptr;
	stopping_ = false;
	started_ = false;
	announced_ = false;
	tileSize_ = 0.0f;
	built_ = 0;
	placementModels_.clear();
	gone_.reset();
	waters_.clear();
	placementTiles_.clear();
	changedBodies_.clear();
	changedPlacements_.clear();
	bodyRanges_.clear();
	bodyTiles_.clear();
	dirty_.clear();
	marked_.clear();
	building_.clear();
	jobs_.clear();
	results_.clear();
	shapes_.clear();
}

void WalkUpdates::bodyChanged(int index) {
	if (started_ && (changedBodies_.empty() || changedBodies_.back() != index)) {
		changedBodies_.push_back(index);
	}
}

void WalkUpdates::buildingChanged(uint32_t placement, bool gone) {
	if (started_ && gone_[placement].exchange(gone ? 1 : 0) != uint8_t(gone ? 1 : 0)) {
		changedPlacements_.push_back(placement);
	}
}

size_t WalkUpdates::pending() const {
	return changedBodies_.size() + changedPlacements_.size() + marked_.size() + building_.size();
}

WalkUpdates::TileRange WalkUpdates::rangeOf(float minX, float minY, float maxX, float maxY) const {
	// Detour has the Y axis of the game the other way round.
	float border = navTileBorder(settings_);
	TileRange range;
	range.left = int(std::floor((minX - border - settings_.originX) / tileSize_));
	range.right = int(std::floor((maxX + border - settings_.originX) / tileSize_));
	range.bottom = int(std::floor((-maxY - border - settings_.originZ) / tileSize_));
	range.top = int(std::floor((-minY + border - settings_.originZ) / tileSize_));
	return range;
}

void WalkUpdates::mark(const TileRange& range) {
	Clock::time_point due = Clock::now() + SettleTime;
	for (int row = range.bottom; row <= range.top; ++row) {
		for (int column = range.left; column <= range.right; ++column) {
			uint64_t tile = keyOf(column, row);
			if (marked_.insert(tile).second) {
				dirty_.emplace_back(due, tile);
			}
		}
	}
}

void WalkUpdates::settleBody(int index) {
	auto known = bodyRanges_.find(index);
	if (known != bodyRanges_.end()) {
		const TileRange range = known->second;
		for (int row = range.bottom; row <= range.top; ++row) {
			for (int column = range.left; column <= range.right; ++column) {
				auto tile = bodyTiles_.find(keyOf(column, row));
				std::vector<int>& here = tile->second;
				here.erase(std::remove(here.begin(), here.end(), index), here.end());
				if (here.empty()) {
					bodyTiles_.erase(tile);
				}
			}
		}
		bodyRanges_.erase(known);
		mark(range);
	}
	if (!stands(index)) {
		return;
	}
	JPH::AABox box = state().system->GetBodyInterface().GetTransformedShape(findBody(index)->id).GetWorldSpaceBounds();
	TileRange range = rangeOf(box.mMin.GetX(), box.mMin.GetY(), box.mMax.GetX(), box.mMax.GetY());
	for (int row = range.bottom; row <= range.top; ++row) {
		for (int column = range.left; column <= range.right; ++column) {
			bodyTiles_[keyOf(column, row)].push_back(index);
		}
	}
	bodyRanges_.emplace(index, range);
	mark(range);
}

void WalkUpdates::settlePlacement(uint32_t index) {
	const State& s = state();
	const JPH::BodyID& id = s.placementBodies[index];
	if (id.IsInvalid()) {
		return;
	}
	JPH::AABox box = s.system->GetBodyInterface().GetTransformedShape(id).GetWorldSpaceBounds();
	mark(rangeOf(box.mMin.GetX(), box.mMin.GetY(), box.mMax.GetX(), box.mMax.GetY()));
}

WalkUpdates::Job WalkUpdates::jobFor(uint64_t tile) {
	Job job;
	job.tile = tile;
	auto found = bodyTiles_.find(tile);
	if (found == bodyTiles_.end()) {
		return job;
	}
	JPH::BodyInterface& bodies = state().system->GetBodyInterface();
	for (int index : found->second) {
		const Body* body = findBody(index);
		if (body == nullptr) {
			continue;
		}
		Piece piece;
		piece.model = body->modelid >= 0 ? findModel(body->modelid) : nullptr;
		if (piece.model == nullptr) {
			piece.shape = trianglesOf(*bodies.GetShape(body->id));
		}
		JPH::RVec3 position = bodies.GetPosition(body->id);
		JPH::Quat turn = bodies.GetRotation(body->id);
		piece.placement.x = float(position.GetX());
		piece.placement.y = float(position.GetY());
		piece.placement.z = float(position.GetZ());
		piece.placement.qx = turn.GetX();
		piece.placement.qy = turn.GetY();
		piece.placement.qz = turn.GetZ();
		// The files of the game turn the other way round.
		piece.placement.qw = -turn.GetW();
		job.pieces.push_back(std::move(piece));
	}
	return job;
}

void WalkUpdates::tick() {
	State& s = state();
	if (!started_ || pending() == 0 || !s.walkMesh.ready()) {
		return;
	}
	if (!s.walkMesh.loaded()) {
		clear();
		return;
	}
	Clock::time_point now = Clock::now();
	if (tileSize_ == 0.0f) {
		const NavmeshHeader& header = s.walkMesh.header();
		settings_ = builtSettings();
		settings_.cellSize = header.cellSize;
		settings_.originX = header.origin[0];
		settings_.originZ = header.origin[2];
		tileSize_ = header.tileWidth;
		firstChange_ = now;
	}
	while (!changedBodies_.empty() && Clock::now() - now < TickBudget) {
		int index = changedBodies_.back();
		changedBodies_.pop_back();
		settleBody(index);
	}
	while (!changedPlacements_.empty() && Clock::now() - now < TickBudget) {
		uint32_t index = changedPlacements_.back();
		changedPlacements_.pop_back();
		settlePlacement(index);
	}

	std::vector<Result> results;
	size_t waiting;
	{
		std::lock_guard<std::mutex> lock(mutex_);
		results.swap(results_);
		waiting = jobs_.size();
	}
	now = Clock::now();
	size_t applied = 0;
	while (applied != results.size() && (applied == 0 || Clock::now() - now < TickBudget)) {
		const Result& result = results[applied++];
		s.walkMesh.replace(columnOf(result.tile), rowOf(result.tile), result.data);
		building_.erase(result.tile);
		++built_;
	}
	if (applied != results.size()) {
		std::lock_guard<std::mutex> lock(mutex_);
		results_.insert(results_.begin(), std::make_move_iterator(results.begin() + std::ptrdiff_t(applied)), std::make_move_iterator(results.end()));
	}

	// Changes still to be taken in may touch the tiles that are due.
	if (changedBodies_.empty() && changedPlacements_.empty()) {
		for (size_t left = dirty_.size(); left != 0 && waiting < workers_.size() * JobsPerThread && dirty_.front().first <= now; --left) {
			uint64_t tile = dirty_.front().second;
			dirty_.pop_front();
			if (building_.count(tile) != 0) {
				dirty_.emplace_back(now + SettleTime, tile);
				continue;
			}
			marked_.erase(tile);
			building_.insert(tile);
			Job job = jobFor(tile);
			{
				std::lock_guard<std::mutex> lock(mutex_);
				jobs_.push_back(std::move(job));
			}
			++waiting;
			wake_.notify_one();
		}
	}

	if (pending() == 0) {
		{
			std::lock_guard<std::mutex> lock(shapesMutex_);
			shapes_.clear();
		}
		if (!announced_) {
			announced_ = true;
			host::print("3DAndreas " A3D_VERSION ": %u tiles of navigation mesh built again round the objects of the server in %.1f s", unsigned(built_), std::chrono::duration<double>(Clock::now() - firstChange_).count());
		}
	}
}

void WalkUpdates::work() {
	while (true) {
		Job job;
		{
			std::unique_lock<std::mutex> lock(mutex_);
			wake_.wait(lock, [this]() {
				return stopping_ || !jobs_.empty();
			});
			if (stopping_) {
				return;
			}
			job = std::move(jobs_.front());
			jobs_.pop_front();
		}
		std::call_once(*indexed_, [this]() {
			indexPlacements();
		});
		Result result;
		build(job, result);
		std::lock_guard<std::mutex> lock(mutex_);
		results_.push_back(std::move(result));
	}
}

void WalkUpdates::indexPlacements() {
	const std::vector<Placement>& placements = state().placements;
	for (uint32_t index = 0; index != uint32_t(placements.size()); ++index) {
		const Model* model = placementModels_[index];
		if (model == nullptr) {
			continue;
		}
		NavPlaced placed = placeNavShape(navSphereOf(*model), placements[index]);
		TileRange range = rangeOf(placed.centre[0] - placed.radius, placed.centre[1] - placed.radius, placed.centre[0] + placed.radius, placed.centre[1] + placed.radius);
		for (int row = range.bottom; row <= range.top; ++row) {
			for (int column = range.left; column <= range.right; ++column) {
				placementTiles_[keyOf(column, row)].push_back(index);
			}
		}
	}
}

const NavShape& WalkUpdates::shapeOf(const Model* model) {
	{
		std::lock_guard<std::mutex> lock(shapesMutex_);
		auto found = shapes_.find(model);
		if (found != shapes_.end()) {
			return *found->second;
		}
	}
	auto shape = std::make_unique<NavShape>(navShapeOf(*model));
	std::lock_guard<std::mutex> lock(shapesMutex_);
	return *shapes_.emplace(model, std::move(shape)).first->second;
}

void WalkUpdates::build(const Job& job, Result& result) {
	const std::vector<Placement>& placements = state().placements;
	std::vector<NavPlaced> placed;
	auto found = placementTiles_.find(job.tile);
	if (found != placementTiles_.end()) {
		for (uint32_t index : found->second) {
			if (gone_[index] == 0) {
				placed.push_back(placeNavShape(shapeOf(placementModels_[index]), placements[index]));
			}
		}
	}
	for (const Piece& piece : job.pieces) {
		placed.push_back(placeNavShape(piece.shape != nullptr ? *piece.shape : shapeOf(piece.model), piece.placement));
	}
	std::vector<const NavPlaced*> solid;
	for (const NavPlaced& piece : placed) {
		if (!piece.shape->triangles.empty()) {
			solid.push_back(&piece);
		}
	}
	result.tile = job.tile;
	int polygons = 0;
	int faults = 0;
	if (!buildNavTile(settings_, columnOf(job.tile), rowOf(job.tile), solid, waters_, result.data, polygons, faults)) {
		result.data.clear();
	}
}

}
