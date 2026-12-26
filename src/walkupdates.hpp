#pragma once

#include "navtile.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace physics {

/**
 * @brief      Keeps the navigation mesh in step with what scripts change: the static bodies they
 *             create, move and destroy, and the map objects they remove.
 *
 * The mesh is one for every virtual world, so it has what stands in world `0` or in every world, and
 * outside the interiors. A change marks the tiles it touches, and threads of low priority build them
 * again a moment later. Only the thread of the server reads the mesh and puts tiles in it, so a walk
 * found meanwhile takes the tiles as they were. A tile with nothing left of the scripts is built with
 * the numbers of the map, so it is the one of the file again.
 */
class WalkUpdates {
public:
	WalkUpdates() = default;
	WalkUpdates(const WalkUpdates&) = delete;
	WalkUpdates& operator=(const WalkUpdates&) = delete;
	~WalkUpdates();

	/**
	 * @brief      Start the threads, once the map is loaded. Nothing below does anything before.
	 */
	void start(int threads);

	void clear();

	/**
	 * @brief      A static body was created, moved or destroyed, or came to another world.
	 */
	void bodyChanged(int index);

	/**
	 * @brief      Whether people may walk where a map object stood, as it is removed.
	 */
	void buildingChanged(uint32_t placement, bool gone);

	void tick();

	/**
	 * @brief      How many tiles are yet to be built again.
	 */
	size_t pending() const;

private:
	using Clock = std::chrono::steady_clock;

	struct TileRange {
		int left = 0;
		int bottom = 0;
		int right = -1;
		int top = -1;
	};

	/**
	 * A static body where it stands. One without a model brings its own shape.
	 */
	struct Piece {
		const Model* model = nullptr;
		std::shared_ptr<const NavShape> shape;
		Placement placement;
	};

	struct Job {
		uint64_t tile = 0;
		std::vector<Piece> pieces;
	};

	struct Result {
		uint64_t tile = 0;
		std::vector<uint8_t> data;
	};

	void work();
	void build(const Job& job, Result& result);
	void indexPlacements();
	TileRange rangeOf(float minX, float minY, float maxX, float maxY) const;
	void settleBody(int index);
	void settlePlacement(uint32_t index);
	void mark(const TileRange& range);
	Job jobFor(uint64_t tile);

	NavSettings mapSettings_;
	NavSettings builtSettings_;
	float tileSize_ = 0.0f;
	bool started_ = false;
	bool announced_ = false;
	Clock::time_point firstChange_;
	size_t built_ = 0;

	std::vector<const Model*> placementModels_;
	std::unique_ptr<std::atomic<uint8_t>[]> gone_;
	std::vector<const Water*> waters_;
	std::unordered_map<uint64_t, std::vector<uint32_t>> placementTiles_;
	std::unique_ptr<std::once_flag> indexed_;

	std::vector<int> changedBodies_;
	std::vector<uint32_t> changedPlacements_;
	std::unordered_map<int, TileRange> bodyRanges_;
	std::unordered_map<uint64_t, std::vector<int>> bodyTiles_;
	std::deque<std::pair<Clock::time_point, uint64_t>> dirty_;
	std::unordered_set<uint64_t> marked_;
	std::unordered_set<uint64_t> building_;

	std::vector<std::thread> workers_;
	std::mutex mutex_;
	std::condition_variable wake_;
	bool stopping_ = false;
	std::deque<Job> jobs_;
	std::vector<Result> results_;
};

}
