#include "../src/database.hpp"
#include "../src/navmesh.hpp"
#include "../src/navtile.hpp"

#include <DetourCommon.h>
#include <DetourNavMesh.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace physics;

namespace {

constexpr float MapEdge = 4000.0f;

struct Settings : NavSettings {
	int threads = 0;
	float minX = -MapEdge;
	float minY = -MapEdge;
	float maxX = MapEdge;
	float maxY = MapEdge;
};

class Builder {
public:
	Builder(const Database& database, const Settings& settings) : database_(database), settings_(settings) {
	}

	bool build(std::vector<NavmeshTile>& tiles, NavmeshHeader& header) {
		prepare();
		header.origin[0] = settings_.originX;
		header.origin[1] = 0.0f;
		header.origin[2] = settings_.originZ;
		header.tileWidth = NavTileCells * settings_.cellSize;
		header.tileHeight = NavTileCells * settings_.cellSize;
		uint32_t count = uint32_t(columns_ * rows_);
		header.maxTiles = 1;
		while (header.maxTiles < count) {
			header.maxTiles <<= 1;
		}
		header.maxPolys = 1u << 16;
		header.radius = settings_.radius;
		header.height = settings_.height;
		header.climb = settings_.climb;
		header.cellSize = settings_.cellSize;
		header.cellHeight = settings_.cellHeight;
		int threads = settings_.threads > 0 ? settings_.threads : int(std::max(1u, std::thread::hardware_concurrency()));
		std::atomic<int> next(0);
		std::atomic<int> done(0);
		std::mutex lock;
		std::vector<std::thread> workers;
		auto started = std::chrono::steady_clock::now();
		for (int worker = 0; worker != threads; ++worker) {
			workers.emplace_back([&]() {
				while (true) {
					int index = next++;
					if (index >= int(count)) {
						break;
					}
					NavmeshTile tile;
					tile.x = index % columns_;
					tile.y = index / columns_;
					if (buildTile(tile)) {
						std::lock_guard<std::mutex> guard(lock);
						tiles.push_back(std::move(tile));
					}
					int finished = ++done;
					if (finished % 2000 == 0) {
						double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
						std::printf("%d of %u tiles in %.0f s\n", finished, count, seconds);
					}
				}
			});
		}
		for (std::thread& worker : workers) {
			worker.join();
		}
		std::sort(tiles.begin(), tiles.end(), [](const NavmeshTile& a, const NavmeshTile& b) {
			return a.y != b.y ? a.y < b.y : a.x < b.x;
		});
		return true;
	}

	size_t polygons() const {
		return polygons_;
	}

	size_t faults() const {
		return faults_;
	}

private:
	void prepare() {
		for (const auto& entry : database_.models) {
			meshes_.emplace(entry.first, navShapeOf(entry.second));
		}
		for (const Placement& placement : database_.placements) {
			auto mesh = meshes_.find(placement.modelid);
			if (mesh == meshes_.end() || mesh->second.triangles.empty()) {
				continue;
			}
			NavPlaced placed = placeNavShape(mesh->second, placement);
			if (placed.centre[0] + placed.radius < settings_.minX || placed.centre[0] - placed.radius > settings_.maxX || placed.centre[1] + placed.radius < settings_.minY || placed.centre[1] - placed.radius > settings_.maxY) {
				continue;
			}
			placed_.push_back(placed);
		}
		float tile = NavTileCells * settings_.cellSize;
		settings_.originX = settings_.minX;
		settings_.originZ = -settings_.maxY;
		columns_ = int(std::ceil((settings_.maxX - settings_.minX) / tile));
		rows_ = int(std::ceil((settings_.maxY - settings_.minY) / tile));
		cells_.assign(size_t(columns_) * size_t(rows_), {});
		float border = navTileBorder(settings_);
		for (uint32_t index = 0; index != uint32_t(placed_.size()); ++index) {
			const NavPlaced& placed = placed_[index];
			float minX = placed.centre[0] - placed.radius - border;
			float maxX = placed.centre[0] + placed.radius + border;
			float minZ = -placed.centre[1] - placed.radius - border;
			float maxZ = -placed.centre[1] + placed.radius + border;
			int left = std::max(int(std::floor((minX - settings_.originX) / tile)), 0);
			int right = std::min(int(std::floor((maxX - settings_.originX) / tile)), columns_ - 1);
			int bottom = std::max(int(std::floor((minZ - settings_.originZ) / tile)), 0);
			int top = std::min(int(std::floor((maxZ - settings_.originZ) / tile)), rows_ - 1);
			for (int row = bottom; row <= top; ++row) {
				for (int column = left; column <= right; ++column) {
					cells_[size_t(row) * size_t(columns_) + size_t(column)].push_back(index);
				}
			}
		}
		for (const Water& water : database_.waters) {
			waters_.push_back(&water);
		}
		std::printf("%zu placements in %d by %d tiles of %.1f m\n", placed_.size(), columns_, rows_, tile);
	}

	bool buildTile(NavmeshTile& tile) {
		std::vector<const NavPlaced*> found;
		for (uint32_t index : cells_[size_t(tile.y) * size_t(columns_) + size_t(tile.x)]) {
			found.push_back(&placed_[index]);
		}
		int count = 0;
		int faults = 0;
		if (!buildNavTile(settings_, tile.x, tile.y, found, waters_, tile.data, count, faults)) {
			return false;
		}
		faults_ += size_t(faults);
		polygons_ += size_t(count);
		return true;
	}

	const Database& database_;
	Settings settings_;
	std::unordered_map<int, NavShape> meshes_;
	std::vector<NavPlaced> placed_;
	std::vector<const Water*> waters_;
	std::vector<std::vector<uint32_t>> cells_;
	int columns_ = 0;
	int rows_ = 0;
	std::atomic<size_t> polygons_{ 0 };
	std::atomic<size_t> faults_{ 0 };
};

void dump(const std::vector<NavmeshTile>& tiles, const std::string& path) {
	FILE* file = std::fopen(path.c_str(), "w");
	if (file == nullptr) {
		return;
	}
	for (const NavmeshTile& tile : tiles) {
		const unsigned char* data = tile.data.data();
		const dtMeshHeader* header = reinterpret_cast<const dtMeshHeader*>(data);
		const float* vertices = reinterpret_cast<const float*>(data + dtAlign4(sizeof(dtMeshHeader)));
		const dtPoly* polys = reinterpret_cast<const dtPoly*>(data + dtAlign4(sizeof(dtMeshHeader)) + dtAlign4(sizeof(float) * 3 * header->vertCount));
		for (int index = 0; index != header->polyCount; ++index) {
			const dtPoly& poly = polys[index];
			std::fprintf(file, "poly");
			for (int corner = 0; corner != poly.vertCount; ++corner) {
				const float* vertex = &vertices[poly.verts[corner] * 3];
				std::fprintf(file, " %.2f %.2f %.2f", vertex[0], -vertex[2], vertex[1]);
			}
			std::fprintf(file, "\n");
		}
	}
	std::fclose(file);
}

}

int main(int argc, char** argv) {
	if (argc < 3) {
		std::printf("usage: navbuild <world.db> <navmesh.db> [--threads n] [--area minX minY maxX maxY]\n");
		return 1;
	}
	Settings settings;
	std::string dumpPath;
	for (int index = 3; index < argc; ++index) {
		std::string option = argv[index];
		if (option == "--threads" && index + 1 < argc) {
			settings.threads = std::atoi(argv[++index]);
		} else if (option == "--cell" && index + 1 < argc) {
			settings.cellSize = float(std::atof(argv[++index]));
		} else if (option == "--detail" && index + 2 < argc) {
			settings.detailDistance = float(std::atof(argv[++index]));
			settings.detailError = float(std::atof(argv[++index]));
		} else if (option == "--simplify" && index + 2 < argc) {
			settings.simplification = float(std::atof(argv[++index]));
			settings.edge = float(std::atof(argv[++index]));
		} else if (option == "--region" && index + 1 < argc) {
			settings.region = std::atoi(argv[++index]);
		} else if (option == "--dump" && index + 1 < argc) {
			dumpPath = argv[++index];
		} else if (option == "--area" && index + 4 < argc) {
			settings.minX = float(std::atof(argv[++index]));
			settings.minY = float(std::atof(argv[++index]));
			settings.maxX = float(std::atof(argv[++index]));
			settings.maxY = float(std::atof(argv[++index]));
		}
	}
	auto start = std::chrono::steady_clock::now();
	Database database;
	if (!readDatabase(argv[1], database) || database.colAndreas) {
		std::printf("cannot read %s as a database of the component\n", argv[1]);
		return 1;
	}
	Builder builder(database, settings);
	std::vector<NavmeshTile> tiles;
	NavmeshHeader header;
	builder.build(tiles, header);
	if (!dumpPath.empty()) {
		dump(tiles, dumpPath);
	}
	if (!writeNavmesh(argv[2], header, tiles)) {
		std::printf("cannot write %s\n", argv[2]);
		return 1;
	}
	double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	std::printf("%zu tiles and %zu polygons, %zu of them bent or with a false wall, %s written in %.1f s, %ju bytes\n", tiles.size(), builder.polygons(), builder.faults(), argv[2], seconds, uintmax_t(std::filesystem::file_size(argv[2])));
	return 0;
}
