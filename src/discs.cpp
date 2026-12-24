#include "physics.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace physics {

namespace {

enum class DiscStepKind {
	Move,
	Disc,
	Wall,
	Pocket
};

struct DiscWall {
	float fromX;
	float fromY;
	float toX;
	float toY;
	float bounce;
	float keep;
};

struct DiscPocket {
	float x;
	float y;
	float radius;
};

struct Disc {
	float x;
	float y;
	float radius;
	float bounce;
	bool live;
};

struct DiscStep {
	int disc;
	DiscStepKind kind;
	int time;
	float x;
	float y;
	int next;
	int other;
	float speed;
};

struct DiscTable {
	bool used = false;
	AMX* owner = nullptr;
	float rolling = 0.05f;
	float damping = 0.3f;
	float stop = 0.01f;
	float tick = 0.1f;
	std::vector<DiscWall> walls;
	std::vector<DiscPocket> pockets;
	std::vector<Disc> discs;
	std::vector<DiscStep> steps;
};

std::vector<DiscTable> tables;
std::vector<int> freeTables;

/**
 * Steps a trial may take, enough for a break of sixteen discs to settle.
 */
constexpr size_t TrialSteps = 8192;

/**
 * Steps a run may keep, two megabytes of them.
 */
constexpr int MostSteps = 65536;

DiscTable* findTable(cell id) {
	if (id < 0 || id >= cell(tables.size()) || !tables[size_t(id)].used) {
		return nullptr;
	}
	return &tables[size_t(id)];
}

Disc* findDisc(DiscTable& table, cell disc) {
	if (disc < 0 || disc >= cell(table.discs.size())) {
		return nullptr;
	}
	return &table.discs[size_t(disc)];
}

struct DiscRules {
	float rolling;
	float damping;
	float stop;
	float tick;
};

static_assert(sizeof(DiscWall) == 24 && sizeof(DiscPocket) == 12 && sizeof(Disc) == 20 && sizeof(DiscStep) == 32, "the disc records match the Rust core");

extern "C" size_t a3d_run_discs(DiscRules rules, const DiscWall* walls, size_t wallCount, const DiscPocket* pockets, size_t pocketCount, Disc* discs, size_t discCount, size_t cue, float speedX, float speedY, float limit, size_t most, DiscStep* steps, size_t capacity);
extern "C" void a3d_try_discs(DiscRules rules, const DiscWall* walls, size_t wallCount, const DiscPocket* pockets, size_t pocketCount, Disc* discs, size_t discCount, size_t cue, float speedX, float speedY, float limit, size_t most, int* fallen, float* clearance, A3D::DiscTrial* trial);

DiscRules rulesOf(const DiscTable& table) {
	return { table.rolling, table.damping, table.stop, table.tick };
}

int runTable(DiscTable& table, int cue, float speedX, float speedY, float limit, int most) {
	table.steps.resize(size_t(most) + table.discs.size());
	size_t count = a3d_run_discs(rulesOf(table), table.walls.data(), table.walls.size(), table.pockets.data(), table.pockets.size(), table.discs.data(), table.discs.size(), size_t(cue), speedX, speedY, limit, size_t(most), table.steps.data(), table.steps.size());
	table.steps.resize(count);
	return int(count);
}

cell AMX_NATIVE_CALL A3D_CreateDiscTable(AMX* amx, const cell* params) {
	float rolling = readFloat(params, 1);
	float damping = readFloat(params, 2);
	float stop = readFloat(params, 3);
	float tick = readFloat(params, 4);
	if (!finite(rolling) || !finite(damping) || !finite(stop) || !finite(tick) || rolling < 0.0f || damping < 0.0f || stop < 0.0f || tick <= 0.0f) {
		return -1;
	}
	int id;
	if (freeTables.empty()) {
		id = int(tables.size());
		tables.emplace_back();
	} else {
		id = freeTables.back();
		freeTables.pop_back();
	}
	DiscTable& table = tables[size_t(id)];
	table = DiscTable();
	table.used = true;
	table.owner = amx;
	table.rolling = rolling;
	table.damping = damping;
	table.stop = stop;
	table.tick = tick;
	return id;
}

cell AMX_NATIVE_CALL A3D_DestroyDiscTable(AMX* amx, const cell* params) {
	if (findTable(params[1]) == nullptr) {
		return false;
	}
	tables[size_t(params[1])] = DiscTable();
	freeTables.push_back(int(params[1]));
	return true;
}

cell AMX_NATIVE_CALL A3D_IsValidDiscTable(AMX* amx, const cell* params) {
	return findTable(params[1]) != nullptr;
}

cell AMX_NATIVE_CALL A3D_AddDiscWall(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	DiscWall wall { readFloat(params, 2), readFloat(params, 3), readFloat(params, 4), readFloat(params, 5), readFloat(params, 6), readFloat(params, 7) };
	if (table == nullptr || !finite(wall.fromX) || !finite(wall.fromY) || !finite(wall.toX) || !finite(wall.toY) || !finite(wall.bounce) || !finite(wall.keep)) {
		return -1;
	}
	table->walls.push_back(wall);
	return cell(table->walls.size()) - 1;
}

cell AMX_NATIVE_CALL A3D_AddDiscPocket(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	DiscPocket pocket { readFloat(params, 2), readFloat(params, 3), readFloat(params, 4) };
	if (table == nullptr || !finite(pocket.x) || !finite(pocket.y) || !finite(pocket.radius) || pocket.radius < 0.0f) {
		return -1;
	}
	table->pockets.push_back(pocket);
	return cell(table->pockets.size()) - 1;
}

cell AMX_NATIVE_CALL A3D_AddDisc(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	Disc disc { readFloat(params, 2), readFloat(params, 3), readFloat(params, 4), readFloat(params, 5), true };
	if (table == nullptr || !finite(disc.x) || !finite(disc.y) || !finite(disc.radius) || !finite(disc.bounce) || disc.radius <= 0.0f) {
		return -1;
	}
	table->discs.push_back(disc);
	return cell(table->discs.size()) - 1;
}

cell AMX_NATIVE_CALL A3D_SetDiscPosition(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	Disc* disc = table != nullptr ? findDisc(*table, params[2]) : nullptr;
	float x = readFloat(params, 3);
	float y = readFloat(params, 4);
	if (disc == nullptr || !finite(x) || !finite(y)) {
		return false;
	}
	disc->x = x;
	disc->y = y;
	return true;
}

cell AMX_NATIVE_CALL A3D_GetDiscPosition(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	Disc* disc = table != nullptr ? findDisc(*table, params[2]) : nullptr;
	if (disc == nullptr) {
		return false;
	}
	return writeFloat(amx, params[3], disc->x) && writeFloat(amx, params[4], disc->y);
}

cell AMX_NATIVE_CALL A3D_SetDiscOnTable(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	Disc* disc = table != nullptr ? findDisc(*table, params[2]) : nullptr;
	if (disc == nullptr) {
		return false;
	}
	disc->live = params[3] != 0;
	return true;
}

cell AMX_NATIVE_CALL A3D_IsDiscOnTable(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	Disc* disc = table != nullptr ? findDisc(*table, params[2]) : nullptr;
	return disc != nullptr && disc->live;
}

cell AMX_NATIVE_CALL A3D_RunDiscTable(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	Disc* disc = table != nullptr ? findDisc(*table, params[2]) : nullptr;
	float speedX = readFloat(params, 3);
	float speedY = readFloat(params, 4);
	float limit = readFloat(params, 5);
	int most = std::min(int(params[6]), MostSteps);
	if (disc == nullptr || !disc->live || !finite(speedX) || !finite(speedY) || !finite(limit) || limit <= 0.0f || most < int(table->discs.size()) * 4) {
		return 0;
	}
	return runTable(*table, int(params[2]), speedX, speedY, limit, most);
}

cell AMX_NATIVE_CALL A3D_GetDiscStepCount(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	return table != nullptr ? cell(table->steps.size()) : 0;
}

cell AMX_NATIVE_CALL A3D_GetDiscStep(AMX* amx, const cell* params) {
	DiscTable* table = findTable(params[1]);
	if (table == nullptr || params[2] < 0 || params[2] >= cell(table->steps.size())) {
		return false;
	}
	const DiscStep& step = table->steps[size_t(params[2])];
	return writeCell(amx, params[3], step.disc)
		&& writeCell(amx, params[4], cell(step.kind))
		&& writeCell(amx, params[5], step.time)
		&& writeFloat(amx, params[6], step.x)
		&& writeFloat(amx, params[7], step.y)
		&& writeCell(amx, params[8], step.next)
		&& writeCell(amx, params[9], step.other)
		&& writeFloat(amx, params[10], step.speed);
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_CreateDiscTable", A3D_CreateDiscTable },
	{ "A3D_DestroyDiscTable", A3D_DestroyDiscTable },
	{ "A3D_IsValidDiscTable", A3D_IsValidDiscTable },
	{ "A3D_AddDiscWall", A3D_AddDiscWall },
	{ "A3D_AddDiscPocket", A3D_AddDiscPocket },
	{ "A3D_AddDisc", A3D_AddDisc },
	{ "A3D_SetDiscPosition", A3D_SetDiscPosition },
	{ "A3D_GetDiscPosition", A3D_GetDiscPosition },
	{ "A3D_SetDiscOnTable", A3D_SetDiscOnTable },
	{ "A3D_IsDiscOnTable", A3D_IsDiscOnTable },
	{ "A3D_RunDiscTable", A3D_RunDiscTable },
	{ "A3D_GetDiscStepCount", A3D_GetDiscStepCount },
	{ "A3D_GetDiscStep", A3D_GetDiscStep },
};

}

void registerDiscNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

void forgetDiscs(AMX* amx) {
	for (size_t id = 0; id != tables.size(); ++id) {
		if (tables[id].used && tables[id].owner == amx) {
			tables[id] = DiscTable();
			freeTables.push_back(int(id));
		}
	}
}

void stopDiscs() {
	tables.clear();
	freeTables.clear();
}

bool tryDiscs(int id, int disc, float speedX, float speedY, float limit, int count, A3D::DiscPlace* places, int* fallen, float* clearance, A3D::DiscTrial& trial) {
	DiscTable* table = findTable(id);
	if (table == nullptr || count != int(table->discs.size()) || disc < 0 || disc >= count || !places[disc].live || !finite(speedX) || !finite(speedY) || !finite(limit) || limit <= 0.0f) {
		return false;
	}
	std::vector<Disc> discs = table->discs;
	for (int i = 0; i != count; ++i) {
		discs[size_t(i)].x = places[i].x;
		discs[size_t(i)].y = places[i].y;
		discs[size_t(i)].live = places[i].live;
	}
	a3d_try_discs(rulesOf(*table), table->walls.data(), table->walls.size(), table->pockets.data(), table->pockets.size(), discs.data(), discs.size(), size_t(disc), speedX, speedY, limit, TrialSteps, fallen, clearance, &trial);
	for (int i = 0; i != count; ++i) {
		places[i] = { discs[size_t(i)].x, discs[size_t(i)].y, discs[size_t(i)].live };
	}
	return true;
}

int discPockets(int id, A3D::DiscCircle* pockets, int size) {
	DiscTable* table = findTable(id);
	if (table == nullptr) {
		return 0;
	}
	int count = std::min(size, int(table->pockets.size()));
	for (int i = 0; i != count; ++i) {
		pockets[i] = { table->pockets[size_t(i)].x, table->pockets[size_t(i)].y, table->pockets[size_t(i)].radius };
	}
	return count;
}

bool discCircle(int id, int disc, A3D::DiscCircle& circle) {
	DiscTable* table = findTable(id);
	Disc* found = table != nullptr ? findDisc(*table, disc) : nullptr;
	if (found == nullptr) {
		return false;
	}
	circle = { found->x, found->y, found->radius };
	return true;
}

}
