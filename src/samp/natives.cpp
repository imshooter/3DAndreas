#include "natives.hpp"

#include "../amxapi.hpp"

#include <algorithm>
#include <array>
#include <vector>

namespace physics::samp {

namespace {

constexpr int MaxArguments = 16;

const char* const Names[] = {
	"GetPlayerPoolSize",
	"IsPlayerConnected",
	"IsPlayerNPC",
	"GetPlayerState",
	"GetPlayerPos",
	"GetPlayerVelocity",
	"GetPlayerVirtualWorld",
	"GetPlayerInterior",
	"GetPlayerVehicleID",
	"GetPlayerPing",
	"GetPlayerDrunkLevel",
	"SetPlayerDrunkLevel",
	"GetPlayerKeys",
	"GetPlayerFacingAngle",
	"GetPlayerCameraPos",
	"GetPlayerCameraFrontVector",
	"GetPlayerCameraZoom",
	"GetPlayerCameraAspectRatio",
	"GetVehiclePoolSize",
	"GetVehicleModel",
	"GetVehiclePos",
	"GetVehicleRotationQuat",
	"GetVehicleVelocity",
	"GetVehicleVirtualWorld",
	"GetVehicleZAngle",
	"SetVehicleVelocity",
	"GetActorPoolSize",
	"IsValidActor",
	"GetActorPos",
	"GetActorVirtualWorld",
	"CreateObject",
	"IsValidObject",
	"GetObjectModel",
	"IsObjectMoving",
	"StopObject",
	"SetObjectPos",
	"SetObjectRot",
	"MoveObject",
	"DestroyObject",
	"GangZoneCreate",
	"GangZoneShowForPlayer",
	"GangZoneHideForPlayer",
	"GangZoneDestroy"
};

static_assert(sizeof Names / sizeof Names[0] == size_t(Native::Count), "a native without a name");

/**
 * An abstract machine with nothing but a heap, which holds the arguments a native takes by reference:
 * the natives of the server only ask it for the address of those.
 */
struct Machine {
	AMX amx {};
	AMX_HEADER header {};
	std::array<cell, MaxArguments> heap {};

	Machine() {
		amx.base = reinterpret_cast<unsigned char*>(&header);
		amx.data = reinterpret_cast<unsigned char*>(heap.data());
		amx.stk = cell(sizeof heap);
		amx.stp = cell(sizeof heap);
	}
};

struct Natives {
	std::vector<AMX*> scripts;
	std::array<AMX_NATIVE, size_t(Native::Count)> functions {};
	Machine machine;
};

Natives& natives() {
	static Natives instance;
	return instance;
}

/**
 * The function a script's native table holds for a native, once the server registered it.
 */
AMX_NATIVE registered(AMX* amx, const char* name) {
	int index = -1;
	if (amxapi::findNative(amx, name, &index) != AMX_ERR_NONE || index < 0) {
		return nullptr;
	}
	const AMX_HEADER* header = reinterpret_cast<const AMX_HEADER*>(amx->base);
	const AMX_FUNCSTUBNT* stub = reinterpret_cast<const AMX_FUNCSTUBNT*>(amx->base + header->natives + index * header->defsize);
	return reinterpret_cast<AMX_NATIVE>(stub->address);
}

AMX_NATIVE resolve(Native native) {
	Natives& n = natives();
	AMX_NATIVE& function = n.functions[size_t(native)];
	for (size_t i = 0; function == nullptr && i != n.scripts.size(); ++i) {
		function = registered(n.scripts[i], Names[size_t(native)]);
	}
	return function;
}

}

void addScript(AMX* amx) {
	natives().scripts.push_back(amx);
}

void removeScript(AMX* amx) {
	std::vector<AMX*>& scripts = natives().scripts;
	scripts.erase(std::remove(scripts.begin(), scripts.end(), amx), scripts.end());
}

void forgetNatives() {
	Natives& n = natives();
	n.scripts.clear();
	n.functions.fill(nullptr);
}

bool has(Native native) {
	return resolve(native) != nullptr;
}

cell call(Native native, std::initializer_list<cell> values, cell* results, int references) {
	AMX_NATIVE function = resolve(native);
	int count = int(values.size()) + references;
	if (function == nullptr || count > MaxArguments) {
		return 0;
	}
	Machine& machine = natives().machine;
	std::array<cell, MaxArguments + 1> params;
	params[0] = cell(count * sizeof(cell));
	std::copy(values.begin(), values.end(), params.begin() + 1);
	for (int i = 0; i != references; ++i) {
		machine.heap[size_t(i)] = 0;
		params[values.size() + 1 + size_t(i)] = cell(i * sizeof(cell));
	}
	machine.amx.hea = cell(references * sizeof(cell));
	cell result = function(&machine.amx, params.data());
	for (int i = 0; i != references; ++i) {
		results[i] = machine.heap[size_t(i)];
	}
	machine.amx.hea = 0;
	return result;
}

float callFloat(Native native, std::initializer_list<cell> values) {
	cell result = call(native, values);
	return amx_ctof(result);
}

}
