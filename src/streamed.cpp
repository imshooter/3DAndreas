#include "physics.hpp"

#include "host.hpp"

#include <algorithm>
#include <vector>

/**
 * What a streamer shows a body with. The include has a script call the streamer, in publics of its own, and one
 * compiled with an older include only has `@A3D_MoveDynamicObject`.
 */
namespace physics {

namespace {

/**
 * What the server calls an object that a player does not have.
 */
constexpr cell NoObject = 0xFFFF;

cell ask(const Body& body, const char* name, const std::vector<cell>& arguments) {
	Script* script = ownerOf(body);
	cell answer = 0;
	return script != nullptr && callPublic(*script, name, arguments, &answer) ? answer : 0;
}

cell itemOf(int objectid) {
	return cell(objectid & ~StreamedObject);
}

}

void showStreamed(Body& body, int objectid) {
	body.sync = Sync::Script;
	body.objectid = objectid | StreamedObject;
	cell model = ask(body, "@A3D_GetDynamicObjectModel", { cell(objectid) });
	body.shownModel = model > 0 ? int(model) : -1;
	body.split = model > 0 && host::tellsApart();
}

int idFor(const Body& body, int objectid, int playerid) {
	if (objectid < 0 || (objectid & StreamedObject) == 0) {
		return objectid;
	}
	cell shown = ask(body, "@A3D_GetDynamicObjectID", { cell(playerid), itemOf(objectid) });
	return shown > 0 && shown != NoObject ? int(shown) : -1;
}

StreamRoom roomOfStreamer(const Body& body, int playerid) {
	int most = int(ask(body, "@A3D_GetDynamicObjectLimit", { cell(playerid) }));
	return { most, most - int(ask(body, "@A3D_CountDynamicObjects", { cell(playerid) })) };
}

int makeStreamedCarrier(const Body& body, int modelid, Vector3 position, Vector3 rotation) {
	cell carrierid = ask(body, "@A3D_MakeDynamicCarrier", { itemOf(body.objectid), modelid, amx_ftoc(position.x), amx_ftoc(position.y), amx_ftoc(position.z), amx_ftoc(rotation.x), amx_ftoc(rotation.y), amx_ftoc(rotation.z) });
	return carrierid > 0 ? int(carrierid) | StreamedObject : -1;
}

bool carryStreamed(const Body& body, Vector3 offset, Vector3 tilt, bool turns) {
	int players = 0;
	for (const Watcher& watcher : state().watchers) {
		players = std::max(players, watcher.playerid + 1);
	}
	return ask(body, "@A3D_CarryDynamicObject", { itemOf(body.objectid), itemOf(body.carrierid), amx_ftoc(offset.x), amx_ftoc(offset.y), amx_ftoc(offset.z), amx_ftoc(tilt.x), amx_ftoc(tilt.y), amx_ftoc(tilt.z), turns, players }) != 0;
}

void letGoStreamed(const Body& body, Vector3 position, Vector3 rotation) {
	ask(body, "@A3D_LetGoDynamicObject", { itemOf(body.objectid), itemOf(body.carrierid), amx_ftoc(position.x), amx_ftoc(position.y), amx_ftoc(position.z), amx_ftoc(rotation.x), amx_ftoc(rotation.y), amx_ftoc(rotation.z) });
}

void moveStreamed(const Body& body, int objectid, Vector3 position, float speed, Vector3 rotation, float ahead) {
	ask(body, "@A3D_MoveDynamicObject", { itemOf(objectid), amx_ftoc(position.x), amx_ftoc(position.y), amx_ftoc(position.z), amx_ftoc(speed), amx_ftoc(rotation.x), amx_ftoc(rotation.y), amx_ftoc(rotation.z), amx_ftoc(ahead) });
}

}
