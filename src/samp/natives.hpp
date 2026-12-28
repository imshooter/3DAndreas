#pragma once

#include <initializer_list>

/* malloc.h of Windows defines alloca as amx.h does, so it comes first. */
#if defined _WIN32
	#include <malloc.h>
#endif

#include <amx/amx.h>

/**
 * The natives of the SA-MP server that 3DAndreas calls itself. A plugin is not given them, so they are
 * read from the native table of a loaded script once the server registered them there. The include
 * names them all in a public of its own on SA-MP, so every script that includes it holds them.
 */
namespace physics::samp {

enum class Native {
	GetPlayerPoolSize,
	IsPlayerConnected,
	IsPlayerNPC,
	GetPlayerState,
	GetPlayerPos,
	GetPlayerVelocity,
	GetPlayerVirtualWorld,
	GetPlayerInterior,
	GetPlayerVehicleID,
	GetPlayerPing,
	GetPlayerDrunkLevel,
	SetPlayerDrunkLevel,
	GetPlayerKeys,
	GetPlayerFacingAngle,
	GetPlayerCameraPos,
	GetPlayerCameraFrontVector,
	GetPlayerCameraZoom,
	GetPlayerCameraAspectRatio,
	GetVehiclePoolSize,
	GetVehicleModel,
	GetVehiclePos,
	GetVehicleRotationQuat,
	GetVehicleVelocity,
	GetVehicleVirtualWorld,
	GetVehicleZAngle,
	SetVehicleVelocity,
	GetActorPoolSize,
	IsValidActor,
	GetActorPos,
	GetActorVirtualWorld,
	CreateObject,
	IsValidObject,
	GetObjectModel,
	IsObjectMoving,
	StopObject,
	SetObjectPos,
	SetObjectRot,
	MoveObject,
	DestroyObject,
	GangZoneCreate,
	GangZoneShowForPlayer,
	GangZoneHideForPlayer,
	GangZoneDestroy,
	Count
};

void addScript(AMX* amx);
void removeScript(AMX* amx);

/**
 * Forget every native, so none is called once the server took its pools down, as it does before it
 * unloads its plugins.
 */
void forgetNatives();

/**
 * Whether the server registered a native in a loaded script.
 */
bool has(Native native);

/**
 * Call a native with `values`, followed by `references` arguments passed by reference, whose values
 * after the call are written to `results`.
 *
 * @return     what the native returned, `0` when it is unknown
 */
cell call(Native native, std::initializer_list<cell> values, cell* results = nullptr, int references = 0);

float callFloat(Native native, std::initializer_list<cell> values);

}
