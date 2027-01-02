#pragma once

#include <sdk.hpp>
#include <Server/Components/Actors/actors.hpp>
#include <Server/Components/CustomModels/custommodels.hpp>
#include <Server/Components/Objects/objects.hpp>
#include <Server/Components/Pawn/pawn.hpp>
#include <Server/Components/Vehicles/vehicles.hpp>

/**
 * The open.mp server 3DAndreas runs in as a component, and the components it uses.
 */
namespace physics::omp {

struct Server {
	ICore* core = nullptr;
	IPlayerPool* players = nullptr;
	IPawnComponent* pawn = nullptr;
	IObjectsComponent* objects = nullptr;
	IVehiclesComponent* vehicles = nullptr;
	IActorsComponent* actors = nullptr;
	ICustomModelsComponent* customModels = nullptr;
};

Server& server();

/**
 * Tells the drunk level that counts frames apart from the one a script sets, and counts what each player is sent to
 * acknowledge.
 */
void watchNetworks(bool watches);
void forgetDrunkLevel(int playerid);

}
