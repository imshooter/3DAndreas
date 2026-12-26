#include "physics.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace physics {

namespace {

constexpr float DefaultReach = 300.0f;
constexpr float ArriveDistance = 15.0f;
constexpr float StrayDistance = 30.0f;
constexpr float ReturnDistance = 15.0f;
constexpr float AdvanceStep = 10.0f;
constexpr float Continuity = 0.05f;
constexpr uint32_t BehindSegments = 16;
constexpr uint32_t AheadSegments = 64;
constexpr double DisplayInterval = 0.2;
constexpr int MaxSquares = 512;
constexpr float SlightTurn = 60.0f;
constexpr float SharpTurn = 120.0f;
constexpr float BackTurn = 160.0f;
constexpr float WalkDirect = 500.0f;
constexpr float WalkLeg = 3.0f;

/**
 * How far above and under the mesh the ground of a walk is looked for, and how far a line between two
 * points of the walk may be off the ground and off its turns.
 */
constexpr float GroundAbove = 0.6f;
constexpr float GroundBelow = 0.8f;
constexpr float GroundTolerance = 0.15f;
constexpr float TurnTolerance = 0.05f;

enum class Turn : cell {
	None,
	SlightLeft,
	Left,
	SharpLeft,
	SlightRight,
	Right,
	SharpRight,
	Back
};

struct Progress {
	float position = 0.0f;
	float away = 0.0f;
	uint32_t segment = 0;
};

const RouteNetwork& networkOf(RouteType type) {
	State& s = state();
	return type == RouteType::Walk ? s.walkNetwork : s.roadNetwork;
}

void output(AMX* amx, const cell* params, int index, cell value) {
	if (params[0] >= cell(index * sizeof(cell))) {
		writeCell(amx, params[index], value);
	}
}

bool typeOf(cell value, RouteType& type) {
	if (value < 0 || value >= RouteTypes) {
		return false;
	}
	type = RouteType(value);
	return true;
}

Route* findRoute(cell routeid) {
	State& s = state();
	if (routeid < 0 || routeid >= cell(s.routes.size()) || !s.routes[size_t(routeid)].used) {
		return nullptr;
	}
	return &s.routes[size_t(routeid)];
}

Turn turnOf(float angle) {
	float size = std::abs(angle);
	if (size >= BackTurn) {
		return Turn::Back;
	}
	int step = size < SlightTurn ? 1 : size < SharpTurn ? 2 : 3;
	return Turn((angle > 0.0f ? 0 : 3) + step);
}

bool places(const RouteNetwork& network, Vector3 from, Vector3 to, RouteType type, float reach, bool connected, NetworkPlace& start, NetworkPlace& end) {
	return network.nearest(from.x, from.y, from.z, reach, type, connected, start) && network.nearest(to.x, to.y, to.z, reach, type, connected, end);
}

bool findPath(RouteType type, Vector3 from, Vector3 to, float heading, float reach, RouteResult& result) {
	const RouteNetwork& network = networkOf(type);
	NetworkPlace start;
	NetworkPlace end;
	if (!places(network, from, to, type, reach, false, start, end)) {
		return false;
	}
	if (network.route(start, end, type, heading, result)) {
		return true;
	}
	if (network.connects(start, type) && network.connects(end, type)) {
		return false;
	}
	return places(network, from, to, type, reach, true, start, end) && network.route(start, end, type, heading, result);
}

/**
 * The type of a route of `A3D::Road`, or the first one for a value that is not of it.
 */
RouteType roadType(int type) {
	return type > int(RouteType::Fastest) && type <= int(RouteType::Traffic) ? RouteType(type) : RouteType::Fastest;
}

float spacing(const RoutePoint& a, const RoutePoint& b) {
	return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

bool walkPath(Vector3 from, Vector3 to, float reach, RouteResult& result) {
	const WalkMesh& mesh = state().walkMesh;
	RoutePoint start = { from.x, from.y, from.z };
	RoutePoint end = { to.x, to.y, to.z };
	bool walkable = mesh.loaded();
	std::vector<RoutePoint> leg;
	float length;
	if (walkable && std::hypot(to.x - from.x, to.y - from.y) <= WalkDirect && mesh.path(start, end, leg, length)) {
		result.points = std::move(leg);
		result.turns.clear();
		result.length = length;
		result.time = length / WalkSpeed;
		result.cost = result.time;
		return true;
	}
	if (!findPath(RouteType::Walk, from, to, -1.0f, reach, result)) {
		return false;
	}
	if (!walkable) {
		return true;
	}
	if (spacing(start, result.points.front()) > WalkLeg && mesh.path(start, result.points.front(), leg, length)) {
		leg.pop_back();
		for (RouteTurn& turn : result.turns) {
			turn.point += uint32_t(leg.size());
		}
		result.points.insert(result.points.begin(), leg.begin(), leg.end());
		result.length += length;
		result.time += length / WalkSpeed;
	}
	if (spacing(result.points.back(), end) > WalkLeg && mesh.path(result.points.back(), end, leg, length)) {
		result.points.insert(result.points.end(), leg.begin() + 1, leg.end());
		result.length += length;
		result.time += length / WalkSpeed;
	}
	return true;
}

Progress follow(const Route& route, Vector3 at, float previous, uint32_t hint) {
	const std::vector<RoutePoint>& points = route.result.points;
	Progress progress;
	if (points.size() < 2) {
		progress.away = points.empty() ? 0.0f : glm::distance(at, Vector3(points[0].x, points[0].y, points[0].z));
		return progress;
	}
	uint32_t segments = uint32_t(points.size()) - 1;
	auto scan = [&](uint32_t first, uint32_t last) {
		float best = std::numeric_limits<float>::infinity();
		for (uint32_t index = first; index < last; ++index) {
			const RoutePoint& a = points[index];
			const RoutePoint& b = points[index + 1];
			float dx = b.x - a.x;
			float dy = b.y - a.y;
			float dz = (b.z - a.z) * 2.0f;
			float span = dx * dx + dy * dy + dz * dz;
			float t = span > 0.0f ? std::clamp(((at.x - a.x) * dx + (at.y - a.y) * dy + (at.z - a.z) * 2.0f * dz) / span, 0.0f, 1.0f) : 0.0f;
			float px = a.x + dx * t - at.x;
			float py = a.y + dy * t - at.y;
			float pz = (a.z - at.z) * 2.0f + dz * t;
			float position = route.along[index] + (route.along[index + 1] - route.along[index]) * t;
			float score = px * px + py * py + pz * pz + std::abs(position - previous) * Continuity;
			if (score < best) {
				best = score;
				progress.position = position;
				progress.segment = index;
				progress.away = std::sqrt(px * px + py * py + pz * pz * 0.25f);
			}
		}
	};
	uint32_t first = hint > BehindSegments ? hint - BehindSegments : 0;
	uint32_t last = std::min(hint + AheadSegments, segments);
	scan(first, last);
	if (progress.away > StrayDistance && (first != 0 || last != segments)) {
		scan(0, segments);
	}
	return progress;
}

void nextTurn(const Route& route, float position, Turn& turn, float& distance) {
	turn = Turn::None;
	distance = route.along.empty() ? 0.0f : std::max(route.along.back() - position, 0.0f);
	for (const RouteTurn& found : route.result.turns) {
		float at = route.along[found.point];
		if (at > position + 1.0f || (found.point == 0 && position <= 1.0f)) {
			turn = turnOf(found.angle);
			distance = std::max(at - position, 0.0f);
			return;
		}
	}
}

void hideSquares(int playerid, RouteDisplay& display) {
	for (const LineSquare& square : display.shown) {
		host::hideSquare(playerid, square.clientid);
	}
	display.shown.clear();
}

void draw(int playerid, RouteDisplay& display, const Route& route) {
	std::vector<LineSquare> wanted;
	planLine(route.result.points, route.along, display.position, display.width, display.squares, wanted);
	LineChange change = compareLine(display.shown, wanted);
	for (const LineSquare& square : change.hidden) {
		host::hideSquare(playerid, square.clientid);
	}
	std::vector<LineSquare> shown = std::move(change.kept);
	for (LineSquare& square : change.added) {
		int clientid = host::showSquare(playerid, square.x, square.y, square.size, display.colour);
		if (clientid < 0) {
			break;
		}
		square.clientid = clientid;
		shown.push_back(square);
	}
	std::sort(shown.begin(), shown.end(), lineBefore);
	display.shown = std::move(shown);
}

void hideDisplay(int playerid) {
	State& s = state();
	if (playerid < 0 || playerid >= int(s.routeDisplays.size()) || s.routeDisplays[size_t(playerid)].route < 0) {
		return;
	}
	RouteDisplay& display = s.routeDisplays[size_t(playerid)];
	hideSquares(playerid, display);
	display = RouteDisplay();
}

void destroyRoute(int routeid) {
	State& s = state();
	for (int playerid = 0; playerid != int(s.routeDisplays.size()); ++playerid) {
		if (s.routeDisplays[size_t(playerid)].route == routeid) {
			hideDisplay(playerid);
		}
	}
	s.routes[size_t(routeid)] = Route();
	s.freeRoutes.push_back(routeid);
}

cell keepRoute(AMX* amx, RouteType type, RouteResult result) {
	State& s = state();
	int routeid;
	if (!s.freeRoutes.empty()) {
		routeid = s.freeRoutes.back();
		s.freeRoutes.pop_back();
	} else {
		routeid = int(s.routes.size());
		s.routes.emplace_back();
	}
	Route& route = s.routes[size_t(routeid)];
	route.used = true;
	route.owner = amx;
	route.type = type;
	route.result = std::move(result);
	route.along.assign(route.result.points.size(), 0.0f);
	for (size_t index = 1; index < route.result.points.size(); ++index) {
		const RoutePoint& a = route.result.points[index - 1];
		const RoutePoint& b = route.result.points[index];
		route.along[index] = route.along[index - 1] + glm::distance(Vector3(a.x, a.y, a.z), Vector3(b.x, b.y, b.z));
	}
	return routeid;
}

cell AMX_NATIVE_CALL A3D_FindRoute(AMX* amx, const cell* params) {
	RouteType type;
	if (!typeOf(params[7], type)) {
		return -1;
	}
	float heading = readFloat(params, 8);
	float reach = optionalFloat(params, 9, DefaultReach);
	RouteResult result;
	Vector3 from = readVector(params, 1);
	Vector3 to = readVector(params, 4);
	if (!(type == RouteType::Walk ? walkPath(from, to, reach, result) : findPath(type, from, to, heading, reach, result))) {
		return -1;
	}
	return keepRoute(amx, type, std::move(result));
}

/**
 * The last step a straight line from another reaches while it passes close to all between them. Each
 * step narrows how much such a line may rise and turn aside.
 */
size_t farthestStraight(const std::vector<RoutePoint>& steps, size_t from) {
	const RoutePoint& start = steps[from];
	float wayX = steps[from + 1].x - start.x;
	float wayY = steps[from + 1].y - start.y;
	float turn = TurnTolerance * std::hypot(wayX, wayY);
	float leastRise = -std::numeric_limits<float>::infinity();
	float mostRise = std::numeric_limits<float>::infinity();
	float leastAside = leastRise;
	float mostAside = mostRise;
	size_t reached = from + 1;
	for (size_t at = from + 1; at != steps.size(); ++at) {
		float x = steps[at].x - start.x;
		float y = steps[at].y - start.y;
		float up = steps[at].z - start.z;
		float ahead = x * wayX + y * wayY;
		float aside = y * wayX - x * wayY;
		if (!(ahead > 0.0f) || up < leastRise * ahead || up > mostRise * ahead || aside < leastAside * ahead || aside > mostAside * ahead) {
			break;
		}
		reached = at;
		leastRise = std::max(leastRise, (up - GroundTolerance) / ahead);
		mostRise = std::min(mostRise, (up + GroundTolerance) / ahead);
		leastAside = std::max(leastAside, (aside - turn) / ahead);
		mostAside = std::min(mostAside, (aside + turn) / ahead);
	}
	return reached;
}

/**
 * Puts the steps of a walk on the ground, as the mesh is up to a few decimetres off it, and leaves out
 * those a straight line passes close to.
 */
void followGround(std::vector<RoutePoint>& steps, RouteResult& result) {
	for (RoutePoint& step : steps) {
		findGround(Vector3(step.x, step.y, step.z + GroundAbove), GroundAbove + GroundBelow, 0, CollideMap | CollideStatic, -1, step.z);
	}
	result.points.assign(1, steps.front());
	result.length = 0.0f;
	for (size_t from = 0; from + 1 < steps.size();) {
		size_t to = farthestStraight(steps, from);
		result.length += spacing(steps[from], steps[to]);
		result.points.push_back(steps[to]);
		from = to;
	}
}

cell AMX_NATIVE_CALL A3D_FindWalkRoute(AMX* amx, const cell* params) {
	RouteResult result;
	RoutePoint from = { readFloat(params, 1), readFloat(params, 2), readFloat(params, 3) };
	RoutePoint to = { readFloat(params, 4), readFloat(params, 5), readFloat(params, 6) };
	std::vector<RoutePoint> steps;
	if (!state().walkMesh.walk(from, to, steps, params[7] != 0)) {
		return -1;
	}
	followGround(steps, result);
	result.time = result.length / WalkSpeed;
	result.cost = result.time;
	return keepRoute(amx, RouteType::Walk, std::move(result));
}

cell AMX_NATIVE_CALL A3D_DestroyRoute(AMX* amx, const cell* params) {
	if (findRoute(params[1]) == nullptr) {
		return false;
	}
	destroyRoute(params[1]);
	return true;
}

cell AMX_NATIVE_CALL A3D_IsValidRoute(AMX* amx, const cell* params) {
	return findRoute(params[1]) != nullptr;
}

cell AMX_NATIVE_CALL A3D_GetRouteLength(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	float length = route == nullptr ? 0.0f : route->result.length;
	return amx_ftoc(length);
}

cell AMX_NATIVE_CALL A3D_GetRouteTime(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	float time = route == nullptr ? 0.0f : route->result.time;
	return amx_ftoc(time);
}

cell AMX_NATIVE_CALL A3D_GetRoutePointCount(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	return route == nullptr ? 0 : cell(route->result.points.size());
}

cell AMX_NATIVE_CALL A3D_GetRoutePoint(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	if (route == nullptr || params[2] < 0 || params[2] >= cell(route->result.points.size())) {
		return false;
	}
	const RoutePoint& point = route->result.points[size_t(params[2])];
	return writeVector(amx, params, 3, Vector3(point.x, point.y, point.z));
}

cell AMX_NATIVE_CALL A3D_GetRoutePoints(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	cell* x = addressOf(amx, params[2]);
	cell* y = addressOf(amx, params[3]);
	cell* z = addressOf(amx, params[4]);
	if (route == nullptr || x == nullptr || y == nullptr || z == nullptr || params[5] < 0) {
		return 0;
	}
	cell count = std::clamp(cell(route->result.points.size()) - params[5], cell(0), std::max(params[6], cell(0)));
	for (cell index = 0; index != count; ++index) {
		const RoutePoint& point = route->result.points[size_t(params[5] + index)];
		x[index] = amx_ftoc(point.x);
		y[index] = amx_ftoc(point.y);
		z[index] = amx_ftoc(point.z);
	}
	return count;
}

cell AMX_NATIVE_CALL A3D_GetRouteTurnCount(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	return route == nullptr ? 0 : cell(route->result.turns.size());
}

cell AMX_NATIVE_CALL A3D_GetRouteTurn(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	if (route == nullptr || params[2] < 0 || params[2] >= cell(route->result.turns.size())) {
		return cell(Turn::None);
	}
	const RouteTurn& turn = route->result.turns[size_t(params[2])];
	const RoutePoint& point = route->result.points[turn.point];
	writeVector(amx, params, 3, Vector3(point.x, point.y, point.z));
	output(amx, params, 6, amx_ftoc(route->along[turn.point]));
	return cell(turnOf(turn.angle));
}

cell AMX_NATIVE_CALL A3D_GetRouteProgress(AMX* amx, const cell* params) {
	Route* route = findRoute(params[1]);
	if (route == nullptr) {
		return false;
	}
	Progress progress = follow(*route, readVector(params, 2), route->position, route->segment);
	route->position = progress.position;
	route->segment = progress.segment;
	Turn turn;
	float turnDistance;
	nextTurn(*route, progress.position, turn, turnDistance);
	float remaining = std::max(route->along.back() - progress.position, 0.0f);
	writeFloat(amx, params[5], remaining);
	output(amx, params, 6, amx_ftoc(progress.away));
	output(amx, params, 7, cell(progress.segment + 1));
	output(amx, params, 8, cell(turn));
	output(amx, params, 9, amx_ftoc(turnDistance));
	return true;
}

cell AMX_NATIVE_CALL A3D_MeasureRoute(AMX* amx, const cell* params) {
	RouteType type;
	if (!typeOf(params[9], type)) {
		return false;
	}
	const RouteNetwork& network = networkOf(type);
	Vector3 from = readVector(params, 1);
	Vector3 to = readVector(params, 4);
	float heading = readFloat(params, 10);
	float reach = optionalFloat(params, 11, DefaultReach);
	NetworkPlace start;
	NetworkPlace end;
	float length;
	float time;
	if (type == RouteType::Walk) {
		RouteResult result;
		if (!walkPath(from, to, reach, result)) {
			return false;
		}
		writeFloat(amx, params[7], result.length);
		writeFloat(amx, params[8], result.time);
		return true;
	}
	if (!places(network, from, to, type, reach, false, start, end)) {
		return false;
	}
	bool found = network.measure(start, end, type, heading, length, time);
	if (!found && !(network.connects(start, type) && network.connects(end, type))) {
		found = places(network, from, to, type, reach, true, start, end) && network.measure(start, end, type, heading, length, time);
	}
	if (!found) {
		return false;
	}
	writeFloat(amx, params[7], length);
	writeFloat(amx, params[8], time);
	return true;
}

cell AMX_NATIVE_CALL A3D_FindNearestByRoute(AMX* amx, const cell* params) {
	RouteType type;
	cell* x = addressOf(amx, params[4]);
	cell* y = addressOf(amx, params[5]);
	cell* z = addressOf(amx, params[6]);
	if (!typeOf(params[8], type) || x == nullptr || y == nullptr || z == nullptr || params[7] <= 0) {
		return -1;
	}
	const RouteNetwork& network = networkOf(type);
	Vector3 from = readVector(params, 1);
	float heading = readFloat(params, 9);
	float reach = optionalFloat(params, 10, DefaultReach);
	std::vector<NetworkPlace> targets;
	std::vector<cell> owners;
	for (cell index = 0; index != params[7]; ++index) {
		NetworkPlace nearby;
		NetworkPlace main;
		bool anywhere = network.nearest(amx_ctof(x[index]), amx_ctof(y[index]), amx_ctof(z[index]), reach, type, false, nearby);
		if (anywhere) {
			targets.push_back(nearby);
			owners.push_back(index);
		}
		if (anywhere && network.connects(nearby, type)) {
			continue;
		}
		if (network.nearest(amx_ctof(x[index]), amx_ctof(y[index]), amx_ctof(z[index]), reach, type, true, main)) {
			targets.push_back(main);
			owners.push_back(index);
		}
	}
	cell best = -1;
	float bestCost = std::numeric_limits<float>::infinity();
	for (int connected = 0; connected != 2; ++connected) {
		NetworkPlace start;
		if (!network.nearest(from.x, from.y, from.z, reach, type, connected != 0, start)) {
			continue;
		}
		float cost;
		int found = network.closest(start, targets, type, heading, cost);
		if (found >= 0 && cost < bestCost) {
			bestCost = cost;
			best = owners[size_t(found)];
		}
		if (network.connects(start, type)) {
			break;
		}
	}
	return best;
}

cell AMX_NATIVE_CALL A3D_GetNearestPathPoint(AMX* amx, const cell* params) {
	RouteType type;
	if (!typeOf(params[8], type)) {
		return false;
	}
	const RouteNetwork& network = networkOf(type);
	float reach = optionalFloat(params, 9, 100.0f);
	NetworkPlace place;
	if (!network.nearest(readFloat(params, 1), readFloat(params, 2), readFloat(params, 3), reach, type, false, place)) {
		return false;
	}
	float angle = wrapDegrees(network.headingAt(place, type));
	writeVector(amx, params, 4, Vector3(place.point.x, place.point.y, place.point.z));
	output(amx, params, 7, amx_ftoc(angle));
	return true;
}

cell AMX_NATIVE_CALL A3D_ShowRouteForPlayer(AMX* amx, const cell* params) {
	State& s = state();
	host::PlayerView player;
	Route* route = findRoute(params[2]);
	float width = readFloat(params, 4);
	if (!host::player(params[1], player) || player.bot || route == nullptr || width <= 0.0f || params[5] <= 0) {
		return false;
	}
	int playerid = player.id;
	if (playerid >= int(s.routeDisplays.size())) {
		s.routeDisplays.resize(size_t(playerid) + 1);
	}
	RouteDisplay& display = s.routeDisplays[size_t(playerid)];
	uint32_t colour = uint32_t(params[3]);
	std::vector<LineSquare> shown;
	if (display.route >= 0 && display.colour == colour && display.width == width) {
		shown = std::move(display.shown);
	} else {
		hideDisplay(playerid);
	}
	display = RouteDisplay();
	display.shown = std::move(shown);
	display.route = params[2];
	display.colour = colour;
	display.width = width;
	display.squares = std::min(int(params[5]), MaxSquares);
	Progress progress = follow(*route, player.position, 0.0f, 0);
	display.position = progress.position;
	display.segment = progress.segment;
	display.closest = progress.away;
	draw(playerid, display, *route);
	return true;
}

cell AMX_NATIVE_CALL A3D_HideRouteForPlayer(AMX* amx, const cell* params) {
	State& s = state();
	int playerid = params[1];
	if (playerid < 0 || playerid >= int(s.routeDisplays.size()) || s.routeDisplays[size_t(playerid)].route < 0) {
		return false;
	}
	hideDisplay(playerid);
	return true;
}

cell AMX_NATIVE_CALL A3D_GetPlayerRoute(AMX* amx, const cell* params) {
	State& s = state();
	int playerid = params[1];
	if (playerid < 0 || playerid >= int(s.routeDisplays.size())) {
		return -1;
	}
	return s.routeDisplays[size_t(playerid)].route;
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_FindRoute", A3D_FindRoute },
	{ "A3D_FindWalkRoute", A3D_FindWalkRoute },
	{ "A3D_DestroyRoute", A3D_DestroyRoute },
	{ "A3D_IsValidRoute", A3D_IsValidRoute },
	{ "A3D_GetRouteLength", A3D_GetRouteLength },
	{ "A3D_GetRouteTime", A3D_GetRouteTime },
	{ "A3D_GetRoutePointCount", A3D_GetRoutePointCount },
	{ "A3D_GetRoutePoint", A3D_GetRoutePoint },
	{ "A3D_GetRoutePoints", A3D_GetRoutePoints },
	{ "A3D_GetRouteTurnCount", A3D_GetRouteTurnCount },
	{ "A3D_GetRouteTurn", A3D_GetRouteTurn },
	{ "A3D_GetRouteProgress", A3D_GetRouteProgress },
	{ "A3D_MeasureRoute", A3D_MeasureRoute },
	{ "A3D_FindNearestByRoute", A3D_FindNearestByRoute },
	{ "A3D_GetNearestPathPoint", A3D_GetNearestPathPoint },
	{ "A3D_ShowRouteForPlayer", A3D_ShowRouteForPlayer },
	{ "A3D_HideRouteForPlayer", A3D_HideRouteForPlayer },
	{ "A3D_GetPlayerRoute", A3D_GetPlayerRoute },
};

}

int roadPath(Vector3 from, Vector3 to, int type, float heading, int lane, A3D::RoadPoint* points, int size) {
	RouteResult route;
	if (points == nullptr || size <= 0 || !findPath(roadType(type), from, to, heading, DefaultReach, route)) {
		return 0;
	}
	std::vector<LanePoint> line = laneLine(route, std::max(lane, 0));
	int count = std::min(int(line.size()), size);
	for (int index = 0; index != count; ++index) {
		const LanePoint& found = line[size_t(index)];
		points[index].position = Vector3(found.point.x, found.point.y, found.point.z);
		points[index].speed = route.roads[found.from].speed;
	}
	return count;
}

void loadRoutes(PathGraph roads, PathGraph walks) {
	State& s = state();
	s.routesStarted = std::chrono::steady_clock::now();
	s.routesAnnounced = roads.nodes.empty();
	if (s.routesAnnounced) {
		return;
	}
	s.walkNetwork.buildWalks(std::move(walks), roads);
	s.roadNetwork.buildRoads(std::move(roads));
}

void stopRoutes() {
	State& s = state();
	s.roadNetwork.clear();
	s.walkNetwork.clear();
	s.walkMesh.clear();
}

void forgetRoutes(AMX* amx) {
	State& s = state();
	for (int routeid = 0; routeid != int(s.routes.size()); ++routeid) {
		if (s.routes[size_t(routeid)].used && s.routes[size_t(routeid)].owner == amx) {
			destroyRoute(routeid);
		}
	}
}

void removeRoutePlayer(int playerid) {
	State& s = state();
	if (playerid >= 0 && playerid < int(s.routeDisplays.size())) {
		s.routeDisplays[size_t(playerid)] = RouteDisplay();
	}
}

void updateRoutes() {
	State& s = state();
	if (!s.routesAnnounced && s.roadNetwork.ready() && s.walkNetwork.ready() && s.walkMesh.ready()) {
		s.routesAnnounced = true;
		std::chrono::steady_clock::time_point readyAt = std::max({ s.roadNetwork.readyAt(), s.walkNetwork.readyAt(), s.walkMesh.readyAt() });
		double seconds = std::chrono::duration<double>(readyAt - s.routesStarted).count();
		if (s.walkMesh.loaded()) {
			host::print("3DAndreas " A3D_VERSION ": routes on %u road and %u path junctions, and %u tiles of navigation mesh in %.1f MB, ready in %.1f s", unsigned(s.roadNetwork.junctionCount()), unsigned(s.walkNetwork.junctionCount()), unsigned(s.walkMesh.tileCount()), double(s.walkMesh.byteCount()) / 1048576.0, seconds);
		} else {
			host::print("3DAndreas " A3D_VERSION ": routes on %u road and %u path junctions, ready in %.1f s, without %s", unsigned(s.roadNetwork.junctionCount()), unsigned(s.walkNetwork.junctionCount()), seconds, s.settings.navmesh.c_str());
		}
		if (s.walkMesh.damaged()) {
			host::warn("[3DAndreas] %s is cut short or damaged, so there is no navigation mesh. Copy it to the server again, as a binary file.", s.settings.navmesh.c_str());
		}
	}
	if (s.now - s.routesUpdatedAt < DisplayInterval) {
		return;
	}
	s.routesUpdatedAt = s.now;
	for (int playerid = 0; playerid < int(s.routeDisplays.size()); ++playerid) {
		RouteDisplay& display = s.routeDisplays[size_t(playerid)];
		if (display.route < 0) {
			continue;
		}
		host::PlayerView player;
		Route* route = findRoute(display.route);
		if (!host::player(playerid, player) || route == nullptr) {
			hideDisplay(playerid);
			continue;
		}
		int routeid = display.route;
		Progress progress = follow(*route, player.position, display.position, display.segment);
		display.position = progress.position;
		display.segment = progress.segment;
		draw(playerid, display, *route);
		auto found = s.scripts.find(route->owner);
		Script* script = found == s.scripts.end() ? nullptr : &found->second;
		float remaining = std::max(route->along.back() - progress.position, 0.0f);
		Turn turn;
		float turnDistance;
		nextTurn(*route, progress.position, turn, turnDistance);
		int step = int(turnDistance / AdvanceStep);
		bool advanced = cell(turn) != display.turn || step != display.step;
		display.turn = int(turn);
		display.step = step;
		display.closest = std::min(display.closest, progress.away);
		if (!display.arrived && remaining <= ArriveDistance && progress.away <= StrayDistance) {
			display.arrived = true;
			if (script != nullptr) {
				callPublic(*script, "A3D_OnRouteArrived", { cell(playerid), cell(routeid) });
			}
			continue;
		}
		if (!display.strayed && progress.away > display.closest + StrayDistance) {
			display.strayed = true;
			if (script != nullptr) {
				callPublic(*script, "A3D_OnRouteLeft", { cell(playerid), cell(routeid), amx_ftoc(progress.away) });
			}
			continue;
		}
		if (display.strayed && progress.away < display.closest + ReturnDistance) {
			display.strayed = false;
		}
		if (advanced && !display.strayed && script != nullptr) {
			callPublic(*script, "A3D_OnRouteAdvanced", { cell(playerid), cell(routeid), amx_ftoc(remaining), cell(turn), amx_ftoc(turnDistance) });
		}
	}
}

void registerRouteNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

}
