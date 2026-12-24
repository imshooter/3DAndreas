#include "physics.hpp"

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

constexpr float CellSize = 32.0f;

/**
 * The game keeps the width of a path of pedestrians in eighths of a metre: its peds keep within half
 * of it to either side of the node.
 */
constexpr float WidthUnit = 0.125f;

/**
 * The nodes of the paths of pedestrians and a grid of them: the nodes in cell `c` are those of
 * `cells` from `first[c]` to `first[c + 1]`.
 */
struct WalkNodes {
	PathGraph graph;
	float minX = 0.0f;
	float minY = 0.0f;
	int columns = 0;
	int rows = 0;
	std::vector<uint32_t> first;
	std::vector<uint32_t> cells;
};

WalkNodes& walkNodes() {
	static WalkNodes instance;
	return instance;
}

int columnOf(const WalkNodes& nodes, float x) {
	return int(std::clamp((x - nodes.minX) / CellSize, 0.0f, float(nodes.columns - 1)));
}

int rowOf(const WalkNodes& nodes, float y) {
	return int(std::clamp((y - nodes.minY) / CellSize, 0.0f, float(nodes.rows - 1)));
}

bool validNode(cell node) {
	return node >= 0 && node < cell(walkNodes().graph.nodes.size());
}

cell AMX_NATIVE_CALL A3D_FindWalkNode(AMX* amx, const cell* params) {
	return nearestWalkNode(Vector3(readFloat(params, 1), readFloat(params, 2), readFloat(params, 3)), optionalFloat(params, 4, 50.0f));
}

cell AMX_NATIVE_CALL A3D_GetWalkNode(AMX* amx, const cell* params) {
	Vector3 position;
	float width = 0.0f;
	int links = walkNodeOf(int(params[1]), position, width, nullptr, 0);

	if (links < 0) {
		return -1;
	}

	writeVector(amx, params, 2, position);

	if (params[0] >= cell(5 * sizeof(cell))) {
		writeCell(amx, params[5], amx_ftoc(width));
	}

	return links;
}

cell AMX_NATIVE_CALL A3D_GetWalkNodeLink(AMX* amx, const cell* params) {
	const PathGraph& graph = walkNodes().graph;

	if (!validNode(params[1])) {
		return -1;
	}

	uint32_t node = uint32_t(params[1]);

	if (params[2] < 0 || params[2] >= cell(graph.first[node + 1] - graph.first[node])) {
		return -1;
	}

	const PathLink& link = graph.links[graph.first[node] + uint32_t(params[2])];

	if (params[0] >= cell(3 * sizeof(cell))) {
		writeCell(amx, params[3], (link.flags & PathLights) != 0 ? A3D::CrossingLights : (link.flags & PathCrossing) != 0 ? A3D::CrossingRoad : A3D::CrossingNone);
	}

	return cell(link.target);
}

const AMX_NATIVE_INFO natives[] = {
	{ "A3D_FindWalkNode", A3D_FindWalkNode },
	{ "A3D_GetWalkNode", A3D_GetWalkNode },
	{ "A3D_GetWalkNodeLink", A3D_GetWalkNodeLink }
};

}

void loadWalkNodes(const PathGraph& walks) {
	WalkNodes& nodes = walkNodes();

	nodes = WalkNodes();

	if (walks.nodes.empty()) {
		return;
	}

	nodes.graph = walks;

	float maxX = walks.nodes.front().x;
	float maxY = walks.nodes.front().y;

	nodes.minX = maxX;
	nodes.minY = maxY;

	for (const PathNode& node : walks.nodes) {
		nodes.minX = std::min(nodes.minX, node.x);
		nodes.minY = std::min(nodes.minY, node.y);
		maxX = std::max(maxX, node.x);
		maxY = std::max(maxY, node.y);
	}

	nodes.columns = int((maxX - nodes.minX) / CellSize) + 1;
	nodes.rows = int((maxY - nodes.minY) / CellSize) + 1;
	nodes.first.assign(size_t(nodes.columns) * size_t(nodes.rows) + 1, 0);

	for (const PathNode& node : walks.nodes) {
		nodes.first[size_t(rowOf(nodes, node.y)) * size_t(nodes.columns) + size_t(columnOf(nodes, node.x)) + 1] += 1;
	}

	for (size_t i = 1; i != nodes.first.size(); ++i) {
		nodes.first[i] += nodes.first[i - 1];
	}

	std::vector<uint32_t> placed(nodes.first.begin(), nodes.first.end() - 1);

	nodes.cells.resize(walks.nodes.size());

	for (uint32_t index = 0; index != uint32_t(walks.nodes.size()); ++index) {
		const PathNode& node = walks.nodes[index];

		nodes.cells[placed[size_t(rowOf(nodes, node.y)) * size_t(nodes.columns) + size_t(columnOf(nodes, node.x))]++] = index;
	}
}

void stopWalkNodes() {
	walkNodes() = WalkNodes();
}

int nearestWalkNode(Vector3 point, float reach) {
	const WalkNodes& nodes = walkNodes();

	if (nodes.columns == 0 || !finite(point) || !(reach > 0.0f)) {
		return -1;
	}

	int best = -1;
	float bestSquared = reach * reach;

	for (int row = rowOf(nodes, point.y - reach); row <= rowOf(nodes, point.y + reach); ++row) {
		for (int column = columnOf(nodes, point.x - reach); column <= columnOf(nodes, point.x + reach); ++column) {
			size_t cellIndex = size_t(row) * size_t(nodes.columns) + size_t(column);

			for (uint32_t i = nodes.first[cellIndex]; i != nodes.first[cellIndex + 1]; ++i) {
				const PathNode& node = nodes.graph.nodes[nodes.cells[i]];
				float dx = node.x - point.x;
				float dy = node.y - point.y;
				float dz = (node.z - point.z) * 2.0f;
				float squared = dx * dx + dy * dy + dz * dz;

				if (squared < bestSquared) {
					bestSquared = squared;
					best = int(nodes.cells[i]);
				}
			}
		}
	}

	return best;
}

int walkNodeOf(int node, Vector3& position, float& width, A3D::WalkLink* links, int size) {
	const PathGraph& graph = walkNodes().graph;

	if (!validNode(node)) {
		return -1;
	}

	const PathNode& found = graph.nodes[size_t(node)];
	uint32_t first = graph.first[size_t(node)];
	int count = int(graph.first[size_t(node) + 1] - first);

	position = Vector3(found.x, found.y, found.z);
	width = float(found.width) * WidthUnit;

	for (int i = 0; i < std::min(count, size); ++i) {
		const PathLink& link = graph.links[first + uint32_t(i)];

		links[i].node = int(link.target);
		links[i].crossing = (link.flags & PathLights) != 0 ? A3D::CrossingLights : (link.flags & PathCrossing) != 0 ? A3D::CrossingRoad : A3D::CrossingNone;
	}

	return count;
}

void registerWalkNodeNatives(AMX* amx) {
	amxapi::registerNatives(amx, natives, int(sizeof natives / sizeof natives[0]));
}

}
