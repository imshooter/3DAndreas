#include "physics.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>

namespace physics {

namespace {

constexpr uint32_t ClumpChunk = 0x10;
constexpr uint32_t ExtensionChunk = 0x03;
constexpr uint32_t CollisionChunk = 0x0253F2FF;
constexpr int CollisionChunkDepth = 2;

/**
 * @brief      The collision of a model laid out as the core reads it, each triangle wound the other
 *             way round from the file.
 */
struct ModelFields {
	std::vector<RustSphereFields> spheres;
	std::vector<RustBoxFields> boxes;
	std::vector<float> vertices;
	std::vector<uint32_t> triangles;
	std::vector<uint8_t> surfaces;

	RustModelFields view() const {
		return {
			spheres.data(),
			uint32_t(spheres.size()),
			boxes.data(),
			uint32_t(boxes.size()),
			reinterpret_cast<const float (*)[3]>(vertices.data()),
			uint32_t(vertices.size() / 3),
			reinterpret_cast<const uint32_t (*)[3]>(triangles.data()),
			surfaces.data(),
			uint32_t(surfaces.size()),
		};
	}
};

ModelFields fieldsOf(const Model& model) {
	ModelFields fields;
	for (const Sphere& sphere : model.spheres) {
		fields.spheres.push_back({ { sphere.x, sphere.y, sphere.z }, sphere.radius, sphere.material });
	}
	for (const Box& box : model.boxes) {
		fields.boxes.push_back({ { box.minX, box.minY, box.minZ }, { box.maxX, box.maxY, box.maxZ }, box.material });
	}
	for (const Vertex& vertex : model.vertices) {
		fields.vertices.insert(fields.vertices.end(), { vertex.x / VertexScale, vertex.y / VertexScale, vertex.z / VertexScale });
	}
	for (const Face& face : model.faces) {
		fields.triangles.insert(fields.triangles.end(), { uint32_t(face.a), uint32_t(face.c), uint32_t(face.b) });
		fields.surfaces.push_back(face.material);
	}
	return fields;
}

uint8_t firstSurface(const Model& model) {
	if (!model.faces.empty()) {
		return model.faces.front().material;
	}
	if (!model.boxes.empty()) {
		return model.boxes.front().material;
	}
	return model.spheres.empty() ? 0 : model.spheres.front().material;
}

RustShape buildDescribed(const ModelSettings& settings, uint8_t surface) {
	State& s = state();
	float offset[3]{ settings.offset.x, settings.offset.y, settings.offset.z };
	if (settings.shape == ModelShape::Sphere) {
		return a3d_rust_sphere_shape(s.engine, settings.radius, offset, surface);
	}
	if (settings.shape == ModelShape::Box) {
		float size[3]{ settings.size.x, settings.size.y, settings.size.z };
		return a3d_rust_box_shape(s.engine, size, offset, surface);
	}
	if (settings.shape == ModelShape::Cylinder) {
		return a3d_rust_cylinder_shape(s.engine, settings.height * 0.5f, settings.radius, uint8_t(settings.axis), offset, surface);
	}
	return NoShape;
}

bool findCollisionChunk(const std::vector<char>& data, size_t at, size_t end, int depth, size_t& begin, size_t& size) {
	while (end - at >= 12) {
		uint32_t header[3];
		std::memcpy(header, data.data() + at, sizeof header);
		size_t inner = at + 12;
		if (header[1] > end - inner) {
			return false;
		}
		if (header[0] == CollisionChunk) {
			begin = inner;
			size = header[1];
			return true;
		}
		if ((header[0] == ClumpChunk || header[0] == ExtensionChunk) && depth != CollisionChunkDepth && findCollisionChunk(data, inner, inner + header[1], depth + 1, begin, size)) {
			return true;
		}
		at = inner + header[1];
	}
	return false;
}

}

const Model* findModel(int modelid) {
	State& s = state();
	auto found = s.models.find(modelid);
	if (found != s.models.end()) {
		return &found->second;
	}
	StringView dff;
	StringView txd;
	if (s.customModels == nullptr || s.customWithoutCollision.count(modelid) != 0 || !s.customModels->getCustomModelPath(modelid, dff, txd)) {
		return nullptr;
	}
	StringView folder = s.core->getConfig().getString("artwork.models_path");
	std::string path = folder.empty() ? std::string(dff.data(), dff.size()) : std::string(folder.data(), folder.size()) + "/" + std::string(dff.data(), dff.size());
	std::ifstream file(path, std::ios::binary);
	std::vector<char> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
	size_t begin;
	size_t size;
	CollisionEntry entry;
	size_t used;
	if (!findCollisionChunk(data, 0, data.size(), 0, begin, size) || !readCollision(data.data() + begin, size, entry, used)) {
		s.customWithoutCollision.insert(modelid);
		return nullptr;
	}
	cleanModel(entry.model);
	return &s.models.emplace(modelid, std::move(entry.model)).first->second;
}

State& state() {
	static State* instance = new State();
	return *instance;
}

glm::quat toQuat(Vector3 euler) {
	GTAQuat rotation(euler);
	return glm::normalize(glm::quat(rotation.q.w, -rotation.q.x, -rotation.q.y, -rotation.q.z));
}

Vector3 toEuler(const glm::quat& rotation) {
	return GTAQuat(rotation.w, -rotation.x, -rotation.y, -rotation.z).ToEuler();
}

void startWorld() {
	State& s = state();
	RustSettings settings{ StandardGravity, s.settings.contactDistance, s.colAndreas };
	s.engine = a3d_rust_start(&settings);
}

void stopWorld() {
	State& s = state();
	a3d_rust_stop(s.engine);
	s.engine = nullptr;
	s.staticShapes.clear();
	s.dynamicShapes.clear();
	s.vehicleShapes.clear();
	s.playerShape = NoShape;
}

bool loadDatabase(const std::string& path) {
	State& s = state();
	Database database;
	if (!readDatabase(path, database)) {
		return false;
	}
	s.colAndreas = database.colAndreas;
	s.models = std::move(database.models);
	s.placements = std::move(database.placements);
	s.surfaces = std::move(database.surfaces);
	s.waters = std::move(database.waters);
	indexWater();
	loadRoutes(std::move(database.roads), std::move(database.walks));
	return true;
}

int buildMap() {
	State& s = state();
	s.placementPlaced.assign(s.placements.size(), 0);
	s.placementRemoved.assign(s.placements.size(), 0);
	s.removals.clear();
	int built = 0;
	for (uint32_t index = 0; index != uint32_t(s.placements.size()); ++index) {
		const Placement& placement = s.placements[index];
		RustShape shape = staticShape(placement.modelid);
		float position[3]{ placement.x, placement.y, placement.z };
		float rotation[4]{ placement.qx, placement.qy, placement.qz, -placement.qw };
		if (shape == NoShape || !a3d_rust_add_piece(s.engine, index, shape, position, rotation, placement.interior)) {
			continue;
		}
		s.placementPlaced[index] = 1;
		++built;
	}
	s.mapBodies = built;
	return built;
}

RustShape staticShape(int modelid) {
	State& s = state();
	auto cached = s.staticShapes.find(modelid);
	if (cached != s.staticShapes.end()) {
		return cached->second;
	}
	const Model* model = findModel(modelid);
	if (model == nullptr) {
		return NoShape;
	}
	ModelFields fields = fieldsOf(*model);
	RustModelFields view = fields.view();
	RustShape shape = a3d_rust_static_model_shape(s.engine, &view);
	s.staticShapes.emplace(modelid, shape);
	return shape;
}

RustShape dynamicShape(int modelid) {
	State& s = state();
	auto cached = s.dynamicShapes.find(modelid);
	if (cached != s.dynamicShapes.end()) {
		return cached->second;
	}
	const Model* model = findModel(modelid);
	const ModelSettings* settings = findModelSettings(modelid);
	RustShape shape;
	if (settings != nullptr && settings->shape != ModelShape::Collision) {
		shape = buildDescribed(*settings, model == nullptr ? 0 : firstSurface(*model));
	} else if (model != nullptr) {
		ModelFields fields = fieldsOf(*model);
		RustModelFields view = fields.view();
		shape = a3d_rust_dynamic_model_shape(s.engine, &view);
	} else {
		return NoShape;
	}
	s.dynamicShapes.emplace(modelid, shape);
	return shape;
}

}
