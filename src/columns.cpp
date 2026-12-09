#include "columns.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Math/Mat44.h>
#include <Jolt/Math/Quat.h>

#include <algorithm>
#include <initializer_list>
#include <unordered_map>
#include <utility>

namespace physics {

namespace {

constexpr uint32_t TrianglePart = 0u << 30;
constexpr uint32_t BoxPart = 1u << 30;
constexpr uint32_t SpherePart = 2u << 30;
constexpr uint32_t KindMask = 3u << 30;
constexpr float MinimumHalfExtent = 0.005f;
constexpr float FlatArea = 1e-9f;

struct Point {
	float x;
	float y;
	float z;
};

struct Bounds2 {
	float minX;
	float minY;
	float maxX;
	float maxY;
	float top;
};

Point boxCentre(const Box& box) {
	return { (box.minX + box.maxX) * 0.5f, (box.minY + box.maxY) * 0.5f, (box.minZ + box.maxZ) * 0.5f };
}

Point boxHalf(const Box& box) {
	return {
		std::max(std::abs(box.maxX - box.minX) * 0.5f, MinimumHalfExtent),
		std::max(std::abs(box.maxY - box.minY) * 0.5f, MinimumHalfExtent),
		std::max(std::abs(box.maxZ - box.minZ) * 0.5f, MinimumHalfExtent)
	};
}

Point vertexOf(const Vertex& vertex) {
	return { vertex.x / VertexScale, vertex.y / VertexScale, vertex.z / VertexScale };
}

/**
 * A number that keeps points near each other on the map near each other when sorted by it: the
 * bits of the column and the row of a 10 cm grid, taken in turn. The point is measured from the
 * corner of the map.
 */
uint32_t nearness(float across, float along) {
	uint32_t column = uint32_t(std::clamp(across * 10.0f, 0.0f, 65535.0f));
	uint32_t row = uint32_t(std::clamp(along * 10.0f, 0.0f, 65535.0f));
	uint32_t code = 0;
	for (int bit = 0; bit != 16; ++bit) {
		code |= ((column >> bit) & 1u) << (bit * 2);
		code |= ((row >> bit) & 1u) << (bit * 2 + 1);
	}
	return code;
}

/**
 * The signed area of a triangle seen from above, twice over.
 */
float flatArea(Point a, Point b, Point c) {
	return (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
}

}

Columns::~Columns() {
	clear();
}

void Columns::build(std::vector<Piece> pieces) {
	clear();
	stopping_.store(false, std::memory_order_relaxed);
	startedAt_ = std::chrono::steady_clock::now();
	worker_ = std::thread([this, pieces = std::move(pieces)]() mutable {
		fill(std::move(pieces));
	});
}

void Columns::clear() {
	stopping_.store(true, std::memory_order_relaxed);
	if (worker_.joinable()) {
		worker_.join();
	}
	built_.store(false, std::memory_order_release);
	placements_ = {};
	shapes_ = {};
	vertices_ = {};
	faces_ = {};
	boxes_ = {};
	spheres_ = {};
	frames_ = {};
	levels_ = {};
}

bool Columns::ready() const {
	return built_.load(std::memory_order_acquire);
}

std::chrono::steady_clock::time_point Columns::startedAt() const {
	return startedAt_;
}

std::chrono::steady_clock::time_point Columns::readyAt() const {
	return std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(readyAt_.load(std::memory_order_relaxed)));
}

size_t Columns::byteCount() const {
	size_t bytes = frames_.size() * sizeof(Frame) + placements_.size() * sizeof(uint32_t);
	bytes += shapes_.size() * sizeof(Shape) + vertices_.size() * sizeof(Vertex) + faces_.size() * sizeof(Face);
	bytes += boxes_.size() * sizeof(Box) + spheres_.size() * sizeof(Sphere);
	for (const Level& level : levels_) {
		bytes += level.entries.size() * sizeof(Entry) + level.starts.size() * sizeof(uint32_t);
	}
	return bytes;
}

bool Columns::crossed(const Entry& entry, float x, float y, float top, float bottom, float& height) const {
	const Shape& shape = shapes_[entry.piece];
	const Frame& frame = frames_[entry.piece];
	const std::array<float, 9>& r = frame.axes;
	const std::array<float, 3>& t = frame.position;
	uint32_t index = entry.part & ~KindMask;
	auto world = [&](Point local) -> Point {
		return {
			r[0] * local.x + r[1] * local.y + r[2] * local.z + t[0],
			r[3] * local.x + r[4] * local.y + r[5] * local.z + t[1],
			r[6] * local.x + r[7] * local.y + r[8] * local.z + t[2]
		};
	};
	switch (entry.part & KindMask) {
	case TrianglePart: {
		const Face& face = faces_[shape.face + index];
		Point a = world(vertexOf(vertices_[shape.vertex + face.a]));
		Point b = world(vertexOf(vertices_[shape.vertex + face.b]));
		Point c = world(vertexOf(vertices_[shape.vertex + face.c]));
		Point point = { x, y, 0.0f };
		float area = flatArea(a, b, c);
		float weightA = flatArea(b, c, point) / area;
		float weightB = flatArea(c, a, point) / area;
		float weightC = flatArea(a, b, point) / area;
		if (weightA < 0.0f || weightB < 0.0f || weightC < 0.0f) {
			return false;
		}
		height = weightA * a.z + weightB * b.z + weightC * c.z;
		break;
	}
	case BoxPart: {
		const Box& box = boxes_[shape.box + index];
		Point centre = boxCentre(box);
		Point half = boxHalf(box);
		Point start = { x - t[0], y - t[1], top - t[2] };
		float local[3] = {
			r[0] * start.x + r[3] * start.y + r[6] * start.z - centre.x,
			r[1] * start.x + r[4] * start.y + r[7] * start.z - centre.y,
			r[2] * start.x + r[5] * start.y + r[8] * start.z - centre.z
		};
		float down[3] = { -r[6], -r[7], -r[8] };
		float extent[3] = { half.x, half.y, half.z };
		float length = top - bottom;
		float enter = -1e30f;
		float leave = 1e30f;
		for (int axis = 0; axis != 3; ++axis) {
			if (std::abs(down[axis]) < 1e-12f) {
				if (std::abs(local[axis]) > extent[axis]) {
					return false;
				}
				continue;
			}
			float near = (-extent[axis] - local[axis]) / down[axis];
			float far = (extent[axis] - local[axis]) / down[axis];
			enter = std::max(enter, std::min(near, far));
			leave = std::min(leave, std::max(near, far));
		}
		if (enter > leave || enter <= 0.0f || enter > length) {
			return false;
		}
		height = top - enter;
		return true;
	}
	case SpherePart: {
		const Sphere& sphere = spheres_[shape.sphere + index];
		Point centre = world({ sphere.x, sphere.y, sphere.z });
		float across = sphere.radius * sphere.radius - (x - centre.x) * (x - centre.x) - (y - centre.y) * (y - centre.y);
		if (across < 0.0f) {
			return false;
		}
		float rise = std::sqrt(across);
		if (top <= centre.z + rise) {
			return false;
		}
		height = centre.z + rise;
		break;
	}
	default:
		return false;
	}
	return height <= top && height >= bottom;
}

void Columns::fill(std::vector<Piece> pieces) {
	std::vector<std::pair<uint32_t, uint32_t>> order;
	for (uint32_t index = 0; index != uint32_t(pieces.size()); ++index) {
		const Piece& piece = pieces[index];
		if (piece.model != nullptr) {
			order.push_back({ nearness(piece.placement.x - Origin, piece.placement.y - Origin), index });
		}
	}
	if (order.size() > 65536) {
		return;
	}
	std::sort(order.begin(), order.end());
	size_t count = order.size();
	placements_.assign(count, 0);
	std::vector<const Model*> models(count, nullptr);
	frames_.assign(count, Frame());
	for (size_t slot = 0; slot != count; ++slot) {
		uint32_t index = order[slot].second;
		const Piece& piece = pieces[index];
		placements_[slot] = index;
		const Placement& placement = piece.placement;
		JPH::Mat44 rotation = JPH::Mat44::sRotation(JPH::Quat(placement.qx, placement.qy, placement.qz, -placement.qw).Normalized());
		Frame& frame = frames_[slot];
		for (int row = 0; row != 3; ++row) {
			for (int column = 0; column != 3; ++column) {
				frame.axes[size_t(row * 3 + column)] = rotation(row, column);
			}
		}
		frame.position = { placement.x, placement.y, placement.z };
		models[slot] = piece.model;
	}
	std::unordered_map<const Model*, Shape> copied;
	shapes_.assign(count, Shape());
	for (size_t slot = 0; slot != count; ++slot) {
		const Model* model = models[slot];
		auto found = copied.find(model);
		if (found != copied.end()) {
			shapes_[slot] = found->second;
			continue;
		}
		Shape shape;
		shape.vertex = uint32_t(vertices_.size());
		shape.face = uint32_t(faces_.size());
		shape.box = uint32_t(boxes_.size());
		shape.sphere = uint32_t(spheres_.size());
		vertices_.insert(vertices_.end(), model->vertices.begin(), model->vertices.end());
		faces_.insert(faces_.end(), model->faces.begin(), model->faces.end());
		boxes_.insert(boxes_.end(), model->boxes.begin(), model->boxes.end());
		spheres_.insert(spheres_.end(), model->spheres.begin(), model->spheres.end());
		copied.emplace(model, shape);
		shapes_[slot] = shape;
	}
	auto visit = [&](auto&& each) {
		for (uint32_t index = 0; index != uint32_t(count) && !stopping_.load(std::memory_order_relaxed); ++index) {
			const Model* model = models[index];
			const std::array<float, 9>& r = frames_[index].axes;
			const std::array<float, 3>& t = frames_[index].position;
			auto world = [&](Point local) -> Point {
				return {
					r[0] * local.x + r[1] * local.y + r[2] * local.z + t[0],
					r[3] * local.x + r[4] * local.y + r[5] * local.z + t[1],
					r[6] * local.x + r[7] * local.y + r[8] * local.z + t[2]
				};
			};
			auto add = [&](uint32_t part, std::initializer_list<Point> corners) {
				Bounds2 bounds = { 1e30f, 1e30f, -1e30f, -1e30f, -1e30f };
				for (Point corner : corners) {
					bounds.minX = std::min(bounds.minX, corner.x);
					bounds.minY = std::min(bounds.minY, corner.y);
					bounds.maxX = std::max(bounds.maxX, corner.x);
					bounds.maxY = std::max(bounds.maxY, corner.y);
					bounds.top = std::max(bounds.top, corner.z);
				}
				each(index, part, bounds);
			};
			for (uint32_t face = 0; face != uint32_t(model->faces.size()); ++face) {
				const Face& triangle = model->faces[face];
				Point a = world(vertexOf(model->vertices[triangle.a]));
				Point b = world(vertexOf(model->vertices[triangle.b]));
				Point c = world(vertexOf(model->vertices[triangle.c]));
				if (std::abs(flatArea(a, b, c)) > FlatArea) {
					add(TrianglePart | face, { a, b, c });
				}
			}
			for (uint32_t box = 0; box != uint32_t(model->boxes.size()); ++box) {
				Point centre = boxCentre(model->boxes[box]);
				Point half = boxHalf(model->boxes[box]);
				Point p[8];
				for (int corner = 0; corner != 8; ++corner) {
					p[corner] = world({
						centre.x + ((corner & 1) ? half.x : -half.x),
						centre.y + ((corner & 2) ? half.y : -half.y),
						centre.z + ((corner & 4) ? half.z : -half.z)
					});
				}
				add(BoxPart | box, { p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7] });
			}
			for (uint32_t sphere = 0; sphere != uint32_t(model->spheres.size()); ++sphere) {
				const Sphere& ball = model->spheres[sphere];
				if (ball.radius <= 0.0f) {
					continue;
				}
				Point centre = world({ ball.x, ball.y, ball.z });
				add(SpherePart | sphere, {
					{ centre.x - ball.radius, centre.y - ball.radius, centre.z + ball.radius },
					{ centre.x + ball.radius, centre.y + ball.radius, centre.z + ball.radius }
				});
			}
		}
	};
	float size = 4.0f;
	for (Level& level : levels_) {
		level.size = size;
		level.cells = size_t(-2.0f * Origin / size);
		size *= 4.0f;
	}
	struct Span {
		size_t level;
		size_t firstColumn;
		size_t lastColumn;
		size_t firstRow;
		size_t lastRow;
	};
	auto spanOf = [this](const Bounds2& bounds, Span& span) {
		float minX = std::max(bounds.minX, Origin) - Origin;
		float minY = std::max(bounds.minY, Origin) - Origin;
		float maxX = std::min(bounds.maxX, -Origin - 0.001f) - Origin;
		float maxY = std::min(bounds.maxY, -Origin - 0.001f) - Origin;
		if (minX > maxX || minY > maxY) {
			return false;
		}
		for (span.level = 0; span.level != Levels; ++span.level) {
			float cell = levels_[span.level].size;
			span.firstColumn = size_t(minX / cell);
			span.lastColumn = size_t(maxX / cell);
			span.firstRow = size_t(minY / cell);
			span.lastRow = size_t(maxY / cell);
			if (span.lastColumn - span.firstColumn <= 1 && span.lastRow - span.firstRow <= 1) {
				break;
			}
		}
		span.level = std::min(span.level, Levels - 1);
		return true;
	};
	std::array<std::vector<uint32_t>, Levels> counts;
	for (size_t index = 0; index != Levels; ++index) {
		counts[index].assign(levels_[index].cells * levels_[index].cells, 0);
	}
	visit([&](uint32_t, uint32_t, const Bounds2& bounds) {
		Span span;
		if (!spanOf(bounds, span)) {
			return;
		}
		Level& level = levels_[span.level];
		for (size_t row = span.firstRow; row <= span.lastRow; ++row) {
			for (size_t column = span.firstColumn; column <= span.lastColumn; ++column) {
				counts[span.level][row * level.cells + column] += 1;
			}
		}
	});
	if (stopping_.load(std::memory_order_relaxed)) {
		return;
	}
	auto step = [](float share, bool far) {
		float steps = share * Steps;
		return uint8_t(std::clamp(far ? std::ceil(steps) : std::floor(steps), 0.0f, Steps - 1.0f));
	};
	std::array<std::vector<uint32_t>, Levels> cursors;
	for (size_t index = 0; index != Levels; ++index) {
		Level& level = levels_[index];
		size_t cells = level.cells * level.cells;
		level.starts.assign(cells + 1, 0);
		for (size_t cell = 0; cell != cells; ++cell) {
			level.starts[cell + 1] = level.starts[cell] + counts[index][cell];
		}
		level.entries.resize(level.starts.back());
		cursors[index].assign(level.starts.begin(), level.starts.end() - 1);
		counts[index] = {};
	}
	visit([&](uint32_t piece, uint32_t part, const Bounds2& bounds) {
		Span span;
		if (!spanOf(bounds, span)) {
			return;
		}
		Level& level = levels_[span.level];
		for (size_t row = span.firstRow; row <= span.lastRow; ++row) {
			for (size_t column = span.firstColumn; column <= span.lastColumn; ++column) {
				float left = Origin + float(column) * level.size;
				float near = Origin + float(row) * level.size;
				level.entries[cursors[span.level][row * level.cells + column]++] = {
					int16_t(std::clamp(std::ceil(bounds.top * Decimetres), -32768.0f, 32767.0f)),
					uint16_t(piece),
					part,
					step((bounds.minX - left) / level.size, false),
					step((bounds.minY - near) / level.size, false),
					step((bounds.maxX - left) / level.size, true),
					step((bounds.maxY - near) / level.size, true)
				};
			}
		}
	});
	if (stopping_.load(std::memory_order_relaxed)) {
		return;
	}
	for (Level& level : levels_) {
		for (size_t cell = 0; cell + 1 < level.starts.size(); ++cell) {
			std::sort(level.entries.begin() + level.starts[cell], level.entries.begin() + level.starts[cell + 1], [](const Entry& first, const Entry& second) {
				return first.top > second.top;
			});
		}
	}
	readyAt_.store(std::chrono::steady_clock::now().time_since_epoch().count(), std::memory_order_relaxed);
	built_.store(true, std::memory_order_release);
}

}
