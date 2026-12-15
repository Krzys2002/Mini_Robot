#include "world/ObstacleMapFile.hpp"

#include <charconv>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace micro_robot {
namespace {

constexpr const char* kHeader = "micro_robot_obstacles";

// Unsigned decimal only: no sign, prefix or trailing characters.
[[nodiscard]] bool parseUnsigned(const std::string& token, std::uint64_t& value)
{
    if (token.empty() || token.front() < '0' || token.front() > '9') return false;
    const auto* end = token.data() + token.size();
    const auto [ptr, ec] = std::from_chars(token.data(), end, value);
    return ec == std::errc{} && ptr == end;
}

// One whitespace-delimited token, consumed in full, as a finite classic-locale
// double. Rejects tokens such as "0.1-0.1" that a stream read would split in two.
[[nodiscard]] bool parseFinite(const std::string& token, double& value)
{
    if (token.empty()) return false;
    std::istringstream in{token};
    in.imbue(std::locale::classic());
    double parsed{};
    if (!(in >> parsed) || in.peek() != std::char_traits<char>::eof() || !std::isfinite(parsed)) return false;
    value = parsed;
    return true;
}

} // namespace

std::string validateObstacleMap(const ObstacleMap& map)
{
    if (map.frameId.empty()) return "Obstacle map frame identity is required.";
    if (map.obstacles.size() > kMaxObstacles) return "Obstacle map has too many obstacles.";
    if (map.nextObstacleId == 0) return "Obstacle map ID allocator must start above zero.";
    for (const auto& [id, obstacle] : map.obstacles) {
        if (id.value() == 0) return "Obstacle ID zero is reserved.";
        if (!(obstacle.id == id)) return "Obstacle map key does not match its obstacle ID.";
        if (id.value() >= map.nextObstacleId) return "Obstacle map ID allocator does not exceed every stored ID.";
        const auto check = ObstaclePolygon::validate(obstacle.polygon.vertices(), map.bounds);
        if (!check) return "Obstacle " + std::to_string(id.value()) + " is invalid for the map bounds.";
        if (!(*check.polygon == obstacle.polygon)) return "Obstacle " + std::to_string(id.value()) + " is not canonical.";
    }
    return {};
}

std::string serializeObstacleMap(const ObstacleMap& map)
{
    if (auto error = validateObstacleMap(map); !error.empty()) throw std::invalid_argument(error);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10)
        << kHeader << ' ' << ObstacleMapFormatVersion
        << "\nframe " << std::quoted(map.frameId)
        << "\ndimensions " << map.bounds.width().value << ' ' << map.bounds.height().value
        << "\nminimum " << map.bounds.minimum().x.value << ' ' << map.bounds.minimum().y.value
        << "\nnext_id " << map.nextObstacleId
        << "\ncount " << map.obstacles.size() << '\n';
    for (const auto& [id, obstacle] : map.obstacles) {
        const auto& vertices = obstacle.polygon.vertices();
        out << "obstacle " << id.value() << ' ' << vertices.size();
        for (const auto& vertex : vertices) out << ' ' << vertex.x.value << ' ' << vertex.y.value;
        out << '\n';
    }
    auto text = out.str();
    if (text.size() > MaximumObstacleMapBytes) throw std::invalid_argument("Obstacle map is too large.");
    return text;
}

ObstacleMapParseResult parseObstacleMap(std::string_view text)
{
    const auto reject = [](std::string error) { return ObstacleMapParseResult{std::nullopt, std::move(error)}; };
    if (text.empty() || text.size() > MaximumObstacleMapBytes) return reject("Empty or oversized obstacle map.");
    std::istringstream in{std::string{text}};
    in.imbue(std::locale::classic());
    std::string token;
    const auto keyword = [&](const char* expected) { return static_cast<bool>(in >> token) && token == expected; };
    const auto unsignedValue = [&](std::uint64_t& value) { return static_cast<bool>(in >> token) && parseUnsigned(token, value); };
    const auto finite = [&](double& value) { return static_cast<bool>(in >> token) && parseFinite(token, value); };
    const auto quoted = [&](std::string& value) {
        in >> std::ws;
        return in.peek() == '"' && static_cast<bool>(in >> std::quoted(value));
    };
    try {
        std::uint64_t version{};
        if (!keyword(kHeader) || !unsignedValue(version)) return reject("Invalid obstacle map header.");
        if (version != static_cast<std::uint64_t>(ObstacleMapFormatVersion))
            return reject("Unsupported obstacle map version.");
        std::string frameId;
        if (!keyword("frame") || !quoted(frameId))
            return reject("Invalid obstacle map frame identity.");
        double width{}, height{}, minX{}, minY{};
        if (!keyword("dimensions") || !finite(width) || !finite(height)
            || !keyword("minimum") || !finite(minX) || !finite(minY))
            return reject("Invalid obstacle map bounds.");
        const WorkspaceBounds bounds{Meters{width}, Meters{height}, {Meters{minX}, Meters{minY}}};
        std::uint64_t nextId{}, count{};
        if (!keyword("next_id") || !unsignedValue(nextId)) return reject("Invalid obstacle map ID allocator.");
        if (!keyword("count") || !unsignedValue(count)) return reject("Invalid obstacle map count.");
        if (count > kMaxObstacles) return reject("Obstacle map has too many obstacles.");
        ObstacleMap map{std::move(frameId), bounds, nextId, {}};
        for (std::uint64_t i = 0; i < count; ++i) {
            std::uint64_t idValue{}, vertexCount{};
            if (!keyword("obstacle") || !unsignedValue(idValue) || !unsignedValue(vertexCount))
                return reject("Invalid obstacle record.");
            if (vertexCount > kMaxObstacleVertices) return reject("Obstacle has too many vertices.");
            std::vector<WorldPoint2D> vertices(static_cast<std::size_t>(vertexCount));
            for (auto& vertex : vertices) {
                double x{}, y{};
                if (!finite(x) || !finite(y)) return reject("Invalid obstacle vertex.");
                vertex = WorldPoint2D{Meters{x}, Meters{y}};
            }
            const ObstacleId id{idValue};
            if (map.obstacles.contains(id)) return reject("Duplicate obstacle ID.");
            auto polygon = ObstaclePolygon::validate(std::move(vertices), bounds);
            if (!polygon) return reject("Obstacle " + std::to_string(idValue) + " has invalid geometry.");
            map.obstacles.emplace(id, Obstacle{id, std::move(*polygon.polygon)});
        }
        in >> std::ws;
        if (!in.eof()) return reject("Unexpected obstacle map trailing data.");
        if (auto error = validateObstacleMap(map); !error.empty()) return reject(std::move(error));
        return {std::move(map), {}};
    } catch (const std::exception& error) {
        return reject(error.what());
    }
}

} // namespace micro_robot
