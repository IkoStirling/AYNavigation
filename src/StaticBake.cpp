#include <AYNavigation/StaticBake.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace ayt::navigation {
namespace {
class EmptyBakeSpace final : public Space {
public:
    explicit EmptyBakeSpace(Stamp revision) : _revision(revision) {}
    Stamp stamp() const noexcept override { return _revision; }
    bool contains(Location, const Profile&) const override { return false; }
    bool accepts(const Step&, const Profile&) const override { return false; }
    bool permits(const Step&, Location, Location,
                 const Profile&) const override { return false; }
private:
    Stamp _revision;
};

bool validBox(const BakeBox& box, bool floor)
{
    return finite(box.minimum) && finite(box.maximum)
        && std::abs(box.minimum.x) <= 1e12 && std::abs(box.minimum.y) <= 1e12
        && std::abs(box.minimum.z) <= 1e12 && std::abs(box.maximum.x) <= 1e12
        && std::abs(box.maximum.y) <= 1e12 && std::abs(box.maximum.z) <= 1e12
        && box.minimum.x < box.maximum.x
        && box.minimum.z < box.maximum.z
        && (floor ? box.minimum.y <= box.maximum.y
                  : box.minimum.y < box.maximum.y);
}

bool validFlatFootprint(const BakeBox& box)
{
    if (!box.topCorners) return true;
    const auto& [origin, alongU, alongV] = *box.topCorners;
    const auto u = alongU - origin;
    const auto v = alongV - origin;
    if (!finite(origin) || !finite(alongU) || !finite(alongV)
        || u.y != 0.0 || v.y != 0.0
        || length(u) == 0.0 || length(v) == 0.0
        || std::abs(dot(u, v)) > 1e-6 * length(u) * length(v))
        return false;
    const double tolerance = 1e-6 * std::max(length(u), length(v));
    const auto inside = [&](Vec3 corner) {
        return corner.x >= box.minimum.x - tolerance && corner.x <= box.maximum.x + tolerance
            && corner.z >= box.minimum.z - tolerance && corner.z <= box.maximum.z + tolerance;
    };
    return inside(origin) && inside(alongU) && inside(alongV)
        && inside(origin + u + v);
}

bool overlapXZ(const BakeBox& a, const BakeBox& b) noexcept
{
    return a.minimum.x < b.maximum.x && a.maximum.x > b.minimum.x
        && a.minimum.z < b.maximum.z && a.maximum.z > b.minimum.z;
}

bool validRamp(const BakeRamp& ramp)
{
    if (!validBox(ramp.footprint, true) || ramp.footprint.topCorners) return false;
    const double heights[]{ramp.y00, ramp.y10, ramp.y01, ramp.y11};
    for (double y : heights)
        if (!std::isfinite(y) || y < ramp.footprint.minimum.y
            || y > ramp.footprint.maximum.y) return false;
    return std::abs((ramp.y00 + ramp.y11) - (ramp.y10 + ramp.y01))
        <= 1e-4;
}

bool validHeightfield(const BakeBox& floor, const BakeHeightfield& field,
                      double bakeCellSize)
{
    if (field.columns < 2 || field.rows < 2
        || field.columns > 64 || field.rows > 64
        || field.heights.size()
            != std::size_t(field.columns) * std::size_t(field.rows)
        || (field.interpolation != BakeHeightInterpolation::Bilinear
            && field.interpolation != BakeHeightInterpolation::MinCornerToMaxCorner)
        || !std::isfinite(bakeCellSize) || bakeCellSize <= 0.0)
        return false;
    const double spacingX = (floor.maximum.x - floor.minimum.x)
        / double(field.columns - 1);
    const double spacingZ = (floor.maximum.z - floor.minimum.z)
        / double(field.rows - 1);
    if (spacingX < bakeCellSize * 0.25
        || spacingZ < bakeCellSize * 0.25)
        return false;
    for (double y : field.heights)
        if (!std::isfinite(y) || y < floor.minimum.y
            || y > floor.maximum.y) return false;
    return true;
}

double surfaceY(const BakeBox& floor, const BakeRamp* ramp,
                const BakeHeightfield* field,
                double x, double z) noexcept
{
    if (!ramp && !field) return floor.maximum.y;
    if (field) {
        const double u = std::clamp((x - floor.minimum.x)
            / (floor.maximum.x - floor.minimum.x)
            * double(field->columns - 1), 0.0, double(field->columns - 1));
        const double v = std::clamp((z - floor.minimum.z)
            / (floor.maximum.z - floor.minimum.z)
            * double(field->rows - 1), 0.0, double(field->rows - 1));
        const auto x0 = std::min<std::size_t>(
            std::size_t(std::floor(u)), field->columns - 2);
        const auto z0 = std::min<std::size_t>(
            std::size_t(std::floor(v)), field->rows - 2);
        const double fx = u - double(x0), fz = v - double(z0);
        const auto& values = field->heights;
        const auto stride = std::size_t(field->columns);
        const double y00 = values[z0 * stride + x0];
        const double y10 = values[z0 * stride + x0 + 1];
        const double y01 = values[(z0 + 1) * stride + x0];
        const double y11 = values[(z0 + 1) * stride + x0 + 1];
        if (field->interpolation == BakeHeightInterpolation::MinCornerToMaxCorner) {
            return fx <= fz
                ? (1.0 - fz) * y00 + (fz - fx) * y01 + fx * y11
                : (1.0 - fx) * y00 + (fx - fz) * y10 + fz * y11;
        }
        return (1.0 - fx) * (1.0 - fz) * y00
            + fx * (1.0 - fz) * y10
            + (1.0 - fx) * fz * y01 + fx * fz * y11;
    }
    const double u = (x - floor.minimum.x) /
        (floor.maximum.x - floor.minimum.x);
    const double v = (z - floor.minimum.z) /
        (floor.maximum.z - floor.minimum.z);
    return (1.0 - u) * (1.0 - v) * ramp->y00
        + u * (1.0 - v) * ramp->y10
        + (1.0 - u) * v * ramp->y01 + u * v * ramp->y11;
}

bool intersects(double minX, double maxX, double minZ, double maxZ,
                const BakeBox& blocker, double minFloorY,
                double maxFloorY, double height)
{
    if (blocker.maximum.y <= minFloorY
        || blocker.minimum.y >= maxFloorY + height)
        return false;
    return blocker.minimum.x < maxX && blocker.maximum.x > minX
        && blocker.minimum.z < maxZ && blocker.maximum.z > minZ;
}

bool clearCorridor(const BakeRegion& region, const BakeBox& floor, Vec3 a, Vec3 b,
                   double width, double height,
                   double minFloorY, double maxFloorY)
{
    const double half = width * 0.5;
    const double minX = std::min(a.x, b.x) - half;
    const double maxX = std::max(a.x, b.x) + half;
    const double minZ = std::min(a.z, b.z) - half;
    const double maxZ = std::max(a.z, b.z) + half;
    if (!floor.topCorners && (minX < floor.minimum.x || maxX > floor.maximum.x
        || minZ < floor.minimum.z || maxZ > floor.maximum.z))
        return false;
    for (const auto& blocker : region.blockers)
        if (intersects(minX, maxX, minZ, maxZ, blocker,
                       minFloorY, maxFloorY, height))
            return false;
    // The same authored Box can support its own grid and obstruct an actor
    // on another surface. The primary heightfield is authored as samples,
    // so it is not treated as a solid filled AABB.
    const auto intersectsOtherFloor = [&](const BakeBox& other) {
        return &other != &floor && other.maximum.y > other.minimum.y
            && intersects(minX, maxX, minZ, maxZ, other,
                          minFloorY, maxFloorY, height);
    };
    if (!region.primaryHeightfield && intersectsOtherFloor(region.floor)) return false;
    if (std::any_of(region.additionalFloors.begin(), region.additionalFloors.end(),
                    intersectsOtherFloor)) return false;
    return true;
}

struct RegionGrid {
    std::size_t nx = 0, nz = 0;
    std::vector<NodeId> nodes;
};
} // namespace

StaticBakeWorld::StaticBakeWorld(std::uint64_t spaceId, BakeConfig config)
    : _spaceId(spaceId), _config(config)
{
    _report.stamp.space = spaceId;
    if (spaceId) {
        _report.stamp.version = 1;
        _emptySpace = std::make_shared<EmptyBakeSpace>(_report.stamp);
    }
}

Result<std::shared_ptr<const GraphSpace>> StaticBakeWorld::publishRegion(
    BakeRegion region)
{
    if (!region.id || !region.contentVersion || !validBox(region.floor, true)
        || !validFlatFootprint(region.floor)
        || (region.floor.topCorners && region.primaryHeightfield)
        || region.additionalFloors.size() + region.ramps.size() > 16
        || (region.primaryHeightfield
            && !validHeightfield(region.floor, *region.primaryHeightfield,
                                 _config.cellSize)))
        return {Error::Invalid};
    for (const auto& floor : region.additionalFloors)
        if (!validBox(floor, true) || !validFlatFootprint(floor)) return {Error::Invalid};
    for (std::size_t i = 0; i <= region.additionalFloors.size(); ++i) {
        const auto& a = i == 0 ? region.floor : region.additionalFloors[i - 1];
        for (std::size_t j = i + 1; j <= region.additionalFloors.size(); ++j) {
            const auto& b = j == 0 ? region.floor : region.additionalFloors[j - 1];
            if (std::abs(a.maximum.y - b.maximum.y) < 0.001
                && a.minimum.x < b.maximum.x && a.maximum.x > b.minimum.x
                && a.minimum.z < b.maximum.z && a.maximum.z > b.minimum.z)
                return {Error::Invalid};
        }
    }
    for (const auto& blocker : region.blockers)
        if (!validBox(blocker, false)) return {Error::Invalid};
    for (std::size_t i = 0; i < region.ramps.size(); ++i) {
        const auto& ramp = region.ramps[i];
        if (!validRamp(ramp) || overlapXZ(region.floor, ramp.footprint))
            return {Error::Invalid};
        for (const auto& flat : region.additionalFloors)
            if (overlapXZ(flat, ramp.footprint)) return {Error::Invalid};
        for (std::size_t j = 0; j < i; ++j)
            if (overlapXZ(region.ramps[j].footprint, ramp.footprint))
                return {Error::Invalid};
    }
    if (const auto old = _regions.find(region.id); old != _regions.end()) {
        if (region.contentVersion < old->second.contentVersion)
            return {Error::Stale};
        if (region.contentVersion == old->second.contentVersion)
            return old->second == region
                ? Result<std::shared_ptr<const GraphSpace>>{Error::None, _graph}
                : Result<std::shared_ptr<const GraphSpace>>{Error::Stale};
    }
    auto staged = _regions;
    staged[region.id] = std::move(region);
    return rebuild(std::move(staged), _connections);
}

Result<std::shared_ptr<const GraphSpace>> StaticBakeWorld::refreshRegion(
    BakeRegion region)
{
    if (const auto old = _regions.find(region.id); old != _regions.end()) {
        const auto& previous = old->second;
        if (region.floor == previous.floor
            && region.blockers == previous.blockers
            && region.additionalFloors == previous.additionalFloors
            && region.ramps == previous.ramps
            && region.primaryHeightfield == previous.primaryHeightfield)
            return {Error::None, _graph};
        if (previous.contentVersion == std::numeric_limits<std::uint64_t>::max())
            return {Error::Budget};
        region.contentVersion = previous.contentVersion + 1;
    } else {
        region.contentVersion = 1;
    }
    return publishRegion(std::move(region));
}

Result<std::shared_ptr<const GraphSpace>> StaticBakeWorld::unloadRegion(RegionId id)
{
    if (!_regions.contains(id)) return {Error::Missing};
    auto staged = _regions;
    staged.erase(id);
    return rebuild(std::move(staged), _connections);
}

Result<std::shared_ptr<const GraphSpace>> StaticBakeWorld::setConnections(
    std::vector<BakeConnection> connections)
{
    for (const auto& connection : connections) {
        if (!connection.from || !connection.to
            || !finite(connection.departure) || !finite(connection.arrival)
            || (connection.from == connection.to
                && length(connection.departure - connection.arrival) < 0.001)
            || !connection.traversal
            || bool(connection.resource) != bool(connection.capacity))
            return {Error::Invalid};
    }
    if (connections == _connections) return {Error::None, _graph};
    return rebuild(_regions, std::move(connections));
}

Result<StaticBakeWorld::RegionFragment> StaticBakeWorld::bakeRegion(
    const BakeRegion& region) const
{
    RegionFragment fragment;
    const auto maxCells = std::min<std::size_t>(_config.maxCells, 10000);
    const auto maxLinks = std::min<std::size_t>(_config.maxLinks, 50000);
    const auto surfaces = 1 + region.additionalFloors.size() + region.ramps.size();
    auto floorAt = [&](std::size_t index) -> const BakeBox& {
        if (index == 0) return region.floor;
        if (index <= region.additionalFloors.size())
            return region.additionalFloors[index - 1];
        return region.ramps[index - 1 - region.additionalFloors.size()].footprint;
    };
    auto rampAt = [&](std::size_t index) -> const BakeRamp* {
        if (index <= region.additionalFloors.size()) return nullptr;
        return &region.ramps[index - 1 - region.additionalFloors.size()];
    };
    auto fieldAt = [&](std::size_t index) -> const BakeHeightfield* {
        return index == 0 && region.primaryHeightfield
            ? &*region.primaryHeightfield : nullptr;
    };
    std::vector<RegionGrid> grids;
    grids.reserve(surfaces);
    NodeId nextNode = 1;
    for (std::size_t surface = 0; surface < surfaces; ++surface) {
        const auto& floor = floorAt(surface);
        const auto* ramp = rampAt(surface);
        const auto* field = fieldAt(surface);
        Vec3 origin{floor.minimum.x, 0.0, floor.minimum.z};
        Vec3 extentX{floor.maximum.x - floor.minimum.x, 0.0, 0.0};
        Vec3 extentZ{0.0, 0.0, floor.maximum.z - floor.minimum.z};
        if (floor.topCorners) {
            const auto& [first, alongX, alongZ] = *floor.topCorners;
            origin = first;
            extentX = alongX - first;
            extentZ = alongZ - first;
        }
        const double dx = length(extentX);
        const double dz = length(extentZ);
        if (!std::isfinite(dx) || !std::isfinite(dz)
            || dx < _config.cellSize || dz < _config.cellSize)
            return {Error::Invalid};
        const double cellsX = std::floor(dx / _config.cellSize);
        const double cellsZ = std::floor(dz / _config.cellSize);
        if (!std::isfinite(cellsX) || !std::isfinite(cellsZ)
            || cellsX > double(maxCells) || cellsZ > double(maxCells))
            return {Error::Budget};
        const auto nx = static_cast<std::size_t>(cellsX);
        const auto nz = static_cast<std::size_t>(cellsZ);
        if (!nx || !nz || nx > maxCells / nz
            || nx * nz > maxCells - fragment.cells)
            return {Error::Budget};
        fragment.cells += nx * nz;
        RegionGrid grid{nx, nz, std::vector<NodeId>(nx * nz, 0)};
        const auto directionX = extentX * (1.0 / dx);
        const auto directionZ = extentZ * (1.0 / dz);
        // Cardinal neighbors in this frame stay inside the same convex
        // support rectangle as their endpoints, including the corridor width.
        for (std::size_t z = 0; z < nz; ++z) {
            for (std::size_t x = 0; x < nx; ++x) {
                const auto point = origin
                    + directionX * ((double(x) + 0.5) * _config.cellSize)
                    + directionZ * ((double(z) + 0.5) * _config.cellSize);
                const Vec3 center{point.x,
                    surfaceY(floor, ramp, field, point.x, point.z), point.z};
                if (!clearCorridor(region, floor, center, center,
                                   _config.corridorWidth, _config.agentHeight,
                                   center.y, center.y)) {
                    ++fragment.blockedCells;
                    continue;
                }
                grid.nodes[z * nx + x] = nextNode;
                fragment.nodes.push_back({nextNode++, {region.id, center}});
            }
        }
        grids.push_back(std::move(grid));
    }
    LinkId nextLink = 1;
    for (std::size_t surface = 0; surface < surfaces; ++surface) {
        const auto& floor = floorAt(surface);
        const auto* field = fieldAt(surface);
        const auto& grid = grids[surface];
        for (std::size_t z = 0; z < grid.nz; ++z) {
            for (std::size_t x = 0; x < grid.nx; ++x) {
                const auto id = grid.nodes[z * grid.nx + x];
                if (!id) continue;
                for (const auto [nx, nz] : {
                         std::pair{x + 1, z}, std::pair{x, z + 1}}) {
                    if (nx >= grid.nx || nz >= grid.nz) continue;
                    const auto neighbor = grid.nodes[nz * grid.nx + nx];
                    if (!neighbor) continue;
                    const auto a = fragment.nodes[id - 1].location.position;
                    const auto b = fragment.nodes[neighbor - 1].location.position;
                    const double horizontal = std::hypot(a.x - b.x, a.z - b.z);
                    double minFloorY = std::min(a.y, b.y);
                    double maxFloorY = std::max(a.y, b.y);
                    if (field) {
                        bool tooSteep = false;
                        Vec3 previous = a;
                        for (int sample = 1; sample <= 16; ++sample) {
                            const double t = double(sample) / 16.0;
                            const Vec3 point{a.x + (b.x - a.x) * t,
                                surfaceY(floor, nullptr, field,
                                    a.x + (b.x - a.x) * t,
                                    a.z + (b.z - a.z) * t),
                                a.z + (b.z - a.z) * t};
                            minFloorY = std::min(minFloorY, point.y);
                            maxFloorY = std::max(maxFloorY, point.y);
                            if (std::abs(point.y - previous.y)
                                > _config.maxRisePerHorizontal
                                    * std::hypot(point.x - previous.x,
                                                 point.z - previous.z) + 1e-9)
                                tooSteep = true;
                            previous = point;
                        }
                        if (tooSteep) continue;
                    } else if (std::abs(a.y - b.y)
                        > _config.maxRisePerHorizontal * horizontal + 1e-9)
                        continue;
                    if (!clearCorridor(region, floor, a, b,
                                       _config.corridorWidth, _config.agentHeight,
                                       minFloorY, maxFloorY))
                        continue;
                    if (fragment.links.size() + 2 > maxLinks) return {Error::Budget};
                    const auto linkCost = static_cast<std::uint64_t>(
                        std::ceil(length(b - a) * 1000.0));
                    fragment.links.push_back({nextLink++, id, neighbor,
                        _config.corridorWidth, _config.agentHeight, linkCost});
                    fragment.links.push_back({nextLink++, neighbor, id,
                        _config.corridorWidth, _config.agentHeight, linkCost});
                }
            }
        }
    }
    return {Error::None, std::move(fragment)};
}

Result<std::shared_ptr<const GraphSpace>> StaticBakeWorld::rebuild(
    std::map<RegionId, BakeRegion> regions,
    std::vector<BakeConnection> connections)
{
    if (!_spaceId || !std::isfinite(_config.cellSize)
        || !std::isfinite(_config.corridorWidth)
        || !std::isfinite(_config.agentHeight)
        || !std::isfinite(_config.maxRisePerHorizontal)
        || _config.cellSize <= 0.0 || _config.cellSize > 1e6
        || _config.corridorWidth <= 0.0
        || _config.corridorWidth > _config.cellSize
        || _config.agentHeight <= 0.0 || _config.agentHeight > 1e6
        || _config.maxRisePerHorizontal <= 0.0
        || _config.maxRisePerHorizontal > 10.0
        || !_config.maxCells || !_config.maxLinks
        || _report.stamp.version == std::numeric_limits<std::uint64_t>::max())
        return {Error::Invalid};

    BakeReport report;
    report.stamp = {_spaceId, _report.stamp.version + 1};
    report.regions = regions.size();
    if (regions.empty()) {
        auto empty = std::make_shared<EmptyBakeSpace>(report.stamp);
        _regions = std::move(regions);
        _fragments.clear();
        _nodeIds.clear();
        _linkIds.clear();
        _connections = std::move(connections);
        _graph.reset();
        _emptySpace = std::move(empty);
        _report = report;
        return {Error::None, _graph};
    }
    GraphDefinition graph;
    graph.stamp = report.stamp;
    std::map<RegionId, std::shared_ptr<const RegionFragment>> fragments;
    std::map<RegionId, std::vector<NodeId>> nodeIds;
    std::map<RegionId, std::vector<LinkId>> linkIds;
    NodeId nextNode = 1;
    LinkId nextLink = 1;
    if (_graph) {
        for (const auto& node : _graph->definition().nodes) {
            if (node.id == std::numeric_limits<NodeId>::max()) return {Error::Budget};
            nextNode = std::max(nextNode, node.id + 1);
        }
        for (const auto& link : _graph->definition().links) {
            if (link.id == std::numeric_limits<LinkId>::max()) return {Error::Budget};
            nextLink = std::max(nextLink, link.id + 1);
        }
    }
    std::size_t cellCount = 0;
    const auto maxCells = std::min<std::size_t>(_config.maxCells, 10000);
    const auto maxLinks = std::min<std::size_t>(_config.maxLinks, 50000);
    const auto cost = static_cast<std::uint64_t>(std::ceil(_config.cellSize * 1000.0));
    for (const auto& [regionId, region] : regions) {
        const auto old = _regions.find(regionId);
        const auto cached = _fragments.find(regionId);
        const bool unchanged = old != _regions.end()
            && cached != _fragments.end() && old->second == region;
        if (unchanged) {
            fragments.emplace(regionId, cached->second);
        } else {
            auto baked = bakeRegion(region);
            if (!baked) return {baked.error};
            fragments.emplace(regionId,
                std::make_shared<const RegionFragment>(std::move(baked.value)));
            ++report.geometryRebakes;
        }
        const auto& fragment = *fragments.at(regionId);
        if (fragment.cells > maxCells - cellCount) return {Error::Budget};
        cellCount += fragment.cells;
        report.blockedCells += fragment.blockedCells;
        auto& ids = nodeIds[regionId];
        if (unchanged && _nodeIds.contains(regionId)
            && _nodeIds.at(regionId).size() == fragment.nodes.size())
            ids = _nodeIds.at(regionId);
        else {
            if (fragment.nodes.size() > std::numeric_limits<NodeId>::max() - nextNode)
                return {Error::Budget};
            ids.reserve(fragment.nodes.size());
            for (std::size_t i = 0; i < fragment.nodes.size(); ++i)
                ids.push_back(nextNode++);
        }
        for (std::size_t i = 0; i < fragment.nodes.size(); ++i)
            graph.nodes.push_back({ids[i], fragment.nodes[i].location});
    }
    if (graph.nodes.empty()) return {Error::NoPath};
    for (const auto& [regionId, fragmentPtr] : fragments) {
        const auto& fragment = *fragmentPtr;
        const auto& nodes = nodeIds.at(regionId);
        if (fragment.links.size() > maxLinks - graph.links.size())
            return {Error::Budget};
        auto& ids = linkIds[regionId];
        if (_fragments.contains(regionId)
            && _fragments.at(regionId) == fragmentPtr
            && _linkIds.contains(regionId)
            && _linkIds.at(regionId).size() == fragment.links.size())
            ids = _linkIds.at(regionId);
        else {
            if (fragment.links.size() > std::numeric_limits<LinkId>::max() - nextLink)
                return {Error::Budget};
            ids.reserve(fragment.links.size());
            for (std::size_t i = 0; i < fragment.links.size(); ++i)
                ids.push_back(nextLink++);
        }
        for (std::size_t i = 0; i < fragment.links.size(); ++i) {
            const auto& local = fragment.links[i];
            auto link = local;
            link.id = ids[i];
            link.from = nodes.at(local.from - 1);
            link.to = nodes.at(local.to - 1);
            graph.links.push_back(link);
        }
    }
    auto nearest = [&](RegionId regionId, Vec3 target) -> NodeId {
        NodeId bestId = 0;
        double best = _config.cellSize;
        for (const auto& node : graph.nodes) {
            if (node.location.region != regionId) continue;
            const double distance = length(node.location.position - target);
            if (distance <= best && (!bestId || distance < best)) {
                best = distance;
                bestId = node.id;
            }
        }
        return bestId;
    };
    for (const auto& connection : connections) {
        if (!regions.contains(connection.from) || !regions.contains(connection.to)) {
            ++report.disabledConnections;
            continue;
        }
        const auto from = nearest(connection.from, connection.departure);
        const auto to = nearest(connection.to, connection.arrival);
        if (!from || !to || from == to) return {Error::NoPath};
        if (graph.links.size() + 1 > maxLinks) return {Error::Budget};
        graph.links.push_back({nextLink++, from, to, _config.corridorWidth,
                               _config.agentHeight, cost, 0, connection.resource,
                               connection.capacity, connection.traversal});
    }
    auto compiled = GraphSpace::compile(std::move(graph));
    if (!compiled) return compiled;
    report.nodes = compiled.value->definition().nodes.size();
    report.links = compiled.value->definition().links.size();
    _regions = std::move(regions);
    _fragments = std::move(fragments);
    _nodeIds = std::move(nodeIds);
    _linkIds = std::move(linkIds);
    _connections = std::move(connections);
    _graph = compiled.value;
    _report = report;
    return {Error::None, _graph};
}

} // namespace ayt::navigation
