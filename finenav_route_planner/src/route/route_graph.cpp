// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_route_planner/route/route_graph.hpp"

#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>

namespace route {

namespace {

using Json = nlohmann::json;

double polylineLength(const std::vector<std::pair<double, double>>& pts)
{
    double len = 0.0;
    for (size_t i = 1; i < pts.size(); ++i) {
        double dx = pts[i].first  - pts[i - 1].first;
        double dy = pts[i].second - pts[i - 1].second;
        len += std::hypot(dx, dy);
    }
    return len;
}

std::optional<unsigned> readId(const Json& value)
{
    if (!value.is_number_unsigned() || value > std::numeric_limits<unsigned>::max())
        return std::nullopt;
    return value.get<unsigned>();
}

bool validPoint(const Json& p)
{
    return p.is_array() && p.size() >= 2 && p[0].is_number() && p[1].is_number();
}

}  // namespace

std::optional<Graph> loadFromJson(const std::string& geojson)
try {
    const auto document = Json::parse(geojson);
    const auto& features = document.at("features");
    if (!features.is_array()) return std::nullopt;

    Graph graph;
    // Resolve nodes first so edges can precede their endpoints in the file.
    for (const auto& feature : features) {
        const auto& geometry = feature.at("geometry");
        if (geometry.at("type") != "Point") continue;
        const auto& props = feature.at("properties");
        const auto& p = geometry.at("coordinates");
        const auto id = readId(props.at("id"));
        if (!id || !validPoint(p) || !graph.id_index.emplace(*id, graph.nodes.size()).second)
            return std::nullopt;
        graph.nodes.push_back({*id, p[0].get<double>(), p[1].get<double>(),
                               props.value("frame", std::string{})});
    }
    if (graph.nodes.empty()) return std::nullopt;
    graph.adj.resize(graph.nodes.size());

    for (const auto& feature : features) {
        const auto& geometry = feature.at("geometry");
        const auto& type = geometry.at("type");
        if (type != "LineString" && type != "MultiLineString") continue;
        const auto& props = feature.at("properties");
        const auto start = readId(props.at("startid"));
        const auto end = readId(props.at("endid"));
        if (!start || !end) return std::nullopt;
        const auto from = graph.indexOf(*start), to = graph.indexOf(*end);
        if (from == SIZE_MAX || to == SIZE_MAX) return std::nullopt;

        const auto& coords = geometry.at("coordinates");
        if (!coords.is_array()) return std::nullopt;
        std::vector<std::pair<double, double>> points;
        auto appendLine = [&](const Json& line) {
            if (!line.is_array() || line.size() < 2) return false;
            for (const auto& p : line) {
                if (!validPoint(p)) return false;
                points.emplace_back(p[0].get<double>(), p[1].get<double>());
            }
            return true;
        };
        if (coords.empty()) {
            points = {{graph.nodes[from].x, graph.nodes[from].y},
                      {graph.nodes[to].x, graph.nodes[to].y}};
        } else if (type == "LineString") {
            if (!appendLine(coords)) return std::nullopt;
        } else {
            for (const auto& line : coords)
                if (!appendLine(line)) return std::nullopt;
        }
        const double cost = props.value("cost", 0.0);
        const bool fixed = !props.value("overridable", true) && cost > 0.0;
        graph.adj[from].push_back({to, fixed ? cost : polylineLength(points), std::move(points)});
    }
    return graph;
} catch (const Json::exception&) {
    return std::nullopt;
}

}  // namespace route
