#include "sentry_decision/region_map.hpp"

#include <yaml-cpp/yaml.h>

#include <sstream>

namespace sentry_decision
{

bool RegionMap::load(const std::string & path, std::string & error)
{
  regions_.clear();
  try {
    const YAML::Node root = YAML::LoadFile(path);
    const YAML::Node regions_node = root["regions"];
    if (!regions_node || !regions_node.IsSequence()) {
      error = "region file has no 'regions' sequence: " + path;
      return false;
    }
    for (const auto & node : regions_node) {
      if (!node["id"] || !node["points"] || !node["points"].IsSequence()) {
        error = "region entry missing id/points: " + path;
        return false;
      }
      Region region;
      region.id = node["id"].as<std::string>();
      if (region.id.empty()) {
        error = "region entry has empty id: " + path;
        return false;
      }
      if (node["frame_id"]) {
        region.frame_id = node["frame_id"].as<std::string>();
      }
      if (node["type"]) {
        region.type = node["type"].as<int>();
      }
      if (node["notes"]) {
        region.notes = node["notes"].as<std::string>();
      }
      for (const auto & point : node["points"]) {
        if (!point["x"] || !point["y"]) {
          error = "region point missing x/y in region '" + region.id + "'";
          return false;
        }
        Point2D p;
        p.x = point["x"].as<double>();
        p.y = point["y"].as<double>();
        region.points.push_back(p);
      }
      if (region.points.size() < 3) {
        error = "region '" + region.id + "' has fewer than 3 points";
        return false;
      }
      // The editor writes a nearly-closed polygon (last point close to first).
      // Drop an exact/near duplicate closing vertex to avoid zero-length edges.
      if (region.points.size() > 3) {
        const auto & first = region.points.front();
        const auto & last = region.points.back();
        const double dx = first.x - last.x;
        const double dy = first.y - last.y;
        if (dx * dx + dy * dy < 0.02 * 0.02) {
          region.points.pop_back();
        }
      }
      if (find(region.id) != nullptr) {
        error = "duplicate region id: " + region.id;
        return false;
      }
      regions_.push_back(std::move(region));
    }
    if (regions_.empty()) {
      error = "region file contains no regions: " + path;
      return false;
    }
    return true;
  } catch (const std::exception & e) {
    error = "failed to parse region file '" + path + "': " + e.what();
    return false;
  }
}

bool RegionMap::pointInPolygon(const std::vector<Point2D> & polygon, double x, double y)
{
  bool inside = false;
  const std::size_t n = polygon.size();
  for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = polygon[i].x;
    const double yi = polygon[i].y;
    const double xj = polygon[j].x;
    const double yj = polygon[j].y;
    const bool crosses = ((yi > y) != (yj > y)) &&
      (x < (xj - xi) * (y - yi) / (yj - yi) + xi);
    if (crosses) {
      inside = !inside;
    }
  }
  return inside;
}

std::string RegionMap::regionAt(double x, double y) const
{
  for (const auto & region : regions_) {
    if (pointInPolygon(region.points, x, y)) {
      return region.id;
    }
  }
  return "";
}

const Region * RegionMap::find(const std::string & id) const
{
  for (const auto & region : regions_) {
    if (region.id == id) {
      return &region;
    }
  }
  return nullptr;
}

}  // namespace sentry_decision
