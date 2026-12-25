#pragma once

#include <string>
#include <vector>

namespace sentry_decision
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct Region
{
  std::string id;
  std::string frame_id;
  int type{0};
  std::string notes;
  std::vector<Point2D> points;
};

/// Loads the map-editor region format:
///   regions:
///     - id: home_site
///       frame_id: map
///       type: 0
///       points: [{x: .., y: .., z: 0}, ...]
class RegionMap
{
public:
  bool load(const std::string & path, std::string & error);

  std::string regionAt(double x, double y) const;
  const Region * find(const std::string & id) const;

  const std::vector<Region> & regions() const {return regions_;}

  static bool pointInPolygon(const std::vector<Point2D> & polygon, double x, double y);

private:
  std::vector<Region> regions_;
};

}  // namespace sentry_decision
