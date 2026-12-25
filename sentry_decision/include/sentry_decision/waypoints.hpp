#pragma once

#include <string>
#include <vector>

namespace sentry_decision
{

struct Waypoint
{
  int id{0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double qx{0.0};
  double qy{0.0};
  double qz{0.0};
  double qw{1.0};
  std::string command;
  double wait_sec{0.0};
};

/// Loads waypoint_editor CSV files:
///   id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command,wait_sec
/// wait_sec (column 9) is optional and falls back to default_wait_s.
bool loadWaypointsCsv(
  const std::string & path,
  double default_wait_s,
  std::vector<Waypoint> & waypoints,
  std::string & error);

}  // namespace sentry_decision
