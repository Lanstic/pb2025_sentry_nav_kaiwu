#include "sentry_decision/waypoints.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>

namespace sentry_decision
{
namespace
{

std::string trim(const std::string & value)
{
  const auto begin = std::find_if_not(
    value.begin(), value.end(), [](unsigned char c) {return std::isspace(c);});
  const auto end = std::find_if_not(
    value.rbegin(), value.rend(), [](unsigned char c) {return std::isspace(c);}).base();
  if (begin >= end) {
    return "";
  }
  return std::string(begin, end);
}

std::vector<std::string> splitCsv(const std::string & line)
{
  std::vector<std::string> tokens;
  std::stringstream stream(line);
  std::string token;
  while (std::getline(stream, token, ',')) {
    tokens.push_back(trim(token));
  }
  if (!line.empty() && line.back() == ',') {
    tokens.emplace_back();
  }
  return tokens;
}

double parseWaitFromCommand(const std::string & command, double fallback)
{
  std::stringstream stream(command);
  std::string token;
  while (std::getline(stream, token, ';')) {
    token = trim(token);
    const std::string prefix = "wait:";
    if (token.rfind(prefix, 0) == 0) {
      try {
        return std::max(0.0, std::stod(token.substr(prefix.size())));
      } catch (const std::exception &) {
        return fallback;
      }
    }
  }
  return fallback;
}

}  // namespace

bool loadWaypointsCsv(
  const std::string & path,
  double default_wait_s,
  std::vector<Waypoint> & waypoints,
  std::string & error)
{
  waypoints.clear();
  std::ifstream file(path);
  if (!file.is_open()) {
    error = "cannot open waypoint file: " + path;
    return false;
  }

  std::string line;
  bool first_line = true;
  int line_number = 0;
  while (std::getline(file, line)) {
    ++line_number;
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (trim(line).empty()) {
      continue;
    }
    const auto tokens = splitCsv(line);
    if (tokens.size() < 8) {
      if (first_line) {
        first_line = false;
        continue;
      }
      continue;
    }
    try {
      Waypoint waypoint;
      waypoint.id = static_cast<int>(std::stod(tokens[0]));
      waypoint.x = std::stod(tokens[1]);
      waypoint.y = std::stod(tokens[2]);
      waypoint.z = std::stod(tokens[3]);
      waypoint.qx = std::stod(tokens[4]);
      waypoint.qy = std::stod(tokens[5]);
      waypoint.qz = std::stod(tokens[6]);
      waypoint.qw = std::stod(tokens[7]);
      if (tokens.size() > 8) {
        waypoint.command = tokens[8];
      }
      double wait_sec = default_wait_s;
      if (tokens.size() > 9 && !tokens[9].empty()) {
        wait_sec = std::max(0.0, std::stod(tokens[9]));
      } else if (!waypoint.command.empty()) {
        wait_sec = parseWaitFromCommand(waypoint.command, default_wait_s);
      }
      waypoint.wait_sec = std::max(0.0, wait_sec);
      const double norm = waypoint.qx * waypoint.qx + waypoint.qy * waypoint.qy +
        waypoint.qz * waypoint.qz + waypoint.qw * waypoint.qw;
      if (norm < 1e-9) {
        waypoint.qx = 0.0;
        waypoint.qy = 0.0;
        waypoint.qz = 0.0;
        waypoint.qw = 1.0;
      }
      waypoints.push_back(std::move(waypoint));
      first_line = false;
    } catch (const std::exception &) {
      if (first_line) {
        // Header row: skip.
        first_line = false;
        continue;
      }
      error = "invalid waypoint CSV row " + std::to_string(line_number) +
        " in " + path;
      return false;
    }
  }

  if (waypoints.empty()) {
    error = "waypoint file contains no valid waypoints: " + path;
    return false;
  }
  return true;
}

}  // namespace sentry_decision
