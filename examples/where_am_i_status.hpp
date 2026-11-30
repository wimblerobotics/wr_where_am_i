// Copyright 2026 Wimble Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#ifndef WR_WHERE_AM_I__WHERE_AM_I_STATUS_HPP_
#define WR_WHERE_AM_I__WHERE_AM_I_STATUS_HPP_

#include <optional>
#include <string>

namespace wr_where_am_i
{

/// The string field `name` of a flat JSON object ("" if absent).
inline std::string jsonString(const std::string & json, const std::string & name)
{
  const std::string key = "\"" + name + "\"";
  auto pos = json.find(key);
  if (pos == std::string::npos) {
    return "";
  }
  pos = json.find_first_not_of(" :", pos + key.size());
  if (pos == std::string::npos || json[pos] != '"') {
    return "";
  }
  const auto end = json.find('"', pos + 1);
  return end == std::string::npos ? "" : json.substr(pos + 1, end - pos - 1);
}

/// The boolean field `name` of a flat JSON object; nullopt if absent or not a bool.
inline std::optional<bool> jsonBool(const std::string & json, const std::string & name)
{
  const std::string key = "\"" + name + "\"";
  const auto pos = json.find(key);
  if (pos == std::string::npos) {
    return std::nullopt;
  }
  const auto value = json.find_first_not_of(" :", pos + key.size());
  if (value != std::string::npos && json.compare(value, 4, "true") == 0) {
    return true;
  }
  if (value != std::string::npos && json.compare(value, 5, "false") == 0) {
    return false;
  }
  return std::nullopt;
}

// Example: gate a mission (patrol, delivery, ...) on /where_am_i/status
// from C++ without a JSON library. Copy this header into your package.
// Usage, in a std_msgs/String subscription callback:
//   const std::string blocker = wr_where_am_i::whereAmIStartBlocker(msg->data);
//   if (!blocker.empty()) { RCLCPP_WARN(get_logger(), "%s", blocker.c_str()); return; }

/**
 * Why a mission may not start on where_am_i's latest status, or "".
 *
 * where_am_i's "amcl_ok" accepts 'agrees', 'differs' and an ambiguous guess
 * with AMCL on one of the two places; it refuses 'amcl_suspect' (the
 * watchdog reseeds AMCL) and an open operator question. An older where_am_i
 * without the field needs an exact 'agrees'.
 */
inline std::string whereAmIStartBlocker(const std::string & json)
{
  const std::string verdict = jsonString(json, "verdict");
  const bool asking = jsonBool(json, "asking").value_or(false);
  if (jsonBool(json, "amcl_ok").value_or(verdict == "agrees" && !asking)) {
    return "";
  }
  return "localization not confirmed: where_am_i says " + verdict +
         (asking ? " (asked the operator which place)" :
         " (the watchdog reseeds AMCL when it is sure)");
}

}  // namespace wr_where_am_i

#endif  // WR_WHERE_AM_I__WHERE_AM_I_STATUS_HPP_
