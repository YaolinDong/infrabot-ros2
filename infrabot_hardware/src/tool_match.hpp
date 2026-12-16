// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cmath>
#include <locale>
#include <sstream>
#include <string>
#include "infrabot/robot.hpp"

namespace infrabot_hardware
{
// The SDK exports float32 with round-trip precision. Compare every field
// since a slot number or even a revision can be reused after deletion.
inline bool matches_tool(
  const std::string & name, const std::string & fields, const infrabot::ToolParams & actual)
{
  std::istringstream in(fields);
  in.imbue(std::locale::classic());
  unsigned id, revision;
  if (actual.name != name || !(in >> id >> revision) ||
    id != actual.id || revision != actual.revision)
  {
    return false;
  }
  auto same = [&in](float value) {
      float expected;
      return (in >> expected) && std::isfinite(expected) && std::abs(expected - value) <= 1e-6f;
    };
  if (!same(actual.mass_kg)) return false;
  for (const auto & vector : {actual.com_m, actual.tcp_m, actual.rpy_rad}) {
    for (float v : vector) if (!same(v)) return false;
  }
  return (in >> std::ws).eof();
}
}  // namespace infrabot_hardware
