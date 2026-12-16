// SPDX-License-Identifier: Apache-2.0
// Read-only launch helper. No telemetry registration, heartbeat or control commands.
#include <charconv>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <string_view>
#include "infrabot/robot.hpp"

namespace
{
bool port(std::string_view input, uint16_t & result)
{
  const auto end = input.data() + input.size();
  const auto parsed = std::from_chars(input.data(), end, result);
  return parsed.ec == std::errc{} && parsed.ptr == end && result != 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  uint16_t command_port = INFRABOT_COMMAND_PORT;
  uint16_t telemetry_port = INFRABOT_TELEMETRY_PORT;
  if (argc != 2 && (argc != 4 || !port(argv[2], command_port) || !port(argv[3], telemetry_port))) {
    std::cerr << "Usage: read_tool CONTROLLER_IP [COMMAND_PORT TELEMETRY_PORT]\n";
    return 2;
  }
  infrabot::ToolParams p;
  std::string error;
  if (!infrabot::Tool::read_active(argv[1], p, error, command_port, telemetry_port)) {
    std::cerr << error << '\n';
    return 1;
  }
  auto vector = [](const auto & v) {
      std::cout << '[' << v[0] << ',' << v[1] << ',' << v[2] << ']';
    };
  std::cout.imbue(std::locale::classic());
  std::cout << std::setprecision(std::numeric_limits<float>::max_digits10)
            << "{\"name\":" << std::quoted(p.name) << ",\"id\":" << unsigned(p.id)
            << ",\"revision\":" << p.revision << ",\"mass_kg\":" << p.mass_kg << ",\"com_m\":";
  vector(p.com_m);
  std::cout << ",\"tcp_m\":";
  vector(p.tcp_m);
  std::cout << ",\"rpy_rad\":";
  vector(p.rpy_rad);
  std::cout << "}\n";
  return 0;
}
