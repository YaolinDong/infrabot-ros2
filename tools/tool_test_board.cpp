// SPDX-License-Identifier: Apache-2.0
// Use the pinned SDK's own controller fixture. No hardware or fixed UDP ports.
#include <iostream>
#include "fake_mcu.hpp"

int main()
{
  fake::FakeMcu board;
  board.set_test_tool();
  std::cout << board.command_port << ' ' << board.telemetry_port << std::endl;
  std::cin.get();  // The test closes stdin after the reader exits.
  if (!board.info_count || !board.tool_requests || board.telemetry_registrations ||
    board.heartbeat_count || board.tool_commits || board.enabled_mask ||
    board.motion_count || board.cartesian_count)
  {
    std::cerr << "Expected only discovery and a read-only tool query\n";
    return 1;
  }
  return 0;
}
