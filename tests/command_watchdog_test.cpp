#include <cassert>
#include <cstdint>
#include <limits>

#include "go2_cmd_vel_bridge/command_safety.hpp"
#include "go2_cmd_vel_bridge/command_watchdog.hpp"

int main()
{
  go2_cmd_vel_bridge::CommandWatchdog watchdog(250U);

  // Startup without a command must not issue repeated StopMove calls.
  assert(!watchdog.ShouldStop(1000U));
  assert(!watchdog.armed());

  assert(!watchdog.OnValidCommand(1000U));
  assert(watchdog.armed());
  assert(!watchdog.ShouldStop(1250U));
  assert(watchdog.ShouldStop(1251U));
  assert(watchdog.stopped());

  // One outage creates one stop request, even if the receive loop keeps
  // waking while no new datagram arrives.
  assert(!watchdog.ShouldStop(1500U));
  assert(!watchdog.ShouldStop(5000U));

  // A fresh command reports recovery and rearms the next outage.
  assert(watchdog.OnValidCommand(6000U));
  assert(!watchdog.stopped());
  assert(!watchdog.ShouldStop(6250U));
  assert(watchdog.ShouldStop(6251U));

  const auto bounded = go2_cmd_vel_bridge::sanitize_planar_command(
    0.8, -0.2, 0.7, 0.5, 0.1, 0.4);
  assert(bounded.valid);
  assert(bounded.vx == 0.5F);
  assert(bounded.vy == -0.1F);
  assert(bounded.vyaw == 0.4F);
  const auto non_finite = go2_cmd_vel_bridge::sanitize_planar_command(
    std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.5, 0.1, 0.4);
  assert(!non_finite.valid);
  assert(non_finite.vx == 0.0F && non_finite.vy == 0.0F && non_finite.vyaw == 0.0F);
  return 0;
}
