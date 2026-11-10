#pragma once
#include "j1_core.hpp"
// All values intentionally unknown. Only populate from signed bench evidence.
// This default does not even start Serial1. Console commands cannot bypass it.
inline ar4_j1::Config bench_config() {
  ar4_j1::Config c;
  // c.isolated_bus_verified: only J1 physically present, or verified no group
  // collisions. c.read_verified: installed firmware, FA/FB captures,
  // address/baud/mode confirmed. c.motion_verified: separate authorization +
  // independent stopping arrangement. c.mechanics_verified, f5_verified,
  // stop_verified: signed mechanical/protocol evidence. Configure
  // timing/envelope/speed/acc/shaft-error units from measured bench limits.
  return c;
}
