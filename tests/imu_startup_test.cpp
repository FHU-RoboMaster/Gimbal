// Build with C++20 and LibXR src/{core,utils} on the include path.
#include "../GimbalGuard.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

static void CheckStartup()
{
  GimbalGuard guard;
  assert(!guard.HasImuStarted());
  // Early enable, no data, one topic only, then a stale counterpart.
  for (int n = 0; n < 41000; ++n)
    assert(!guard.Allow(true, UINT64_MAX, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, UINT64_MAX, 1000, 1000, true, 0, 0));
  assert(!guard.Allow(true, 1000, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, 50001, 1000, 1000, true, 0, 0));
  assert(!guard.HasImuStarted());
  assert(guard.Allow(true, 800, 900, 1000, true, 0, 0));
  assert(guard.HasImuStarted());

  // Restored availability cannot clear an active fault, even after a long wait.
  assert(!guard.Allow(true, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(guard.HasImuStarted());
  for (int n = 0; n < 41000; ++n)
    assert(!guard.Allow(true, 800, 900, 1000, true, 0, 0));
  assert(!guard.Allow(false, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(guard.HasImuStarted());
  assert(!guard.Allow(true, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, 0));
  assert(!guard.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));

  // Valid samples received while relaxed also end the one-time exception.
  GimbalGuard relaxed;
  assert(!relaxed.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(relaxed.HasImuStarted());
  assert(!relaxed.Allow(true, 50001, 0, 1000, true, 0, 0));
  assert(!relaxed.Allow(true, 0, 0, 1000, true, 0, 0));

  GimbalGuard invalid;
  assert(!invalid.Allow(true, 0, 0, 1000, true, 0, 0, false));
  assert(!invalid.HasImuStarted());
  assert(!invalid.Allow(true, 0, 0, 1000, true, 0, 0));
  assert(!invalid.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(invalid.Allow(true, 0, 0, 1000, true, 0, 0));
}

static void CheckGuard()
{
  GimbalGuard guard;
  auto rearm = [&]()
  {
    assert(!guard.Allow(true, 0, 0, 1000, true, 0.1f, 0));
    assert(!guard.Allow(false, 0, 0, 1000, true, 0, 0));
    assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));
  };
  assert(guard.Allow(true, 1000, 1000, 1000, true, 0, 0));
  assert(!guard.Allow(true, UINT64_MAX, 1000, 1000, true, 0, 0));
  rearm();
  assert(guard.Allow(true, 50000, 50000, 1000, true, 0, 0));
  assert(!guard.Allow(true, 50001, 0, 1000, true, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 50001, 1000, true, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 1000, false, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 0, true, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 50001, true, 0, 0));
  rearm();
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  assert(!guard.Allow(true, 0, 0, 1000, true, nan, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, nan));
  rearm();
  assert(!guard.CheckOutput(0, nan));
  rearm();
  assert(!guard.CheckOutput(nan, 0));
  rearm();
  for (int n = 0; n < 500; ++n)
    assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));
  for (int n = 0; n < 49; ++n)
    assert(guard.Allow(true, 0, 0, 1000, true, 0, -0.6f));
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, -0.6f));
  rearm();
  for (int n = 0; n < 500; ++n)
    assert(guard.Allow(true, 0, 0, 1000, true, (n % 2) * 0.001f, 1.0f));
}

int main()
{
  CheckStartup();
  CheckGuard();
  std::puts("IMU startup and runtime latch checks passed.");
}
