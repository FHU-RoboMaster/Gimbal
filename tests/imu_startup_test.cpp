// Build with C++20 and LibXR src/{core,utils} on the include path.
#include "../GimbalGuard.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

static void CheckStartup()
{
  using State = GimbalGuard::ImuState;
  using Fault = GimbalGuard::Fault;
  GimbalGuard guard;
  assert(guard.GetImuState() == State::WAITING);
  // Early enable, no data, one topic only, then a stale counterpart.
  for (int n = 0; n < 41000; ++n)
    assert(!guard.Allow(true, UINT64_MAX, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, UINT64_MAX, 1000, 1000, true, 0, 0));
  assert(!guard.Allow(true, 1000, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, 50001, 1000, 1000, true, 0, 0));
  assert(guard.GetImuState() == State::WAITING && guard.GetFault() == Fault::NONE);
  assert(guard.Allow(true, 800, 900, 1000, true, 0, 0));
  assert(guard.GetImuState() == State::READY);

  // Restored availability cannot clear an active fault, even after a long wait.
  assert(!guard.Allow(true, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(guard.GetImuState() == State::UNAVAILABLE && guard.GetFault() == Fault::IMU_TIMEOUT);
  for (int n = 0; n < 41000; ++n)
    assert(!guard.Allow(true, 800, 900, 1000, true, 0, 0));
  assert(guard.GetImuState() == State::READY && guard.GetFault() == Fault::IMU_TIMEOUT);
  assert(!guard.Allow(false, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(guard.GetFault() == Fault::NONE && guard.GetImuState() == State::UNAVAILABLE);
  assert(!guard.Allow(true, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(guard.GetFault() == Fault::IMU_TIMEOUT);

  // Valid samples received while relaxed also end the one-time exception.
  GimbalGuard relaxed;
  assert(!relaxed.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(relaxed.GetImuState() == State::READY);
  assert(!relaxed.Allow(true, 50001, 0, 1000, true, 0, 0));
  assert(relaxed.GetFault() == Fault::IMU_TIMEOUT);

  GimbalGuard invalid;
  assert(!invalid.Allow(true, 0, 0, 1000, true, 0, 0, false));
  assert(invalid.GetFault() == Fault::INVALID_FEEDBACK);
  assert(!invalid.Allow(true, 0, 0, 1000, true, 0, 0));
  assert(!invalid.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(invalid.Allow(true, 0, 0, 1000, true, 0, 0));
}

static void CheckGuard()
{
  using Fault = GimbalGuard::Fault;
  GimbalGuard guard;
  auto rearm = [&]()
  {
    assert(!guard.Allow(true, 0, 0, 1000, true, 0.1f, 0));
    assert(!guard.Allow(false, 0, 0, 1000, true, 0, 0));
    assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));
  };
  assert(guard.Allow(true, 1000, 1000, 1000, true, 0, 0));
  assert(!guard.Allow(true, UINT64_MAX, 1000, 1000, true, 0, 0));
  assert(guard.GetFault() == Fault::IMU_TIMEOUT);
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
  assert(guard.GetFault() == Fault::INVALID_FEEDBACK);
  rearm();
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, nan));
  rearm();
  assert(!guard.CheckOutput(0, nan));
  assert(guard.GetFault() == Fault::INVALID_OUTPUT);
  rearm();
  assert(!guard.CheckOutput(nan, 0));
  rearm();
  for (int n = 0; n < 500; ++n)
    assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));
  for (int n = 0; n < 49; ++n)
    assert(guard.Allow(true, 0, 0, 1000, true, 0, -0.6f));
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, -0.6f));
  assert(guard.GetFault() == Fault::FROZEN_GYRO);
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
