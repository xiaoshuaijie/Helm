// Build with C++20, -DLIBXR_DEFAULT_SCALAR=float and LibXR src/{core,utils} includes.
#include "../Modules/FHU-RoboMaster/Gimbal/GimbalGuard.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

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

static void CheckIntegral()
{
  LibXR::PID<float> pid(LibXR::PID<float>::Param{1, 0.32f, 0.18f, 0, 0.75f, 2.4f, false});
  for (float sign : {-1.0f, 1.0f})
  {
    pid.Reset();
    for (int n = 0; n < 2000; ++n)
      CalculateYawRate(pid, sign, sign, 0.5f * sign, 0.001f);
    assert(pid.GetIntegralError() == sign * 0.75f);
    // Direct reversal. Old I must no longer oppose the first new command.
    float out = CalculateYawRate(pid, -0.5f * sign, sign, 0, 0.001f);
    assert(std::abs(out + sign * 0.16009f) < 1e-6f);
    assert(std::abs(pid.GetIntegralError() + sign * 0.0005f) < 1e-6f);
    pid.SetIntegralError(0.75f * sign);
    for (int n = 0; n < 500; ++n)
    {
      out = CalculateYawRate(pid, 0, n == 0 ? sign : 0, 0.5f * sign, 0.001f);
      assert(out * sign < -0.159f && pid.GetIntegralError() == 0);
      assert(pid.LastFeedback() == 0.5f * sign);
    }
    assert(CalculateYawRate(pid, 0, 0, 0, 0.001f) == 0);
    assert(CalculateYawRate(pid, -0.5f * sign, 0, 0, 0.001f) * sign < -0.159f);
    CalculateYawRate(pid, sign * 0.005f, -0.5f * sign, 0, 0.001f);
    assert(pid.GetIntegralError() == 0);
  }
}

int main()
{
  CheckGuard();
  CheckIntegral();
  std::puts("Gimbal guard and yaw integral checks passed.");
}
