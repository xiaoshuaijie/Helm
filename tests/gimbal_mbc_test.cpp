// Host test. Run from the Helm root with a C++17 compiler.
#include "../Modules/FHU-RoboMaster/Gimbal/GimbalMbc.hpp"

#include <cassert>
#include <cmath>

static GimbalMbc::Param Model(bool pitch, bool yaw)
{
  // Synthetic coefficients. A disabled axis deliberately has no inertia or gains.
  GimbalMbc::Param p{};
  p.enable_pit = pitch;
  p.enable_yaw = yaw;
  p.fric_eps = 0.15f;
  if (pitch)
  {
    p.j_pit = 0.02f;
    p.pit_kp = 100;
    p.pit_kd = 10;
    p.pit_wo = 20;
    p.pit_wmax = 4;
    p.pit_torque_max = 1;
  }
  if (yaw)
  {
    p.j_yaw0 = 0.03f;
    p.j_yaw_c2 = 0.01f;
    p.yaw_kp = 80;
    p.yaw_kd = 10;
    p.yaw_wo = 20;
    p.yaw_wmax = 5;
    p.yaw_torque_max = 1.5f;
  }
  return p;
}

static void CheckAxes(bool pitch, bool yaw)
{
  auto p = Model(pitch, yaw);
  assert(GimbalMbc::Valid(p));
  GimbalMbc m(p);
  m.Reset(0, 0, 0);
  float pit_cmd = -0.7f, yaw_cmd = 0.6f;
  auto step = [&]()
  {
    m.Step(0.001f, 0.1f, -0.1f, 0, 0, 0, 0, 0, {}, 0.25f, pit_cmd, yaw_cmd);
    m.Applied(pit_cmd, yaw_cmd);
  };
  step();
  assert(std::abs(pit_cmd - (pitch ? 0.45f : -0.7f)) < 1e-6f);
  assert(std::abs(yaw_cmd - (yaw ? -0.32f : 0.6f)) < 1e-6f);
  for (int i = 0; i < 100; ++i)
  {
    step();
    assert(pitch ? std::abs(pit_cmd) <= p.pit_torque_max : pit_cmd == -0.7f);
    assert(yaw ? std::abs(yaw_cmd) <= p.yaw_torque_max : yaw_cmd == 0.6f);
  }
  m.Reset(0, 0, 0);
  step();
  assert(m.GetTerms().eso_pit == 0 && m.GetTerms().eso_yaw == 0);
}

int main()
{
  for (bool pitch : {false, true})
    for (bool yaw : {false, true})
      CheckAxes(pitch, yaw);

  auto p = Model(true, false);
  p.j_pit = 0;
  assert(!GimbalMbc::Valid(p));
  p = Model(false, true);
  p.j_yaw_s2 = p.j_yaw0;
  assert(!GimbalMbc::Valid(p));

  // A Pitch cross term must use the selected Yaw PID request.
  p = Model(true, false);
  p.pit_yaw_acc = 0.01f;
  assert(!GimbalMbc::Valid(p));
  p.j_yaw0 = 0.04f;
  assert(GimbalMbc::Valid(p));
  GimbalMbc m(p);
  float pit_cmd = 0, yaw_cmd = 0.4f;
  m.Step(0.001f, 0, 0, 0, 0, 0, 0, 0, {}, 0, pit_cmd, yaw_cmd);
  assert(std::abs(pit_cmd - 0.1f) < 1e-6f && yaw_cmd == 0.4f);
}
