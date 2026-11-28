// Analytic circular motion, fixed pose, zero drift, real wall penetration latch.
#include "kinematic.hpp"
#include <iostream>

int main()
{
  char error[1024]{};
  const char *xml = R"(<mujoco><option timestep=".002"/><worldbody>
    <geom type="plane" size="10 10 .1"/>
    <geom type="box" pos="2 0 .3" size=".05 2 .3"/>
    <body pos="0 0 .3"><freejoint/><geom type="sphere" size=".1" mass="1"/>
      <body><joint type="hinge"/><geom type="sphere" pos="0 0 .1" size=".02" mass=".1"/></body>
    </body></worldbody></mujoco>)";
  auto *vfs = new mjVFS;
  mj_defaultVFS(vfs);
  mj_addBufferVFS(vfs, "fixture.xml", xml, std::char_traits<char>::length(xml));
  auto *m = mj_loadXML("fixture.xml", vfs, error, sizeof(error));
  mj_deleteVFS(vfs);
  delete vfs;
  if (!m) {std::cerr << error << '\n'; return 2;}
  auto *d = mj_makeData(m);
  mj_forward(m, d);
  KinematicBase base(m, d);
  std::uint64_t steps = 0;
  for (int i = 0; i < 4000; ++i) base.step(m, d, steps, .1, .05, .2);
  const double a = 1.6;
  bool passed = std::abs(d->qpos[0]-(.1*std::sin(a)+.05*(std::cos(a)-1))/.2) < 1e-10
    && std::abs(d->qpos[1]-(.1*(1-std::cos(a))+.05*std::sin(a))/.2) < 1e-10
    && d->qpos[2] == .3 && d->qpos[7] == 0.;
  const double x = d->qpos[0], y = d->qpos[1], qw = d->qpos[3];
  for (int i = 0; i < 4000; ++i) base.step(m, d, steps, 0., 0., 0.);
  passed &= d->qpos[0] == x && d->qpos[1] == y && d->qpos[3] == qw;
  mj_resetData(m, d);
  KinematicBase wall(m, d);
  steps = 0;
  for (int i = 0; i < 5000; ++i) wall.step(m, d, steps, .3, 0., 0.);
  const double stopped_x = d->qpos[0];
  passed &= wall.blocked && stopped_x < 1.86 && d->ncon > 0;
  for (int i = 0; i < 500; ++i) wall.step(m, d, steps, .3, 0., 0.);
  passed &= d->qpos[0] == stopped_x && d->qvel[0] == 0.;
  mj_deleteData(d);
  mj_deleteModel(m);
  std::cout << "KINEMATIC_ARC_ZERO_WALL " << (passed ? "PASS" : "FAIL") << '\n';
  return passed ? 0 : 1;
}
