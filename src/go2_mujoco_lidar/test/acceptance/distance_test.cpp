// Offline real-MJCF regression: no stepping, DDS, ROS, controller or motion.
// Translate the freejoint to analytic wall-face / pillar-sphere gaps. Compare
// the exact simulator instrument expression, including all collision geoms.
#include "../wall_hug/clearance_2d.h"
#include "signed_distance.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <chrono>
#include <vector>

int main(int argc, char** argv)
{
  if (argc != 2) return 2;
  char error[1024]{};
  auto* m = mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if (!m) {std::cerr << error << '\n'; return 2;}
  auto* d = mj_makeData(m);
  std::vector<int> robots;
  const char* types[] = {"plane","hfield","sphere","capsule","ellipsoid","cylinder","box","mesh","sdf"};
  for (int g = 0; g < m->ngeom; ++g)
    if (m->geom_bodyid[g] != 0 && (m->geom_contype[g] || m->geom_conaffinity[g])) {
      robots.push_back(g);
      const char* name = mj_id2name(m,mjOBJ_GEOM,g);
      std::cout << "ROBOT id=" << g << " body=" << mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[g])
                << " name=" << (name ? name : "(unnamed)") << " type=" << types[m->geom_type[g]] << '\n';
    }
  mj_forward(m, d);
  std::cout << std::setprecision(17) << "MuJoCo " << mj_versionString()
            << " disableflags=" << m->opt.disableflags
            << " ccd_iterations=" << m->opt.ccd_iterations
            << " ccd_tolerance=" << m->opt.ccd_tolerance << '\n';
  double south_support = 0.;
  for (int r : robots)
    south_support = std::max(south_support,
      d->qpos[1]-d->geom_xpos[3*r+1]+extent2d(m,d,r,0,1));
  const int front_foot = mj_name2id(m,mjOBJ_GEOM,"FR");
  if (front_foot < 0 || m->geom_type[front_foot] != mjGEOM_SPHERE) return 2;
  const double foot_x = d->geom_xpos[3*front_foot]-d->qpos[0];
  const double foot_y = d->geom_xpos[3*front_foot+1]-d->qpos[1];
  const double foot_radius = m->geom_size[3*front_foot];
  bool passed = true;
  double maximum_query_ms = 0.;
  const double tolerance = distanceBound+1e-6;
  for (int arrangement = 0; arrangement < 3; ++arrangement) {
    const char* name = arrangement == 0 ? "south_band_mid" : "pillar_central";
    const int target = mj_name2id(m, mjOBJ_GEOM, name);
    if (target < 0) return 2;
    std::cout << "TARGET id=" << target << " name=" << name << " type=" << types[m->geom_type[target]] << '\n';
    for (double expected : {.30, .10, .02, -.01}) {
      mj_resetData(m, d);
      if (m->geom_type[target] == mjGEOM_BOX) {
        d->qpos[0] = -1.025;
        d->qpos[1] = m->geom_pos[3*target+1]+m->geom_size[3*target+1]
                    +south_support+expected;
      } else if (arrangement == 1) {
        // Official base front sphere: centre x=.293, radius=.047.
        // Its front x=.340 exceeds the base cylinder (.335) and all legs
        // in this reset pose. The pillar spans the sphere's height.
        d->qpos[0] = m->geom_pos[3*target]-m->geom_size[3*target]-.340-expected;
        d->qpos[1] = m->geom_pos[3*target+1];
      } else {
        // Aim the real FR foot sphere at the pillar's north face. Raise the
        // freejoint so this reset leg's foot lies inside the pillar's height.
        d->qpos[0] = m->geom_pos[3*target]-foot_x;
        d->qpos[1] = m->geom_pos[3*target+1]+m->geom_size[3*target]
                    -foot_y+foot_radius+expected;
        d->qpos[2] = .6;
      }
      mj_forward(m, d);
      const int flags = m->opt.disableflags;
      int nearest = -1;
      const double measured = robotSignedDistance(m, d, target, robots, &nearest);
      const auto started = std::chrono::steady_clock::now();
      for (int i = 0; i < 50; ++i) robotSignedDistance(m,d,target,robots);
      const double query_ms = std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-started).count()/50.;
      maximum_query_ms = std::max(maximum_query_ms, query_ms);
      bool ok = std::isfinite(measured) && std::abs(measured-expected) <= tolerance
                && measured <= expected+1e-6;
      ok &= m->opt.disableflags == flags;
      // The wall cases deliberately make a calf/foot sphere, rather than the
      // trunk, the closest collision geom. All four signed gaps cover it.
      if (arrangement != 1)
        ok &= m->geom_type[nearest] == mjGEOM_SPHERE &&
              std::string(mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[nearest])).find("calf") != std::string::npos;
      passed &= ok;
      std::cout << name << (arrangement == 2 ? "_foot" : "")
                << " expected=" << expected << " measured=" << measured
                << " nearest=" << nearest << " body=" << mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[nearest])
                << " type=" << types[m->geom_type[nearest]]
                << " tolerance=" << tolerance << " mean_query_ms=" << query_ms
                << ' ' << (ok ? "PASS" : "FAIL") << '\n';
      if (!ok)
        for (int r : robots) {
          const double gap = signedGeomDistance(m, d, target, r);
          if (gap <= measured+tolerance)
            std::cout << "  limiting robot=" << r << " body="
                      << mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[r])
                      << " type=" << m->geom_type[r] << " gap=" << gap
                      << " analytic_xy=" << clearance2d(m,d,target,r) << '\n';
        }
    }
  }
  // Explicit regressions for the pair types that returned native zero on x86.
  // Orient the chosen real geom vertically, then translate its freejoint only.
  for (int kind : {mjGEOM_CYLINDER, mjGEOM_BOX}) {
    const int target = mj_name2id(m, mjOBJ_GEOM, "pillar_central");
    int robot = -1;
    for (int r : robots) {
      const std::string body = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[r]);
      if (m->geom_type[r] == kind &&
          body == (kind == mjGEOM_BOX ? "base_link" : "FR_calf")) {robot = r; break;}
    }
    if (robot < 0) return 2;
    mj_resetData(m,d);
    mj_forward(m,d);
    double quat[4], inverse[4];
    mju_mat2Quat(quat,d->geom_xmat+9*robot);
    mju_negQuat(inverse,quat);
    mju_copy(d->qpos+3,inverse,4);
    mj_forward(m,d);
    const double expected = kind == mjGEOM_BOX ? .30 : .02;
    const double extent = m->geom_size[3*robot];
    const double desired[] = {d->geom_xpos[3*target]+m->geom_size[3*target]+extent+expected,
                              d->geom_xpos[3*target+1], d->geom_xpos[3*target+2]};
    for (int k = 0; k < 3; ++k)
      d->qpos[k] += desired[k]-d->geom_xpos[3*robot+k];
    mj_forward(m,d);
    const double measured = signedGeomDistance(m,d,target,robot);
    const bool ok = std::isfinite(measured) && std::abs(measured-expected) <= tolerance
                    && measured <= expected+1e-6;
    passed &= ok;
    std::cout << "pillar_" << (kind == mjGEOM_BOX ? "trunk" : "cylinder_leg")
              << " expected=" << expected << " measured=" << measured
              << " bound=" << distanceBound << ' ' << (ok ? "PASS" : "FAIL") << '\n';
  }
  // Measure the complete same C++ -> NumPy runtime call, including transfer and
  // all 23 geoms. Caches are warm as they will be after startup.
  const int wall = mj_name2id(m,mjOBJ_GEOM,"south_band_mid");
  const auto started = std::chrono::steady_clock::now();
  for (int i = 0; i < 200; ++i) robotSignedDistance(m,d,wall,robots);
  const double ms = std::chrono::duration<double,std::milli>(
    std::chrono::steady_clock::now()-started).count()/200.;
  std::cout << "RUNTIME h=" << distanceSpacing << " bound=" << distanceBound
            << " mean_ms=" << ms << " known_cases_max_mean_ms=" << maximum_query_ms
            << " instrument_period_ms=" << m->opt.timestep*1000 << '\n';
  // Unsupported collision types must fail rather than vanish from the min.
  const int robot = robots.front(), saved_type = m->geom_type[robot];
  m->geom_type[robot] = mjGEOM_HFIELD;
  bool rejected = false;
  try {signedGeomDistance(m,d,mj_name2id(m,mjOBJ_GEOM,"south_band_mid"),robot);}
  catch (const std::runtime_error&) {rejected = true;}
  m->geom_type[robot] = saved_type;
  passed &= rejected;
  std::cout << "UNSUPPORTED_GEOM " << (rejected ? "PASS" : "FAIL") << '\n';
  mj_deleteData(d);
  mj_deleteModel(m);
  return passed ? 0 : 1;
}
