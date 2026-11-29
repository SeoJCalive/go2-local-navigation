// Offline/runtime distance instrument, in metres and world coordinates.
// MuJoCo 3.3.6 native GJK can return false zero for separated box pairs
// (distance_test: south_band_mid / FR_thigh, true gap .02975 m).
// Use MuJoCo's dedicated box narrowphase for that primitive pair. Other
// pairs retain native CCD. A shallow read-only model view changes query
// dispatch only; the physics model, contacts and kinematic latch stay intact.
#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <vector>

inline double signedGeomDistance(const mjModel* model, const mjData* data,
                                 int a, int b)
{
  for (int g : {a, b})
    switch (model->geom_type[g]) {
      case mjGEOM_SPHERE: case mjGEOM_CAPSULE: case mjGEOM_ELLIPSOID:
      case mjGEOM_CYLINDER: case mjGEOM_BOX: case mjGEOM_MESH: break;
      default: throw std::runtime_error("signed distance requires convex collision geoms");
    }
  mjModel query = *model;
  if (model->geom_type[a] == mjGEOM_BOX && model->geom_type[b] == mjGEOM_BOX)
    query.opt.disableflags |= mjDSBL_NATIVECCD;
  return mj_geomDistance(&query, data, a, b, 100., nullptr);
}

inline double robotSignedDistance(const mjModel* model, const mjData* data,
                                  int target, const std::vector<int>& robots,
                                  int* nearest = nullptr)
{
  double distance = std::numeric_limits<double>::infinity();
  for (int r : robots) {
    const double gap = signedGeomDistance(model, data, target, r);
    if (gap < distance) {
      distance = gap;
      if (nearest) *nearest = r;
    }
  }
  return distance;
}
