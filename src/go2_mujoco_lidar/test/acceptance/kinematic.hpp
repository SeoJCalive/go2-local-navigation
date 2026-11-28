// SIM-ONLY / Nav2 layer test. Prescribed freejoint motion replaces locomotion.
// Collision/sensor evaluation still uses the original MuJoCo model and data.
#pragma once
#include <mujoco/mujoco.h>
#include <cmath>
#include <cstdint>
#include <vector>

class KinematicBase
{
public:
  explicit KinematicBase(const mjModel *model, const mjData *data)
  : pose(data->qpos, data->qpos + model->nq)
  {
    const auto *q = data->qpos + 3;
    angle = std::atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]));
  }

  void step(const mjModel *model, mjData *data, std::uint64_t &steps,
            double vx, double vy, double wz)
  {
    if (blocked) vx = vy = wz = 0.;
    const double dt = model->opt.timestep;
    const double turn = wz*dt, middle = angle + turn/2;
    // Exact SE(2) exponential, continuous at zero yaw rate.
    const double scale = turn == 0. ? dt : dt*std::sin(turn/2)/(turn/2);
    pose[0] += scale*(std::cos(middle)*vx-std::sin(middle)*vy);
    pose[1] += scale*(std::sin(middle)*vx+std::cos(middle)*vy);
    angle += turn;
    pose[3] = std::cos(angle/2);
    pose[4] = pose[5] = 0.;
    pose[6] = std::sin(angle/2);
    mju_copy(data->qpos, pose.data(), model->nq);
    mju_zero(data->qvel, model->nv);
    data->qvel[0] = std::cos(angle)*vx-std::sin(angle)*vy;
    data->qvel[1] = std::sin(angle)*vx+std::cos(angle)*vy;
    data->qvel[5] = wz;
    data->time = static_cast<double>(++steps)*dt;
    mj_forward(model, data);
    for (int i = 0; i < data->ncon; ++i) {
      const auto &c = data->contact[i];
      const bool a_world = model->geom_bodyid[c.geom[0]] == 0;
      const bool b_world = model->geom_bodyid[c.geom[1]] == 0;
      const int world = a_world ? c.geom[0] : c.geom[1];
      if (a_world != b_world && model->geom_type[world] != mjGEOM_PLANE && c.dist < 0.)
        blocked = true;
    }
  }

  bool blocked = false;
private:
  std::vector<mjtNum> pose;
  double angle;
};
