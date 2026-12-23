
/*
 * Copyright (C) 2025 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

#include "SimulationFeatures.hh"

#include <mujoco/mjdata.h>

#include <algorithm>
#include <cmath>
#include <memory>

#include <gz/common/Profiler.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace gz
{
namespace physics
{
namespace mujoco
{

/////////////////////////////////////////////////
void SimulationFeatures::WorldForwardStep(const Identity &_worldID,
                                          ForwardStep::Output &_h,
                                          ForwardStep::State & /*_x*/,
                                          const ForwardStep::Input &_u)
{
  GZ_PROFILE("SimulationFeatures::WorldForwardStep");
  GZ_PROFILE_BEGIN("Recompile");
  auto worldInfo = this->ReferenceInterface<WorldInfo>(_worldID);
  this->RecompileSpec(*worldInfo);
  auto *dtDur = _u.Query<std::chrono::steady_clock::duration>();
  double stepSize = 0.001;
  if (dtDur)
  {
    std::chrono::duration<double> dt = *dtDur;
    stepSize = dt.count();
  }
  GZ_PROFILE_END();

  worldInfo->mjModelObj->opt.timestep = stepSize;

  auto *m = worldInfo->mjModelObj;
  auto *d = worldInfo->mjDataObj;

  worldInfo->ballJointPositionsCache.assign(
      worldInfo->ballJointPositionsCache.size(), std::nullopt);

  this->UpdateVelocityServoGains(*worldInfo);

  // The link accelerations are the change in velocity over the step, see
  // below, so keep the velocities from before the step.
  auto &qaccStep = worldInfo->qaccStep;
  qaccStep.assign(d->qvel, d->qvel + m->nv);

  mj_step(m, d);

  // Synchronize Cartesian position and velocity kinematics for the new state.
  // In MuJoCo, the numerical integrator in mj_step (Stage 24) advances the
  // joint space variables (qpos/qvel) to the new state, but does not recompute
  // the corresponding Cartesian kinematic and frame variables (e.g. xpos,
  // xipos, site_xpos, cvel). These are normally computed lazily at the start of
  // the next step. Synchronizing them here ensures that immediate downstream
  // state queries (like Link::FrameDataRelativeToWorld) return accurate,
  // lag-free results for the current timestep.
  //
  // Only these three stages are needed, and calling them directly rather than
  // mj_fwdPosition/mj_fwdVelocity matters for two reasons:
  //
  // 1. Cost. mj_fwdPosition also runs collision detection, builds and
  //    factorizes the mass matrix, and constructs the constraint set; all of
  //    that is discarded and recomputed by the next mj_step, so it is pure
  //    waste. Skipping it removes most of the plugin's per-step overhead.
  //
  // 2. Contact consistency. mj_fwdPosition rebuilds the efc arrays through
  //    mj_makeConstraint, which allocates them on the arena without solving
  //    them, so GetContactsFromLastStep would end up pairing contacts with
  //    whatever the arena happened to hold. That surfaces as reported normal
  //    forces that are negative, which a solved contact can never be.
  //    Leaving d->contact as mj_step solved it keeps every reported contact
  //    paired with the force that produced it. As in dartsim, contacts
  //    describe the pose the solver used, at the start of the step, rather
  //    than the pose reached after integration.
  mj_kinematics(m, d);  // xpos, xquat, xipos, ximat, geom_xpos, site_xpos/xmat
  mj_comPos(m, d);      // subtree_com, cdof, cinert
  mj_comVel(m, d);      // cvel, needed by mj_objectVelocity

  // Body accelerations (cacc), reported by FrameDataRelativeToWorld. mj_step
  // computes them only when a sensor needs them, and before the kinematics
  // above were refreshed, so compute them here. They are computed from the
  // change in joint velocity over the step rather than from qacc: the
  // implicit integrators (implicitfast is the default) and Euler with damping
  // advance qvel with an acceleration they keep to themselves, while qacc
  // keeps the explicit one, which for a velocity servo is many times larger.
  // qacc is swapped back afterwards, and qaccStep keeps the accelerations of
  // the step, which GetJointAcceleration reports.
  for (int i = 0; i < m->nv; ++i)
    qaccStep[i] = (d->qvel[i] - qaccStep[i]) / stepSize;
  std::swap_ranges(qaccStep.begin(), qaccStep.end(), d->qacc);
  mj_rnePostConstraint(m, d);
  std::swap_ranges(qaccStep.begin(), qaccStep.end(), d->qacc);

  // Clear joint control forces so that they are not applied in the next
  // timestep, which is the expected behavior in Gazebo.
  std::fill(d->ctrl, d->ctrl + m->nu, 0.0);

  // Clear external forces/torques applied to links so that they are not applied
  // in the next timestep, which is the expected behavior in Gazebo.
  std::fill(d->xfrc_applied, d->xfrc_applied + 6 * m->nbody, 0.0);

  worldInfo->jointForceCmdReceived.assign(
    worldInfo->jointForceCmdReceived.size(), 0);
  this->WriteRequiredData(_h);
  this->Write(_h.Get<ChangedWorldPoses>());
}

/////////////////////////////////////////////////
void SimulationFeatures::UpdateVelocityServoGains(WorldInfo &_worldInfo)
{
  auto *m = _worldInfo.mjModelObj;
  auto *d = _worldInfo.mjDataObj;

  // Dynamically compute the actuator servo gain parameters based on the true
  // joint composite rotational inertia to provide a uniform
  // configuration-independent tracking response.
  for (int i = 0; i < m->nu; ++i)
  {
    if (m->actuator_biastype[i] == mjBIAS_AFFINE)
    {
      const int jointId = m->actuator_trnid[i * 2];
      const int dofIndex = m->jnt_dofadr[jointId];

      // Extract effective diagonal inertia for this DOF.
      // The Matrix M in MuJoCo is represented in a compressed sparse row (CSR)
      // format.
      double J = 0.0;
      const int rowStart = m->M_rowadr[dofIndex];
      const int rowNnz = m->M_rownnz[dofIndex];
      for (int k = 0; k < rowNnz; ++k)
      {
        if (m->M_colind[rowStart + k] == dofIndex)
        {
          J = d->M[rowStart + k];
          break;
        }
      }

      // The time constant for the velocity servo controller as a fraction of
      // the timestep (5%).
      constexpr double kServoTimeConstantFraction = 0.05;

      // Compute gain using a fixed time constant of 0.05 timesteps.
      //
      // In velocity servo mode (mjBIAS_AFFINE):
      // - gainprm[0] is the gain coefficient (kv).
      // - biasprm[2] is the velocity feedback coefficient (-kv).
      //
      // The net actuator force is computed as:
      //   force = gainprm[0] * ctrl + biasprm[0]
      //         + biasprm[1] * pos + biasprm[2] * vel
      //         = kv * ctrl - kv * vel
      //         = kv * (ctrl - vel)
      // which implements a proportional velocity controller.
      //
      // Because MuJoCo integrates velocity damping (biasprm[2]) implicitly via
      // semi-implicit Euler, we can use an arbitrarily large kv (tau < dt)
      // without causing numerical instability. This attempts to mimic DART's
      // 1-step LCP hard constraints, but can result in large forces applied to
      // the sytem.
      const double tau = kServoTimeConstantFraction * m->opt.timestep;
      double kv = J / tau;

      if (m->jnt_actfrclimited[jointId])
      {
        // jnt_actfrcrange is symmetric [-maxEffort, +maxEffort] for SDF joints.
        const double maxEffort = m->jnt_actfrcrange[2 * jointId + 1];
        const double absErr = std::abs(d->ctrl[i] - d->qvel[dofIndex]);
        if (maxEffort <= 0.0)
        {
          kv = 0.0;
        }
        else if (absErr > 0.0)
        {
          // In MuJoCo >= 3.15, mjd_actuator_vel drops the implicit velocity
          // derivative when a joint's actuator force saturates jnt_actfrcrange.
          // With tau = 0.05 * dt (kv = 20 * J / dt), moderate velocity errors
          // (0.05 * dv_max <= |err| < dv_max) saturate the actuator, lose
          // implicit damping, overshoot, and chatter around the setpoint.
          // Capping kv so |kv * err| stays strictly below maxEffort keeps the
          // actuator unsaturated so implicit damping stays active while still
          // delivering ~99.9% of maxEffort during large-error transients.
          constexpr double kEffortSafetyFactor = 0.999;
          kv = std::min(kv, kEffortSafetyFactor * maxEffort / absErr);
        }
      }

      // Statelessly update the actuator parameters
      m->actuator_gainprm[i * mjNGAIN] = kv;
      m->actuator_biasprm[i * mjNBIAS + 2] = -kv;
    }
  }
}

/////////////////////////////////////////////////
void SimulationFeatures::Write(WorldPoses &_worldPoses) const
{
  _worldPoses.entries.clear();
  for (const auto &[worldId, worldInfo] : this->worlds.idToObject)
  {
    mjData *d = worldInfo->mjDataObj;
    for (const auto &[modelId, model] : worldInfo->models.idToObject)
    {
      for (const auto &[linkId, link] : model->links.idToObject)
      {
        int bodyId = mjs_getId(link->body->element);
        auto &wp = _worldPoses.entries.emplace_back();
        wp.pose = getBodyWorldPoseFromMjData(d, bodyId);
        wp.body = link->entityId;
      }
    }
  }
}

/////////////////////////////////////////////////
void SimulationFeatures::Write(ChangedWorldPoses &_changedPoses) const
{
  _changedPoses.entries.clear();
  for (const auto &[worldId, worldInfo] : this->worlds.idToObject)
  {
    mjData *d = worldInfo->mjDataObj;

    for (const auto &[modelId, model] : worldInfo->models.idToObject)
    {
      for (const auto &[linkId, link] : model->links.idToObject)
      {
        int bodyId = mjs_getId(link->body->element);
        if (bodyId < 0 ||
            static_cast<std::size_t>(bodyId) >= worldInfo->prevBodyPoses.size())
          continue;

        WorldPose wp;
        wp.pose = getBodyWorldPoseFromMjData(d, bodyId);
        wp.body = linkId;

        // If the body's pose is new or has changed, save this new pose and
        // add it to the output poses. Otherwise, keep the existing body pose
        auto &prevPose = worldInfo->prevBodyPoses[bodyId];
        if (!prevPose.has_value() ||
            !prevPose->Pos().Equal(wp.pose.Pos(), 1e-6) ||
            !prevPose->Rot().Equal(wp.pose.Rot(), 1e-6))
        {
          _changedPoses.entries.push_back(wp);
          prevPose = wp.pose;
        }
      }
    }
  }
}

/////////////////////////////////////////////////
std::vector<SimulationFeatures::ContactInternal>
SimulationFeatures::GetContactsFromLastStep(const Identity &_worldID) const
{
  std::vector<SimulationFeatures::ContactInternal> outContacts;
  auto *const worldInfo = this->ReferenceInterface<WorldInfo>(_worldID);

  if (!worldInfo || !worldInfo->mjDataObj || !worldInfo->mjModelObj)
    return outContacts;

  const mjModel *m = worldInfo->mjModelObj;
  const mjData *d = worldInfo->mjDataObj;

  for (int i = 0; i < d->ncon; ++i)
  {
    const mjContact *con = d->contact + i;

    std::shared_ptr<ShapeInfo> shape1 = nullptr;
    std::shared_ptr<ShapeInfo> shape2 = nullptr;

    if (con->geom[0] >= 0 &&
        static_cast<std::size_t>(con->geom[0]) <
            worldInfo->geomIdToShapeInfo.size())
      shape1 = worldInfo->geomIdToShapeInfo[con->geom[0]];
    if (con->geom[1] >= 0 &&
        static_cast<std::size_t>(con->geom[1]) <
            worldInfo->geomIdToShapeInfo.size())
      shape2 = worldInfo->geomIdToShapeInfo[con->geom[1]];

    if (shape1 && shape2)
    {
      CompositeData extraData;
      auto &extraContactData =
          extraData.Get<SimulationFeatures::ExtraContactData>();

      mjtNum contactForce[6];
      mj_contactForce(m, d, i, contactForce);

      // In mujoco, con->frame is a rotation matrix that transforms vectors
      // from the world frame to the contact frame (storing local axes as rows).
      // We multiply the local contact force by its transpose (inverse) to
      // transform the force back into the world frame.
      using Matrix3RowMajor = Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>;
      Eigen::Map<const Matrix3RowMajor> contactFrame(con->frame);
      Eigen::Map<const Eigen::Vector<mjtNum, 3>> localForce(contactForce);

      extraContactData.force =
          (contactFrame.transpose() * localForce).cast<double>();
      extraContactData.normal = Eigen::Vector3d(con->frame[0], con->frame[1],
                                                con->frame[2]);
      extraContactData.depth = -con->dist;

      outContacts.push_back(SimulationFeatures::ContactInternal {
          this->GenerateIdentity(shape1->entityId, shape1),
          this->GenerateIdentity(shape2->entityId, shape2),
          Eigen::Vector3d(con->pos[0], con->pos[1], con->pos[2]),
          extraData
      });
    }
  }

  return outContacts;
}

}  // namespace mujoco
}  // namespace physics
}  // namespace gz
