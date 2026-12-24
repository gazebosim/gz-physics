/*
 * Copyright (C) 2026 Open Source Robotics Foundation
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

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <string>

#include <Eigen/Geometry>

#include <sdf/Root.hh>
#include <sdf/World.hh>

#include <gz/plugin/Loader.hh>
#include <gz/physics/FeatureList.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/Joint.hh>
#include <gz/physics/Link.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/World.hh>
#include <gz/physics/sdf/ConstructModel.hh>
#include <gz/physics/sdf/ConstructWorld.hh>

#include <mujoco/mujoco.h>

#include <test/Utils.hh>

#include "Base.hh"

struct TestFeatures : public gz::physics::FeatureList<
    gz::physics::ForwardStep,
    gz::physics::GetBasicJointState,
    gz::physics::GetJointFromModel,
    gz::physics::GetLinkFromModel,
    gz::physics::GetModelFromWorld,
    gz::physics::LinkFrameSemantics,
    gz::physics::Gravity,
    gz::physics::SetBasicJointState,
    gz::physics::SetJointVelocityCommandFeature,
    gz::physics::sdf::ConstructSdfWorld>
{
};

using WorldPtr = gz::physics::World3dPtr<TestFeatures>;
using LinkPtr = gz::physics::Link3dPtr<TestFeatures>;
using AssertVectorApprox = gz::physics::test::AssertVectorApprox;

/////////////////////////////////////////////////
WorldPtr LoadWorld(const std::string &_sdf)
{
  gz::plugin::Loader loader;
  loader.LoadLib(mujoco_plugin_LIB);
  auto plugin = loader.Instantiate("gz::physics::mujoco::Plugin");
  EXPECT_TRUE(plugin);
  auto engine = gz::physics::RequestEngine3d<TestFeatures>::From(plugin);
  EXPECT_TRUE(engine);
  if (!engine)
    return nullptr;

  sdf::Root root;
  const sdf::Errors errors = root.LoadSdfString(_sdf);
  EXPECT_TRUE(errors.empty()) << errors.front();
  if (!errors.empty())
    return nullptr;
  return engine->ConstructWorld(*root.WorldByIndex(0));
}

/////////////////////////////////////////////////
/// \brief A world with the given gravity and a 2 kg box whose center of mass
/// is offset from its link origin by _comX along x.
std::string BoxWorld(const std::string &_gravity, double _z, double _comX,
                     bool _ground)
{
  const std::string ground = R"(
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal></plane></geometry>
        </collision>
      </link>
    </model>)";
  return R"(<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="default">
    <gravity>)" + _gravity + R"(</gravity>)" + (_ground ? ground : "") + R"(
    <model name="box">
      <pose>0 0 )" + std::to_string(_z) + R"( 0 0 0</pose>
      <link name="link">
        <inertial>
          <pose>)" + std::to_string(_comX) + R"( 0 0 0 0 0</pose>
          <mass>2.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
        <collision name="collision">
          <pose>)" + std::to_string(_comX) + R"( 0 0 0 0 0</pose>
          <geometry><box><size>0.2 0.2 0.2</size></box></geometry>
        </collision>
      </link>
    </model>
  </world>
</sdf>)";
}

/////////////////////////////////////////////////
LinkPtr GetBoxLink(const WorldPtr &_world)
{
  auto model = _world->GetModel("box");
  EXPECT_TRUE(model);
  return model ? model->GetLink("link") : nullptr;
}

/////////////////////////////////////////////////
/// \brief Step input with the given step size.
gz::physics::ForwardStep::Input StepInput(double _dt)
{
  gz::physics::ForwardStep::Input input;
  input.Get<std::chrono::steady_clock::duration>() =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(_dt));
  return input;
}

/////////////////////////////////////////////////
/// \brief A world with a base fixed to the world and an arm attached to it by
/// a revolute joint. The arm's link origin is 1 m above the world origin and
/// the joint is _jointX along the arm's x axis from it, rotating about _axis.
std::string ArmWorld(double _jointX, const std::string &_axis)
{
  return R"(<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="default">
    <gravity>0 0 -9.8</gravity>
    <model name="arm">
      <joint name="fix" type="fixed">
        <parent>world</parent>
        <child>base</child>
      </joint>
      <link name="base">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <link name="link">
        <pose>0 0 1 0 0 0</pose>
        <inertial>
          <mass>2.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <joint name="joint" type="revolute">
        <pose>)" + std::to_string(_jointX) + R"( 0 0 0 0 0</pose>
        <parent>base</parent>
        <child>link</child>
        <axis><xyz>)" + _axis + R"(</xyz></axis>
      </joint>
    </model>
  </world>
</sdf>)";
}

/////////////////////////////////////////////////
// Setting the state or the gravity invalidates the accelerations of the last
// step: until the next step, the links and joints report zero, as they do
// before the first step. The common link_acceleration test checks the
// accelerations themselves.
TEST(LinkAcceleration, StateChangeClearsAccelerations)
{
  auto world = LoadWorld(ArmWorld(0.0, "0 0 1"));
  ASSERT_TRUE(world);
  auto model = world->GetModel("arm");
  ASSERT_TRUE(model);
  auto link = model->GetLink("link");
  ASSERT_TRUE(link);
  auto joint = model->GetJoint("joint");
  ASSERT_TRUE(joint);

  auto input = StepInput(0.001);
  gz::physics::ForwardStep::State state;
  gz::physics::ForwardStep::Output output;
  AssertVectorApprox vectorPredicate(1e-12);

  auto stepWithCommand = [&]()
  {
    joint->SetVelocityCommand(0, 1.0);
    world->Step(output, state, input);
    ASSERT_GT(std::abs(joint->GetAcceleration(0)), 1.0);
    ASSERT_GT(link->FrameDataRelativeToWorld().angularAcceleration.norm(),
              1.0);
  };
  auto expectZero = [&]()
  {
    const auto frameData = link->FrameDataRelativeToWorld();
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.angularAcceleration);
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.linearAcceleration);
    EXPECT_DOUBLE_EQ(0.0, joint->GetAcceleration(0));
  };

  // Before the first step.
  expectZero();

  stepWithCommand();
  joint->SetVelocity(0, 0.0);
  expectZero();

  stepWithCommand();
  joint->SetPosition(0, 0.5);
  expectZero();

  stepWithCommand();
  world->SetGravity(Eigen::Vector3d(0, 0, -1.0));
  expectZero();
}

/////////////////////////////////////////////////
// With gravity disabled in MuJoCo, cacc carries no gravity offset, so none is
// added back: a body with nothing acting on it reports no acceleration.
TEST(LinkAcceleration, GravityDisabled)
{
  auto world = LoadWorld(BoxWorld("0 0 -9.8", 10.0, 0.0, false));
  ASSERT_TRUE(world);
  auto link = GetBoxLink(world);
  ASSERT_TRUE(link);

  auto *worldInfo = static_cast<gz::physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());
  worldInfo->mjSpecObj->option.disableflags |= mjDSBL_GRAVITY;
  ASSERT_NE(nullptr, worldInfo->mjModelObj);
  worldInfo->mjModelObj->opt.disableflags |= mjDSBL_GRAVITY;

  gz::physics::ForwardStep::Input input;
  gz::physics::ForwardStep::State state;
  gz::physics::ForwardStep::Output output;
  world->Step(output, state, input);

  AssertVectorApprox vectorPredicate(1e-9);
  const auto frameData = link->FrameDataRelativeToWorld();
  EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                      frameData.linearVelocity);
  EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                      frameData.linearAcceleration);
}
