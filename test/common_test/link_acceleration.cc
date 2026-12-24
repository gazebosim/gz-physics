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
#include <cstddef>
#include <iostream>
#include <set>
#include <string>

#include <Eigen/Geometry>

#include <gz/common/Console.hh>
#include <gz/plugin/Loader.hh>

#include "test/TestLibLoader.hh"
#include "test/Utils.hh"

#include <gz/physics/FindFeatures.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/FreeGroup.hh>
#include <gz/physics/FrameSemantics.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/Joint.hh>
#include <gz/physics/Link.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/sdf/ConstructWorld.hh>

#include <sdf/Root.hh>
#include <sdf/World.hh>

using AssertVectorApprox = gz::physics::test::AssertVectorApprox;

struct LinkAccelerationFeatureList : gz::physics::FeatureList<
    gz::physics::AddLinkExternalForceTorque,
    gz::physics::FindFreeGroupFeature,
    gz::physics::ForwardStep,
    gz::physics::GetBasicJointState,
    gz::physics::GetJointFromModel,
    gz::physics::GetLinkFromModel,
    gz::physics::GetModelFromWorld,
    gz::physics::LinkFrameSemantics,
    gz::physics::SetFreeGroupWorldVelocity,
    gz::physics::SetJointVelocityCommandFeature,
    gz::physics::sdf::ConstructSdfWorld
> { };

using WorldPtr = gz::physics::World3dPtr<LinkAccelerationFeatureList>;
using LinkPtr = gz::physics::Link3dPtr<LinkAccelerationFeatureList>;

template <class T>
class LinkAccelerationTest:
  public testing::Test, public gz::physics::TestLibLoader
{
  // Documentation inherited
  public: void SetUp() override
  {
    gz::common::Console::SetVerbosity(4);

    loader.LoadLib(LinkAccelerationTest::GetLibToTest());

    pluginNames = gz::physics::FindFeatures3d<T>::From(loader);
    if (pluginNames.empty())
    {
      std::cerr << "No plugins with required features found in "
                << GetLibToTest() << std::endl;
      GTEST_SKIP();
    }

    for (const std::string &name : this->pluginNames)
    {
      // \todo(anyone) These engines do not compute link accelerations.
      if (this->EngineInList(name, {"bullet", "bullet-featherstone", "tpe"}))
      {
        GTEST_SKIP() << this->PhysicsEngineName(name)
                     << " does not report link accelerations";
      }
    }
  }

  /// \brief Construct a world from an SDF string with the given plugin.
  public: WorldPtr LoadWorld(const std::string &_pluginName,
                             const std::string &_sdf)
  {
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(_pluginName);
    auto engine =
        gz::physics::RequestEngine3d<LinkAccelerationFeatureList>::From(
            plugin);
    EXPECT_NE(nullptr, engine);
    if (!engine)
      return nullptr;

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(_sdf);
    EXPECT_TRUE(errors.empty()) << errors;
    if (!errors.empty())
      return nullptr;
    return engine->ConstructWorld(*root.WorldByIndex(0));
  }

  public: std::set<std::string> pluginNames;
  public: gz::plugin::Loader loader;
};

using LinkAccelerationTestTypes =
  ::testing::Types<LinkAccelerationFeatureList>;
TYPED_TEST_SUITE(LinkAccelerationTest, LinkAccelerationTestTypes);

/////////////////////////////////////////////////
/// \brief A world with the given gravity and a 2 kg box whose center of mass
/// is offset from its link origin by _comX along x, optionally resting on a
/// ground plane.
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
/// \brief A world with a base fixed to the world and an arm attached to it by
/// a revolute joint about z, whose axis passes through the arm's link origin.
const char kArmWorld[] = R"(<?xml version="1.0" ?>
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
        <parent>base</parent>
        <child>link</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>
    </model>
  </world>
</sdf>)";

/////////////////////////////////////////////////
LinkPtr GetBoxLink(const WorldPtr &_world)
{
  auto model = _world->GetModel("box");
  EXPECT_NE(nullptr, model);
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
// Before the first step there are no solved accelerations, so the link
// reports none, even under gravity.
TYPED_TEST(LinkAccelerationTest, ZeroBeforeFirstStep)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    auto world = this->LoadWorld(name, BoxWorld("0 0 -9.8", 1.0, 0.0, false));
    ASSERT_NE(nullptr, world);
    auto link = GetBoxLink(world);
    ASSERT_NE(nullptr, link);

    AssertVectorApprox vectorPredicate(1e-12);
    const auto frameData = link->FrameDataRelativeToWorld();
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.linearAcceleration);
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.angularAcceleration);
  }
}

/////////////////////////////////////////////////
// A falling body accelerates at gravity. This is what gz-sim's IMU system
// subtracts gravity from, so a falling accelerometer reads zero.
TYPED_TEST(LinkAccelerationTest, FreeFall)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    auto world = this->LoadWorld(name, BoxWorld("0 0 -9.8", 10.0, 0.0, false));
    ASSERT_NE(nullptr, world);
    auto link = GetBoxLink(world);
    ASSERT_NE(nullptr, link);

    auto input = StepInput(0.001);
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;
    world->Step(output, state, input);

    AssertVectorApprox vectorPredicate(1e-9);
    const auto frameData = link->FrameDataRelativeToWorld();
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d(0, 0, -9.8),
                        frameData.linearAcceleration);
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.angularAcceleration);
  }
}

/////////////////////////////////////////////////
// A body resting on the ground doesn't accelerate: the contact force cancels
// gravity.
TYPED_TEST(LinkAccelerationTest, RestingOnGround)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    auto world = this->LoadWorld(name, BoxWorld("0 0 -9.8", 0.1, 0.0, true));
    ASSERT_NE(nullptr, world);
    auto link = GetBoxLink(world);
    ASSERT_NE(nullptr, link);

    auto input = StepInput(0.001);
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;
    for (std::size_t i = 0; i < 2000; ++i)
      world->Step(output, state, input);

    AssertVectorApprox vectorPredicate(1e-3);
    const auto frameData = link->FrameDataRelativeToWorld();
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.linearAcceleration);
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.angularAcceleration);
  }
}

/////////////////////////////////////////////////
// An external force and torque produce F / m and tau / I for one step, and
// the accelerations return to zero once they are cleared.
TYPED_TEST(LinkAccelerationTest, ExternalForceAndTorque)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    auto world = this->LoadWorld(name, BoxWorld("0 0 0", 1.0, 0.0, false));
    ASSERT_NE(nullptr, world);
    auto link = GetBoxLink(world);
    ASSERT_NE(nullptr, link);

    auto input = StepInput(0.001);
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;

    link->AddExternalForce(Eigen::Vector3d(2, -4, 0));
    link->AddExternalTorque(Eigen::Vector3d(0, 0, 0.1));
    world->Step(output, state, input);

    AssertVectorApprox vectorPredicate(1e-6);
    auto frameData = link->FrameDataRelativeToWorld();
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d(1, -2, 0),
                        frameData.linearAcceleration);
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d(0, 0, 10),
                        frameData.angularAcceleration);

    world->Step(output, state, input);
    frameData = link->FrameDataRelativeToWorld();
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.linearAcceleration);
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.angularAcceleration);
  }
}

/////////////////////////////////////////////////
// A body spinning freely about its center of mass, which is 0.5 m from the
// link origin. The center of mass doesn't accelerate, but the link origin
// moves on a circle around it, so its acceleration is centripetal:
// w^2 * (com - origin), 2 m/s^2 toward the center of mass.
TYPED_TEST(LinkAccelerationTest, CentripetalAtOffsetOrigin)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    auto world = this->LoadWorld(name, BoxWorld("0 0 0", 1.0, 0.5, false));
    ASSERT_NE(nullptr, world);
    auto link = GetBoxLink(world);
    ASSERT_NE(nullptr, link);
    auto freeGroup = world->GetModel("box")->FindFreeGroup();
    ASSERT_NE(nullptr, freeGroup);

    const double w = 2.0;
    freeGroup->SetWorldAngularVelocity(Eigen::Vector3d(0, 0, w));

    const double dt = 0.001;
    auto input = StepInput(dt);
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;
    world->Step(output, state, input);

    const auto frameData = link->FrameDataRelativeToWorld();
    const Eigen::Vector3d expected =
        w * w * (frameData.pose * Eigen::Vector3d(0.5, 0, 0) -
                 frameData.pose.translation());
    ASSERT_NEAR(2.0, expected.norm(), 1e-9);

    // The engines may evaluate the acceleration at the start or at the end
    // of the step, during which the link turns by w * dt, which rotates the
    // expected acceleration by about 2 * w * dt = 4e-3 m/s^2.
    AssertVectorApprox vectorPredicate(1e-2);
    EXPECT_PRED_FORMAT2(vectorPredicate, expected,
                        frameData.linearAcceleration);
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        frameData.angularAcceleration);
  }
}

/////////////////////////////////////////////////
// A joint commanded to a velocity reaches most of it in one step. The link
// reports the acceleration the step integrated, the change in angular velocity
// over the step divided by the step size, and the joint reports the same.
TYPED_TEST(LinkAccelerationTest, VelocityCommandedJoint)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    auto world = this->LoadWorld(name, kArmWorld);
    ASSERT_NE(nullptr, world);
    auto model = world->GetModel("arm");
    ASSERT_NE(nullptr, model);
    auto link = model->GetLink("link");
    ASSERT_NE(nullptr, link);
    auto joint = model->GetJoint("joint");
    ASSERT_NE(nullptr, joint);

    const double dt = 0.001;
    auto input = StepInput(dt);
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;

    const auto before = link->FrameDataRelativeToWorld();
    joint->SetVelocityCommand(0, 1.0);
    world->Step(output, state, input);
    const auto after = link->FrameDataRelativeToWorld();

    // The servo gets most of the way to the command in one step.
    EXPECT_GT(after.angularVelocity.z(), 0.5);

    AssertVectorApprox vectorPredicate(1e-6);
    EXPECT_PRED_FORMAT2(vectorPredicate,
                        (after.angularVelocity - before.angularVelocity) / dt,
                        after.angularAcceleration);
    // The link origin is on the joint axis, so it doesn't accelerate.
    EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                        after.linearAcceleration);
    // The joint reports the same acceleration as its child link.
    EXPECT_NEAR(after.angularAcceleration.z(), joint->GetAcceleration(0),
                1e-6);
  }
}

int main(int argc, char *argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  if (!LinkAccelerationTest<LinkAccelerationFeatureList>::init(argc, argv))
    return -1;
  return RUN_ALL_TESTS();
}
