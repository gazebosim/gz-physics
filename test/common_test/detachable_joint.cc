/*
 * Copyright (C) 2022 Open Source Robotics Foundation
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
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Loader.hh>

#include <gz/math/Helpers.hh>
#include <gz/math/eigen3/Conversions.hh>

#include "test/TestLibLoader.hh"
#include "test/Utils.hh"
#include "Worlds.hh"

#include "gz/physics/FrameSemantics.hh"
#include <gz/physics/FindFeatures.hh>
#include <gz/physics/FixedJoint.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/FreeGroup.hh>
#include <gz/physics/FreeJoint.hh>
#include <gz/physics/GetContacts.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/Joint.hh>
#include <gz/physics/RemoveEntities.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/RevoluteJoint.hh>
#include <gz/physics/Shape.hh>
#include <gz/physics/sdf/ConstructModel.hh>
#include <gz/physics/sdf/ConstructWorld.hh>

#include <sdf/Root.hh>

template <class T>
class DetachableJointTest:
  public testing::Test, public gz::physics::TestLibLoader
{
  // Documentation inherited
  public: void SetUp() override
  {
    gz::common::Console::SetVerbosity(4);

    std::cerr << "DetachableJointTest::GetLibToTest() " << DetachableJointTest::GetLibToTest() << '\n';

    loader.LoadLib(DetachableJointTest::GetLibToTest());

    pluginNames = gz::physics::FindFeatures3d<T>::From(loader);
    if (pluginNames.empty())
    {
      std::cerr << "No plugins with required features found in "
                << GetLibToTest() << std::endl;
      GTEST_SKIP();
    }
    for (const std::string &name : this->pluginNames)
    {
      if(this->PhysicsEngineName(name) == "tpe")
      {
        GTEST_SKIP();
      }
    }
  }

  public: std::set<std::string> pluginNames;
  public: gz::plugin::Loader loader;
};

struct DetachableJointFeatureList: gz::physics::FeatureList<
    gz::physics::ForwardStep,
    gz::physics::GetBasicJointProperties,
    gz::physics::GetBasicJointState,
    gz::physics::GetEngineInfo,
    gz::physics::GetJointFromModel,
    gz::physics::GetLinkFromModel,
    gz::physics::GetModelFromWorld,
    gz::physics::LinkFrameSemantics,
    gz::physics::SetBasicJointState,
    gz::physics::AttachFixedJointFeature,
    gz::physics::DetachJointFeature,
    gz::physics::SetJointTransformFromParentFeature,
    gz::physics::sdf::ConstructSdfWorld
> { };

using DetachableJointTestTypes =
  ::testing::Types<DetachableJointFeatureList>;
TYPED_TEST_SUITE(DetachableJointTest,
                 DetachableJointTestTypes);

TYPED_TEST(DetachableJointTest, CorrectAttachmentPoints)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);

    auto engine =
      gz::physics::RequestEngine3d<DetachableJointFeatureList>::From(plugin);
    ASSERT_NE(nullptr, engine);

    sdf::Root root;
    const sdf::Errors errors = root.Load(
      common_test::worlds::kDetachableJointWorld);
    ASSERT_TRUE(errors.empty()) << errors.front();

    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    auto cylinder1 = world->GetModel("cylinder1");
    ASSERT_NE(nullptr, cylinder1);
    auto cylinder1_base_link = cylinder1->GetLink("base_link");
    ASSERT_NE(nullptr, cylinder1_base_link);
    auto cylinder1_link1 = cylinder1->GetLink("link1");
    ASSERT_NE(nullptr, cylinder1_link1);

    auto cylinder2 = world->GetModel("cylinder2");
    ASSERT_NE(nullptr, cylinder2);
    auto cylinder2_link2 = cylinder2->GetLink("link2");
    ASSERT_NE(nullptr, cylinder2_link2);

    // Create a detachable joint
    const auto poseParent =
      cylinder1_link1->FrameDataRelativeToWorld().pose;
    const auto poseChild =
      cylinder2_link2->FrameDataRelativeToWorld().pose;
    const auto poseParentChild = poseParent.inverse() * poseChild;
    auto jointPtrPhys =
      cylinder2_link2->AttachFixedJoint(cylinder1_link1);
    ASSERT_NE(nullptr, jointPtrPhys);
    jointPtrPhys->SetTransformFromParent(poseParentChild);

    {
      // Check initial conditions
      // Cylinder 1 is fixed 0.5m above cylinder 2, which is 1.5m above the
      // ground.
      auto frameDataC1L1 = cylinder1_link1->FrameDataRelativeToWorld();
      auto frameDataC2L2 = cylinder2_link2->FrameDataRelativeToWorld();
      EXPECT_EQ(gz::math::Pose3d(0, 0, 2, 0, 0, 0),
                gz::math::eigen3::convert(frameDataC1L1.pose));
      EXPECT_EQ(gz::math::Pose3d(0, 0, 1.5, 0, 0, 0),
                gz::math::eigen3::convert(frameDataC2L2.pose));
    }

    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;

    for (std::size_t i = 0; i < 1000 ; ++i)
    {
      // step forward and expect lower link to fall
      world->Step(output, state, input);
    }

    {
      // Check final conditions with joint attached
      // If the joint was attached correctly, the top cylinder should be
      // fixed 0.5m above the bottom cylinder, which is resting on the ground.
      auto frameDataC1L1 = cylinder1_link1->FrameDataRelativeToWorld();
      auto frameDataC2L2 = cylinder2_link2->FrameDataRelativeToWorld();
      EXPECT_NEAR(0.55, frameDataC1L1.pose.translation().z(), 1e-2);
      EXPECT_NEAR(0.05, frameDataC2L2.pose.translation().z(), 1e-2);
    }

    // Detach joint and step physics
    jointPtrPhys->Detach();
    for (std::size_t i = 0; i < 1000; ++i)
    {
      world->Step(output, state, input);
    }

    {
      // Check final conditions after joint detached
      // If the joint was detached correctly, the top cylinder should be
      // resting directly on the bottom cylinder, which is resting on the
      // ground.
      auto frameDataC1L1 = cylinder1_link1->FrameDataRelativeToWorld();
      auto frameDataC2L2 = cylinder2_link2->FrameDataRelativeToWorld();
      EXPECT_NEAR(0.15, frameDataC1L1.pose.translation().z(), 1e-2);
      EXPECT_NEAR(0.05, frameDataC2L2.pose.translation().z(), 1e-2);
    }
  }
}

<<<<<<< HEAD
=======
TYPED_TEST(DetachableJointTest, DetachableJointHeavyPayloadWeld)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);

    auto engine =
        gz::physics::RequestEngine3d<TypeParam>::From(plugin);
    ASSERT_NE(nullptr, engine);

    std::string worldStr = R"(
    <sdf version="1.9">
      <world name="weld_test_world">
        <model name="M1">
          <static>true</static>
          <link name="parent_link">
            <inertial>
              <mass>1.0</mass>
              <inertia>
                <ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz>
              </inertia>
            </inertial>
          </link>
        </model>
        <model name="M2">
          <pose>1.0 0 1.0 0 0 0</pose>
          <link name="child_link">
            <inertial>
              <mass>1000.0</mass>
              <inertia>
                <ixx>100.0</ixx><iyy>100.0</iyy><izz>100.0</izz>
              </inertia>
            </inertial>
          </link>
        </model>
      </world>
    </sdf>)";

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(worldStr);
    ASSERT_TRUE(errors.empty()) << errors;

    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    auto model1 = world->GetModel("M1");
    auto model2 = world->GetModel("M2");
    ASSERT_NE(nullptr, model1);
    ASSERT_NE(nullptr, model2);

    auto parentLink = model1->GetLink("parent_link");
    auto childLink = model2->GetLink("child_link");
    ASSERT_NE(nullptr, parentLink);
    ASSERT_NE(nullptr, childLink);

    const auto frameDataParent = parentLink->FrameDataRelativeToWorld();
    const auto frameDataChild = childLink->FrameDataRelativeToWorld();

    const auto poseParent = frameDataParent.pose;
    const auto poseChild = frameDataChild.pose;
    const auto poseParentChild = poseParent.inverse() * poseChild;

    auto fixedJoint = childLink->AttachFixedJoint(parentLink);
    ASSERT_NE(nullptr, fixedJoint);
    fixedJoint->SetTransformFromParent(poseParentChild);

    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;

    // Step 2000 times (2.0 seconds of simulation time)
    for (std::size_t i = 0; i < 2000; ++i)
    {
      world->Step(output, state, input);
    }

    // Verify the relative pose is preserved with a very strict tolerance
    const auto newFrameDataParent = parentLink->FrameDataRelativeToWorld();
    const auto newFrameDataChild = childLink->FrameDataRelativeToWorld();

    const auto newPoseParentChild =
        newFrameDataParent.pose.inverse() * newFrameDataChild.pose;
    const gz::math::Pose3d gzPoseParentChild =
        gz::math::eigen3::convert(poseParentChild);
    const gz::math::Pose3d gzNewPoseParentChild =
        gz::math::eigen3::convert(newPoseParentChild);

    EXPECT_NEAR(gzPoseParentChild.Pos().X(), gzNewPoseParentChild.Pos().X(),
                1e-4);
    EXPECT_NEAR(gzPoseParentChild.Pos().Y(), gzNewPoseParentChild.Pos().Y(),
                1e-4);
    EXPECT_NEAR(gzPoseParentChild.Pos().Z(), gzNewPoseParentChild.Pos().Z(),
                1e-4);
  }
}

/////////////////////////////////////////////////
// Verify that detaching a fixed joint and re-attaching the same child link to
// a different parent link holds the child against gravity.
TYPED_TEST(DetachableJointTest, ReattachToDifferentParent)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);

    auto engine = gz::physics::RequestEngine3d<TypeParam>::From(plugin);
    ASSERT_NE(nullptr, engine);

    const std::string worldStr = R"(
    <sdf version="1.9">
      <world name="reattach_different_parent_world">
        <model name="ground_plane">
          <static>true</static>
          <link name="ground_link">
            <collision name="ground_collision">
              <geometry>
                <plane>
                  <normal>0 0 1</normal>
                  <size>20 20</size>
                </plane>
              </geometry>
            </collision>
          </link>
        </model>
        <model name="parent1">
          <pose>-2 0 0.5 0 0 0</pose>
          <link name="parent1_link">
            <inertial>
              <mass>100.0</mass>
              <inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz></inertia>
            </inertial>
            <collision name="parent1_collision">
              <geometry><box><size>2 2 1</size></box></geometry>
            </collision>
          </link>
        </model>
        <model name="parent2">
          <pose>2 0 0.5 0 0 0</pose>
          <link name="parent2_link">
            <inertial>
              <mass>100.0</mass>
              <inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz></inertia>
            </inertial>
            <collision name="parent2_collision">
              <geometry><box><size>2 2 1</size></box></geometry>
            </collision>
          </link>
        </model>
        <model name="child">
          <pose>0 0 1.5 0 0 0</pose>
          <link name="child_link">
            <inertial>
              <mass>1.0</mass>
              <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>
            </inertial>
            <collision name="child_collision">
              <geometry><sphere><radius>0.1</radius></sphere></geometry>
            </collision>
          </link>
        </model>
      </world>
    </sdf>)";

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(worldStr);
    ASSERT_TRUE(errors.empty()) << errors;

    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    auto parent1 = world->GetModel("parent1")->GetLink("parent1_link");
    auto parent2 = world->GetModel("parent2")->GetLink("parent2_link");
    auto child = world->GetModel("child")->GetLink("child_link");
    ASSERT_TRUE(parent1 && parent2 && child);

    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;

    // 1. Attach child to parent1 and verify it is held against gravity.
    const auto poseP1C =
        parent1->FrameDataRelativeToWorld().pose.inverse() *
        child->FrameDataRelativeToWorld().pose;
    auto joint1 = child->AttachFixedJoint(parent1);
    ASSERT_NE(nullptr, joint1);
    joint1->SetTransformFromParent(poseP1C);

    for (std::size_t i = 0; i < 100; ++i)
      world->Step(output, state, input);

    EXPECT_NEAR(1.5, child->FrameDataRelativeToWorld().pose.translation().z(),
                2e-2);

    // 2. Detach and verify child falls.
    joint1->Detach();
    for (std::size_t i = 0; i < 100; ++i)
      world->Step(output, state, input);

    const auto poseAfterFall = child->FrameDataRelativeToWorld().pose;
    EXPECT_LT(poseAfterFall.translation().z(), 1.47);

    // 3. Re-attach child to a different parent (parent2) and verify it holds
    // instead of continuing to fall under gravity.
    const auto poseP2C =
        parent2->FrameDataRelativeToWorld().pose.inverse() * poseAfterFall;
    auto joint2 = child->AttachFixedJoint(parent2);
    ASSERT_NE(nullptr, joint2);
    joint2->SetTransformFromParent(poseP2C);

    for (std::size_t i = 0; i < 200; ++i)
      world->Step(output, state, input);

    const auto poseFinal = child->FrameDataRelativeToWorld().pose;
    EXPECT_NEAR(poseAfterFall.translation().x(), poseFinal.translation().x(),
                2e-2);
    EXPECT_NEAR(poseAfterFall.translation().y(), poseFinal.translation().y(),
                2e-2);
    EXPECT_NEAR(poseAfterFall.translation().z(), poseFinal.translation().z(),
                2e-2);
  }
}


struct DetachableJointResetFeatureList: gz::physics::FeatureList<
    DetachableJointFeatureList,
    gz::physics::FindFreeGroupFeature,
    gz::physics::SetFreeGroupWorldPose,
    gz::physics::SetFreeGroupWorldVelocity
> { };

template <class T>
using DetachableJointResetTest = DetachableJointTest<T>;

using DetachableJointResetTestTypes =
  ::testing::Types<DetachableJointResetFeatureList>;
TYPED_TEST_SUITE(DetachableJointResetTest,
                 DetachableJointResetTestTypes);
// This test verifies both the reset behavior and different relative pose
// re-attachment of detachable joints.
// The workflow is:
// 1. Attach the joint initially at the default relative pose, step, and
//    detach it.
// 2. Step so that the child link falls.
// 3. Reset the simulation: Move the child model back to its original pose and
//    velocities, and re-attach the joint at the default relative pose.
//    Verify stability.
// 4. Detach again, manually move the child model to a different relative
//    pose (offset Z = -0.8), and re-attach the joint at this new relative
//    pose. Verify the constraint is correctly enforced at the new pose.
TYPED_TEST(DetachableJointResetTest, DetachableJointResetAndReattach)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);

    auto engine =
      gz::physics::RequestEngine3d<TypeParam>::From(plugin);
    ASSERT_NE(nullptr, engine);

    sdf::Root root;
    const sdf::Errors errors = root.Load(
      common_test::worlds::kDetachableJointWorld);
    ASSERT_TRUE(errors.empty()) << errors.front();

    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    auto cylinder1 = world->GetModel("cylinder1");
    ASSERT_NE(nullptr, cylinder1);
    auto cylinder1Link1 = cylinder1->GetLink("link1");

    auto cylinder2 = world->GetModel("cylinder2");
    ASSERT_NE(nullptr, cylinder2);
    auto cylinder2Link2 = cylinder2->GetLink("link2");

    // 1. Initial attachment
    const auto poseParent =
      cylinder1Link1->FrameDataRelativeToWorld().pose;
    const auto poseChild =
      cylinder2Link2->FrameDataRelativeToWorld().pose;
    const auto poseParentChild = poseParent.inverse() * poseChild;
    auto jointPtrPhys =
      cylinder2Link2->AttachFixedJoint(cylinder1Link1);
    ASSERT_NE(nullptr, jointPtrPhys);
    jointPtrPhys->SetTransformFromParent(poseParentChild);

    // Step 100 times
    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;
    for (std::size_t i = 0; i < 100; ++i)
      world->Step(output, state, input);

    // 2. Detach joint
    jointPtrPhys->Detach();

    // Step 100 times (cylinder 2 falls)
    for (std::size_t i = 0; i < 100; ++i)
      world->Step(output, state, input);

    // Verify cylinder 2 has fallen
    auto frameDataC2L2AfterFall =
        cylinder2Link2->FrameDataRelativeToWorld();
    EXPECT_LT(frameDataC2L2AfterFall.pose.translation().z(), 1.4);

    // 3. Reset Simulation Poses & Velocities
    // Reset cylinder 2 pose back to initial pose (z = 1.5) and velocities to 0
    auto freeGroupC2 = cylinder2->FindFreeGroup();
    ASSERT_NE(nullptr, freeGroupC2);
    freeGroupC2->SetWorldPose(poseChild);
    freeGroupC2->SetWorldLinearVelocity(Eigen::Vector3d::Zero());
    freeGroupC2->SetWorldAngularVelocity(Eigen::Vector3d::Zero());

    // Reset cylinder 1 base prismatic joint position and velocity to 0
    auto baseJoint = cylinder1->GetJoint("base_joint");
    ASSERT_NE(nullptr, baseJoint);
    baseJoint->SetPosition(0, 0.0);
    baseJoint->SetVelocity(0, 0.0);

    // Verify cylinder 2 pose has been updated in the physics engine
    auto frameDataC2L2AfterReset =
        cylinder2Link2->FrameDataRelativeToWorld();
    EXPECT_NEAR(1.5, frameDataC2L2AfterReset.pose.translation().z(), 1e-4);

    // 4. Re-attach joint at initial relative pose
    auto jointPtrPhysNew =
      cylinder2Link2->AttachFixedJoint(cylinder1Link1);
    ASSERT_NE(nullptr, jointPtrPhysNew);
    jointPtrPhysNew->SetTransformFromParent(poseParentChild);

    // Step simulation after reset. We expect reasonable velocities & stability
    for (std::size_t i = 0; i < 10; ++i)
    {
      world->Step(output, state, input);
      auto frameDataC1 = cylinder1Link1->FrameDataRelativeToWorld();
      auto frameDataC2 = cylinder2Link2->FrameDataRelativeToWorld();
      EXPECT_LT(frameDataC1.linearVelocity.norm(), 1.0);
      EXPECT_LT(frameDataC2.linearVelocity.norm(), 1.0);
    }

    // 5. Detach and re-attach at a different pose
    jointPtrPhysNew->Detach();

    // Move cylinder 2 to a new offset (different relative pose)
    // Initial z offset was -0.5. Let's make it -0.8 (z = 1.2)
    Eigen::Isometry3d poseChildNew = poseChild;
    poseChildNew.translation().z() = 1.2;
    const auto poseParentChildNew = poseParent.inverse() * poseChildNew;

    freeGroupC2->SetWorldPose(poseChildNew);
    freeGroupC2->SetWorldLinearVelocity(Eigen::Vector3d::Zero());
    freeGroupC2->SetWorldAngularVelocity(Eigen::Vector3d::Zero());

    // Re-attach joint at NEW relative pose
    auto jointPtrPhysDifferentPose =
      cylinder2Link2->AttachFixedJoint(cylinder1Link1);
    ASSERT_NE(nullptr, jointPtrPhysDifferentPose);
    jointPtrPhysDifferentPose->SetTransformFromParent(poseParentChildNew);

    // Step 10 times to let simulation stabilize
    for (std::size_t i = 0; i < 10; ++i)
      world->Step(output, state, input);

    // Verify cylinder 2 is held at the new relative pose (offset z = -0.8)
    auto frameDataC1Final = cylinder1Link1->FrameDataRelativeToWorld();
    auto frameDataC2Final = cylinder2Link2->FrameDataRelativeToWorld();
    double currentZOffset = frameDataC2Final.pose.translation().z() -
        frameDataC1Final.pose.translation().z();
    EXPECT_NEAR(-0.8, currentZOffset, 1e-3);
  }
}

>>>>>>> d0e367f (Add common test for reattaching detachable joint to a different parent (#1220))
struct DetachableJointRemoveModelFeatureList: gz::physics::FeatureList<
    DetachableJointFeatureList,
    gz::physics::GetNestedModelFromModel,
    gz::physics::RemoveModelFromWorld
> { };

template <class T>
class DetachableJointRemoveModelTest : public DetachableJointTest<T>
{
  using FeaturePolicy3d = gz::physics::FeaturePolicy3d;

  /// \brief Construct the first world of an SDF string.
  /// \param[in] _pluginName Name of the physics plugin to use.
  /// \param[in] _sdf SDF string with the world.
  /// \param[out] _engine The engine.
  /// \param[out] _world The constructed world.
  public: void ConstructWorld(
              const std::string &_pluginName,
              const std::string &_sdf,
              gz::physics::EnginePtr<FeaturePolicy3d, T> &_engine,
              gz::physics::WorldPtr<FeaturePolicy3d, T> &_world)
  {
    std::cout << "Testing plugin: " << _pluginName << std::endl;
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(_pluginName);

    _engine = gz::physics::RequestEngine3d<T>::From(plugin);
    ASSERT_NE(nullptr, _engine);

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(_sdf);
    ASSERT_TRUE(errors.empty()) << errors;

    _world = _engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, _world);
  }

  /// \brief Step a world a number of times.
  /// \param[in] _world The world to step.
  /// \param[in] _steps Number of steps.
  public: static void Step(gz::physics::WorldPtr<FeaturePolicy3d, T> &_world,
                           std::size_t _steps)
  {
    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;
    for (std::size_t i = 0; i < _steps; ++i)
      _world->Step(output, state, input);
  }
};

using DetachableJointRemoveModelTestTypes =
  ::testing::Types<DetachableJointRemoveModelFeatureList>;
TYPED_TEST_SUITE(DetachableJointRemoveModelTest,
                 DetachableJointRemoveModelTestTypes);

/////////////////////////////////////////////////
// A model named _name at height _z with one box link named _linkName.
// _extra is added inside the model, e.g. a nested model.
static std::string removeModelSdf(const std::string &_name,
    const std::string &_linkName, double _z, bool _static,
    const std::string &_extra = "")
{
  return std::string("<model name='") + _name + "'>"
    "<static>" + (_static ? "true" : "false") + "</static>"
    "<pose>0 0 " + std::to_string(_z) + " 0 0 0</pose>"
    "<link name='" + _linkName + "'>"
    "  <inertial><mass>1.0</mass>"
    "    <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>"
    "  </inertial>"
    "  <collision name='collision'>"
    "    <geometry><box><size>0.2 0.2 0.2</size></box></geometry>"
    "  </collision>"
    "</link>" + _extra +
    "</model>";
}

/////////////////////////////////////////////////
// Model "parent" at z = 3 and model "child" at z = 2. _staticModel names the
// one that is static. If _nestedParent is true, model "parent" also has a
// nested model "nested" with a link "nested_link" at the same pose.
static std::string removeModelWorld(const std::string &_staticModel,
    bool _nestedParent = false)
{
  const std::string nested = _nestedParent ?
      removeModelSdf("nested", "nested_link", 0.0,
          _staticModel == "parent") : "";
  return "<sdf version='1.9'><world name='remove_model_world'>" +
      removeModelSdf("parent", "link", 3.0, _staticModel == "parent",
          nested) +
      removeModelSdf("child", "link", 2.0, _staticModel == "child") +
      "</world></sdf>";
}

struct DetachableJointContactFeatures : gz::physics::FeatureList<
    DetachableJointRemoveModelFeatureList,
    gz::physics::FindFreeGroupFeature,
    gz::physics::SetFreeGroupWorldPose,
    gz::physics::GetContactsFromLastStepFeature,
    gz::physics::GetNestedModelFromModel
> {};

template <class T>
using DetachableJointContactTest = DetachableJointRemoveModelTest<T>;
using DetachableJointContactTypes =
    ::testing::Types<DetachableJointContactFeatures>;
TYPED_TEST_SUITE(DetachableJointContactTest, DetachableJointContactTypes);

/////////////////////////////////////////////////
// Which link of the child model is attached to the parent. The finger always
// touches the root link of the child model.
enum class AttachedLink
{
  // The root link, which is also the link that the finger touches
  kRoot,
  // Another link of the child model
  kOther,
  // A link of a model nested in the child model
  kNested,
  // A link of a separate model, which holds the child model through a chain of
  // two more fixed joints
  kSeparate
};

/////////////////////////////////////////////////
// Turn a parent and child that are attached by a fixed joint while a finger
// touches the child, then detach the joint and check the contact normals.
template <class Test, class T>
void testContactNormalsAfterDetach(Test *_test, AttachedLink _attachedLink)
{
  for (const std::string &name : _test->pluginNames)
  {
    CHECK_SUPPORTED_ENGINE(name, "bullet-featherstone")

    // The attached link is offset along Y, so that it only moves with the
    // touched link and is not in contact with anything itself.
    const std::string attachedLink =
        "<link name='attached'>" +
        std::string(_attachedLink == AttachedLink::kOther ?
            "<pose>0 0.5 0 0 0 0</pose>" : "") +
        "  <inertial><mass>1.0</mass>"
        "    <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>"
        "  </inertial>"
        "  <collision name='collision'>"
        "    <geometry><box><size>0.2 0.2 0.2</size></box></geometry>"
        "  </collision>"
        "</link>";
    std::string extra;
    if (_attachedLink == AttachedLink::kOther)
    {
      extra = attachedLink +
          "<joint name='fixed' type='fixed'>"
          "  <parent>link</parent><child>attached</child>"
          "</joint>";
    }
    else if (_attachedLink == AttachedLink::kNested)
    {
      extra = "<model name='nested'><pose>0 0.5 0 0 0 0</pose>" +
          attachedLink + "</model>"
          "<joint name='fixed' type='fixed'>"
          "  <parent>link</parent><child>nested::attached</child>"
          "</joint>";
    }
    std::string separate;
    if (_attachedLink == AttachedLink::kSeparate)
    {
      separate = "<model name='middle'><pose>0 0.5 0 0 0 0</pose>" +
          attachedLink + "</model>"
          "<model name='separate'><pose>0 1 0 0 0 0</pose>" +
          attachedLink + "</model>";
    }

    // The 0.2 m child and finger boxes overlap by 0.1 mm along Z.
    // The finger is separate because the fixed joint disables collisions
    // between the parent and child.
    const std::string sdf =
        "<sdf version='1.9'><world name='release'><gravity>0 0 0</gravity>" +
        removeModelSdf("parent", "link", 0.4, false) +
        removeModelSdf("child", "link", 0, false, extra) +
        removeModelSdf("finger", "link", -0.1999, false) + separate +
        "</world></sdf>";
    gz::physics::EnginePtr<gz::physics::FeaturePolicy3d, T> engine;
    gz::physics::WorldPtr<gz::physics::FeaturePolicy3d, T> world;
    ASSERT_NO_FATAL_FAILURE(_test->ConstructWorld(name, sdf, engine, world));

    // The order of the colliders determines the sign of the normal.
    const auto checkNormals = [&](const Eigen::Vector3d &_axis)
    {
      const auto contacts = world->GetContactsFromLastStep();
      ASSERT_FALSE(contacts.empty());
      for (const auto &contact : contacts)
      {
        const auto *data = contact.template Query<
            typename gz::physics::World3d<T>::ExtraContactData>();
        ASSERT_NE(nullptr, data);
        EXPECT_GT(std::abs(data->normal.dot(_axis)), 0.99);
      }
    };

    auto parent = world->GetModel("parent");
    auto childModel = world->GetModel("child");
    ASSERT_NE(nullptr, childModel);
    auto child = childModel->GetLink(
        _attachedLink == AttachedLink::kOther ? "attached" : "link");
    if (_attachedLink == AttachedLink::kNested)
    {
      auto nested = childModel->GetNestedModel("nested");
      ASSERT_NE(nullptr, nested);
      child = nested->GetLink("attached");
    }
    double attachedY = _attachedLink == AttachedLink::kRoot ? 0 : 0.5;
    if (_attachedLink == AttachedLink::kSeparate)
    {
      auto middle = world->GetModel("middle")->GetLink("attached");
      auto separateLink = world->GetModel("separate")->GetLink("attached");
      const Eigen::Isometry3d offset(Eigen::Translation3d(0, -0.5, 0));
      auto middleJoint = middle->AttachFixedJoint(separateLink);
      ASSERT_NE(nullptr, middleJoint);
      middleJoint->SetTransformFromParent(offset);
      auto childJoint = child->AttachFixedJoint(middle);
      ASSERT_NE(nullptr, childJoint);
      childJoint->SetTransformFromParent(offset);
      child = separateLink;
      attachedY = 1;
    }
    ASSERT_NE(nullptr, child);
    auto finger = world->GetModel("finger")->FindFreeGroup();
    ASSERT_NE(nullptr, finger);
    auto group = parent->FindFreeGroup();
    ASSERT_NE(nullptr, group);
    auto joint = child->AttachFixedJoint(parent->GetLink("link"));
    ASSERT_NE(nullptr, joint);
    joint->SetTransformFromParent(
        Eigen::Isometry3d(Eigen::Translation3d(0, attachedY, -0.4)));
    _test->Step(world, 1);
    ASSERT_NO_FATAL_FAILURE(checkNormals(Eigen::Vector3d::UnitZ()));

    // Turn the assembly from Z to X. Step once to propagate the parent's
    // pose to the attached child's collider before moving the finger.
    const Eigen::AngleAxisd turn(GZ_PI_2, Eigen::Vector3d::UnitY());
    group->SetWorldPose(Eigen::Translation3d(0.4, 0, 0) * turn);
    _test->Step(world, 1);

    // Tilt the finger slightly so only one edge touches. The other edge
    // can retain cached contacts with the original Z normals.
    finger->SetWorldPose(Eigen::Translation3d(-0.2, 0, 0) *
        Eigen::AngleAxisd(GZ_PI_2 + 0.01, Eigen::Vector3d::UnitY()));
    _test->Step(world, 1);
    joint->Detach();
    _test->Step(world, 1);

    checkNormals(Eigen::Vector3d::UnitX());
  }
}

/////////////////////////////////////////////////
TYPED_TEST(DetachableJointContactTest, ContactNormalsAfterDetach)
{
  testContactNormalsAfterDetach<TestFixture, TypeParam>(
      this, AttachedLink::kRoot);
}

/////////////////////////////////////////////////
TYPED_TEST(DetachableJointContactTest, ContactNormalsAfterDetachOtherLink)
{
  testContactNormalsAfterDetach<TestFixture, TypeParam>(
      this, AttachedLink::kOther);
}

/////////////////////////////////////////////////
TYPED_TEST(DetachableJointContactTest, ContactNormalsAfterDetachNestedLink)
{
  testContactNormalsAfterDetach<TestFixture, TypeParam>(
      this, AttachedLink::kNested);
}

/////////////////////////////////////////////////
TYPED_TEST(DetachableJointContactTest, ContactNormalsAfterDetachSeparateModel)
{
  testContactNormalsAfterDetach<TestFixture, TypeParam>(
      this, AttachedLink::kSeparate);
}

// Number of steps (1 ms each) to hold the joint before removing a model.
// Bullet puts a body to sleep after it has been at rest for 2 s, so this
// also checks that the body is woken up when the constraint is removed.
static constexpr std::size_t kHoldSteps = 4000;

/////////////////////////////////////////////////
// Removing the static parent model of a detachable joint should remove the
// fixed constraint, so the dynamic child falls. Detaching the joint
// afterwards should do nothing.
TYPED_TEST(DetachableJointRemoveModelTest, RemoveParentModel)
{
  for (const std::string &name : this->pluginNames)
  {
    // Only bullet-featherstone is checked for now. dartsim keeps the child
    // in place when the parent model is removed, and does not hold a
    // dynamic parent with a static child.
    CHECK_SUPPORTED_ENGINE(name, "bullet-featherstone")

    gz::physics::EnginePtr<gz::physics::FeaturePolicy3d, TypeParam> engine;
    gz::physics::WorldPtr<gz::physics::FeaturePolicy3d, TypeParam> world;
    ASSERT_NO_FATAL_FAILURE(this->ConstructWorld(
        name, removeModelWorld("parent"), engine, world));

    auto parentLink = world->GetModel("parent")->GetLink("link");
    auto childLink = world->GetModel("child")->GetLink("link");
    ASSERT_NE(nullptr, parentLink);
    ASSERT_NE(nullptr, childLink);

    auto fixedJoint = childLink->AttachFixedJoint(parentLink);
    ASSERT_NE(nullptr, fixedJoint);
    fixedJoint->SetTransformFromParent(
        parentLink->FrameDataRelativeToWorld().pose.inverse() *
        childLink->FrameDataRelativeToWorld().pose);

    this->Step(world, kHoldSteps);

    // The child is held by the static parent
    EXPECT_NEAR(2.0,
        childLink->FrameDataRelativeToWorld().pose.translation().z(), 1e-3);

    EXPECT_TRUE(world->RemoveModel("parent"));
    EXPECT_EQ(nullptr, world->GetModel("parent"));

    this->Step(world, 100);

    // The child falls once the parent is gone (about 5 cm in 0.1 s)
    EXPECT_LT(childLink->FrameDataRelativeToWorld().pose.translation().z(),
        1.99);

    // Detaching the joint of a removed parent should not throw
    EXPECT_NO_THROW(fixedJoint->Detach());
    this->Step(world, 10);
  }
}

/////////////////////////////////////////////////
// Removing the static child model of a detachable joint should remove the
// fixed constraint, so the dynamic parent falls.
TYPED_TEST(DetachableJointRemoveModelTest, RemoveChildModel)
{
  for (const std::string &name : this->pluginNames)
  {
    // See RemoveParentModel
    CHECK_SUPPORTED_ENGINE(name, "bullet-featherstone")

    gz::physics::EnginePtr<gz::physics::FeaturePolicy3d, TypeParam> engine;
    gz::physics::WorldPtr<gz::physics::FeaturePolicy3d, TypeParam> world;
    ASSERT_NO_FATAL_FAILURE(this->ConstructWorld(
        name, removeModelWorld("child"), engine, world));

    auto parentLink = world->GetModel("parent")->GetLink("link");
    auto childLink = world->GetModel("child")->GetLink("link");
    ASSERT_NE(nullptr, parentLink);
    ASSERT_NE(nullptr, childLink);

    auto fixedJoint = childLink->AttachFixedJoint(parentLink);
    ASSERT_NE(nullptr, fixedJoint);
    fixedJoint->SetTransformFromParent(
        parentLink->FrameDataRelativeToWorld().pose.inverse() *
        childLink->FrameDataRelativeToWorld().pose);

    this->Step(world, kHoldSteps);

    // The parent is held by the static child
    EXPECT_NEAR(3.0,
        parentLink->FrameDataRelativeToWorld().pose.translation().z(), 1e-3);

    EXPECT_TRUE(world->RemoveModel("child"));
    EXPECT_EQ(nullptr, world->GetModel("child"));

    this->Step(world, 100);

    // The parent falls once the child is gone (about 5 cm in 0.1 s)
    EXPECT_LT(parentLink->FrameDataRelativeToWorld().pose.translation().z(),
        2.99);
  }
}

/////////////////////////////////////////////////
// Same as RemoveParentModel, but the parent link is in a nested model of
// the removed model.
TYPED_TEST(DetachableJointRemoveModelTest, RemoveNestedParentModel)
{
  for (const std::string &name : this->pluginNames)
  {
    // See RemoveParentModel
    CHECK_SUPPORTED_ENGINE(name, "bullet-featherstone")

    gz::physics::EnginePtr<gz::physics::FeaturePolicy3d, TypeParam> engine;
    gz::physics::WorldPtr<gz::physics::FeaturePolicy3d, TypeParam> world;
    ASSERT_NO_FATAL_FAILURE(this->ConstructWorld(
        name, removeModelWorld("parent", true), engine, world));

    auto nestedModel = world->GetModel("parent")->GetNestedModel("nested");
    ASSERT_NE(nullptr, nestedModel);
    auto parentLink = nestedModel->GetLink("nested_link");
    auto childLink = world->GetModel("child")->GetLink("link");
    ASSERT_NE(nullptr, parentLink);
    ASSERT_NE(nullptr, childLink);

    auto fixedJoint = childLink->AttachFixedJoint(parentLink);
    ASSERT_NE(nullptr, fixedJoint);
    fixedJoint->SetTransformFromParent(
        parentLink->FrameDataRelativeToWorld().pose.inverse() *
        childLink->FrameDataRelativeToWorld().pose);

    this->Step(world, 100);

    // The child is held by the static nested parent
    EXPECT_NEAR(2.0,
        childLink->FrameDataRelativeToWorld().pose.translation().z(), 1e-3);

    EXPECT_TRUE(world->RemoveModel("parent"));
    EXPECT_EQ(nullptr, world->GetModel("parent"));

    this->Step(world, 100);

    // The child falls once the parent is gone
    EXPECT_LT(childLink->FrameDataRelativeToWorld().pose.translation().z(),
        1.99);

    EXPECT_NO_THROW(fixedJoint->Detach());
    this->Step(world, 10);
  }
}

/////////////////////////////////////////////////
// Attach and detach a joint between the same two models a few times, then
// attach once more and remove the static parent model. Each joint should
// hold the child while attached. Removing the parent should drop the last
// joint, and detaching the old joints afterwards should do nothing.
TYPED_TEST(DetachableJointRemoveModelTest, RepeatedAttachDetachRemoveModel)
{
  for (const std::string &name : this->pluginNames)
  {
    // See RemoveParentModel
    CHECK_SUPPORTED_ENGINE(name, "bullet-featherstone")

    gz::physics::EnginePtr<gz::physics::FeaturePolicy3d, TypeParam> engine;
    gz::physics::WorldPtr<gz::physics::FeaturePolicy3d, TypeParam> world;
    ASSERT_NO_FATAL_FAILURE(this->ConstructWorld(
        name, removeModelWorld("parent"), engine, world));

    auto parentLink = world->GetModel("parent")->GetLink("link");
    auto childLink = world->GetModel("child")->GetLink("link");
    ASSERT_NE(nullptr, parentLink);
    ASSERT_NE(nullptr, childLink);

    auto childZ = [&childLink]()
    {
      return childLink->FrameDataRelativeToWorld().pose.translation().z();
    };

    auto attach = [&parentLink, &childLink]()
    {
      auto joint = childLink->AttachFixedJoint(parentLink);
      if (joint)
      {
        joint->SetTransformFromParent(
            parentLink->FrameDataRelativeToWorld().pose.inverse() *
            childLink->FrameDataRelativeToWorld().pose);
      }
      return joint;
    };

    std::vector<decltype(attach())> oldJoints;
    for (int i = 0; i < 3; ++i)
    {
      auto fixedJoint = attach();
      ASSERT_NE(nullptr, fixedJoint);

      // The child is held by the static parent
      const double heldZ = childZ();
      this->Step(world, 100);
      EXPECT_NEAR(heldZ, childZ(), 1e-3) << "cycle " << i;

      // Detach without stepping so that the child is still at rest when the
      // next joint is attached
      fixedJoint->Detach();
      oldJoints.push_back(fixedJoint);
    }

    auto fixedJoint = attach();
    ASSERT_NE(nullptr, fixedJoint);
    const double heldZ = childZ();
    this->Step(world, 100);
    EXPECT_NEAR(heldZ, childZ(), 1e-3);

    EXPECT_TRUE(world->RemoveModel("parent"));
    EXPECT_EQ(nullptr, world->GetModel("parent"));
    ASSERT_NE(nullptr, world->GetModel("child"));

    this->Step(world, 100);

    // The child falls once the parent is gone
    EXPECT_LT(childZ(), heldZ - 0.01);

    // Detaching the old joints and the last one again should not throw
    for (auto &oldJoint : oldJoints)
      EXPECT_NO_THROW(oldJoint->Detach());
    EXPECT_NO_THROW(fixedJoint->Detach());
    this->Step(world, 10);

    // The child can still be removed
    EXPECT_TRUE(world->RemoveModel("child"));
    EXPECT_EQ(nullptr, world->GetModel("child"));
    this->Step(world, 10);
  }
}

int main(int argc, char *argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  if (!DetachableJointTest<DetachableJointFeatureList>::init(
       argc, argv))
    return -1;
  return RUN_ALL_TESTS();
}
