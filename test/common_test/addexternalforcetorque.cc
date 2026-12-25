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

#include <gz/common/Console.hh>
#include <gz/plugin/Loader.hh>

#include <gz/math/Pose3.hh>
#include <gz/math/MassMatrix3.hh>
#include <gz/math/Vector3.hh>
#include <gz/math/eigen3/Conversions.hh>

#include "test/TestLibLoader.hh"
#include "test/Utils.hh"
#include "Worlds.hh"

#include <gz/physics/FindFeatures.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/FrameSemantics.hh>
#include <gz/physics/GetBoundingBox.hh>
#include <gz/physics/Joint.hh>
#include <gz/physics/Link.hh>
#include <gz/physics/World.hh>
#include <gz/physics/sdf/ConstructWorld.hh>
#include <gz/physics/sdf/ConstructModel.hh>
#include <gz/physics/sdf/ConstructLink.hh>

#include <sdf/Collision.hh>
#include <sdf/Geometry.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/Sphere.hh>

template <class T>
class LinkFeaturesTest:
  public testing::Test, public gz::physics::TestLibLoader
{
  // Documentation inherited
  public: void SetUp() override
  {
    gz::common::Console::SetVerbosity(4);

    loader.LoadLib(LinkFeaturesTest::GetLibToTest());

    // TODO(ahcorde): We should also run the 3f, 2d, and 2f variants of
    // FindFeatures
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

using AssertVectorApprox = gz::physics::test::AssertVectorApprox;

struct LinkFeaturesList : gz::physics::FeatureList<
    gz::physics::AddLinkExternalForceTorque,
    gz::physics::ForwardStep,
    gz::physics::GetBasicJointState,
    gz::physics::Gravity,
    gz::physics::SetBasicJointState,
    gz::physics::sdf::ConstructSdfWorld,
    gz::physics::sdf::ConstructSdfModel,
    gz::physics::GetJointFromModel,
    gz::physics::GetLinkFromModel,
    gz::physics::GetModelFromWorld,
    gz::physics::LinkFrameSemantics
> { };

using LinkFeaturesTestTypes =
  ::testing::Types<LinkFeaturesList>;
TYPED_TEST_SUITE(LinkFeaturesTest,
                 LinkFeaturesTestTypes,);

TYPED_TEST(LinkFeaturesTest, JointSetCommand)
{
  for (const std::string &name : this->pluginNames)
  {
    std::cout << "Testing plugin: " << name << std::endl;
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);

    auto engine = gz::physics::RequestEngine3d<LinkFeaturesList>::From(plugin);
    ASSERT_NE(nullptr, engine);

    sdf::Root root;
    const sdf::Errors errors = root.Load(common_test::worlds::kSphereSdf);
    ASSERT_TRUE(errors.empty()) << errors.front();

    const std::string modelName{"sphere"};
    const std::string linkName{"sphere_link"};

    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    EXPECT_NE(nullptr, world);

    world->SetGravity(Eigen::Vector3d::Zero());
    AssertVectorApprox vectorPredicateGravity(1e-10);
    EXPECT_PRED_FORMAT2(vectorPredicateGravity, Eigen::Vector3d::Zero(),
      world->GetGravity());

    auto model = world->GetModel(modelName);
    ASSERT_NE(nullptr, model);

    auto link = model->GetLink(linkName);
    ASSERT_NE(nullptr, link);

    const double mass = 1.0;
    gz::math::MassMatrix3d massMatrix{
      mass,
      gz::math::Vector3d{0.4, 0.4, 0.4},
      gz::math::Vector3d::Zero};

    gz::physics::ForwardStep::Input input;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;

    AssertVectorApprox vectorPredicate(1e-4);

    // Check that link is at rest
    {
      const auto frameData = link->FrameDataRelativeToWorld();

      EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                          frameData.linearVelocity);
      EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                          frameData.angularVelocity);
      EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                          frameData.linearAcceleration);
      EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                          frameData.angularAcceleration);
    }

    // The moment of inertia of the sphere is a multiple of the identity matrix.
    // This means that the moi is invariant to rotation so we can use this matrix
    // without converting it to the world frame.
    Eigen::Matrix3d moi = gz::math::eigen3::convert(massMatrix.Moi());

    // world->Step(output, state, input);

    // Apply forces in the world frame at zero offset
    // API: AddExternalForce(relForce, relPosition)
    // API: AddExternalTorque(relTorque)

    const Eigen::Vector3d cmdForce{1, -1, 0};
    link->AddExternalForce(
        gz::physics::RelativeForce3d(gz::physics::FrameID::World(), cmdForce),
        gz::physics::RelativePosition3d(*link, Eigen::Vector3d::Zero()));

    const Eigen::Vector3d cmdTorque{0, 0, 0.1 * GZ_PI};
    link->AddExternalTorque(
        gz::physics::RelativeTorque3d(gz::physics::FrameID::World(), cmdTorque));


    auto initialFrameData = link->FrameDataRelativeToWorld();

    world->Step(output, state, input);

    {
      const auto frameData = link->FrameDataRelativeToWorld();

      auto accelLinear = (frameData.linearVelocity - initialFrameData.linearVelocity) * 1000;
      auto accelAngular = (frameData.angularVelocity - initialFrameData.angularVelocity) * 1000;

      EXPECT_PRED_FORMAT2(vectorPredicate, cmdForce,
                          mass * (accelLinear));

      // The moment of inertia of the sphere is a multiple of the identity matrix.
      // Hence the gyroscopic coupling terms are zero
      EXPECT_PRED_FORMAT2(vectorPredicate, cmdTorque,
                          moi * accelAngular);
    }

    initialFrameData = link->FrameDataRelativeToWorld();

    world->Step(output, state, input);

    // Check that the forces and torques are reset
    {
      const auto frameData = link->FrameDataRelativeToWorld();

      auto accelLinear = (frameData.linearVelocity - initialFrameData.linearVelocity) * 1000;
      auto accelAngular = (frameData.angularVelocity - initialFrameData.angularVelocity) * 1000;

      EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                          accelLinear);

      EXPECT_PRED_FORMAT2(vectorPredicate, Eigen::Vector3d::Zero(),
                          accelAngular);
    }

    // Apply forces in the local frame
    // The sphere is rotated by pi in the +z so the local x and y axes are in
    // the -x and -y of the world frame respectively
    initialFrameData = link->FrameDataRelativeToWorld();

    const Eigen::Vector3d cmdLocalForce{1, -1, 0};
    link->AddExternalForce(
        gz::physics::RelativeForce3d(*link, cmdLocalForce),
        gz::physics::RelativePosition3d(*link, Eigen::Vector3d::Zero()));

    const Eigen::Vector3d cmdLocalTorque{0.1 * GZ_PI, 0, 0};
    link->AddExternalTorque(gz::physics::RelativeTorque3d(*link, cmdLocalTorque));

    world->Step(output, state, input);

    {
      const Eigen::Vector3d expectedForce =
          Eigen::AngleAxisd(GZ_PI, Eigen::Vector3d::UnitZ()) * cmdLocalForce;

      const Eigen::Vector3d expectedTorque =
          Eigen::AngleAxisd(GZ_PI, Eigen::Vector3d::UnitZ()) * cmdLocalTorque;

      const auto frameData = link->FrameDataRelativeToWorld();

      auto accelLinear =
          (frameData.linearVelocity - initialFrameData.linearVelocity) * 1000;
      auto accelAngular =
          (frameData.angularVelocity - initialFrameData.angularVelocity) * 1000;

      EXPECT_PRED_FORMAT2(vectorPredicate, expectedForce,
                          mass * (accelLinear));

      // The moment of inertia of the sphere is a multiple of the identity
      // matrix. Hence the gyroscopic coupling terms are zero
      EXPECT_PRED_FORMAT2(vectorPredicate, expectedTorque,
                          moi * accelAngular);
    }

    // Test the other AddExternalForce and AddExternalTorque APIs
    // API: AddExternalForce(force)
    // API: AddExternalTorque(torque)
    link->AddExternalForce(cmdForce);
    link->AddExternalTorque(cmdTorque);

    initialFrameData = link->FrameDataRelativeToWorld();

    world->Step(output, state, input);

    {
      const auto frameData = link->FrameDataRelativeToWorld();

      auto accelLinear = (frameData.linearVelocity - initialFrameData.linearVelocity) * 1000;
      auto accelAngular = (frameData.angularVelocity - initialFrameData.angularVelocity) * 1000;

      EXPECT_PRED_FORMAT2(vectorPredicate, cmdForce,
                          mass * (accelLinear));

      // The moment of inertia of the sphere is a multiple of the identity matrix.
      // Hence the gyroscopic coupling terms are zero
      EXPECT_PRED_FORMAT2(vectorPredicate, cmdTorque,
                          moi * accelAngular);
    }

    // Apply the force at an offset
    // API: AddExternalForce(relForce, relPosition)
    Eigen::Vector3d offset{0.1, 0.2, 0.3};
    link->AddExternalForce(gz::physics::RelativeForce3d(*link, cmdLocalForce),
                           gz::physics::RelativePosition3d(*link, offset));

    initialFrameData = link->FrameDataRelativeToWorld();

    world->Step(output, state, input);

    {
      const auto frameData = link->FrameDataRelativeToWorld();

      auto accelLinear = (frameData.linearVelocity - initialFrameData.linearVelocity) * 1000;
      auto accelAngular = (frameData.angularVelocity - initialFrameData.angularVelocity) * 1000;

      EXPECT_PRED_FORMAT2(vectorPredicate,
                          frameData.pose.linear() * cmdLocalForce,
                          mass * (accelLinear));

      // The moment of inertia of the sphere is a multiple of the identity matrix.
      // Hence the gyroscopic coupling terms are zero
      EXPECT_PRED_FORMAT2(vectorPredicate,
                          frameData.pose.linear() * offset.cross(cmdLocalForce),
                          moi * accelAngular);
    }

    // Apply force at an offset using the more convenient API
    // API: AddExternalForce(force, frame, position)
    link->AddExternalForce(cmdLocalForce, *link, offset);

    initialFrameData = link->FrameDataRelativeToWorld();

    world->Step(output, state, input);

    {
      const auto frameData = link->FrameDataRelativeToWorld();

      auto accelLinear = (frameData.linearVelocity - initialFrameData.linearVelocity) * 1000;
      auto accelAngular = (frameData.angularVelocity - initialFrameData.angularVelocity) * 1000;

      EXPECT_PRED_FORMAT2(vectorPredicate,
                          frameData.pose.linear() * cmdLocalForce,
                          mass * (accelLinear));

      // The moment of inertia of the sphere is a multiple of the identity matrix.
      // Hence the gyroscopic coupling terms are zero
      EXPECT_PRED_FORMAT2(vectorPredicate,
                          frameData.pose.linear() * offset.cross(cmdLocalForce),
                          moi * accelAngular);
    }

  }
}

TYPED_TEST(LinkFeaturesTest, RotatedLinkAndInertialExternalTorque)
{
  const std::string worldStr = R"(
    <sdf version="1.8">
      <world name="rotated_torque_world">
        <gravity>0 0 0</gravity>
        <model name="rotated_link">
          <pose>0 0 0 0 0 1.5707963267948966</pose>
          <link name="link">
            <inertial>
              <mass>1.0</mass>
              <inertia>
                <ixx>0.4</ixx><iyy>0.4</iyy><izz>0.4</izz>
              </inertia>
            </inertial>
          </link>
        </model>
        <model name="rotated_inertial">
          <pose>0 3 0 0 0 0</pose>
          <link name="link">
            <inertial>
              <pose>0 0 0 0 0 1.5707963267948966</pose>
              <mass>1.0</mass>
              <inertia>
                <ixx>0.4</ixx><iyy>0.4</iyy><izz>0.4</izz>
              </inertia>
            </inertial>
          </link>
        </model>
      </world>
    </sdf>)";

  for (const std::string &name : this->pluginNames)
  {
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);
    auto engine = gz::physics::RequestEngine3d<LinkFeaturesList>::From(plugin);
    ASSERT_NE(nullptr, engine);

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(worldStr);
    ASSERT_TRUE(errors.empty()) << errors.front();

    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    const Eigen::Matrix3d moi = Eigen::Matrix3d::Identity() * 0.4;
    AssertVectorApprox vectorPredicate(1e-4);
    gz::physics::ForwardStep::Input input;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;

    // 1. Model yawed +pi/2: verify world-frame and link-frame torques.
    {
      auto model = world->GetModel("rotated_link");
      ASSERT_NE(nullptr, model);
      auto link = model->GetLink("link");
      ASSERT_NE(nullptr, link);

      const Eigen::Vector3d cmdWorldTorque{0.4, 0.0, 0.0};
      auto before = link->FrameDataRelativeToWorld();
      link->AddExternalTorque(cmdWorldTorque);
      world->Step(output, state, input);
      auto after = link->FrameDataRelativeToWorld();
      const Eigen::Vector3d accelWorld =
          (after.angularVelocity - before.angularVelocity) * 1000.0;
      EXPECT_PRED_FORMAT2(vectorPredicate, cmdWorldTorque, moi * accelWorld);

      const Eigen::Vector3d cmdLocalTorque{0.4, 0.0, 0.0};
      before = link->FrameDataRelativeToWorld();
      const Eigen::Vector3d expectedWorld =
          before.pose.linear() * cmdLocalTorque;
      link->AddExternalTorque(
          gz::physics::RelativeTorque3d(*link, cmdLocalTorque));
      world->Step(output, state, input);
      after = link->FrameDataRelativeToWorld();
      const Eigen::Vector3d accelLocal =
          (after.angularVelocity - before.angularVelocity) * 1000.0;
      EXPECT_PRED_FORMAT2(vectorPredicate, expectedWorld, moi * accelLocal);
    }

    // 2. Unrotated model with inertial pose yawed +pi/2: COM-frame rotation
    // must not be re-applied to world-frame torques.
    {
      auto model = world->GetModel("rotated_inertial");
      ASSERT_NE(nullptr, model);
      auto link = model->GetLink("link");
      ASSERT_NE(nullptr, link);

      const Eigen::Vector3d cmdTorque{0.4, 0.0, 0.0};
      auto before = link->FrameDataRelativeToWorld();
      link->AddExternalTorque(cmdTorque);
      world->Step(output, state, input);
      auto after = link->FrameDataRelativeToWorld();
      const Eigen::Vector3d accelWorld =
          (after.angularVelocity - before.angularVelocity) * 1000.0;
      EXPECT_PRED_FORMAT2(vectorPredicate, cmdTorque, moi * accelWorld);

      before = link->FrameDataRelativeToWorld();
      const Eigen::Vector3d expectedWorld = before.pose.linear() * cmdTorque;
      link->AddExternalTorque(
          gz::physics::RelativeTorque3d(*link, cmdTorque));
      world->Step(output, state, input);
      after = link->FrameDataRelativeToWorld();
      const Eigen::Vector3d accelLocal =
          (after.angularVelocity - before.angularVelocity) * 1000.0;
      EXPECT_PRED_FORMAT2(vectorPredicate, expectedWorld, moi * accelLocal);
    }
  }
}

TYPED_TEST(LinkFeaturesTest, ChildLinkExternalForceAndTorque)
{
  // Fixed-base model yawed +pi/2 around Z so the revolute joint (local +Y)
  // has world axis (-1, 0, 0) and child COM starts at world (0, 1, 0).
  // Effective inertia about the joint is I_yy + m * r^2 = 1 + 1 * 1^2 = 2.
  const std::string worldStr = R"(
    <sdf version="1.8">
      <world name="child_wrench_world">
        <gravity>0 0 0</gravity>
        <model name="arm">
          <pose>0 0 0 0 0 1.5707963267948966</pose>
          <link name="base">
            <inertial>
              <mass>1.0</mass>
              <inertia>
                <ixx>1.0</ixx><iyy>1.0</iyy><izz>1.0</izz>
              </inertia>
            </inertial>
          </link>
          <joint name="fixed_world" type="fixed">
            <parent>world</parent>
            <child>base</child>
          </joint>
          <link name="child">
            <pose>1 0 0 0 0 0</pose>
            <inertial>
              <mass>1.0</mass>
              <inertia>
                <ixx>1.0</ixx><iyy>1.0</iyy><izz>1.0</izz>
              </inertia>
            </inertial>
          </link>
          <joint name="rev" type="revolute">
            <pose relative_to="base">0 0 0 0 0 0</pose>
            <parent>base</parent>
            <child>child</child>
            <axis>
              <xyz>0 1 0</xyz>
            </axis>
          </joint>
        </model>
      </world>
    </sdf>)";

  for (const std::string &name : this->pluginNames)
  {
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);
    auto engine = gz::physics::RequestEngine3d<LinkFeaturesList>::From(plugin);
    ASSERT_NE(nullptr, engine);

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(worldStr);
    ASSERT_TRUE(errors.empty()) << errors.front();

    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    auto model = world->GetModel("arm");
    ASSERT_NE(nullptr, model);
    auto child = model->GetLink("child");
    ASSERT_NE(nullptr, child);
    auto rev = model->GetJoint("rev");
    ASSERT_NE(nullptr, rev);

    gz::physics::ForwardStep::Input input;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;

    // 1. Force at child COM on step 0 (before any previous WorldForwardStep):
    // moment about joint is (0,1,0) x (0,0,1) = (1,0,0), dot (-1,0,0) = -1,
    // alpha = -1 / 2 = -0.5 rad/s^2 -> dVel = -0.0005 rad/s.
    child->AddExternalForce(
        gz::physics::RelativeForce3d(
            gz::physics::FrameID::World(), Eigen::Vector3d(0.0, 0.0, 1.0)),
        gz::physics::RelativePosition3d(*child, Eigen::Vector3d::Zero()));
    world->Step(output, state, input);
    EXPECT_NEAR(-0.0005, rev->GetVelocity(0), 1e-5);

    // 2. Child-link external torque (world frame and link frame) after a step.
    rev->SetPosition(0, 0.0);
    rev->SetVelocity(0, 0.0);
    world->Step(output, state, input);

    // World torque (-2, 0, 0) is aligned with joint axis (-1, 0, 0):
    // alpha = +2 / 2 = +1.0 rad/s^2 -> dVel = +0.001 rad/s.
    child->AddExternalTorque(Eigen::Vector3d(-2.0, 0.0, 0.0));
    world->Step(output, state, input);
    EXPECT_NEAR(0.001, rev->GetVelocity(0), 1e-5);

    // World torque (0, 2, 0) is perpendicular to joint axis (-1, 0, 0):
    // expected dVel = 0.
    rev->SetPosition(0, 0.0);
    rev->SetVelocity(0, 0.0);
    child->AddExternalTorque(Eigen::Vector3d(0.0, 2.0, 0.0));
    world->Step(output, state, input);
    EXPECT_NEAR(0.0, rev->GetVelocity(0), 1e-5);

    // Link-frame torque (0, 2, 0) is along child +Y == joint axis:
    // expected dVel = +0.001 rad/s.
    rev->SetPosition(0, 0.0);
    rev->SetVelocity(0, 0.0);
    child->AddExternalTorque(
        gz::physics::RelativeTorque3d(*child, Eigen::Vector3d(0.0, 2.0, 0.0)));
    world->Step(output, state, input);
    EXPECT_NEAR(0.001, rev->GetVelocity(0), 1e-5);

    // 3. Force at child COM immediately after SetPosition (child moves to
    // world (0, 0, -1)): moment (0,0,-1) x (0,1,0) = (1,0,0),
    // dot (-1,0,0) = -1 -> dVel = -0.0005 rad/s.
    rev->SetPosition(0, GZ_PI * 0.5);
    rev->SetVelocity(0, 0.0);
    child->AddExternalForce(
        gz::physics::RelativeForce3d(
            gz::physics::FrameID::World(), Eigen::Vector3d(0.0, 1.0, 0.0)),
        gz::physics::RelativePosition3d(*child, Eigen::Vector3d::Zero()));
    world->Step(output, state, input);
    EXPECT_NEAR(-0.0005, rev->GetVelocity(0), 1e-5);
  }
}

int main(int argc, char *argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  if (!LinkFeaturesTest<LinkFeaturesList>::init(
       argc, argv))
    return -1;
  return RUN_ALL_TESTS();
}
