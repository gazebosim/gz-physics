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

#include <algorithm>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>

#include <gz/common/Console.hh>
#include <gz/plugin/Loader.hh>

#include <gz/math/Pose3.hh>
#include <gz/math/eigen3/Conversions.hh>

#include "test/TestLibLoader.hh"
#include "test/Utils.hh"
#include "Worlds.hh"

#include <gz/physics/sdf/ConstructJoint.hh>
#include <gz/physics/sdf/ConstructLink.hh>
#include <gz/physics/sdf/ConstructModel.hh>
#include <gz/physics/sdf/ConstructCollision.hh>
#include <gz/physics/sdf/ConstructWorld.hh>

#include "gz/physics/BoxShape.hh"
#include "gz/physics/ContactProperties.hh"
#include "gz/physics/CapsuleShape.hh"
#include "gz/physics/ConeShape.hh"
#include "gz/physics/CylinderShape.hh"
#include "gz/physics/EllipsoidShape.hh"
#include <gz/physics/FreeGroup.hh>
#include <gz/physics/GetBoundingBox.hh>
#include <gz/physics/GetContacts.hh>
#include <gz/physics/GetBatchRayIntersection.hh>
#include <gz/physics/GetRayIntersection.hh>
#include <gz/physics/Joint.hh>
#include "gz/physics/SphereShape.hh"

#include <gz/physics/ConstructEmpty.hh>
#include <gz/physics/FindFeatures.hh>
#include <gz/physics/FixedJoint.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/FrameSemantics.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/World.hh>

#include <sdf/Root.hh>

// The features that an engine must have to be loaded by this loader.
struct Features : gz::physics::FeatureList<
  gz::physics::ConstructEmptyWorldFeature,

  gz::physics::FindFreeGroupFeature,
  gz::physics::SetFreeGroupWorldPose,
  gz::physics::SetFreeGroupWorldVelocity,

  gz::physics::GetContactsFromLastStepFeature,
  gz::physics::CollisionFilterMaskFeature,

  gz::physics::GetModelFromWorld,
  gz::physics::GetLinkFromModel,
  gz::physics::GetShapeFromLink,
  gz::physics::GetModelBoundingBox,

  gz::physics::sdf::ConstructSdfLink,
  gz::physics::sdf::ConstructSdfModel,
  gz::physics::sdf::ConstructSdfCollision,
  gz::physics::sdf::ConstructSdfWorld,

  gz::physics::ForwardStep,

  gz::physics::AttachBoxShapeFeature,
  gz::physics::AttachSphereShapeFeature,
  gz::physics::AttachConeShapeFeature,
  gz::physics::AttachCylinderShapeFeature,
  gz::physics::AttachEllipsoidShapeFeature,
  gz::physics::AttachCapsuleShapeFeature,
  gz::physics::GetSphereShapeProperties,
  gz::physics::GetBoxShapeProperties,
  gz::physics::GetConeShapeProperties,
  gz::physics::GetCylinderShapeProperties,
  gz::physics::GetCapsuleShapeProperties,
  gz::physics::GetEllipsoidShapeProperties
> {};

template <class T>
class SimulationFeaturesTest:
  public testing::Test, public gz::physics::TestLibLoader
{
  // Documentation inherited
  public: void SetUp() override
  {
    gz::common::Console::SetVerbosity(4);

    std::unordered_set<std::string> sharedLibs =
        loader.LoadLib(SimulationFeaturesTest::GetLibToTest());

    ASSERT_FALSE(sharedLibs.empty())
        << "Failed to load plugin library " << GetLibToTest();

    // TODO(ahcorde): We should also run the 3f, 2d, and 2f variants of
    // FindFeatures
    pluginNames = gz::physics::FindFeatures3d<T>::From(loader);
    if (pluginNames.empty())
    {
      std::cerr << "No plugins with required features found in "
                << GetLibToTest() << std::endl;
      GTEST_SKIP();
    }
  }

  public: std::set<std::string> pluginNames;
  public: gz::plugin::Loader loader;
};

template <class T>
gz::physics::World3dPtr<T> LoadPluginAndWorld(
    const gz::plugin::Loader &_loader,
    const std::string &_pluginName,
    const std::string &_world)
{
  gz::plugin::PluginPtr plugin = _loader.Instantiate(_pluginName);

  gzdbg << " -- Plugin name: " << _pluginName << std::endl;

  auto engine =
    gz::physics::RequestEngine3d<T>::From(plugin);
  EXPECT_NE(nullptr, engine);

  sdf::Root root;
  const sdf::Errors &errors = root.Load(_world);
  EXPECT_EQ(0u, errors.size());
  const sdf::World *sdfWorld = root.WorldByIndex(0);
  auto world = engine->ConstructWorld(*sdfWorld);
  EXPECT_NE(nullptr, world);
  return world;
}

using AssertVectorApprox = gz::physics::test::AssertVectorApprox;

/// \brief Step forward in a world
/// \param[in] _world The world to step in
/// \param[in] _firstTime Whether this is the very first time this world is
/// being stepped in (true) or not (false)
/// \param[in] _numSteps The number of steps to take in _world
/// \return true if the forward step output was checked, false otherwise
template <class T>
std::pair<bool, gz::physics::ForwardStep::Output> StepWorld(
  const gz::physics::World3dPtr<T> &_world,
  bool _firstTime,
  const std::size_t _numSteps = 1)
{
  EXPECT_NE(nullptr, _world);
  gz::physics::ForwardStep::Input input;
  gz::physics::ForwardStep::State state;
  gz::physics::ForwardStep::Output output;

  bool checkedOutput = false;
  for (size_t i = 0; i < _numSteps; ++i)
  {
    _world->Step(output, state, input);

    // If link poses have changed, this should have been written to output.
    // Link poses are considered "changed" if they are new, so if this is the
    // very first step in a world, all of the link data is new and output
    // should not be empty
    if (_firstTime && (i == 0))
    {
      EXPECT_FALSE(
          output.Get<gz::physics::ChangedWorldPoses>().entries.empty());
      checkedOutput = true;
    }

    if (i == _numSteps - 2)
    {
      // This is needed so Step populates WorldPoses even though we haven't
      // queried them.
      output.ResetQueries();
    }
  }

  return std::make_pair(checkedOutput, output);
}

// The features that an engine must have to be loaded by this loader.
struct FeaturesContacts : gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::GetContactsFromLastStepFeature,
  gz::physics::ForwardStep
> {};

template <class T>
class SimulationFeaturesContactsTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesContactsTestTypes =
  ::testing::Types<FeaturesContacts>;
TYPED_TEST_SUITE(SimulationFeaturesContactsTest,
                 SimulationFeaturesContactsTestTypes);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesContactsTest, Contacts)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<FeaturesContacts>(
      this->loader,
      name,
      common_test::worlds::kShapesWorld);

    // Step for contact data to be populated
    auto checkedOutput = StepWorld<FeaturesContacts>(world, true, 5).first;
    EXPECT_TRUE(checkedOutput);

    auto contacts = world->GetContactsFromLastStep();
    // Large box collides with other shapes
    EXPECT_NE(0u, contacts.size());

    // TPE does not support generate contact force, normal, depth data.
    if (this->PhysicsEngineName(name) == "tpe") continue;

    bool checkedForces = false;
    for (const auto &contact : contacts)
    {
      const auto *extraContactData =
          contact.template Query<
              gz::physics::World3d<FeaturesContacts>::ExtraContactData>();
      ASSERT_NE(nullptr, extraContactData);
      EXPECT_FALSE(extraContactData->normal.isZero());
      EXPECT_GE(extraContactData->depth, 0.0);

      // check that force and normal are in the same direction if force is
      // non-zero
      if (!extraContactData->force.isZero())
      {
        EXPECT_GT(extraContactData->force.dot(extraContactData->normal), 0.0);
        checkedForces = true;
      }
    }
    EXPECT_TRUE(checkedForces);
  }
}

// The features that an engine must have to be loaded by this loader.
struct FeaturesCollisionPairMaxContacts : gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::CollisionDetector,
  gz::physics::CollisionPairMaxContacts,
  gz::physics::FindFreeGroupFeature,
  gz::physics::ForwardStep,
  gz::physics::FreeGroupFrameSemantics,
  gz::physics::GetContactsFromLastStepFeature,
  gz::physics::GetModelFromWorld,
  gz::physics::SetFreeGroupWorldPose
> {};

template <class T>
class SimulationFeaturesCollisionPairMaxContactsTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesCollisionPairMaxContactsTestTypes =
  ::testing::Types<FeaturesCollisionPairMaxContacts>;
TYPED_TEST_SUITE(SimulationFeaturesCollisionPairMaxContactsTest,
                 SimulationFeaturesCollisionPairMaxContactsTestTypes);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesCollisionPairMaxContactsTest,
    CollisionPairMaxContacts)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<FeaturesCollisionPairMaxContacts>(
      this->loader,
      name,
      common_test::worlds::kShapesWorld);
    auto checkedOutput = StepWorld<FeaturesCollisionPairMaxContacts>(
        world, true, 1).first;
    EXPECT_TRUE(checkedOutput);

    auto contacts = world->GetContactsFromLastStep();
    EXPECT_EQ(std::numeric_limits<std::size_t>::max(),
              world->GetCollisionPairMaxContacts());
    // Large box collides with other shapes
    EXPECT_GT(contacts.size(), 30u);

    world->SetCollisionPairMaxContacts(1u);
    EXPECT_EQ(1u, world->GetCollisionPairMaxContacts());
    checkedOutput = StepWorld<FeaturesCollisionPairMaxContacts>(
        world, true, 1).first;
    EXPECT_TRUE(checkedOutput);

    contacts = world->GetContactsFromLastStep();
    EXPECT_EQ(5u, contacts.size());

    world->SetCollisionPairMaxContacts(0u);
    EXPECT_EQ(0u, world->GetCollisionPairMaxContacts());
    checkedOutput = StepWorld<FeaturesCollisionPairMaxContacts>(
        world, true, 1).first;
    EXPECT_TRUE(checkedOutput);

    contacts = world->GetContactsFromLastStep();
    EXPECT_EQ(0u, contacts.size());

    if (name == "gz::physics::dartsim::Plugin")
    {
      EXPECT_EQ("ode", world->GetCollisionDetector());
      world->SetCollisionDetector("bullet");
      EXPECT_EQ("bullet", world->GetCollisionDetector());
      world->SetCollisionPairMaxContacts(1u);
      EXPECT_EQ(1u, world->GetCollisionPairMaxContacts());
      checkedOutput = StepWorld<FeaturesCollisionPairMaxContacts>(
          world, true, 1).first;
      EXPECT_TRUE(checkedOutput);
      contacts = world->GetContactsFromLastStep();
      EXPECT_EQ(5u, contacts.size());
    }
  }
}

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesCollisionPairMaxContactsTest,
    CollisionPairMaxContactsSelection)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<FeaturesCollisionPairMaxContacts>(
      this->loader,
      name,
      common_test::worlds::kCollisionPairContactPointSdf);
    auto checkedOutput = StepWorld<FeaturesCollisionPairMaxContacts>(
        world, true, 1).first;
    EXPECT_TRUE(checkedOutput);

    // Verify initial pose
    const gz::math::Pose3d initialPose = gz::math::Pose3d::Zero;
    auto ellipsoid = world->GetModel("ellipsoid");
    ASSERT_NE(nullptr, ellipsoid);
    auto ellipsoidFreeGroup = ellipsoid->FindFreeGroup();
    ASSERT_NE(nullptr, ellipsoidFreeGroup);
    auto box = world->GetModel("box");
    ASSERT_NE(nullptr, box);
    auto boxFreeGroup = box->FindFreeGroup();
    ASSERT_NE(nullptr, boxFreeGroup);
    auto ellipsoidFrameData = ellipsoidFreeGroup->FrameDataRelativeToWorld();
    auto boxFrameData = boxFreeGroup->FrameDataRelativeToWorld();
    EXPECT_EQ(initialPose,
              gz::math::eigen3::convert(ellipsoidFrameData.pose));
    EXPECT_EQ(initialPose,
              gz::math::eigen3::convert(boxFrameData.pose));

    // Get all contacts between box and ellipsoid
    auto contacts = world->GetContactsFromLastStep();
    EXPECT_EQ(std::numeric_limits<std::size_t>::max(),
              world->GetCollisionPairMaxContacts());
    EXPECT_GT(contacts.size(), 30u);

    // Find contact point with max penetration depth
    double maxDepth = 0;
    for (const auto &contact : contacts)
    {
      const auto* extraContactData =
          contact.template Query<
          gz::physics::World3d<
          FeaturesCollisionPairMaxContacts>::ExtraContactData>();
      ASSERT_NE(nullptr, extraContactData);
      if (extraContactData->depth > maxDepth)
        maxDepth = extraContactData->depth;
    }
    EXPECT_GT(maxDepth, 0.0);

    // Reset pose back to initial pose
    ellipsoidFreeGroup->SetWorldPose(
      gz::math::eigen3::convert(initialPose));
    boxFreeGroup->SetWorldPose(
      gz::math::eigen3::convert(initialPose));
    ellipsoidFrameData = ellipsoidFreeGroup->FrameDataRelativeToWorld();
    boxFrameData = boxFreeGroup->FrameDataRelativeToWorld();

    EXPECT_EQ(initialPose,
              gz::math::eigen3::convert(ellipsoidFrameData.pose));
    EXPECT_EQ(initialPose,
              gz::math::eigen3::convert(boxFrameData.pose));

    // Set max contact between collision pairs to be 1
    world->SetCollisionPairMaxContacts(1u);
    EXPECT_EQ(1u, world->GetCollisionPairMaxContacts());
    checkedOutput = StepWorld<FeaturesCollisionPairMaxContacts>(
        world, true, 1).first;
    EXPECT_TRUE(checkedOutput);

    contacts = world->GetContactsFromLastStep();
    EXPECT_EQ(1u, contacts.size());

    // Verify that the physics engine picked the contact with max penetration
    // depth
    auto contact = contacts[0];
    const auto* extraContactData =
        contact.template Query<
        gz::physics::World3d<
        FeaturesCollisionPairMaxContacts>::ExtraContactData>();
    ASSERT_NE(nullptr, extraContactData);
    EXPECT_FLOAT_EQ(maxDepth, extraContactData->depth);
  }
}

// The features that an engine must have to be loaded by this loader.
struct FeaturesStep : gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::ForwardStep
> {};

template <class T>
class SimulationFeaturesStepTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesStepTestTypes =
  ::testing::Types<FeaturesStep>;
TYPED_TEST_SUITE(SimulationFeaturesStepTest,
                 SimulationFeaturesStepTestTypes);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesStepTest, StepWorld)
{
  for (const std::string &name : this->pluginNames)
  {
#ifdef _WIN32
    // See https://github.com/gazebosim/gz-physics/issues/483
    CHECK_UNSUPPORTED_ENGINE(name, "bullet")
#endif
    auto world = LoadPluginAndWorld<FeaturesStep>(
      this->loader,
      name,
      common_test::worlds::kShapesWorld);
    auto checkedOutput = StepWorld<FeaturesStep>(world, true, 1000).first;
    EXPECT_TRUE(checkedOutput);
  }
}

// The features that an engine must have to be loaded by this loader.
struct FeaturesFalling : public  gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::GetModelFromWorld,
  gz::physics::GetLinkFromModel,
  gz::physics::ForwardStep
> {};

template <class T>
class SimulationFeaturesFallingTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesFallingTestTypes =
  ::testing::Types<FeaturesFalling>;
TYPED_TEST_SUITE(SimulationFeaturesFallingTest,
                 SimulationFeaturesFallingTestTypes);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesFallingTest, Falling)
{
  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "tpe")

#ifdef _WIN32
    // See https://github.com/gazebosim/gz-physics/issues/483
    CHECK_UNSUPPORTED_ENGINE(name, "bullet")
#endif
    auto world = LoadPluginAndWorld<FeaturesFalling>(
        this->loader, name,
        common_test::worlds::kFallingWorld);

    auto [checkedOutput, output] =
      StepWorld<FeaturesFalling>(world, true, 1000);
    EXPECT_TRUE(checkedOutput);

    const std::vector<gz::physics::WorldPose> worldPoses =
      output.template Get<gz::physics::WorldPoses>().entries;

    ASSERT_GE(worldPoses.size(), 1);
    const auto link = world->GetModel(0)->GetLink("sphere_link");

    // get the pose of the link from the list of worldPoses
    auto poseIt = std::find_if(worldPoses.begin(), worldPoses.end(),
        [&](const auto &_wPose)
        { return _wPose.body == link->EntityID(); });
    ASSERT_NE(poseIt, worldPoses.end());
    auto pos = poseIt->pose.Pos();
    EXPECT_NEAR(pos.Z(), 1.0, 5e-2) << "link: " << link->EntityID();
  }
}

// The features that an engine must have to be loaded by this loader.
struct FeaturesDynamics : public  gz::physics::FeatureList<
  gz::physics::ForwardStep,
  gz::physics::GetBasicJointState,
  gz::physics::GetJointFromModel,
  gz::physics::GetModelFromWorld,
  gz::physics::sdf::ConstructSdfModel,
  gz::physics::sdf::ConstructSdfWorld
> {};

template <class T>
class SimulationFeaturesDynamicsTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesDynamicsTestTypes =
  ::testing::Types<FeaturesDynamics>;
TYPED_TEST_SUITE(SimulationFeaturesDynamicsTest,
                 SimulationFeaturesDynamicsTestTypes);

TYPED_TEST(SimulationFeaturesDynamicsTest, JointDamping)
{
  auto getModelStr = [](const std::string &_name,
      const gz::math::Pose3d &_pose, double _damping)
  {
    std::stringstream modelStr;
    modelStr << R"(
    <sdf version="1.11">
      <model name=")";
    modelStr << _name << R"(">
        <pose>)";
    modelStr << _pose;
    modelStr << R"(</pose>
        <link name="base" />
        <joint name="world_joint" type="fixed">
          <parent>world</parent>
          <child>base</child>
        </joint>
        <link name="body">
          <inertial>
            <mass>2</mass>
          </inertial>
        </link>
        <joint name="test_joint" type="prismatic">
          <parent>base</parent>
          <child>body</child>
          <axis>
            <xyz>0 0 1</xyz>
            <dynamics>
              <damping>)";
    modelStr << _damping;
    modelStr << R"(</damping>
            </dynamics>
          </axis>
        </joint>
      </model>
    </sdf>)";
    return modelStr.str();
  };

  for (const std::string &name : this->pluginNames)
  {
    // The `bullet` plugin does not support prismatic joints.
    CHECK_UNSUPPORTED_ENGINE(name, "bullet")

    auto world = LoadPluginAndWorld<FeaturesDynamics>(
        this->loader, name, common_test::worlds::kEmptySdf);

    auto addModel = [getModelStr, world](const std::string &_name,
        const gz::math::Pose3d &_pose, double _damping)
    {
      sdf::Root root;
      sdf::Errors errors =
          root.LoadSdfString(getModelStr(_name, _pose, _damping));
      ASSERT_TRUE(errors.empty()) << errors.front();
      ASSERT_NE(nullptr, root.Model());
      world->ConstructModel(*root.Model());
    };
    constexpr double kGravityAcc = 9.8;
    constexpr double kMass = 2.0;
    constexpr double kDamping = 5.0;
    addModel("model1", {}, kDamping);
    addModel("model2", gz::math::Pose3d(1, 0, 0, 0, 0, 0), 0.0);

    const auto jointWithDamping =
        world->GetModel("model1")->GetJoint("test_joint");
    ASSERT_TRUE(jointWithDamping);
    const auto jointWithoutDamping =
        world->GetModel("model2")->GetJoint("test_joint");
    ASSERT_TRUE(jointWithoutDamping);

    // The following section verifies that the dynamics of the two models with
    // and without damping are computed correctly upto integration errors.
    //
    // Each model has a prismatic joint whose axis is aligned with gravity, so
    // each link has a downward force due to gravity, and the damped link also
    // has a linear damping force. Initial position and velocity are 0 for both
    // joints.
    // Assuming m, g, d and t denote mass, gravity, damping and time
    // respectively, the motions can be analytically computed as follows:
    //
    // m * dot(v) + d * v = -m * g
    // dot(z) = v
    // where v and z denote joint velocity and position respectively.
    //
    // On integrating, we get for the damped (d ≠ 0) and undamped (d = 0)
    // joints:
    //
    // v_undamped(t) = -g * t
    // z_undamped(t) = -0.5 * g * t^2
    //
    // v_damped(t) = -g * m / d * (1 - exp(-d * t / m))
    // z_damped(t) = -g * m / d * (t - m / d * (1 - exp(-d * t / m)))

    auto vUndamped = [&](double t)
    {
      return -kGravityAcc * t;
    };
    auto zUndamped = [&](double t)
    {
      return -0.5 * kGravityAcc * t * t;
    };
    auto vDamped = [&](double t)
    {
      return -kGravityAcc * kMass / kDamping *
          (1 - std::exp(-kDamping * t / kMass));
    };
    auto zDamped = [&](double t)
    {
      return -kGravityAcc * kMass / kDamping *
          (t - kMass / kDamping * (1 - std::exp(-kDamping * t / kMass)));
    };

    // Step and verify that the position and velocity of both joints match the
    // above formulae up to numerical errors.
    // Default dt is 0.001s.
    double tElapsed = 0;
    for (int i = 1; i < 4; ++i)
    {
      StepWorld<FeaturesDynamics>(world, true, 1000);
      tElapsed += 1.0;

      double expectedVUndamped = vUndamped(tElapsed);
      double expectedZUndamped = zUndamped(tElapsed);
      double expectedVDamped = vDamped(tElapsed);
      double expectedZDamped = zDamped(tElapsed);

      auto posUndamped = jointWithoutDamping->GetPosition(0);
      auto posDamped = jointWithDamping->GetPosition(0);

      EXPECT_NEAR(expectedZUndamped, posUndamped, i * 1e-2);
      EXPECT_NEAR(expectedZDamped, posDamped, i * 1e-2);

      auto velUndamped = jointWithoutDamping->GetVelocity(0);
      auto velDamped = jointWithDamping->GetVelocity(0);

      EXPECT_NEAR(expectedVUndamped, velUndamped, i * 2e-3);
      EXPECT_NEAR(expectedVDamped, velDamped, i * 2e-3);
    }

    // Step again for a long time so that the damped joint achieves close to
    // terminal velocity.
    StepWorld<FeaturesDynamics>(world, false, 2000);

    // Verify that velocity with joint damping matches terminal velocity
    // = m * g / d
    double expectedTerminalVel = -kGravityAcc * kMass / kDamping;
    auto velDamped = jointWithDamping->GetVelocity(0);
    EXPECT_NEAR(expectedTerminalVel, velDamped, 1e-2);
  }
}

TYPED_TEST(SimulationFeaturesDynamicsTest, JointSpringStiffnessPrismatic)
{
  auto getModelStr = [](const std::string &_name,
      const gz::math::Pose3d &_pose, double _springStiffness)
  {
    std::stringstream modelStr;
    modelStr << R"(
    <sdf version="1.11">
      <model name=")";
    modelStr << _name << R"(">
        <pose>)";
    modelStr << _pose;
    modelStr << R"(</pose>
        <link name="base" />
        <joint name="world_joint" type="fixed">
          <parent>world</parent>
          <child>base</child>
        </joint>
        <link name="body">
          <inertial>
            <mass>2</mass>
          </inertial>
        </link>
        <joint name="test_joint" type="prismatic">
          <parent>base</parent>
          <child>body</child>
          <axis>
            <xyz>0 0 1</xyz>
            <dynamics>
              <spring_stiffness>)";
    modelStr << _springStiffness;
    modelStr << R"(</spring_stiffness>
            </dynamics>
          </axis>
        </joint>
      </model>
    </sdf>)";
    return modelStr.str();
  };

  for (const std::string &name : this->pluginNames)
  {
    // The `bullet` plugin does not support prismatic joints.
    CHECK_UNSUPPORTED_ENGINE(name, "bullet")

    auto world = LoadPluginAndWorld<FeaturesDynamics>(
        this->loader, name, common_test::worlds::kEmptySdf);

    auto addModel = [getModelStr, world](const std::string &_name,
        const gz::math::Pose3d &_pose, double _springStiffness)
    {
      sdf::Root root;
      sdf::Errors errors =
          root.LoadSdfString(getModelStr(_name, _pose, _springStiffness));
      ASSERT_TRUE(errors.empty()) << errors.front();
      ASSERT_NE(nullptr, root.Model());
      world->ConstructModel(*root.Model());
    };

    // The test consists of two models in the world, one has a prismatic joint
    // with spring stiffness while the other also has a prismatic joint but
    // with no spring stiffness. When the world is stepped, the links in both
    // models should begin to slide down due to gravity. However, the link
    // connected by the joint with spring stiffness should start to oscillate up
    // and down, while the link in the model without joint spring stiffness
    // should continue to fall.
    constexpr double kSpringStiffness = 100.0;
    addModel("model1", {}, kSpringStiffness);
    addModel("model2", gz::math::Pose3d(1, 0, 0, 0, 0, 0), 0.0);

    const auto jointWithSpringStiffness =
        world->GetModel("model1")->GetJoint("test_joint");
    ASSERT_TRUE(jointWithSpringStiffness);
    const auto jointWithoutSpringStiffness =
        world->GetModel("model2")->GetJoint("test_joint");
    ASSERT_TRUE(jointWithoutSpringStiffness );

    StepWorld<FeaturesDynamics>(world, true, 1);
    double posSpringInitialPos = jointWithSpringStiffness->GetPosition(0);
    double posNoSpringInitialPos = jointWithoutSpringStiffness->GetPosition(0);

    constexpr double kTol = 0.01;
    int velSpringDir = -1;
    int velNoSpringDir = -1;
    int dirChangeSpring = 0;
    int dirChangeNoSpring = 0;
    for (int i = 1; i < 2000; ++i)
    {
      StepWorld<FeaturesDynamics>(world, false, 1);
      double velNoSpring = jointWithoutSpringStiffness->GetVelocity(0);
      double velSpring = jointWithSpringStiffness->GetVelocity(0);
      // count number of velocity direction changes
      // Joint with spring stiffness
      if (velSpring > kTol && velSpringDir < 0)
      {
        dirChangeSpring++;
        velSpringDir = 1;
      }
      else if (velSpring < -kTol && velSpringDir > 0)
      {
        dirChangeSpring++;
        velSpringDir = -1;
      }

      // Joint without spring stiffness
      if (velNoSpring > kTol && velNoSpringDir < 0)
      {
        dirChangeNoSpring++;
        velNoSpringDir = 1;
      }
      else if (velNoSpring < -kTol && velNoSpringDir > 0)
      {
        dirChangeNoSpring++;
        velNoSpringDir = -1;
      }
    }

    // Model with spring stiffness should oscillate up and down,
    // Undamped oscillation frequency in Hz is:
    //     1/(2*pi)*sqrt(k/m) = 1.12Hz
    // where k (spring stiffness) = 100.0, and m (mass) = 2.0.
    // So we expect 2.24 complete cycles in 2 seconds,
    // which is about 4 direction changes
    EXPECT_EQ(4, dirChangeSpring);
    // Model without spring stiffness should only have one downward moving
    // direction
    EXPECT_EQ(0, dirChangeNoSpring);

    // Verify joint spring pos. Model without spring stiffness should continue
    // to fall and so has larger negative joint pos than model with spring
    // stiffness
    double posSpring = jointWithSpringStiffness->GetPosition(0);
    double posNoSpring = jointWithoutSpringStiffness->GetPosition(0);
    EXPECT_GT(posSpringInitialPos, posSpring);
    EXPECT_GT(posNoSpringInitialPos, posNoSpring);
    EXPECT_GT(posSpring, posNoSpring);
  }
}

TYPED_TEST(SimulationFeaturesDynamicsTest, JointSpringStiffnessRevolute)
{
  auto getModelStr = [](const std::string &_name,
      const gz::math::Pose3d &_pose, double _springStiffness)
  {
    std::stringstream modelStr;
    modelStr << R"(
    <sdf version="1.11">
      <model name=")";
    modelStr << _name << R"(">
        <pose>)";
    modelStr << _pose;
    modelStr << R"(</pose>
        <link name="base" />
        <joint name="world_joint" type="fixed">
          <parent>world</parent>
          <child>base</child>
        </joint>
        <link name="body">
          <inertial>
            <inertia>
              <ixx>0.01</ixx>
              <ixy>0.0</ixy>
              <ixz>0.0</ixz>
              <iyy>0.01</iyy>
              <iyz>0.0</iyz>
              <izz>0.01</izz>
            </inertia>
            <mass>1.0</mass>
          </inertial>
        </link>
        <joint name="test_joint" type="revolute">
          <pose>-1.0 0.0 0 0.0 0.0 0.0</pose>
          <parent>base</parent>
          <child>body</child>
          <axis>
            <xyz>0 -1 0</xyz>
            <dynamics>
              <spring_stiffness>)";
    modelStr << _springStiffness;
    modelStr << R"(</spring_stiffness>
            </dynamics>
          </axis>
        </joint>
      </model>
    </sdf>)";
    return modelStr.str();
  };

  for (const std::string &name : this->pluginNames)
  {
    // The `bullet` plugin does not support spring stiffness
    CHECK_UNSUPPORTED_ENGINE(name, "bullet")

    auto world = LoadPluginAndWorld<FeaturesDynamics>(
        this->loader, name, common_test::worlds::kEmptySdf);

    auto addModel = [getModelStr, world](const std::string &_name,
        const gz::math::Pose3d &_pose, double _springStiffness)
    {
      sdf::Root root;
      sdf::Errors errors =
          root.LoadSdfString(getModelStr(_name, _pose, _springStiffness));
      ASSERT_TRUE(errors.empty()) << errors.front();
      ASSERT_NE(nullptr, root.Model());
      world->ConstructModel(*root.Model());
    };

    // The test consists of two models in the world, one has a revolute joint
    // with spring stiffness while the other also has a revolute joint but
    // with no spring stiffness. The joint is at an offset so that when the
    // world is stepped, the links should begin to swing due to gravity.
    // However, the link connected by the joint with spring stiffness should
    // oscillate up and down, while the link in the model without joint spring
    // stiffness should continue to swing freely.
    constexpr double kSpringStiffness = 100.0;
    addModel("model1", {}, kSpringStiffness);
    addModel("model2", gz::math::Pose3d(1, 0, 0, 0, 0, 0), 0.0);

    const auto jointWithSpringStiffness =
        world->GetModel("model1")->GetJoint("test_joint");
    const auto jointWithoutSpringStiffness =
        world->GetModel("model2")->GetJoint("test_joint");

    StepWorld<FeaturesDynamics>(world, true, 1);
    double posSpringInitialPos = jointWithSpringStiffness->GetPosition(0);
    double posNoSpringInitialPos = jointWithoutSpringStiffness->GetPosition(0);

    constexpr double kTol = 0.01;
    int velSpringDir = -1;
    int velNoSpringDir = -1;
    int dirChangeSpring = 0;
    int dirChangeNoSpring = 0;
    for (int i = 1; i < 1000; ++i)
    {
      StepWorld<FeaturesDynamics>(world, false, 1);
      double velNoSpring = jointWithoutSpringStiffness->GetVelocity(0);
      double velSpring = jointWithSpringStiffness->GetVelocity(0);
      // count number of velocity direction changes
      // Joint with spring stiffness
      if (velSpring > kTol && velSpringDir < 0)
      {
        dirChangeSpring++;
        velSpringDir = 1;
      }
      else if (velSpring < -kTol && velSpringDir > 0)
      {
        dirChangeSpring++;
        velSpringDir = -1;
      }

      // Joint without spring stiffness
      if (velNoSpring > kTol && velNoSpringDir < 0)
      {
        dirChangeNoSpring++;
        velNoSpringDir = 1;
      }
      else if (velNoSpring < -kTol && velNoSpringDir > 0)
      {
        dirChangeNoSpring++;
        velNoSpringDir = -1;
      }
    }

    // Model with spring stiffness should swing around an axis,
    // Undamped oscillation frequency in Hz is:
    //     1/(2*pi)*sqrt(k/I_joint) = 1.58Hz,
    // where k (spring stiffness) =  100.0, and
    // I_joint is the moment of inertia around the axis of rotation (-y):
    //     I_joint = I_yy + joint_pos_x^2*mass.
    // where I_yy = 0.01, joint_pos_x = -1.0, and mass = 1.0
    // So 3 direction switches in 1 second.
    EXPECT_EQ(3, dirChangeSpring);
    // Model without spring stiffness should only swing in one direction
    EXPECT_EQ(0, dirChangeNoSpring);

    // Verify joint spring pos. Model without spring stiffness should continue
    // to fall and so has larger negative joint pos than model with spring
    // stiffness
    double posSpring = jointWithSpringStiffness->GetPosition(0);
    double posNoSpring = jointWithoutSpringStiffness->GetPosition(0);
    EXPECT_GT(posSpringInitialPos, posSpring);
    EXPECT_GT(posNoSpringInitialPos, posNoSpring);
    EXPECT_GT(posSpring, posNoSpring);
  }
}

// The features that an engine must have to be loaded by this loader.
struct FeaturesShapeFeatures : gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::GetModelFromWorld,
  gz::physics::GetLinkFromModel,
  gz::physics::GetShapeFromLink,
  gz::physics::GetModelBoundingBox,
  gz::physics::ForwardStep,

  gz::physics::AttachBoxShapeFeature,
  gz::physics::AttachSphereShapeFeature,
  gz::physics::AttachConeShapeFeature,
  gz::physics::AttachCylinderShapeFeature,
  gz::physics::AttachEllipsoidShapeFeature,
  gz::physics::AttachCapsuleShapeFeature,
  gz::physics::GetSphereShapeProperties,
  gz::physics::GetBoxShapeProperties,
  gz::physics::GetConeShapeProperties,
  gz::physics::GetCylinderShapeProperties,
  gz::physics::GetCapsuleShapeProperties,
  gz::physics::GetEllipsoidShapeProperties
> {};

template <class T>
class SimulationFeaturesShapeFeaturesTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesShapeFeaturesTestTypes =
  ::testing::Types<FeaturesShapeFeatures>;
TYPED_TEST_SUITE(SimulationFeaturesShapeFeaturesTest,
                 SimulationFeaturesShapeFeaturesTestTypes);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesShapeFeaturesTest, ShapeFeatures)
{
  for (const std::string &name : this->pluginNames)
  {
#ifdef _WIN32
    // See https://github.com/gazebosim/gz-physics/issues/483
    CHECK_UNSUPPORTED_ENGINE(name, "bullet-featherstone")
#endif
    auto world = LoadPluginAndWorld<FeaturesShapeFeatures>(
        this->loader, name,
        common_test::worlds::kShapesWorld);
    std::cerr << "world model count " << world->GetModelCount() << '\n';
    // test ShapeFeatures
    auto sphere = world->GetModel("sphere");
    EXPECT_NE(nullptr, sphere);
    auto sphereLink = sphere->GetLink(0);
    EXPECT_NE(nullptr, sphereLink);
    auto sphereCollision = sphereLink->GetShape(0);
    EXPECT_NE(nullptr, sphereCollision);
    auto sphereShape = sphereCollision->CastToSphereShape();
    EXPECT_NE(nullptr, sphereShape);
    EXPECT_NEAR(1.0, sphereShape->GetRadius(), 1e-6);

    EXPECT_EQ(1u, sphereLink->GetShapeCount());
    auto sphere2 = sphereLink->AttachSphereShape(
        "sphere2", 1.0, Eigen::Isometry3d::Identity());
    EXPECT_EQ(2u, sphereLink->GetShapeCount());
    EXPECT_EQ(sphere2, sphereLink->GetShape(1));

    auto box = world->GetModel("box");
    EXPECT_NE(nullptr, box);
    auto boxLink = box->GetLink("box_link");
    EXPECT_NE(nullptr, boxLink);
    auto boxCollision = boxLink->GetShape(0);
    EXPECT_NE(nullptr, boxCollision);
    auto boxShape = boxCollision->CastToBoxShape();
    EXPECT_NE(nullptr, boxShape);
    EXPECT_EQ(gz::math::Vector3d(100, 100, 1),
        gz::math::eigen3::convert(boxShape->GetSize()));

    auto box2 = boxLink->AttachBoxShape(
      "box2",
      gz::math::eigen3::convert(
        gz::math::Vector3d(1.2, 1.2, 1.2)),
        Eigen::Isometry3d::Identity());
    EXPECT_EQ(2u, boxLink->GetShapeCount());
    EXPECT_EQ(box2, boxLink->GetShape(1));
    EXPECT_EQ(gz::math::Vector3d(1.2, 1.2, 1.2),
              gz::math::eigen3::convert(boxLink->GetShape(1)->CastToBoxShape()->GetSize()));

    auto cylinder = world->GetModel("cylinder");
    auto cylinderLink = cylinder->GetLink(0);
    auto cylinderCollision = cylinderLink->GetShape(0);
    auto cylinderShape = cylinderCollision->CastToCylinderShape();
    ASSERT_NE(nullptr, cylinderShape);
    EXPECT_NEAR(0.5, cylinderShape->GetRadius(), 1e-6);
    EXPECT_NEAR(1.1, cylinderShape->GetHeight(), 1e-6);

    auto cylinder2 = cylinderLink->AttachCylinderShape(
        "cylinder2", 3.0, 4.0, Eigen::Isometry3d::Identity());
    EXPECT_EQ(2u, cylinderLink->GetShapeCount());
    EXPECT_EQ(cylinder2, cylinderLink->GetShape(1));
    ASSERT_NE(nullptr, cylinderLink->GetShape(1)->CastToCylinderShape());
    EXPECT_NEAR(3.0,
        cylinderLink->GetShape(1)->CastToCylinderShape()->GetRadius(),
        1e-6);
    EXPECT_NEAR(4.0,
        cylinderLink->GetShape(1)->CastToCylinderShape()->GetHeight(),
        1e-6);

    auto ellipsoid = world->GetModel("ellipsoid");
    auto ellipsoidLink = ellipsoid->GetLink(0);
    auto ellipsoidCollision = ellipsoidLink->GetShape(0);
    auto ellipsoidShape = ellipsoidCollision->CastToEllipsoidShape();
    ASSERT_NE(nullptr, ellipsoidShape);
    EXPECT_TRUE(
      gz::math::Vector3d(0.2, 0.3, 0.5).Equal(
      gz::math::eigen3::convert(ellipsoidShape->GetRadii()), 0.1));

    auto ellipsoid2 = ellipsoidLink->AttachEllipsoidShape(
        "ellipsoid2",
        gz::math::eigen3::convert(gz::math::Vector3d(0.2, 0.3, 0.5)),
        Eigen::Isometry3d::Identity());
    EXPECT_EQ(2u, ellipsoidLink->GetShapeCount());
    EXPECT_EQ(ellipsoid2, ellipsoidLink->GetShape(1));

    auto capsule = world->GetModel("capsule");
    auto capsuleLink = capsule->GetLink(0);
    auto capsuleCollision = capsuleLink->GetShape(0);
    auto capsuleShape = capsuleCollision->CastToCapsuleShape();
    ASSERT_NE(nullptr, capsuleShape);
    EXPECT_NEAR(0.2, capsuleShape->GetRadius(), 1e-6);
    EXPECT_NEAR(0.6, capsuleShape->GetLength(), 1e-6);

    auto capsule2 = capsuleLink->AttachCapsuleShape(
        "capsule2", 0.2, 0.6, Eigen::Isometry3d::Identity());
    EXPECT_EQ(2u, capsuleLink->GetShapeCount());
    EXPECT_EQ(capsule2, capsuleLink->GetShape(1));

    auto cone = world->GetModel("cone");
    auto coneLink = cone->GetLink(0);
    auto coneCollision = coneLink->GetShape(0);
    auto coneShape = coneCollision->CastToConeShape();
    ASSERT_NE(nullptr, coneShape);
    EXPECT_NEAR(0.5, coneShape->GetRadius(), 1e-6);
    EXPECT_NEAR(1.1, coneShape->GetHeight(), 1e-6);

    auto cone2 = coneLink->AttachConeShape(
        "cone2", 3.0, 4.0, Eigen::Isometry3d::Identity());
    EXPECT_EQ(2u, coneLink->GetShapeCount());
    EXPECT_EQ(cone2, coneLink->GetShape(1));
    ASSERT_NE(nullptr, coneLink->GetShape(1)->CastToConeShape());
    EXPECT_NEAR(3.0,
        coneLink->GetShape(1)->CastToConeShape()->GetRadius(),
        1e-6);
    EXPECT_NEAR(4.0,
        coneLink->GetShape(1)->CastToConeShape()->GetHeight(),
        1e-6);

    // Test the bounding boxes in the local frames
    auto sphereAABB =
      sphereCollision->GetAxisAlignedBoundingBox(*sphereCollision);
    auto boxAABB =
      boxCollision->GetAxisAlignedBoundingBox(*boxCollision);
    auto cylinderAABB =
      cylinderCollision->GetAxisAlignedBoundingBox(*cylinderCollision);
    auto ellipsoidAABB =
      ellipsoidCollision->GetAxisAlignedBoundingBox(*ellipsoidCollision);
    auto capsuleAABB =
      capsuleCollision->GetAxisAlignedBoundingBox(*capsuleCollision);
    auto coneAABB =
      coneCollision->GetAxisAlignedBoundingBox(*coneCollision);

    EXPECT_TRUE(gz::math::Vector3d(-1, -1, -1).Equal(
                gz::math::eigen3::convert(sphereAABB).Min(), 0.1));
    EXPECT_EQ(gz::math::Vector3d(1, 1, 1),
        gz::math::eigen3::convert(sphereAABB).Max());
    EXPECT_EQ(gz::math::Vector3d(-50, -50, -0.5),
        gz::math::eigen3::convert(boxAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(50, 50, 0.5),
        gz::math::eigen3::convert(boxAABB).Max());
    EXPECT_EQ(gz::math::Vector3d(-0.5, -0.5, -0.55),
        gz::math::eigen3::convert(cylinderAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(0.5, 0.5, 0.55),
        gz::math::eigen3::convert(cylinderAABB).Max());
    EXPECT_TRUE(gz::math::Vector3d(-0.2, -0.3, -0.5).Equal(
                gz::math::eigen3::convert(ellipsoidAABB).Min(), 0.1));
    EXPECT_TRUE(gz::math::Vector3d(0.2, 0.3, 0.5).Equal(
                gz::math::eigen3::convert(ellipsoidAABB).Max(), 0.1));
    EXPECT_TRUE(gz::math::Vector3d(-0.2, -0.2, -0.5).Equal(
                gz::math::eigen3::convert(capsuleAABB).Min(), 0.1));
    EXPECT_TRUE(gz::math::Vector3d(0.2, 0.2, 0.5).Equal(
                gz::math::eigen3::convert(capsuleAABB).Max(), 0.1));
    EXPECT_EQ(gz::math::Vector3d(-0.5, -0.5, -0.55),
        gz::math::eigen3::convert(coneAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(0.5, 0.5, 0.55),
        gz::math::eigen3::convert(coneAABB).Max());

    // check model AABB. By default, the AABBs are in world frame
    auto sphereModelAABB = sphere->GetAxisAlignedBoundingBox();
    auto boxModelAABB = box->GetAxisAlignedBoundingBox();
    auto cylinderModelAABB = cylinder->GetAxisAlignedBoundingBox();
    auto ellipsoidModelAABB = ellipsoid->GetAxisAlignedBoundingBox();
    auto capsuleModelAABB = capsule->GetAxisAlignedBoundingBox();
    auto coneModelAABB = cone->GetAxisAlignedBoundingBox();

    EXPECT_EQ(gz::math::Vector3d(-1, 0.5, -0.5),
        gz::math::eigen3::convert(sphereModelAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(1, 2.5, 1.5),
        gz::math::eigen3::convert(sphereModelAABB).Max());
    EXPECT_EQ(gz::math::Vector3d(-50, -50, -0.1),
        gz::math::eigen3::convert(boxModelAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(50, 50, 1.1),
        gz::math::eigen3::convert(boxModelAABB).Max());
    EXPECT_EQ(gz::math::Vector3d(-3, -4.5, -1.5),
        gz::math::eigen3::convert(cylinderModelAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(3, 1.5, 2.5),
        gz::math::eigen3::convert(cylinderModelAABB).Max());
    EXPECT_TRUE(gz::math::Vector3d(-0.2, -5.3, 0.2).Equal(
    gz::math::eigen3::convert(ellipsoidModelAABB).Min(), 0.1));
    EXPECT_TRUE(gz::math::Vector3d(0.2, -4.7, 1.2).Equal(
    gz::math::eigen3::convert(ellipsoidModelAABB).Max(), 0.1));
    EXPECT_EQ(gz::math::Vector3d(-0.2, -3.2, 0),
        gz::math::eigen3::convert(capsuleModelAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(0.2, -2.8, 1),
        gz::math::eigen3::convert(capsuleModelAABB).Max());
    EXPECT_EQ(gz::math::Vector3d(-3, -9.5, -1.5),
        gz::math::eigen3::convert(coneModelAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(3, -3.5, 2.5),
        gz::math::eigen3::convert(coneModelAABB).Max());
  }
}

struct FreeGroupFeatures : gz::physics::FeatureList<
  gz::physics::FindFreeGroupFeature,
  gz::physics::SetFreeGroupWorldPose,
  gz::physics::SetFreeGroupWorldVelocity,

  gz::physics::GetModelFromWorld,
  gz::physics::GetLinkFromModel,

  gz::physics::FreeGroupFrameSemantics,
  gz::physics::LinkFrameSemantics,

  gz::physics::sdf::ConstructSdfWorld,

  gz::physics::ForwardStep
> {};

template <class T>
class SimulationFeaturesTestFreeGroup :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesTestFreeGroupTypes =
  ::testing::Types<FreeGroupFeatures>;
TYPED_TEST_SUITE(SimulationFeaturesTestFreeGroup,
                 SimulationFeaturesTestFreeGroupTypes);

TYPED_TEST(SimulationFeaturesTestFreeGroup, FreeGroup)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<FreeGroupFeatures>(
      this->loader,
      name,
      common_test::worlds::kSphereSdf);

    // model free group test
    auto model = world->GetModel("sphere");
    ASSERT_NE(nullptr, model);
    auto freeGroup = model->FindFreeGroup();
    ASSERT_NE(nullptr, freeGroup);
    ASSERT_NE(nullptr, freeGroup->RootLink());

    auto link = model->GetLink("sphere_link");
    ASSERT_NE(nullptr, link);
    auto freeGroupLink = link->FindFreeGroup();
    ASSERT_NE(nullptr, freeGroupLink);

    StepWorld<FreeGroupFeatures>(world, true);

    // Set initial pose.
    const gz::math::Pose3d initialPose{0, 0, 2, 0, 0, 0};
    freeGroup->SetWorldPose(
      gz::math::eigen3::convert(initialPose));

    // Set initial velocities.
    const Eigen::Vector3d initialLinearVelocity{0.1, 0.2, 0.3};
    const Eigen::Vector3d initialAngularVelocity{0.4, 0.5, 0.6};
    freeGroup->SetWorldLinearVelocity(initialLinearVelocity);
    freeGroup->SetWorldAngularVelocity(initialAngularVelocity);

    auto freeGroupFrameData = freeGroup->FrameDataRelativeToWorld();
    auto linkFrameData = model->GetLink(0)->FrameDataRelativeToWorld();

    // Before stepping, check that pose matches what was set.
    EXPECT_EQ(initialPose,
              gz::math::eigen3::convert(freeGroupFrameData.pose));
    EXPECT_EQ(initialPose,
              gz::math::eigen3::convert(linkFrameData.pose));

    // Before stepping, check that velocities match what was set.
    AssertVectorApprox vectorPredicateVelocity(1e-7);
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialLinearVelocity,
      freeGroupFrameData.linearVelocity);
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialLinearVelocity,
      linkFrameData.linearVelocity);
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialAngularVelocity,
      freeGroupFrameData.angularVelocity);
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialAngularVelocity,
      linkFrameData.angularVelocity);

    // Step the world
    StepWorld<FreeGroupFeatures>(world, false);

    // Check the velocities again.
    freeGroupFrameData = freeGroup->FrameDataRelativeToWorld();
    linkFrameData = model->GetLink(0)->FrameDataRelativeToWorld();
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialLinearVelocity,
      freeGroupFrameData.linearVelocity);
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialLinearVelocity,
      linkFrameData.linearVelocity);
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialAngularVelocity,
      freeGroupFrameData.angularVelocity);
    EXPECT_PRED_FORMAT2(vectorPredicateVelocity,
      initialAngularVelocity,
      linkFrameData.angularVelocity);
  }
}

template <class T>
class SimulationFeaturesTestBasic :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesTestBasicTypes =
  ::testing::Types<Features>;
TYPED_TEST_SUITE(SimulationFeaturesTestBasic,
                 SimulationFeaturesTestBasicTypes);

TYPED_TEST(SimulationFeaturesTestBasic, ShapeBoundingBox)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<Features>(
      this->loader,
      name,
      common_test::worlds::kFallingWorld);
    auto sphere = world->GetModel("sphere");
    auto sphereCollision = sphere->GetLink(0)->GetShape(0);
    auto ground = world->GetModel("box");
    auto groundCollision = ground->GetLink(0)->GetShape(0);

    // Test the bounding boxes in the local frames
    auto sphereAABB =
        sphereCollision->GetAxisAlignedBoundingBox(*sphereCollision);

    auto groundAABB =
        groundCollision->GetAxisAlignedBoundingBox(*groundCollision);

    EXPECT_EQ(gz::math::Vector3d(-1, -1, -1),
              gz::math::eigen3::convert(sphereAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(1, 1, 1),
              gz::math::eigen3::convert(sphereAABB).Max());
    EXPECT_EQ(gz::math::Vector3d(-50, -50, -0.5),
              gz::math::eigen3::convert(groundAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(50, 50, 0.5),
              gz::math::eigen3::convert(groundAABB).Max());

    // Test the bounding boxes in the world frames
    sphereAABB = sphereCollision->GetAxisAlignedBoundingBox();
    groundAABB = groundCollision->GetAxisAlignedBoundingBox();

    // The sphere shape has a radius of 1.0, so its bounding box will have
    // dimensions of 1.0 x 1.0 x 1.0. When that bounding box is transformed by
    // a 45-degree rotation, the dimensions that are orthogonal to the axis of
    // rotation will dilate from 1.0 to sqrt(2).
    const double d = std::sqrt(2);
    EXPECT_EQ(gz::math::Vector3d(-d, -1, 2.0 - d),
              gz::math::eigen3::convert(sphereAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(d, 1, 2 + d),
              gz::math::eigen3::convert(sphereAABB).Max());
    EXPECT_EQ(gz::math::Vector3d(-50*d, -50*d, -1),
              gz::math::eigen3::convert(groundAABB).Min());
    EXPECT_EQ(gz::math::Vector3d(50*d, 50*d, 0),
              gz::math::eigen3::convert(groundAABB).Max());
  }
}

using FeaturesCollisionContacts=  gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfModel,
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::GetModelFromWorld,
  gz::physics::GetLinkFromModel,
  gz::physics::GetShapeFromLink,
  gz::physics::ForwardStep,
  gz::physics::GetContactsFromLastStepFeature
>;

using SimulationFeaturesCollisionContacts =
    SimulationFeaturesTest<FeaturesCollisionContacts>;

using FeaturesCollisionFilter =  gz::physics::FeatureList<
  FeaturesCollisionContacts,
  gz::physics::CollisionFilterMaskFeature
>;

using SimulationFeaturesCollisionFilter =
    SimulationFeaturesTest<FeaturesCollisionFilter>;

TEST_F(SimulationFeaturesCollisionFilter, CollideBitmasks)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<FeaturesCollisionFilter>(
      this->loader,
      name,
      common_test::worlds::kShapesBitmaskWorld);

    auto baseBox = world->GetModel("box_base");
    auto filteredBox = world->GetModel("box_filtered");
    auto collidingBox = world->GetModel("box_colliding");

    auto collidingShape = collidingBox->GetLink(0)->GetShape(0);
    auto filteredShape = filteredBox->GetLink(0)->GetShape(0);
    auto baseShape = baseBox->GetLink(0)->GetShape(0);
    EXPECT_EQ(0x01, baseShape->GetCollisionFilterMask());
    EXPECT_EQ(0x02, filteredShape->GetCollisionFilterMask());
    EXPECT_EQ(0x03, collidingShape->GetCollisionFilterMask());
    auto checkedOutput = StepWorld<FeaturesCollisionFilter>(world, true).first;
    EXPECT_TRUE(checkedOutput);
    auto contacts = world->GetContactsFromLastStep();
    // Only box_colliding should collide with box_base
    EXPECT_NE(0u, contacts.size());
    for (auto &contact : contacts)
    {
      const auto &contactPoint = contact.template Get<
          gz::physics::World3d<FeaturesCollisionFilter>::ContactPoint>();
      ASSERT_TRUE(contactPoint.collision1);
      ASSERT_TRUE(contactPoint.collision2);
      EXPECT_NE(contactPoint.collision1, contactPoint.collision2);
      auto c1 = contactPoint.collision1;
      auto c2 = contactPoint.collision2;
      auto m1 = c1->GetLink()->GetModel();
      auto m2 = c2->GetLink()->GetModel();
      EXPECT_TRUE(m1->GetName() == "box_base" ||
                  m1->GetName() == "box_colliding");
      EXPECT_TRUE(m2->GetName() == "box_base" ||
                  m2->GetName() == "box_colliding");
    }

    // Now disable collisions for the colliding box as well
    collidingShape->SetCollisionFilterMask(0xF0);
    // Also test the getter
    EXPECT_EQ(0xF0, collidingShape->GetCollisionFilterMask());
    // Step and make sure there are no collisions
    checkedOutput = StepWorld<FeaturesCollisionFilter>(world, false).first;
    EXPECT_FALSE(checkedOutput);
    contacts = world->GetContactsFromLastStep();
    EXPECT_EQ(0u, contacts.size());

    // Now remove both filter masks (no collisions will be filtered)
    // Equivalent to 0xFF
    collidingShape->RemoveCollisionFilterMask();
    filteredShape->RemoveCollisionFilterMask();
    checkedOutput = StepWorld<FeaturesCollisionFilter>(world, false).first;
    EXPECT_FALSE(checkedOutput);
    // Expect box_filtered and box_colliding to collide with box_base
    contacts = world->GetContactsFromLastStep();
    EXPECT_NE(0u, contacts.size());
  }
}

using FeaturesCategoryFilter =  gz::physics::FeatureList<
  FeaturesCollisionFilter,
  gz::physics::CategoryFilterMaskFeature
>;

using SimulationFeaturesCategoryFilter =
    SimulationFeaturesTest<FeaturesCategoryFilter>;

TEST_F(SimulationFeaturesCategoryFilter, CategoryBitmasks)
{
  for (const std::string &name : this->pluginNames)
  {
    // World consists of 2 category A shapes, 2 category B shapes,
    // and 1 category C shape. The shapes in the same category
    // should not collide with each other.
    auto world = LoadPluginAndWorld<FeaturesCategoryFilter>(
      this->loader,
      name,
      common_test::worlds::kShapesCategoryBitmaskWorld);

    auto categoryABox0 = world->GetModel("category_a_box_0");
    auto categoryABox1 = world->GetModel("category_a_box_1");
    auto categoryBBox0 = world->GetModel("category_b_box_0");
    auto categoryBBox1 = world->GetModel("category_b_box_1");
    auto categoryCBox0 = world->GetModel("category_c_box_0");

    auto categoryABox0Shape = categoryABox0->GetLink(0)->GetShape(0);
    auto categoryABox1Shape = categoryABox1->GetLink(0)->GetShape(0);
    auto categoryBBox0Shape = categoryBBox0->GetLink(0)->GetShape(0);
    auto categoryBBox1Shape = categoryBBox1->GetLink(0)->GetShape(0);
    auto categoryCBox0Shape = categoryCBox0->GetLink(0)->GetShape(0);

    EXPECT_EQ(1, categoryABox0Shape->GetCategoryFilterMask());
    EXPECT_EQ(6, categoryABox0Shape->GetCollisionFilterMask());
    EXPECT_EQ(1, categoryABox1Shape->GetCategoryFilterMask());
    EXPECT_EQ(6, categoryABox1Shape->GetCollisionFilterMask());
    EXPECT_EQ(2, categoryBBox0Shape->GetCategoryFilterMask());
    EXPECT_EQ(5, categoryBBox0Shape->GetCollisionFilterMask());
    EXPECT_EQ(2, categoryBBox1Shape->GetCategoryFilterMask());
    EXPECT_EQ(5, categoryBBox1Shape->GetCollisionFilterMask());
    EXPECT_EQ(4, categoryCBox0Shape->GetCategoryFilterMask());
    EXPECT_EQ(3, categoryCBox0Shape->GetCollisionFilterMask());

    auto checkedOutput = StepWorld<FeaturesCategoryFilter>(world, true).first;
    EXPECT_TRUE(checkedOutput);
    auto contacts = world->GetContactsFromLastStep();
    EXPECT_NE(0u, contacts.size());

    // Here is a map of contact collision pairs that we expect to see.
    // The first element is the collision name, and the second element
    // is a list of collisions that we expect it to collide with.
    std::unordered_map<std::string, std::vector<std::string>>
        expectedCollisions;
    expectedCollisions["category_a_box_0"] = {"category_b_box_1",
                                              "category_c_box_0"};
    expectedCollisions["category_a_box_1"] = {"category_b_box_1",
                                              "category_c_box_0"};
    expectedCollisions["category_b_box_0"] = {"category_c_box_0"};
    expectedCollisions["category_b_box_1"] = {"category_a_box_0",
                                              "category_a_box_1",
                                              "category_c_box_0"};
    expectedCollisions["category_c_box_0"] = {"category_a_box_0",
                                              "category_a_box_1",
                                              "category_b_box_0",
                                              "ground_plane"};
    expectedCollisions["ground_plane"] = {"category_c_box_0"};


    // Verify expected collisions against actual contacts reported by the
    // physics engine
    auto checkCollisions = [](
        decltype(contacts) _contacts,
        const std::unordered_map<std::string, std::vector<std::string>>
            &_expectedCollisions)
    {
      for (auto &contact : _contacts)
      {
        const auto &contactPoint = contact.template Get<
            gz::physics::World3d<FeaturesCategoryFilter>::ContactPoint>();
        ASSERT_TRUE(contactPoint.collision1);
        ASSERT_TRUE(contactPoint.collision2);
        EXPECT_NE(contactPoint.collision1, contactPoint.collision2);
        auto c1 = contactPoint.collision1;
        auto c2 = contactPoint.collision2;
        auto m1 = c1->GetLink()->GetModel();
        auto m2 = c2->GetLink()->GetModel();
        auto m1It = _expectedCollisions.find(m1->GetName());
        EXPECT_NE(_expectedCollisions.end(), m1It);
        const std::vector<std::string> &model1CollidingShapes = m1It->second;
        auto m2It = std::find(model1CollidingShapes.begin(),
                              model1CollidingShapes.end(),
                              m2->GetName());
        EXPECT_NE(model1CollidingShapes.end(), m2It);
      }
    };

    checkCollisions(contacts, expectedCollisions);

    // Now set category and collide bitmasks for cateory_b_box_1 to be the same
    // as the shapes in Category A
    categoryBBox1Shape->SetCategoryFilterMask(1);
    categoryBBox1Shape->SetCollisionFilterMask(6);
    EXPECT_EQ(1, categoryBBox1Shape->GetCategoryFilterMask());
    // Step and check collisions
    checkedOutput = StepWorld<FeaturesCategoryFilter>(world, false).first;
    EXPECT_FALSE(checkedOutput);
    auto contacts2 = world->GetContactsFromLastStep();
    EXPECT_NE(0u, contacts2.size());

    // Update the list of expected collision pairs and verify.
    // category_b_box_1 should start colliding with the other category B shape.
    expectedCollisions["category_b_box_0"].push_back("category_b_box_1");
    expectedCollisions["category_b_box_1"].push_back("category_b_box_0");
    // category_b_box_1 should no longer collide with category A shapes.
    auto &catABox0Collisions = expectedCollisions["category_a_box_0"];
    catABox0Collisions.erase(std::remove(catABox0Collisions.begin(),
        catABox0Collisions.end(), "category_b_box_1"), catABox0Collisions.end());
    auto &catABox1Collisions = expectedCollisions["category_a_box_1"];
    catABox1Collisions.erase(std::remove(catABox1Collisions.begin(),
        catABox1Collisions.end(), "category_b_box_1"), catABox1Collisions.end());

    checkCollisions(contacts2, expectedCollisions);

    // Now remove category bitmask for category_a_box_0 and verify that it
    // returns its is now the same as its collide bitmask
    categoryABox0Shape->RemoveCategoryFilterMask();
    EXPECT_EQ(categoryABox0Shape->GetCollisionFilterMask(),
              categoryABox0Shape->GetCategoryFilterMask());
    // Step and check collisions
    checkedOutput = StepWorld<FeaturesCategoryFilter>(world, false).first;
    EXPECT_FALSE(checkedOutput);
    auto contacts3 = world->GetContactsFromLastStep();
    EXPECT_NE(0u, contacts3.size());
    // There should be more contacts
    EXPECT_LT(contacts2.size(), contacts3.size());

    // Update the list of expected collision pairs and verify.
    // Category A shapes should start colliding with each other
    expectedCollisions["category_a_box_0"].push_back("category_a_box_1");
    expectedCollisions["category_a_box_1"].push_back("category_a_box_0");
    // It should also start colliding with category_b_box_1 which wa
    //  previously updated to category A masks.
    expectedCollisions["category_a_box_0"].push_back("category_b_box_1");

    checkCollisions(contacts3, expectedCollisions);
  }
}

/////////////////////////////////////////////////
TEST_F(SimulationFeaturesCategoryFilter, BitmaskSetGetRoundtrip)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<FeaturesCategoryFilter>(
      this->loader,
      name,
      common_test::worlds::kShapesBitmaskWorld);
    ASSERT_NE(nullptr, world);

    auto collidingBox = world->GetModel("box_colliding");
    ASSERT_NE(nullptr, collidingBox);
    auto shape = collidingBox->GetLink(0)->GetShape(0);
    ASSERT_NE(nullptr, shape);

    // Initial state: category mask tracks collision mask if not set
    const uint16_t mask = 0x1234;
    shape->SetCollisionFilterMask(mask);
    EXPECT_EQ(mask, shape->GetCollisionFilterMask());
    EXPECT_EQ(mask, shape->GetCategoryFilterMask());

    // Setting category mask breaks the tracking
    const uint16_t catMask = 0x5678;
    shape->SetCategoryFilterMask(catMask);
    EXPECT_EQ(catMask, shape->GetCategoryFilterMask());
    EXPECT_EQ(mask, shape->GetCollisionFilterMask());

    // Setting collision mask again does NOT change category mask
    const uint16_t mask2 = 0x9ABC;
    shape->SetCollisionFilterMask(mask2);
    EXPECT_EQ(mask2, shape->GetCollisionFilterMask());
    EXPECT_EQ(catMask, shape->GetCategoryFilterMask());
  }
}

/////////////////////////////////////////////////
TEST_F(SimulationFeaturesCategoryFilter, RemoveCategoryMask)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world = LoadPluginAndWorld<FeaturesCategoryFilter>(
      this->loader,
      name,
      common_test::worlds::kShapesBitmaskWorld);
    ASSERT_NE(nullptr, world);

    auto collidingBox = world->GetModel("box_colliding");
    ASSERT_NE(nullptr, collidingBox);
    auto shape = collidingBox->GetLink(0)->GetShape(0);
    ASSERT_NE(nullptr, shape);

    shape->SetCollisionFilterMask(0x00FF);
    shape->SetCategoryFilterMask(0x1234);

    shape->RemoveCategoryFilterMask();

    // Now it should track again
    EXPECT_EQ(0x00FF, shape->GetCollisionFilterMask());
    EXPECT_EQ(0x00FF, shape->GetCategoryFilterMask());

    shape->SetCollisionFilterMask(0xF000);
    EXPECT_EQ(0xF000, shape->GetCollisionFilterMask());
    EXPECT_EQ(0xF000, shape->GetCategoryFilterMask());
  }
}

TYPED_TEST(SimulationFeaturesTestBasic, RetrieveContacts)
{
  for (const std::string &name : this->pluginNames)
  {
  auto world =
    LoadPluginAndWorld<Features>(
      this->loader,
      name,
      common_test::worlds::kShapesWorld);

    auto sphere = world->GetModel("sphere");
    auto sphereFreeGroup = sphere->FindFreeGroup();
    EXPECT_NE(nullptr, sphereFreeGroup);

    auto cylinder = world->GetModel("cylinder");
    auto cylinderFreeGroup = cylinder->FindFreeGroup();
    EXPECT_NE(nullptr, cylinderFreeGroup);

    auto capsule = world->GetModel("capsule");
    auto capsuleFreeGroup = capsule->FindFreeGroup();
    EXPECT_NE(nullptr, capsuleFreeGroup);

    auto ellipsoid = world->GetModel("ellipsoid");
    auto ellipsoidFreeGroup = ellipsoid->FindFreeGroup();
    EXPECT_NE(nullptr, ellipsoidFreeGroup);

    auto cone = world->GetModel("cone");
    auto coneFreeGroup = cone->FindFreeGroup();
    EXPECT_NE(nullptr, coneFreeGroup);

    auto box = world->GetModel("box");

    // step and get contacts
    auto checkedOutput = StepWorld<Features>(world, true).first;
    EXPECT_TRUE(checkedOutput);
    auto contacts = world->GetContactsFromLastStep();

    // large box in the middle should be intersecting with sphere, cylinder,
    // capsule and ellipsoid
    EXPECT_NE(0u, contacts.size());
    unsigned int contactBoxSphere = 0u;
    unsigned int contactBoxCylinder = 0u;
    unsigned int contactBoxCapsule = 0u;
    unsigned int contactBoxEllipsoid = 0u;
    unsigned int contactBoxCone = 0u;

    for (auto &contact : contacts)
    {
      const auto &contactPoint =
          contact.template Get<gz::physics::World3d<Features>::ContactPoint>();
      ASSERT_TRUE(contactPoint.collision1);
      ASSERT_TRUE(contactPoint.collision2);
      EXPECT_NE(contactPoint.collision1, contactPoint.collision2);

      auto c1 = contactPoint.collision1;
      auto c2 = contactPoint.collision2;
      auto m1 = c1->GetLink()->GetModel();
      auto m2 = c2->GetLink()->GetModel();
      if ((m1->GetName() == "sphere" && m2->GetName() == "box") ||
          (m1->GetName() == "box" && m2->GetName() == "sphere"))
      {
        contactBoxSphere++;
      }
      else if ((m1->GetName() == "box" && m2->GetName() == "cylinder") ||
          (m1->GetName() == "cylinder" && m2->GetName() == "box"))
      {
        contactBoxCylinder++;
      }
      else if ((m1->GetName() == "box" && m2->GetName() == "capsule") ||
          (m1->GetName() == "capsule" && m2->GetName() == "box"))
      {
        contactBoxCapsule++;
      }
      else if ((m1->GetName() == "box" && m2->GetName() == "ellipsoid") ||
          (m1->GetName() == "ellipsoid" && m2->GetName() == "box"))
      {
        contactBoxEllipsoid++;
      }
      else if ((m1->GetName() == "box" && m2->GetName() == "cone") ||
          (m1->GetName() == "cone" && m2->GetName() == "box"))
      {
        contactBoxCone++;
      }
      else
      {
        FAIL() << "There should not be contacts between: "
               << m1->GetName() << " " << m2->GetName();
      }
    }
    EXPECT_NE(0u, contactBoxSphere);
    EXPECT_NE(0u, contactBoxCylinder);
    EXPECT_NE(0u, contactBoxCapsule);
    EXPECT_NE(0u, contactBoxEllipsoid);
    EXPECT_NE(0u, contactBoxCone);

    // move sphere away
    sphereFreeGroup->SetWorldPose(gz::math::eigen3::convert(
        gz::math::Pose3d(0, 100, 0.5, 0, 0, 0)));

    // step and get contacts
    checkedOutput = StepWorld<Features>(world, false).first;
    EXPECT_FALSE(checkedOutput);
    contacts = world->GetContactsFromLastStep();

    // large box in the middle should be intersecting with cylinder, capsule,
    // ellipsoid, cone
    EXPECT_NE(0u, contacts.size());

    contactBoxCylinder = 0u;
    contactBoxCapsule = 0u;
    contactBoxEllipsoid = 0u;
    contactBoxCone = 0u;
    for (auto contact : contacts)
    {
      const auto &contactPoint =
          contact.template Get<gz::physics::World3d<Features>::ContactPoint>();
      ASSERT_TRUE(contactPoint.collision1);
      ASSERT_TRUE(contactPoint.collision2);
      EXPECT_NE(contactPoint.collision1, contactPoint.collision2);

      auto c1 = contactPoint.collision1;
      auto c2 = contactPoint.collision2;
      auto m1 = c1->GetLink()->GetModel();
      auto m2 = c2->GetLink()->GetModel();
      if ((m1->GetName() == "box" && m2->GetName() == "cylinder") ||
          (m1->GetName() == "cylinder" && m2->GetName() == "box"))
      {
        contactBoxCylinder++;
      }
      else if ((m1->GetName() == "box" && m2->GetName() == "capsule") ||
          (m1->GetName() == "capsule" && m2->GetName() == "box"))
      {
        contactBoxCapsule++;
      }
      else if ((m1->GetName() == "box" && m2->GetName() == "ellipsoid") ||
          (m1->GetName() == "ellipsoid" && m2->GetName() == "box"))
      {
        contactBoxEllipsoid++;
      }
      else if ((m1->GetName() == "box" && m2->GetName() == "cone") ||
          (m1->GetName() == "cone" && m2->GetName() == "box"))
      {
        contactBoxCone++;
      }
      else
      {
        FAIL() << "There should only be contacts between box and cylinder";
      }
    }
    EXPECT_NE(0u, contactBoxCylinder);
    EXPECT_NE(0u, contactBoxCapsule);
    EXPECT_NE(0u, contactBoxEllipsoid);
    EXPECT_NE(0u, contactBoxCone);

    // move cylinder away
    cylinderFreeGroup->SetWorldPose(gz::math::eigen3::convert(
        gz::math::Pose3d(0, -100, 0.5, 0, 0, 0)));

    // move capsule away
    capsuleFreeGroup->SetWorldPose(gz::math::eigen3::convert(
        gz::math::Pose3d(0, -100, 100, 0, 0, 0)));

    // move ellipsoid away
    ellipsoidFreeGroup->SetWorldPose(gz::math::eigen3::convert(
        gz::math::Pose3d(0, -100, -100, 0, 0, 0)));

    // move cone away
    coneFreeGroup->SetWorldPose(gz::math::eigen3::convert(
        gz::math::Pose3d(100, -100, 0.5, 0, 0, 0)));

    // step and get contacts
    checkedOutput = StepWorld<Features>(world, false).first;
    EXPECT_FALSE(checkedOutput);
    contacts = world->GetContactsFromLastStep();

    // no entities should be colliding
    EXPECT_TRUE(contacts.empty());
  }
}

TEST_F(SimulationFeaturesCollisionContacts,
       ContactsForLinkWithMultipleCollisions)
{
  // This test verifies that the collision entities in contact points
  // are correct. Thest test world consists of a box model with a single
  // link containining multiple collisions over a ground plane. Verify
  // that only the bottom collision in the box model should collide with
  // the ground plane.

  auto getModelStr = [](const std::string &_name,
                            const gz::math::Pose3d &_pose)
  {
    std::stringstream modelStaticStr;
    modelStaticStr << R"(
    <sdf version="1.11">
      <model name=")";
    modelStaticStr << _name << R"(">
        <pose>)";
    modelStaticStr << _pose;
    modelStaticStr << R"(</pose>
        <link name="body">
          <collision name="box_collision_mid">
            <pose>0 0 1.0 0 0 0</pose>
            <geometry>
              <box><size>1 1 1</size></box>
            </geometry>
          </collision>
          <collision name="box_collision_bottom">
            <geometry>
              <box><size>1 1 1</size></box>
            </geometry>
          </collision>
          <collision name="box_collision_top">
            <pose>0 0 2.0 0 0 0</pose>
            <geometry>
              <box><size>1 1 1</size></box>
            </geometry>
          </collision>
        </link>
        <static>false</static>
      </model>
    </sdf>)";
    return modelStaticStr.str();
  };

  for (const std::string &name : this->pluginNames)
  {
    // TPE does not support collision checking with plane shapes.
    if (this->PhysicsEngineName(name) == "tpe") continue;

    auto world =
      LoadPluginAndWorld<FeaturesCollisionContacts>(
        this->loader,
        name,
        common_test::worlds::kGroundSdf);
    ASSERT_NE(nullptr, world);

    sdf::Root root;
    sdf::Errors errors = root.LoadSdfString(getModelStr(
        "boxes", gz::math::Pose3d(0, 0, 0.5, 0, 0, 0)));
    ASSERT_TRUE(errors.empty()) << errors.front();
    ASSERT_NE(nullptr, root.Model());
    world->ConstructModel(*root.Model());

    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;
    for (std::size_t i = 0; i < 10; ++i)
    {
      world->Step(output, state, input);
    }

    // box lands on ground plane
    // verify contacts
    auto contacts = world->GetContactsFromLastStep();
    EXPECT_LT(0u, contacts.size());

    for (auto contact : contacts)
    {
      const auto &contactPoint = contact.template Get<
          gz::physics::World3d<FeaturesCollisionContacts>::ContactPoint>();
      ASSERT_TRUE(contactPoint.collision1);
      ASSERT_TRUE(contactPoint.collision2);
      EXPECT_NE(contactPoint.collision1, contactPoint.collision2);

      auto c1 = contactPoint.collision1;
      auto c2 = contactPoint.collision2;
      // Contacts should be between ground plane model's 'collision'
      // and box model's 'box_collision_bottom' collision
      EXPECT_TRUE(c1->GetName() == "collision" ||
                  c1->GetName() == "box_collision_bottom");
    }
  }
}

struct FeaturesContactPropertiesCallback : gz::physics::FeatureList<
  gz::physics::ConstructEmptyWorldFeature,

  gz::physics::FindFreeGroupFeature,
  gz::physics::SetFreeGroupWorldPose,
  gz::physics::SetFreeGroupWorldVelocity,

  gz::physics::GetContactsFromLastStepFeature,
  gz::physics::CollisionFilterMaskFeature,

  gz::physics::GetModelFromWorld,
  gz::physics::GetLinkFromModel,
  gz::physics::GetShapeFromLink,
  gz::physics::GetModelBoundingBox,

  // gz::physics::sdf::ConstructSdfJoint,
  gz::physics::sdf::ConstructSdfLink,
  gz::physics::sdf::ConstructSdfModel,
  gz::physics::sdf::ConstructSdfCollision,
  gz::physics::sdf::ConstructSdfWorld,

  gz::physics::ForwardStep,

  #ifdef DART_HAS_CONTACT_SURFACE
      gz::physics::SetContactPropertiesCallbackFeature,
  #endif

  gz::physics::AttachBoxShapeFeature,
  gz::physics::AttachSphereShapeFeature,
  gz::physics::AttachCylinderShapeFeature,
  gz::physics::AttachEllipsoidShapeFeature,
  gz::physics::AttachCapsuleShapeFeature,
  gz::physics::GetSphereShapeProperties,
  gz::physics::GetBoxShapeProperties,
  gz::physics::GetCylinderShapeProperties,
  gz::physics::GetCapsuleShapeProperties,
  gz::physics::GetEllipsoidShapeProperties
> {};

#ifdef DART_HAS_CONTACT_SURFACE
using ContactSurfaceParams =
  gz::physics::SetContactPropertiesCallbackFeature::
    ContactSurfaceParams<gz::physics::World3d<FeaturesContactPropertiesCallback>::Policy>;
#endif

template <class T>
class SimulationFeaturesTestFeaturesContactPropertiesCallback :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesTestFeaturesContactPropertiesCallbackTypes =
  ::testing::Types<FeaturesContactPropertiesCallback>;
TYPED_TEST_SUITE(SimulationFeaturesTestFeaturesContactPropertiesCallback,
                 FeaturesContactPropertiesCallback);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesTestFeaturesContactPropertiesCallback, ContactPropertiesCallback)
{
  for (const std::string &name : this->pluginNames)
  {
    auto world =
      LoadPluginAndWorld<FeaturesContactPropertiesCallback>(
          this->loader,
          name,
          common_test::worlds::kContactSdf);

    auto sphere = world->GetModel("sphere");
    auto groundPlane = world->GetModel("ground_plane");
    auto groundPlaneCollision = groundPlane->GetLink(0)->GetShape(0);

    // Use a set because the order of collisions is not determined.
    std::set<gz::physics::Shape3dPtr<FeaturesContactPropertiesCallback>> possibleCollisions = {
      groundPlaneCollision,
      sphere->GetLink(0)->GetShape(0),
      sphere->GetLink(1)->GetShape(0),
      sphere->GetLink(2)->GetShape(0),
      sphere->GetLink(3)->GetShape(0),
    };
    std::map<gz::physics::Shape3dPtr<FeaturesContactPropertiesCallback>, Eigen::Vector3d> expectations
    {
      {sphere->GetLink(0)->GetShape(0), {0.0, 0.0, 0.0}},
        {sphere->GetLink(1)->GetShape(0), {0.0, 1.0, 0.0}},
        {sphere->GetLink(2)->GetShape(0), {1.0, 0.0, 0.0}},
        {sphere->GetLink(3)->GetShape(0), {1.0, 1.0, 0.0}},
    };

    const double gravity = 9.8;
    std::map<gz::physics::Shape3dPtr<FeaturesContactPropertiesCallback>, double> forceExpectations
    {
      // Contact force expectations are: link mass * gravity.
      {sphere->GetLink(0)->GetShape(0), 0.1 * gravity},
        {sphere->GetLink(1)->GetShape(0), 1.0 * gravity},
        {sphere->GetLink(2)->GetShape(0), 2.0 * gravity},
        {sphere->GetLink(3)->GetShape(0), 3.0 * gravity},
    };

    // This procedure checks the validity of a generated contact point. It is
    // used both when checking the contacts after the step is finished and for
    // checking them inside the contact joint properties callback. The callback
    // is called after the contacts are generated but before they affect the
    // physics. That is why contact force is zero during the callback.
    auto checkContact = [&](
        const gz::physics::World3d<FeaturesContactPropertiesCallback>::Contact& _contact,
        const bool zeroForce)
    {
      const auto &contactPoint =
        _contact.Get<gz::physics::World3d<FeaturesContactPropertiesCallback>::ContactPoint>();
      ASSERT_TRUE(contactPoint.collision1);
      ASSERT_TRUE(contactPoint.collision2);

      EXPECT_TRUE(possibleCollisions.find(contactPoint.collision1) !=
          possibleCollisions.end());
      EXPECT_TRUE(possibleCollisions.find(contactPoint.collision2) !=
          possibleCollisions.end());
      EXPECT_NE(contactPoint.collision1, contactPoint.collision2);

      Eigen::Vector3d expectedContactPos = Eigen::Vector3d::Zero();

      // The test expectations are all on the collision that is not the ground
      // plane.
      auto testCollision = contactPoint.collision1;
      if (testCollision == groundPlaneCollision)
      {
        testCollision = contactPoint.collision2;
      }

      expectedContactPos = expectations.at(testCollision);

      EXPECT_TRUE(gz::physics::test::Equal(expectedContactPos,
            contactPoint.point, 1e-6));

      // Check if the engine populated the extra contact data struct
      const auto* extraContactData =
        _contact.Query<gz::physics::World3d<FeaturesContactPropertiesCallback>::ExtraContactData>();
      ASSERT_NE(nullptr, extraContactData);

      // The normal of the contact force is a vector pointing up (z positive)
      EXPECT_NEAR(extraContactData->normal[0], 0.0, 1e-3);
      EXPECT_NEAR(extraContactData->normal[1], 0.0, 1e-3);
      EXPECT_NEAR(extraContactData->normal[2], 1.0, 1e-3);

      // The contact force has only a z component and its value is
      // the the weight of the sphere times the gravitational acceleration
      EXPECT_NEAR(extraContactData->force[0], 0.0, 1e-3);
      EXPECT_NEAR(extraContactData->force[1], 0.0, 1e-3);
      EXPECT_NEAR(extraContactData->force[2],
          zeroForce ? 0 : forceExpectations.at(testCollision), 1e-3);
    };

#ifdef DART_HAS_CONTACT_SURFACE
    size_t numContactCallbackCalls = 0u;
    auto contactCallback = [&](
        const gz::physics::World3d<FeaturesContactPropertiesCallback>::Contact& _contact,
        size_t _numContactsOnCollision,
        ContactSurfaceParams& _surfaceParams)
    {
      numContactCallbackCalls++;
      checkContact(_contact, true);
      EXPECT_EQ(1u, _numContactsOnCollision);
      // the values in _surfaceParams are implemented as std::optional to allow
      // physics engines fill only those parameters that are actually
      // implemented
      ASSERT_TRUE(_surfaceParams.frictionCoeff.has_value());
      ASSERT_TRUE(_surfaceParams.secondaryFrictionCoeff.has_value());
      // not implemented in DART yet
      EXPECT_FALSE(_surfaceParams.rollingFrictionCoeff.has_value());
      // not implemented in DART yet
      EXPECT_FALSE(_surfaceParams.secondaryRollingFrictionCoeff.has_value());
      // not implemented in DART yet
      EXPECT_FALSE(_surfaceParams.torsionalFrictionCoeff.has_value());
      ASSERT_TRUE(_surfaceParams.slipCompliance.has_value());
      ASSERT_TRUE(_surfaceParams.secondarySlipCompliance.has_value());
      ASSERT_TRUE(_surfaceParams.restitutionCoeff.has_value());
      ASSERT_TRUE(_surfaceParams.firstFrictionalDirection.has_value());
      ASSERT_TRUE(_surfaceParams.contactSurfaceMotionVelocity.has_value());
      // these constraint parameters are implemented in DART but are not filled
      // when the callback is called; they are only read after the callback ends
      EXPECT_FALSE(_surfaceParams.errorReductionParameter.has_value());
      EXPECT_FALSE(_surfaceParams.maxErrorReductionVelocity.has_value());
      EXPECT_FALSE(_surfaceParams.maxErrorAllowance.has_value());
      EXPECT_FALSE(_surfaceParams.constraintForceMixing.has_value());

      EXPECT_NEAR(_surfaceParams.frictionCoeff.value(), 1.0, 1e-6);
      EXPECT_NEAR(_surfaceParams.secondaryFrictionCoeff.value(), 1.0, 1e-6);
      EXPECT_NEAR(_surfaceParams.slipCompliance.value(), 0.0, 1e-6);
      EXPECT_NEAR(_surfaceParams.secondarySlipCompliance.value(), 0.0, 1e-6);
      EXPECT_NEAR(_surfaceParams.restitutionCoeff.value(), 0.0, 1e-6);

      EXPECT_TRUE(gz::physics::test::Equal(Eigen::Vector3d(0, 0, 1),
            _surfaceParams.firstFrictionalDirection.value(), 1e-6));

      EXPECT_TRUE(gz::physics::test::Equal(Eigen::Vector3d(0, 0, 0),
            _surfaceParams.contactSurfaceMotionVelocity.value(), 1e-6));
    };
    world->AddContactPropertiesCallback("test", contactCallback);
#endif

    // The first step already has contacts, but the contact force due to the
    // impact does not match the steady-state force generated by the
    // body's weight.
    StepWorld<FeaturesContactPropertiesCallback>(world, true);

#ifdef DART_HAS_CONTACT_SURFACE
    // There are 4 collision bodies in the world all colliding at the same time
    EXPECT_EQ(4u, numContactCallbackCalls);
#endif

    // After a second step, the contact force reaches steady-state
    StepWorld<FeaturesContactPropertiesCallback>(world, false);

#ifdef DART_HAS_CONTACT_SURFACE
    // There are 4 collision bodies in the world all colliding at the same time
    EXPECT_EQ(8u, numContactCallbackCalls);
#endif

    auto contacts = world->GetContactsFromLastStep();
    if(this->PhysicsEngineName(name) != "tpe")
    {
      EXPECT_EQ(4u, contacts.size());
    }

    for (auto &contact : contacts)
    {
      checkContact(contact, false);
    }

#ifdef DART_HAS_CONTACT_SURFACE
    // removing a non-existing callback yields no error but returns false
    EXPECT_FALSE(world->RemoveContactPropertiesCallback("foo"));

    // removing an existing callback works and the callback is no longer called
    EXPECT_TRUE(world->RemoveContactPropertiesCallback("test"));

    // Third step
    StepWorld<FeaturesContactPropertiesCallback>(world, false);

    // Number of callback calls is the same as after the 2nd call
    EXPECT_EQ(8u, numContactCallbackCalls);

    // Now we check that changing _surfaceParams inside the contact properties
    // callback affects the result of the simulation; we set
    // contactSurfaceMotionVelocity to [1,0,0] which accelerates the contact
    // points from 0 m/s to 1 m/s in a single simulation step.

    auto contactCallback2 = [&](
        const gz::physics::World3d<FeaturesContactPropertiesCallback>::Contact& /*_contact*/,
        size_t /*_numContactsOnCollision*/,
        ContactSurfaceParams& _surfaceParams)
    {
      numContactCallbackCalls++;
      // friction direction is [0,0,1] and contact surface motion velocity uses
      // the X value to denote the desired velocity along the friction direction
      _surfaceParams.contactSurfaceMotionVelocity->x() = 1.0;
    };
    world->AddContactPropertiesCallback("test2", contactCallback2);

    numContactCallbackCalls = 0u;
    // Fourth step
    StepWorld<FeaturesContactPropertiesCallback>(world, false);
    EXPECT_EQ(4u, numContactCallbackCalls);

    // Adjust the expected forces to account for the added acceleration along Z
    forceExpectations =
    {
      // Contact force expectations are:
      // link mass * (gravity + acceleration to 1 m.s^-1 in 1 ms)
      {sphere->GetLink(0)->GetShape(0), 0.1 * gravity + 100},
      {sphere->GetLink(1)->GetShape(0), 1.0 * gravity + 999.99},
      {sphere->GetLink(2)->GetShape(0), 2.0 * gravity + 1999.98},
      {sphere->GetLink(3)->GetShape(0), 3.0 * gravity + 2999.97},
    };

    // Verify that the detected contacts correspond to the adjusted expectations
    contacts = world->GetContactsFromLastStep();
    EXPECT_EQ(4u, contacts.size());
    for (auto &contact : contacts)
    {
      checkContact(contact, false);
    }

    EXPECT_TRUE(world->RemoveContactPropertiesCallback("test2"));
#endif
  }
}

TYPED_TEST(SimulationFeaturesTestBasic, MultipleCollisions)
{
  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "tpe")

    auto world = LoadPluginAndWorld<Features>(
      this->loader,
      name,
      common_test::worlds::kMultipleCollisionsSdf);

    // model free group test
    auto model = world->GetModel("box");
    auto freeGroup = model->FindFreeGroup();
    ASSERT_NE(nullptr, freeGroup);
    ASSERT_NE(nullptr, freeGroup->RootLink());

    auto link = model->GetLink("box_link");
    auto freeGroupLink = link->FindFreeGroup();
    ASSERT_NE(nullptr, freeGroupLink);

    StepWorld<Features>(world, true);

    auto frameData = model->GetLink(0)->FrameDataRelativeToWorld();
    EXPECT_EQ(gz::math::Pose3d(0, 0, 4, 0, 0, 0),
        gz::math::eigen3::convert(frameData.pose));

    StepWorld<Features>(world, false, 1000);
    frameData = model->GetLink(0)->FrameDataRelativeToWorld();
    gz::math::Pose3d framePose = gz::math::eigen3::convert(frameData.pose);

    EXPECT_NEAR(0.5, framePose.Z(), 0.1);
  }
}

/////////////////////////////////////////////////
// The features that an engine must have to be loaded by this loader.
struct FeaturesRayIntersections : gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::GetRayIntersectionFromLastStepFeature,
  gz::physics::CollisionDetector,
  gz::physics::ForwardStep
> {};

template <class T>
class SimulationFeaturesRayIntersectionTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesRayIntersectionTestTypes =
    ::testing::Types<FeaturesRayIntersections>;
TYPED_TEST_SUITE(SimulationFeaturesRayIntersectionTest,
                 SimulationFeaturesRayIntersectionTestTypes);

// Collision detectors (as accepted by SetCollisionDetector) that support
// single ray intersection queries in the dartsim plugin, and those that do
// not. The native "dart" collision detector supports raycast only in
// DART versions that ship the complete DARTCollisionDetector (>= 6.20.0),
// so its classification depends on the DART version.
namespace
{
const std::vector<std::string> kRaySupportedCollisionDetectors = {
  "ode",
  "bullet",
#ifdef DART_HAS_DART_COLLISION_DETECTOR
  "dart",
#endif
};

const std::vector<std::string> kRayUnsupportedCollisionDetectors = {
#ifndef DART_HAS_DART_COLLISION_DETECTOR
  "dart",
#endif
  "fcl",
};
}  // namespace

TYPED_TEST(SimulationFeaturesRayIntersectionTest, SupportedRayIntersections)
{
  const auto &supportedCollisionDetectors = kRaySupportedCollisionDetectors;

  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "bullet", "bullet-featherstone", "tpe")

    for (const std::string &collisionDetector : supportedCollisionDetectors) {
      auto world = LoadPluginAndWorld<FeaturesRayIntersections>(
          this->loader,
          name,
          common_test::worlds::kSphereSdf);
      world->SetCollisionDetector(collisionDetector);
      auto checkedOutput = StepWorld<FeaturesRayIntersections>(world, true, 1).first;
      EXPECT_TRUE(checkedOutput);

      // ray hits the sphere
      auto result =
        world->GetRayIntersectionFromLastStep(
            Eigen::Vector3d(-2, 0, 2), Eigen::Vector3d(2, 0, 2));

      auto rayIntersection =
          result.template
            Get<gz::physics::World3d<FeaturesRayIntersections>::RayIntersection>();

      double epsilon = 1e-3;
      EXPECT_TRUE(
          rayIntersection.point.isApprox(Eigen::Vector3d(-1, 0, 2), epsilon));
      EXPECT_TRUE(
          rayIntersection.normal.isApprox(Eigen::Vector3d(-1, 0, 0), epsilon));
      EXPECT_DOUBLE_EQ(rayIntersection.fraction, 0.25);

      // Check that the extra data contains a valid collision shape ID
      auto *extraData = result.template
          Query<gz::physics::World3d<FeaturesRayIntersections>::ExtraRayIntersectionData>();
      ASSERT_NE(nullptr, extraData);
      EXPECT_NE(0u, extraData->collisionShapeId);


      // ray does not hit the sphere
      result = world->GetRayIntersectionFromLastStep(
          Eigen::Vector3d(2, 0, 10), Eigen::Vector3d(-2, 0, 10));
      rayIntersection =
          result.template
            Get<gz::physics::World3d<FeaturesRayIntersections>::RayIntersection>();

      ASSERT_TRUE(rayIntersection.point.array().isNaN().any());
      ASSERT_TRUE(rayIntersection.normal.array().isNaN().any());
      ASSERT_TRUE(std::isinf(rayIntersection.fraction));

      // Check that extra data has no valid collision shape ID for a miss
      auto *extraDataMiss = result.template
          Query<gz::physics::World3d<FeaturesRayIntersections>::ExtraRayIntersectionData>();
      EXPECT_EQ(nullptr, extraDataMiss);      
    }
  }
}

TYPED_TEST(SimulationFeaturesRayIntersectionTest, UnsupportedRayIntersections)
{
  const auto &unsupportedCollisionDetectors = kRayUnsupportedCollisionDetectors;

  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "bullet", "bullet-featherstone", "tpe")

    for (const std::string &collisionDetector : unsupportedCollisionDetectors) {
      auto world = LoadPluginAndWorld<FeaturesRayIntersections>(
          this->loader,
          name,
          common_test::worlds::kSphereSdf);
      world->SetCollisionDetector(collisionDetector);
      auto checkedOutput = StepWorld<FeaturesRayIntersections>(world, true, 1).first;
      EXPECT_TRUE(checkedOutput);

      // ray would hit the sphere, but the collision detector does
      // not support ray intersection
      auto result = world->GetRayIntersectionFromLastStep(
          Eigen::Vector3d(-2, 0, 2), Eigen::Vector3d(2, 0, 2));

      auto rayIntersection =
          result.template
            Get<gz::physics::World3d<FeaturesRayIntersections>::RayIntersection>();

      ASSERT_TRUE(rayIntersection.point.array().isNaN().any());
      ASSERT_TRUE(rayIntersection.normal.array().isNaN().any());
      ASSERT_TRUE(std::isinf(rayIntersection.fraction));

      auto *extraData = result.template
          Query<gz::physics::World3d<FeaturesRayIntersections>::ExtraRayIntersectionData>();
      EXPECT_EQ(nullptr, extraData);
      
    }
  }
}

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesRayIntersectionTest, ClosestRayIntersection)
{
  const auto &supportedCollisionDetectors = kRaySupportedCollisionDetectors;

  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "bullet-featherstone", "tpe")

    for (const std::string &collisionDetector : supportedCollisionDetectors) {
      auto world = LoadPluginAndWorld<FeaturesRayIntersections>(
          this->loader,
          name,
          common_test::worlds::kMultipleObjectsComplexSdf);
      world->SetCollisionDetector(collisionDetector);
      auto checkedOutput = StepWorld<FeaturesRayIntersections>(world, true, 1).first;
      EXPECT_TRUE(checkedOutput);

      // Test ray along X axis, should hit closest sphere at x=1
      // Objects are at different Y positions to confuse spatial traversal
      auto result =
        world->GetRayIntersectionFromLastStep(
            Eigen::Vector3d(-2, 0, 0), Eigen::Vector3d(10, 0, 0));

      auto rayIntersection =
          result.template
            Get<gz::physics::World3d<FeaturesRayIntersections>::RayIntersection>();

      double epsilon = 1e-3;

      // The sphere at x=1 has radius 0.3, so the ray should hit at x=0.7
      // Ray goes from -2 to 10, total length = 12
      // Hit point at x=0.7 is 2.7 units from start, fraction = 2.7/12 = 0.225
      EXPECT_TRUE(
          rayIntersection.point.isApprox(Eigen::Vector3d(0.7, 0, 0), epsilon));
      EXPECT_NEAR(rayIntersection.fraction, 0.225, epsilon);
    }
  }
}

// The features that an engine must have to be loaded by this loader.
struct FeaturesBatchRayIntersections : gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::GetBatchRayIntersectionFromLastStepFeature,
  gz::physics::CollisionDetector,
  gz::physics::ForwardStep
> {};

template <class T>
class SimulationFeaturesBatchRayIntersectionTest :
  public SimulationFeaturesTest<T>{};
using SimulationFeaturesBatchRayIntersectionTestTypes =
    ::testing::Types<FeaturesBatchRayIntersections>;
TYPED_TEST_SUITE(SimulationFeaturesBatchRayIntersectionTest,
                 SimulationFeaturesBatchRayIntersectionTestTypes);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesBatchRayIntersectionTest,
           SupportedBatchRayIntersections)
{
  std::vector<std::string> supportedCollisionDetectors =
    {"ode", "bullet"};

  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "bullet", "bullet-featherstone", "tpe")

    for (const std::string &collisionDetector : supportedCollisionDetectors)
    {
      auto world = LoadPluginAndWorld<FeaturesBatchRayIntersections>(
          this->loader,
          name,
          common_test::worlds::kSphereSdf);
      world->SetCollisionDetector(collisionDetector);
      auto checkedOutput =
        StepWorld<FeaturesBatchRayIntersections>(world, true, 1).first;
      EXPECT_TRUE(checkedOutput);

      using World = gz::physics::World3d<FeaturesBatchRayIntersections>;
      using RayQuery = World::RayQuery;
      using RayIntersection = World::RayIntersection;
      using BatchedRayIntersectionData = World::BatchedRayIntersectionData;

      // Build a batch: first ray hits the sphere, second misses
      std::vector<RayQuery> rays = {
        {Eigen::Vector3d(-2, 0, 2), Eigen::Vector3d(2, 0, 2)},   // hit
        {Eigen::Vector3d(2, 0, 10), Eigen::Vector3d(-2, 0, 10)},  // miss
      };

      BatchedRayIntersectionData output;
      world->GetBatchRayIntersectionFromLastStep(rays, output);
      const auto &results = output.Get<std::vector<RayIntersection>>();

      ASSERT_EQ(2u, results.size());

      // Ray 0 - hits the unit sphere centred at (0,0,2)
      {
        const auto &hit = results[0];
        EXPECT_TRUE(hit.IsHit());
        double epsilon = 1e-3;
        EXPECT_TRUE(hit.point.isApprox(Eigen::Vector3d(-1, 0, 2), epsilon))
          << "hit point: " << hit.point.transpose();
        EXPECT_TRUE(hit.normal.isApprox(Eigen::Vector3d(-1, 0, 0), epsilon))
          << "hit normal: " << hit.normal.transpose();
        EXPECT_DOUBLE_EQ(0.25, hit.fraction);
      }

      // Ray 1 - misses; +INF fraction, NaN point/normal.
      {
        const auto &miss = results[1];
        EXPECT_FALSE(miss.IsHit());
        EXPECT_TRUE(miss.point.array().isNaN().all())
          << "miss point should be NaN: " << miss.point.transpose();
        EXPECT_TRUE(miss.normal.array().isNaN().all())
          << "miss normal should be NaN: " << miss.normal.transpose();
      }
    }
  }
}

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesBatchRayIntersectionTest,
           EmptyBatchRayIntersections)
{
  std::vector<std::string> supportedCollisionDetectors =
    {"ode", "bullet"};

  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "bullet", "bullet-featherstone", "tpe")

    for (const std::string &collisionDetector : supportedCollisionDetectors)
    {
      auto world = LoadPluginAndWorld<FeaturesBatchRayIntersections>(
          this->loader,
          name,
          common_test::worlds::kSphereSdf);
      world->SetCollisionDetector(collisionDetector);
      auto checkedOutput =
        StepWorld<FeaturesBatchRayIntersections>(world, true, 1).first;
      EXPECT_TRUE(checkedOutput);

      using World = gz::physics::World3d<FeaturesBatchRayIntersections>;
      using RayQuery = World::RayQuery;
      using RayIntersection = World::RayIntersection;
      using BatchedRayIntersectionData = World::BatchedRayIntersectionData;

      std::vector<RayQuery> rays;  // intentionally empty
      BatchedRayIntersectionData output;
      world->GetBatchRayIntersectionFromLastStep(rays, output);
      EXPECT_TRUE(output.Get<std::vector<RayIntersection>>().empty());
    }
  }
}

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesBatchRayIntersectionTest,
           UnsupportedBatchRayIntersections)
{
  std::vector<std::string> unsupportedCollisionDetectors =
    {"dart", "fcl"};

  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "bullet", "bullet-featherstone", "tpe")

    for (const std::string &collisionDetector : unsupportedCollisionDetectors)
    {
      auto world = LoadPluginAndWorld<FeaturesBatchRayIntersections>(
          this->loader,
          name,
          common_test::worlds::kSphereSdf);
      world->SetCollisionDetector(collisionDetector);
      auto checkedOutput =
        StepWorld<FeaturesBatchRayIntersections>(world, true, 1).first;
      EXPECT_TRUE(checkedOutput);

      using World = gz::physics::World3d<FeaturesBatchRayIntersections>;
      using RayQuery = World::RayQuery;
      using RayIntersection = World::RayIntersection;
      using BatchedRayIntersectionData = World::BatchedRayIntersectionData;

      // ray would hit the sphere, but the collision detector does not
      // support ray intersection - results must be NaN
      std::vector<RayQuery> rays = {
        {Eigen::Vector3d(-2, 0, 2), Eigen::Vector3d(2, 0, 2)},
      };

      BatchedRayIntersectionData output;
      world->GetBatchRayIntersectionFromLastStep(rays, output);
      const auto &results = output.Get<std::vector<RayIntersection>>();

      ASSERT_EQ(1u, results.size());
      EXPECT_FALSE(results[0].IsHit());
      EXPECT_TRUE(results[0].point.array().isNaN().all());
      EXPECT_TRUE(results[0].normal.array().isNaN().all());
    }
  }
}

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesBatchRayIntersectionTest,
           LargeBatchRayIntersections)
{
  std::vector<std::string> supportedCollisionDetectors =
    {"ode", "bullet"};

  for (const std::string &name : this->pluginNames)
  {
    CHECK_UNSUPPORTED_ENGINE(name, "bullet", "bullet-featherstone", "tpe")

    for (const std::string &collisionDetector : supportedCollisionDetectors)
    {
      auto world = LoadPluginAndWorld<FeaturesBatchRayIntersections>(
          this->loader,
          name,
          common_test::worlds::kSphereSdf);
      world->SetCollisionDetector(collisionDetector);
      auto checkedOutput =
        StepWorld<FeaturesBatchRayIntersections>(world, true, 1).first;
      EXPECT_TRUE(checkedOutput);

      using World = gz::physics::World3d<FeaturesBatchRayIntersections>;
      using RayQuery = World::RayQuery;
      using RayIntersection = World::RayIntersection;
      using BatchedRayIntersectionData = World::BatchedRayIntersectionData;

      // Sphere is centred at (0, 0, 2) with radius 1.
      struct RayCase { RayQuery ray; bool expectedHit; };
      const std::vector<RayCase> cases = {
        // equator crossings
        {{Eigen::Vector3d(-2, 0, 2),    Eigen::Vector3d(2, 0, 2)},    true},
        {{Eigen::Vector3d(0, -2, 2),    Eigen::Vector3d(0, 2, 2)},    true},
        // chords above/below equator
        {{Eigen::Vector3d(-2, 0, 2.5),  Eigen::Vector3d(2, 0, 2.5)},  true},
        {{Eigen::Vector3d(-2, 0, 1.5),  Eigen::Vector3d(2, 0, 1.5)},  true},
        // vertical shots
        {{Eigen::Vector3d(0, 0, 5),     Eigen::Vector3d(0, 0, 1)},    true},
        {{Eigen::Vector3d(0, 0, 10),    Eigen::Vector3d(0, 0, 2)},    true},
        // repeat of first hit — verifies multiple hits in sequence
        {{Eigen::Vector3d(0, -2, 2),    Eigen::Vector3d(0, 2, 2)},    true},
        // misses
        {{Eigen::Vector3d(2, 0, 10),    Eigen::Vector3d(-2, 0, 10)},  false},
        {{Eigen::Vector3d(0, 2, 20),    Eigen::Vector3d(0, -2, 20)},  false},
        {{Eigen::Vector3d(5, 5, 2),     Eigen::Vector3d(10, 5, 2)},   false},
        {{Eigen::Vector3d(3, 3, 2),     Eigen::Vector3d(5, 3, 2)},    false},
        {{Eigen::Vector3d(-2, 1.5, 2),  Eigen::Vector3d(2, 1.5, 2)},  false},
      };

      std::vector<RayQuery> rays;
      rays.reserve(cases.size());
      for (const auto &c : cases)
        rays.push_back(c.ray);

      BatchedRayIntersectionData output;
      world->GetBatchRayIntersectionFromLastStep(rays, output);
      const auto &results = output.Get<std::vector<RayIntersection>>();

      ASSERT_EQ(cases.size(), results.size());

      for (std::size_t i = 0; i < cases.size(); ++i)
      {
        EXPECT_EQ(cases[i].expectedHit, results[i].IsHit())
          << "ray index " << i << " hit mismatch";
      }
    }
  }
}


// Features needed to validate articulated forward kinematics pose updates
// across spawn, base teleports, joint position updates, stepping, and
// detachable fixed constraints.
struct FeaturesForwardKinematics : gz::physics::FeatureList<
  gz::physics::sdf::ConstructSdfWorld,
  gz::physics::ForwardStep,
  gz::physics::LinkFrameSemantics,
  gz::physics::GetEntities,
  gz::physics::FindFreeGroupFeature,
  gz::physics::SetFreeGroupWorldPose,
  gz::physics::SetBasicJointState,
  gz::physics::AttachFixedJointFeature,
  gz::physics::SetJointTransformFromParentFeature
> {};

template <class T>
class SimulationFeaturesForwardKinematicsTest :
  public SimulationFeaturesTest<T> {};
using SimulationFeaturesForwardKinematicsTestTypes =
    ::testing::Types<FeaturesForwardKinematics>;
TYPED_TEST_SUITE(SimulationFeaturesForwardKinematicsTest,
                 SimulationFeaturesForwardKinematicsTestTypes);

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesForwardKinematicsTest,
           ArticulatedChainPoseUpdates)
{
  const std::string sdfStr = R"(
<sdf version="1.8">
  <world name="fk_world">
    <gravity>0 0 -9.81</gravity>
    <model name="chain">
      <pose>1 2 3 0 0 1.5707963267948966</pose>
      <link name="link0">
        <pose>0 0 0 0 0 0</pose>
        <inertial>
          <pose>0.1 -0.05 0.02 0.2 0.3 0.4</pose>
          <mass>1.0</mass>
          <inertia>
            <ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz>
          </inertia>
        </inertial>
      </link>
      <link name="link1">
        <pose>1 0 0 0 0 0</pose>
        <inertial>
          <pose>0.05 0.1 -0.03 0.1 -0.2 0.3</pose>
          <mass>1.0</mass>
          <inertia>
            <ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz>
          </inertia>
        </inertial>
      </link>
      <joint name="j1" type="revolute">
        <parent>link0</parent>
        <child>link1</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>
      <link name="link2">
        <pose>2 0 0 0 0 0</pose>
        <inertial>
          <pose>-0.04 0.06 0.05 -0.3 0.1 0.2</pose>
          <mass>1.0</mass>
          <inertia>
            <ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz>
          </inertia>
        </inertial>
      </link>
      <joint name="j2" type="prismatic">
        <parent>link1</parent>
        <child>link2</child>
        <axis><xyz>1 0 0</xyz></axis>
      </joint>
      <link name="link3">
        <pose>3 0 0 0 0 0</pose>
        <inertial>
          <pose>0.02 -0.03 0.04 0.4 -0.1 -0.2</pose>
          <mass>1.0</mass>
          <inertia>
            <ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz>
          </inertia>
        </inertial>
      </link>
      <joint name="j3" type="fixed">
        <parent>link2</parent>
        <child>link3</child>
      </joint>
    </model>
  </world>
</sdf>)";

  for (const std::string &name : this->pluginNames)
  {
    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);
    auto engine =
        gz::physics::RequestEngine3d<FeaturesForwardKinematics>::From(plugin);
    ASSERT_NE(nullptr, engine);

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(sdfStr);
    ASSERT_TRUE(errors.empty());
    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    auto model = world->GetModel("chain");
    ASSERT_NE(nullptr, model);
    auto l0 = model->GetLink("link0");
    auto l1 = model->GetLink("link1");
    auto l2 = model->GetLink("link2");
    auto l3 = model->GetLink("link3");
    auto j1 = model->GetJoint("j1");
    auto j2 = model->GetJoint("j2");
    ASSERT_NE(nullptr, l0);
    ASSERT_NE(nullptr, l1);
    ASSERT_NE(nullptr, l2);
    ASSERT_NE(nullptr, l3);
    ASSERT_NE(nullptr, j1);
    ASSERT_NE(nullptr, j2);

    auto expectPos = [](const auto &_link, const Eigen::Vector3d &_exp)
    {
      const Eigen::Vector3d pos =
          _link->FrameDataRelativeToWorld().pose.translation();
      EXPECT_PRED_FORMAT2(AssertVectorApprox(1e-4), _exp, pos);
    };

    // 1. Initial spawn before step 0 (yaw +pi/2 maps +X to +Y).
    expectPos(l0, Eigen::Vector3d(1, 2, 3));
    expectPos(l1, Eigen::Vector3d(1, 3, 3));
    expectPos(l2, Eigen::Vector3d(1, 4, 3));
    expectPos(l3, Eigen::Vector3d(1, 5, 3));

    // 2. Teleport base without stepping -> all child links must update.
    auto fg = model->FindFreeGroup();
    ASSERT_NE(nullptr, fg);
    fg->SetWorldPose(gz::math::eigen3::convert(
        gz::math::Pose3d(4, -1, 5, 0, 0, 0)));
    expectPos(l0, Eigen::Vector3d(4, -1, 5));
    expectPos(l1, Eigen::Vector3d(5, -1, 5));
    expectPos(l2, Eigen::Vector3d(6, -1, 5));
    expectPos(l3, Eigen::Vector3d(7, -1, 5));

    // 3. Move revolute + prismatic joints without stepping -> downstream
    //    links must update immediately.
    j1->SetPosition(0, GZ_PI * 0.5);
    j2->SetPosition(0, 0.5);
    expectPos(l0, Eigen::Vector3d(4, -1, 5));
    expectPos(l1, Eigen::Vector3d(5, -1, 5));
    expectPos(l2, Eigen::Vector3d(5, 0.5, 5));
    expectPos(l3, Eigen::Vector3d(5, 1.5, 5));

    // 4. Step forward -> WorldPoses, ChangedWorldPoses, and
    //    FrameDataRelativeToWorld must update and agree.
    gz::physics::ForwardStep::Input input;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;
    for (int step = 0; step < 10; ++step)
    {
      if (step == 9)
        output.ResetQueries();
      world->Step(output, state, input);
    }

    const auto &worldPoses = output.Get<gz::physics::WorldPoses>().entries;
    const auto &changedPoses =
        output.Get<gz::physics::ChangedWorldPoses>().entries;
    EXPECT_EQ(4u, worldPoses.size());
    EXPECT_EQ(4u, changedPoses.size());

    std::unordered_map<std::size_t, gz::math::Pose3d> poseById;
    for (const auto &entry : worldPoses)
      poseById[entry.body] = entry.pose;

    for (const auto &link : {l0, l1, l2, l3})
    {
      const auto fd = link->FrameDataRelativeToWorld();
      EXPECT_LT(fd.pose.translation().z(), 5.0 - 1e-4);
      const auto it = poseById.find(link->EntityID());
      ASSERT_NE(poseById.end(), it);
      const Eigen::Isometry3d outPose = gz::math::eigen3::convert(it->second);
      EXPECT_PRED_FORMAT2(
          AssertVectorApprox(1e-4), fd.pose.translation(),
          outPose.translation());
      EXPECT_TRUE(fd.pose.linear().isApprox(outPose.linear(), 1e-4));
    }
  }
}

/////////////////////////////////////////////////
TYPED_TEST(SimulationFeaturesForwardKinematicsTest,
           DetachableFixedJointParentMoveUpdatesChildLinks)
{
  const std::string sdfStr = R"(
<sdf version="1.8">
  <world name="fk_detach_world">
    <gravity>0 0 0</gravity>
    <model name="parent">
      <pose>0 0 1 0 0 0</pose>
      <link name="base">
        <inertial><mass>1.0</mass></inertial>
        <collision name="c">
          <geometry><box><size>0.2 0.2 0.2</size></box></geometry>
        </collision>
      </link>
    </model>
    <model name="child">
      <pose>0 0 2 0 0 0</pose>
      <link name="child_base">
        <inertial><mass>1.0</mass></inertial>
        <collision name="c">
          <geometry><box><size>0.2 0.2 0.2</size></box></geometry>
        </collision>
      </link>
      <link name="child_tip">
        <pose>1 0 0 0 0 0</pose>
        <inertial>
          <pose>0.1 0.05 0 0 0 0.2</pose>
          <mass>1.0</mass>
        </inertial>
        <collision name="c">
          <geometry><box><size>0.2 0.2 0.2</size></box></geometry>
        </collision>
      </link>
      <joint name="child_j" type="revolute">
        <parent>child_base</parent>
        <child>child_tip</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>
    </model>
  </world>
</sdf>)";

  for (const std::string &name : this->pluginNames)
  {
    CHECK_SUPPORTED_ENGINE(name, "bullet-featherstone")

    gz::plugin::PluginPtr plugin = this->loader.Instantiate(name);
    auto engine =
        gz::physics::RequestEngine3d<FeaturesForwardKinematics>::From(plugin);
    ASSERT_NE(nullptr, engine);

    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(sdfStr);
    ASSERT_TRUE(errors.empty());
    auto world = engine->ConstructWorld(*root.WorldByIndex(0));
    ASSERT_NE(nullptr, world);

    auto parentModel = world->GetModel("parent");
    auto childModel = world->GetModel("child");
    ASSERT_NE(nullptr, parentModel);
    ASSERT_NE(nullptr, childModel);
    auto parentLink = parentModel->GetLink("base");
    auto childBase = childModel->GetLink("child_base");
    auto childTip = childModel->GetLink("child_tip");
    ASSERT_NE(nullptr, parentLink);
    ASSERT_NE(nullptr, childBase);
    ASSERT_NE(nullptr, childTip);

    auto fixedJoint = childBase->AttachFixedJoint(parentLink);
    ASSERT_NE(nullptr, fixedJoint);
    fixedJoint->SetTransformFromParent(
        parentLink->FrameDataRelativeToWorld().pose.inverse() *
        childBase->FrameDataRelativeToWorld().pose);

    // Step once, then query child_tip to warm the FK cache.
    gz::physics::ForwardStep::Input input;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Output output;
    world->Step(output, state, input);

    const Eigen::Vector3d tipBefore =
        childTip->FrameDataRelativeToWorld().pose.translation();
    EXPECT_PRED_FORMAT2(
        AssertVectorApprox(1e-3), Eigen::Vector3d(1, 0, 2), tipBefore);

    // Teleport parent without stepping -> enforceFixedConstraint moves child
    // and must invalidate child's FK cache before the next query.
    auto parentFg = parentModel->FindFreeGroup();
    ASSERT_NE(nullptr, parentFg);
    parentFg->SetWorldPose(gz::math::eigen3::convert(
        gz::math::Pose3d(3, -2, 1, 0, 0, 0)));

    const Eigen::Vector3d tipAfter =
        childTip->FrameDataRelativeToWorld().pose.translation();
    EXPECT_PRED_FORMAT2(
        AssertVectorApprox(1e-3), Eigen::Vector3d(4, -2, 2), tipAfter);
  }
}

int main(int argc, char *argv[])
{
  ::testing::InitGoogleTest(&argc, argv);

  if (!SimulationFeaturesTest<Features>::init(
       argc, argv))
    return -1;
  return RUN_ALL_TESTS();
}
