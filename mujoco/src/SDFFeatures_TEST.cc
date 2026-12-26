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

#include <gtest/gtest.h>
#include <limits>
#include <set>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/Joint.hh>
#include <gz/physics/RemoveEntities.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/sdf/ConstructCollision.hh>
#include <gz/physics/sdf/ConstructModel.hh>
#include <gz/physics/sdf/ConstructWorld.hh>
#include <gz/physics/sdf/ConstructNestedModel.hh>
#include <gz/plugin/Loader.hh>
#include <sdf/Collision.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>
#include <test/Resources.hh>
#include <test/Utils.hh>

#include "test/common_test/Worlds.hh"

#include "Base.hh"
#include <mujoco/mujoco.h>

using namespace gz;

struct TestFeatureList : physics::FeatureList<
    physics::ForwardStep,
    physics::GetBasicJointState,
    physics::GetEngineInfo,
    physics::GetJointFromModel,
    physics::GetWorldFromEngine,
    physics::GetModelFromWorld,
    physics::GetLinkFromModel,
    physics::GetShapeFromLink,
    physics::SetJointVelocityCommandFeature,
    physics::SetJointVelocityLimitsFeature,
    physics::sdf::ConstructSdfModel,
    physics::sdf::ConstructSdfWorld,
    physics::sdf::ConstructSdfNestedModel,
    physics::sdf::ConstructSdfCollision,
    physics::RemoveEntities
> { };

using World = physics::World3d<TestFeatureList>;
using WorldPtr = physics::World3dPtr<TestFeatureList>;
using ModelPtr = physics::Model3dPtr<TestFeatureList>;
using LinkPtr = physics::Link3dPtr<TestFeatureList>;
using ShapePtr = physics::Shape3dPtr<TestFeatureList>;

/////////////////////////////////////////////////
auto LoadEngine()
{
  plugin::Loader loader;
  loader.LoadLib(mujoco_plugin_LIB);

  plugin::PluginPtr mujoco =
      loader.Instantiate("gz::physics::mujoco::Plugin");

  auto engine =
      physics::RequestEngine3d<TestFeatureList>::From(mujoco);
  return engine;
}

enum class LoaderType
{
  Whole,
  Piecemeal
};

/////////////////////////////////////////////////
WorldPtr LoadWorldWhole(const std::string &_world)
{
  auto engine = LoadEngine();
  EXPECT_NE(nullptr, engine);

  sdf::Root root;
  const sdf::Errors &errors = root.Load(_world);
  EXPECT_EQ(0u, errors.size());
  for (const auto & error : errors)
  {
    std::cout << error << std::endl;
  }

  EXPECT_EQ(1u, root.WorldCount());
  const sdf::World *sdfWorld = root.WorldByIndex(0);
  EXPECT_NE(nullptr, sdfWorld);

  auto world = engine->ConstructWorld(*sdfWorld);
  EXPECT_NE(nullptr, world);

  return world;
}

/////////////////////////////////////////////////
WorldPtr LoadWorldWholeString(const std::string &_worldSdf)
{
  auto engine = LoadEngine();
  EXPECT_NE(nullptr, engine);

  sdf::Root root;
  const sdf::Errors &errors = root.LoadSdfString(_worldSdf);
  EXPECT_EQ(0u, errors.size());
  for (const auto & error : errors)
  {
    std::cout << error << std::endl;
  }

  EXPECT_EQ(1u, root.WorldCount());
  const sdf::World *sdfWorld = root.WorldByIndex(0);
  EXPECT_NE(nullptr, sdfWorld);

  auto world = engine->ConstructWorld(*sdfWorld);
  EXPECT_NE(nullptr, world);

  return world;
}

/////////////////////////////////////////////////
class SDFFeatures_TEST : public ::testing::TestWithParam<LoaderType>
{
  public: WorldPtr LoadWorld(const std::string &_world)
  {
    switch(this->GetParam())
    {
      case LoaderType::Whole:
        return LoadWorldWhole(_world);
      // case LoaderType::Piecemeal:
      //   return LoadWorldPiecemeal(_world);
      default:
        std::cout << "Unknown LoaderType "
                  << std::underlying_type_t<LoaderType>(this->GetParam())
                  << " Using LoadWorldWhole" << std::endl;
        return LoadWorldWhole(_world);
    }
  }

  public: WorldPtr LoadWorldString(const std::string &_worldSdf)
  {
    switch(this->GetParam())
    {
      case LoaderType::Whole:
        return LoadWorldWholeString(_worldSdf);
      default:
        std::cout << "Unknown LoaderType "
                  << std::underlying_type_t<LoaderType>(this->GetParam())
                  << " Using LoadWorldWholeString" << std::endl;
        return LoadWorldWholeString(_worldSdf);
    }
  }
};
/////////////////////////////////////////////////
// Test that the mujoco plugin loaded all the relevant information correctly.
TEST_P(SDFFeatures_TEST, CheckMujocoData)
{
  common::Console::SetVerbosity(4);
  using gz::physics::mujoco::Base;
  WorldPtr world = this->LoadWorld(common_test::worlds::kTestWorld);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());
  EXPECT_EQ(9u, worldInfo->models.size());
  auto *m = worldInfo->mjModelObj;
  auto *spec = worldInfo->mjSpecObj;
  ASSERT_NE(nullptr, m);
  auto *worldBody = worldInfo->body;
  ASSERT_NE(nullptr, worldBody);

  auto getNumNodesInTree = [&](const mjsBody *_root)
  {
    auto bodyId = mjs_getId(_root->element);
    auto treeId = m->body_treeid[bodyId];
    return m->tree_bodynum[treeId];
  };

  auto doublePendulum = mjs_findChild(
      worldBody, Base::JoinNames("double_pendulum_with_base", "base").c_str());
  EXPECT_EQ(3, getNumNodesInTree(doublePendulum));

  auto verify = [](const mjsJoint *joint, double damping, double friction,
                   double springRest, double stiffness, double lower,
                   double upper, double maxForce)
  {
    // Element 0 of the damping/stiffness polynomials is the linear coefficient,
    // which is the only one SDFormat populates.
    EXPECT_DOUBLE_EQ(damping, joint->damping[0]);
    EXPECT_DOUBLE_EQ(friction, joint->frictionloss);
    EXPECT_DOUBLE_EQ(springRest, joint->springref);
    EXPECT_DOUBLE_EQ(stiffness, joint->stiffness[0]);
    EXPECT_DOUBLE_EQ(lower, joint->range[0]);
    EXPECT_DOUBLE_EQ(upper, joint->range[1]);
    EXPECT_DOUBLE_EQ(-maxForce, joint->actfrcrange[0]);
    EXPECT_DOUBLE_EQ(maxForce, joint->actfrcrange[1]);
  };
  // Test that things were parsed correctly. These values are either stated or
  // implied in the test.world SDF file.
  auto joint1 = mjs_asJoint(mjs_findElement(
      spec, mjtObj::mjOBJ_JOINT,
      Base::JoinNames("double_pendulum_with_base", "upper_joint").c_str()));
  ASSERT_NE(nullptr, joint1);
  verify(joint1, 3.0, 0.0, 0.0, 0.0, -std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity());

  auto joint2 = mjs_asJoint(mjs_findElement(
      spec, mjtObj::mjOBJ_JOINT,
      Base::JoinNames("double_pendulum_with_base", "lower_joint").c_str()));
  ASSERT_NE(nullptr, joint2);
  verify(joint2, 3.0, 0.0, 0.0, 0.0, -std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity());

  for (const auto *joint : {joint1, joint2})
  {
    EXPECT_DOUBLE_EQ(1.0, joint->axis[0]);
    EXPECT_DOUBLE_EQ(0.0, joint->axis[1]);
    EXPECT_DOUBLE_EQ(0.0, joint->axis[2]);
  }

  {
    int j1Id = mj_name2id(m, mjOBJ_JOINT,
                          Base::JoinNames("joint_limit_test", "j1").c_str());
    ASSERT_NE(-1, j1Id);

    // Verify compiled joint limits in mjModel
    // If compiler.degree was true, the input -0.5 would be interpreted as -0.5
    // degrees, which compiles to -0.0087 radians.
    // With compiler.degree = false, it is interpreted as -0.5 radians.
    EXPECT_NEAR(-0.5, m->jnt_range[2 * j1Id], 1e-4);
    EXPECT_NEAR(0.5, m->jnt_range[2 * j1Id + 1], 1e-4);
  }

  {
    auto freeBodyLink =
        mjs_findChild(worldBody, Base::JoinNames("free_body", "link").c_str());

    ASSERT_NE(nullptr, freeBodyLink);
    EXPECT_EQ(1, getNumNodesInTree(freeBodyLink));

    EXPECT_DOUBLE_EQ(0.0, freeBodyLink->pos[0]);
    EXPECT_DOUBLE_EQ(10.0, freeBodyLink->pos[1]);
    EXPECT_DOUBLE_EQ(10.0, freeBodyLink->pos[2]);
  }

  {
    auto ballJointTestLink = mjs_findChild(
        worldBody, Base::JoinNames("ball_joint_test", "link0").c_str());
    EXPECT_EQ(2, getNumNodesInTree(ballJointTestLink));

    auto ballJoint = mjs_asJoint(
        mjs_findElement(spec, mjtObj::mjOBJ_JOINT,
                        Base::JoinNames("ball_joint_test", "j0").c_str()));
    ASSERT_NE(nullptr, ballJoint);
  }

  {
    auto screwJointTestLink = mjs_findChild(
        worldBody, Base::JoinNames("screw_joint_test", "link0").c_str());
    EXPECT_EQ(2, getNumNodesInTree(screwJointTestLink));

    auto screwJoint1 = mjs_asJoint(
        mjs_findElement(spec, mjtObj::mjOBJ_JOINT,
                        Base::JoinNames("screw_joint_test", "j0").c_str()));
    ASSERT_NE(nullptr, screwJoint1);
    EXPECT_EQ(mjtJoint::mjJNT_HINGE, screwJoint1->type);

    auto screwJoint2 = mjs_asJoint(
        mjs_findElement(
            spec, mjtObj::mjOBJ_JOINT,
            Base::JoinNames("screw_joint_test", "j0_axis2").c_str()));
    ASSERT_NE(nullptr, screwJoint2);
    EXPECT_EQ(mjtJoint::mjJNT_SLIDE, screwJoint2->type);

    // Assert screw joint equality constraint inside compiled mjModel m
    bool foundScrewEquality = false;
    for (int i = 0; i < m->neq; ++i)
    {
      if (m->eq_type[i] == mjEQ_JOINT)
      {
        int j0Id = mj_name2id(
            m, mjOBJ_JOINT,
            Base::JoinNames("screw_joint_test", "j0").c_str());
        int j0Axis2Id = mj_name2id(
            m, mjOBJ_JOINT,
            Base::JoinNames("screw_joint_test", "j0_axis2").c_str());
        if (m->eq_obj1id[i] == j0Axis2Id && m->eq_obj2id[i] == j0Id)
        {
          foundScrewEquality = true;
          // Assert gear ratio coefficient:
          // data[1] = pitch = 2.0 / 2pi = 1.0 / pi
          EXPECT_DOUBLE_EQ(2.0 / (2.0 * mjPI), m->eq_data[i * mjNEQDATA + 1]);
          break;
        }
      }
    }
    EXPECT_TRUE(foundScrewEquality);
  }
}

/////////////////////////////////////////////////
TEST_P(SDFFeatures_TEST, TopLevelModelWithNonZeroRootLinkPose)
{
  std::string worldStr = R"(
  <sdf version="1.10">
    <world name="test_world">
      <model name="my_model">
        <pose>1 2 3  0 0 1.57079632679</pose>
        <link name="my_root_link">
          <pose>0 1 0  1.57079632679 0 0</pose>
        </link>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());

  EXPECT_EQ(1u, worldInfo->models.size());

  using gz::physics::mujoco::Base;
  auto worldBody = worldInfo->body;

  auto rootLink = mjs_findChild(
      worldBody, Base::JoinNames("my_model", "my_root_link").c_str());
  ASSERT_NE(nullptr, rootLink);

  gz::math::Pose3d modelPose(1, 2, 3, 0, 0, GZ_PI/2);
  gz::math::Pose3d linkPose(0, 1, 0, GZ_PI/2, 0, 0);

  gz::math::Pose3d expectedLinkPoseInWorld = modelPose * linkPose;

  EXPECT_NEAR(
      expectedLinkPoseInWorld.Pos().X(), rootLink->pos[0], 1e-6);
  EXPECT_NEAR(
      expectedLinkPoseInWorld.Pos().Y(), rootLink->pos[1], 1e-6);
  EXPECT_NEAR(
      expectedLinkPoseInWorld.Pos().Z(), rootLink->pos[2], 1e-6);

  EXPECT_NEAR(
      expectedLinkPoseInWorld.Rot().W(), rootLink->quat[0], 1e-6);
  EXPECT_NEAR(
      expectedLinkPoseInWorld.Rot().X(), rootLink->quat[1], 1e-6);
  EXPECT_NEAR(
      expectedLinkPoseInWorld.Rot().Y(), rootLink->quat[2], 1e-6);
  EXPECT_NEAR(
      expectedLinkPoseInWorld.Rot().Z(), rootLink->quat[3], 1e-6);
}

/////////////////////////////////////////////////
TEST_P(SDFFeatures_TEST, UniversalJoint)
{
  common::Console::SetVerbosity(4);
  using gz::physics::mujoco::Base;
  std::string worldStr = R"(
  <sdf version="1.9">
    <world name="test_world">
      <model name="universal_joint_test">
        <link name="link0"/>
        <link name="link1"/>
        <joint name="j0" type="universal">
          <parent>link0</parent>
          <child>link1</child>
          <axis>
            <xyz>1 0 0</xyz>
            <dynamics>
              <damping>0.2</damping>
            </dynamics>
          </axis>
          <axis2>
            <xyz>0 1 0</xyz>
            <dynamics>
              <damping>0.3</damping>
            </dynamics>
          </axis2>
        </joint>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());
  EXPECT_EQ(1u, worldInfo->models.size());
  auto *m = worldInfo->mjModelObj;
  auto *spec = worldInfo->mjSpecObj;
  ASSERT_NE(nullptr, m);
  auto *worldBody = worldInfo->body;
  ASSERT_NE(nullptr, worldBody);

  auto getNumNodesInTree = [&](const mjsBody *_root)
  {
    auto bodyId = mjs_getId(_root->element);
    auto treeId = m->body_treeid[bodyId];
    return m->tree_bodynum[treeId];
  };

  auto verify = [](const mjsJoint *joint, double damping, double friction,
                   double springRest, double stiffness, double lower,
                   double upper, double maxForce)
  {
    // Element 0 of the damping/stiffness polynomials is the linear coefficient,
    // which is the only one SDFormat populates.
    EXPECT_DOUBLE_EQ(damping, joint->damping[0]);
    EXPECT_DOUBLE_EQ(friction, joint->frictionloss);
    EXPECT_DOUBLE_EQ(springRest, joint->springref);
    EXPECT_DOUBLE_EQ(stiffness, joint->stiffness[0]);
    EXPECT_DOUBLE_EQ(lower, joint->range[0]);
    EXPECT_DOUBLE_EQ(upper, joint->range[1]);
    EXPECT_DOUBLE_EQ(-maxForce, joint->actfrcrange[0]);
    EXPECT_DOUBLE_EQ(maxForce, joint->actfrcrange[1]);
  };

  auto universalJointTestLink = mjs_findChild(
      worldBody, Base::JoinNames("universal_joint_test", "link0").c_str());
  EXPECT_EQ(2, getNumNodesInTree(universalJointTestLink));

  auto universalJoint1 = mjs_asJoint(
      mjs_findElement(spec, mjtObj::mjOBJ_JOINT,
                      Base::JoinNames("universal_joint_test", "j0").c_str()));
  ASSERT_NE(nullptr, universalJoint1);
  verify(universalJoint1, 0.2, 0.0, 0.0, 0.0,
         -std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(1.0, universalJoint1->axis[0]);
  EXPECT_DOUBLE_EQ(0.0, universalJoint1->axis[1]);
  EXPECT_DOUBLE_EQ(0.0, universalJoint1->axis[2]);

  auto universalJoint2 = mjs_asJoint(
      mjs_findElement(
          spec, mjtObj::mjOBJ_JOINT,
          Base::JoinNames("universal_joint_test", "j0_axis2").c_str()));
  ASSERT_NE(nullptr, universalJoint2);
  verify(universalJoint2, 0.3, 0.0, 0.0, 0.0,
         -std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(0.0, universalJoint2->axis[0]);
  EXPECT_DOUBLE_EQ(1.0, universalJoint2->axis[1]);
  EXPECT_DOUBLE_EQ(0.0, universalJoint2->axis[2]);
}

/////////////////////////////////////////////////
// Test that models can be removed from the world.
TEST_P(SDFFeatures_TEST, ModelRemoval)
{
  WorldPtr world = this->LoadWorld(common_test::worlds::kShapesWorld);
  ASSERT_NE(nullptr, world);

  std::size_t modelCount = world->GetModelCount();
  EXPECT_GT(modelCount, 0u);

  // Get a specific model
  const std::string modelName = "box";
  ModelPtr model = world->GetModel(modelName);
  ASSERT_NE(nullptr, model);

  // Try to remove a model with an out-of-bounds index, should return false
  EXPECT_FALSE(world->RemoveModel(modelCount));

  EXPECT_TRUE(world->RemoveModel(model));

  // The model should be removed from the world's model list immediately
  EXPECT_EQ(modelCount - 1, world->GetModelCount());

  // Try to get it again, should return nullptr
  EXPECT_EQ(nullptr, world->GetModel(modelName));

  // Try to remove it again, should return false
  EXPECT_FALSE(world->RemoveModel(modelName));
}

/////////////////////////////////////////////////
// Test that we can construct a nested model.
TEST_P(SDFFeatures_TEST, ConstructSdfNestedModel)
{
  std::string worldStr = R"(
  <sdf version="1.10">
    <world name="test_world">
      <model name="parent_model">
        <pose>1 2 3  0 0 1.57079632679</pose>
        <link name="parent_link"/>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto parentModel = world->GetModel("parent_model");
  ASSERT_NE(nullptr, parentModel);

  std::string nestedSdfStr = R"(
  <sdf version="1.10">
    <model name="nested_model">
      <pose>1 0 0  0 0 -1.57079632679</pose>
      <link name="nested_link"/>
    </model>
  </sdf>)";
  sdf::Root root;
  const sdf::Errors &errors = root.LoadSdfString(nestedSdfStr);
  EXPECT_EQ(0u, errors.size());

  const sdf::Model *nestedSdf = root.Model();
  ASSERT_NE(nullptr, nestedSdf);

  auto nestedModelId = parentModel->ConstructNestedModel(*nestedSdf);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());

  // ModelInfo size should increase (1 for parent_model, 1 for nested_model)
  EXPECT_EQ(2u, worldInfo->models.size());

  using gz::physics::mujoco::Base;
  auto parentModelInfo = worldInfo->models.at(
      Base::JoinNames("test_world", "parent_model"));
  ASSERT_NE(nullptr, parentModelInfo);

  auto nestedModelInfo = worldInfo->models.at(
      Base::JoinNames("test_world", "parent_model::nested_model"));
  ASSERT_NE(nullptr, nestedModelInfo);

  EXPECT_EQ(nullptr, parentModelInfo->parentModelInfo);
  EXPECT_EQ(parentModelInfo.get(), nestedModelInfo->parentModelInfo);

  auto worldBody = worldInfo->body;
  auto nestedLinkBody = mjs_findChild(
      worldBody,
      Base::JoinNames("parent_model::nested_model", "nested_link").c_str());
  ASSERT_NE(nullptr, nestedLinkBody);

  // Verify that nestedLinkBody is a direct child of the world body.
  auto parentBody = mjs_getParent(nestedLinkBody->element);
  ASSERT_NE(nullptr, parentBody);
  EXPECT_STREQ("world", mjs_getString(mjs_getName(parentBody->element)));

  // Verify that it has a free joint.
  auto firstChildElement =
      mjs_firstChild(nestedLinkBody, mjtObj::mjOBJ_JOINT, 0);
  ASSERT_NE(nullptr, firstChildElement);
  auto firstJoint = mjs_asJoint(firstChildElement);
  ASSERT_NE(nullptr, firstJoint);
  EXPECT_EQ(mjJNT_FREE, firstJoint->type);

  // Verify absolute pose of the nested link body.
  // parent_model absolute pose: [1, 2, 3, 0, 0, pi/2]
  // nested_model relative pose: [1, 0, 0, 0, 0, -pi/2]
  // expected absolute pose: [1, 3, 3, 0, 0, 0]
  EXPECT_NEAR(1.0, nestedLinkBody->pos[0], 1e-6);
  EXPECT_NEAR(3.0, nestedLinkBody->pos[1], 1e-6);
  EXPECT_NEAR(3.0, nestedLinkBody->pos[2], 1e-6);

  EXPECT_NEAR(1.0, nestedLinkBody->quat[0], 1e-6);
  EXPECT_NEAR(0.0, nestedLinkBody->quat[1], 1e-6);
  EXPECT_NEAR(0.0, nestedLinkBody->quat[2], 1e-6);
  EXPECT_NEAR(0.0, nestedLinkBody->quat[3], 1e-6);
}

/////////////////////////////////////////////////
// Test nested model construction with joints and collisions.
TEST_P(SDFFeatures_TEST, NestedModelsJointsAndCollisions)
{
  std::string worldStr = R"(
  <sdf version="1.10">
    <world name="test_world">
      <model name="parent_model">
        <link name="parent_link">
          <collision name="c1"><geometry><box><size>1 1 1</size></box></geometry></collision>
        </link>
        <model name="nested_model_1">
          <link name="nested_link_1">
            <collision name="c2"><geometry><box><size>1 1 1</size></box></geometry></collision>
          </link>
          <link name="nested_link_2">
            <collision name="c3"><geometry><box><size>1 1 1</size></box></geometry></collision>
          </link>
          <joint name="revolute_joint" type="revolute">
            <parent>nested_link_1</parent>
            <child>nested_link_2</child>
            <axis><xyz>0 0 1</xyz></axis>
          </joint>

          <model name="nested_model_2">
            <link name="nested_link_3">
              <collision name="c4"><geometry><box><size>1 1 1</size></box></geometry></collision>
            </link>
            <link name="nested_link_4">
              <collision name="c5"><geometry><box><size>1 1 1</size></box></geometry></collision>
            </link>
            <link name="nested_link_5">
              <collision name="c6"><geometry><box><size>1 1 1</size></box></geometry></collision>
            </link>
            <joint name="ball_joint" type="ball">
              <parent>nested_link_3</parent>
              <child>nested_link_4</child>
            </joint>
            <joint name="fixed_joint" type="fixed">
              <parent>nested_link_4</parent>
              <child>nested_link_5</child>
            </joint>
          </model>
        </model>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());

  // Parent + nested_model_1 + nested_model_2 = 3 models
  EXPECT_EQ(3u, worldInfo->models.size());

  auto *spec = worldInfo->mjSpecObj;
  ASSERT_NE(nullptr, spec);

  // Expect 6 links total. Since they are all under the parent_model,
  // we check the body tree recursively.
  using gz::physics::mujoco::Base;
  auto worldBody = worldInfo->body;

  auto parentLink = mjs_findChild(
      worldBody, Base::JoinNames("parent_model", "parent_link").c_str());
  ASSERT_NE(nullptr, parentLink);

  auto nestedLink1 = mjs_findChild(
      worldBody,
      Base::JoinNames(
          "parent_model::nested_model_1", "nested_link_1").c_str());
  ASSERT_NE(nullptr, nestedLink1);

  auto nestedLink5 = mjs_findChild(
      worldBody,
      Base::JoinNames(
          "parent_model::nested_model_1::nested_model_2",
          "nested_link_5").c_str());
  ASSERT_NE(nullptr, nestedLink5);

  // Verify joints
  auto revJoint = mjs_asJoint(mjs_findElement(
      spec, mjtObj::mjOBJ_JOINT,
      Base::JoinNames(
          "parent_model::nested_model_1", "revolute_joint").c_str()));
  ASSERT_NE(nullptr, revJoint);
  EXPECT_EQ(mjtJoint::mjJNT_HINGE, revJoint->type);

  auto ballJoint = mjs_asJoint(mjs_findElement(
      spec, mjtObj::mjOBJ_JOINT,
      Base::JoinNames(
          "parent_model::nested_model_1::nested_model_2",
          "ball_joint").c_str()));
  ASSERT_NE(nullptr, ballJoint);
  EXPECT_EQ(mjtJoint::mjJNT_BALL, ballJoint->type);

  // Verify contact exclusions (self-collision disabled by default)
  // Exclusions only apply between links within the same model:
  // - parent_model (1 link) -> 0 exclusions
  // - nested_model_1 (2 links) -> 1 exclusion
  // - nested_model_2 (3 links) -> 3 exclusions
  // Total = 4 exclusions
  std::set<std::pair<std::string, std::string>> exclusions;
  for (mjsElement *elem = mjs_firstElement(spec, mjOBJ_EXCLUDE); elem;
       elem = mjs_nextElement(spec, elem))
  {
    mjsExclude *exclude = mjs_asExclude(elem);
    ASSERT_NE(nullptr, exclude);
    std::string b1 = mjs_getString(exclude->bodyname1);
    std::string b2 = mjs_getString(exclude->bodyname2);
    if (b1 < b2)
    {
      exclusions.insert({b1, b2});
    }
    else
    {
      exclusions.insert({b2, b1});
    }
  }

  EXPECT_EQ(4u, exclusions.size());

  auto hasExclusion = [&](const std::string &b1, const std::string &b2) {
    if (b1 < b2)
      return exclusions.find({b1, b2}) != exclusions.end();
    else
      return exclusions.find({b2, b1}) != exclusions.end();
  };

  // Exclusions within nested_model_1
  EXPECT_TRUE(hasExclusion(
      "parent_model::nested_model_1::nested_link_1",
      "parent_model::nested_model_1::nested_link_2"));

  // Exclusions within nested_model_2
  EXPECT_TRUE(hasExclusion(
      "parent_model::nested_model_1::nested_model_2::nested_link_3",
      "parent_model::nested_model_1::nested_model_2::nested_link_4"));
  EXPECT_TRUE(hasExclusion(
      "parent_model::nested_model_1::nested_model_2::nested_link_3",
      "parent_model::nested_model_1::nested_model_2::nested_link_5"));
  EXPECT_TRUE(hasExclusion(
      "parent_model::nested_model_1::nested_model_2::nested_link_4",
      "parent_model::nested_model_1::nested_model_2::nested_link_5"));

  // No exclusions between parent and child models
  EXPECT_FALSE(hasExclusion(
      "parent_model::parent_link",
      "parent_model::nested_model_1::nested_link_1"));
  EXPECT_FALSE(hasExclusion(
      "parent_model::nested_model_1::nested_link_1",
      "parent_model::nested_model_1::nested_model_2::nested_link_5"));
}

/////////////////////////////////////////////////
// Test nested models with cross-boundary joints.
TEST_P(SDFFeatures_TEST, CrossBoundaryJoints)
{
  std::string worldStr = R"(
  <sdf version="1.10">
    <world name="test_world">
      <model name="parent_model">
        <pose>1 2 3  0 0 1.57079632679</pose>
        <link name="parent_link">
          <pose>0 1 0  1.57079632679 0 0</pose>
        </link>
        <model name="nested_model">
          <pose>1 0 0  0 0 -1.57079632679</pose>
          <link name="nested_link">
            <pose>0 0 2  0 1.57079632679 0</pose>
          </link>
        </model>
        <joint name="parent_to_nested_joint" type="revolute">
          <parent>parent_link</parent>
          <child>nested_model::nested_link</child>
          <axis><xyz>0 0 1</xyz></axis>
        </joint>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());

  EXPECT_EQ(2u, worldInfo->models.size());

  auto *spec = worldInfo->mjSpecObj;
  ASSERT_NE(nullptr, spec);

  using gz::physics::mujoco::Base;
  auto worldBody = worldInfo->body;

  auto parentLink = mjs_findChild(
      worldBody, Base::JoinNames("parent_model", "parent_link").c_str());
  ASSERT_NE(nullptr, parentLink);

  auto nestedLink = mjs_findChild(
      worldBody,
      Base::JoinNames("parent_model::nested_model", "nested_link").c_str());
  ASSERT_NE(nullptr, nestedLink);

  gz::math::Pose3d parentModelPose(1, 2, 3, 0, 0, GZ_PI/2);
  gz::math::Pose3d parentLinkPose(0, 1, 0, GZ_PI/2, 0, 0);
  gz::math::Pose3d expectedParentLinkPoseInWorld =
      parentModelPose * parentLinkPose;

  EXPECT_NEAR(
      expectedParentLinkPoseInWorld.Pos().X(), parentLink->pos[0], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInWorld.Pos().Y(), parentLink->pos[1], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInWorld.Pos().Z(), parentLink->pos[2], 1e-6);

  EXPECT_NEAR(
      expectedParentLinkPoseInWorld.Rot().W(), parentLink->quat[0], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInWorld.Rot().X(), parentLink->quat[1], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInWorld.Rot().Y(), parentLink->quat[2], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInWorld.Rot().Z(), parentLink->quat[3], 1e-6);

  gz::math::Pose3d nestedModelPose(1, 0, 0, 0, 0, -GZ_PI/2);
  gz::math::Pose3d nestedLinkPose(0, 0, 2, 0, GZ_PI/2, 0);
  gz::math::Pose3d expectedNestedLinkPoseInParent =
      parentLinkPose.Inverse() * nestedModelPose * nestedLinkPose;

  EXPECT_NEAR(
      expectedNestedLinkPoseInParent.Pos().X(), nestedLink->pos[0], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInParent.Pos().Y(), nestedLink->pos[1], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInParent.Pos().Z(), nestedLink->pos[2], 1e-6);

  EXPECT_NEAR(
      expectedNestedLinkPoseInParent.Rot().W(), nestedLink->quat[0], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInParent.Rot().X(), nestedLink->quat[1], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInParent.Rot().Y(), nestedLink->quat[2], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInParent.Rot().Z(), nestedLink->quat[3], 1e-6);

  // Verify the joint was added
  auto revJoint = mjs_asJoint(mjs_findElement(
      spec, mjtObj::mjOBJ_JOINT,
      Base::JoinNames("parent_model", "parent_to_nested_joint").c_str()));
  ASSERT_NE(nullptr, revJoint);
  EXPECT_EQ(mjtJoint::mjJNT_HINGE, revJoint->type);
}

/////////////////////////////////////////////////
// Test nested models with cross-boundary joints, where parent is in
// nested model and child is in top level model.
TEST_P(SDFFeatures_TEST, CrossBoundaryJointsInverted)
{
  std::string worldStr = R"(
  <sdf version="1.10">
    <world name="test_world">
      <model name="parent_model">
        <pose>1 2 3  0 0 1.57079632679</pose>
        <link name="parent_link">
          <pose>0 1 0  1.57079632679 0 0</pose>
        </link>
        <model name="nested_model">
          <pose>1 0 0  0 0 -1.57079632679</pose>
          <link name="nested_link">
            <pose>0 0 2  0 1.57079632679 0</pose>
          </link>
        </model>
        <joint name="nested_to_parent_joint" type="revolute">
          <parent>nested_model::nested_link</parent>
          <child>parent_link</child>
          <axis><xyz>0 0 1</xyz></axis>
        </joint>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());

  EXPECT_EQ(2u, worldInfo->models.size());

  auto *spec = worldInfo->mjSpecObj;
  ASSERT_NE(nullptr, spec);

  using gz::physics::mujoco::Base;
  auto worldBody = worldInfo->body;

  auto parentLink = mjs_findChild(
      worldBody, Base::JoinNames("parent_model", "parent_link").c_str());
  ASSERT_NE(nullptr, parentLink);

  auto nestedLink = mjs_findChild(
      worldBody,
      Base::JoinNames("parent_model::nested_model", "nested_link").c_str());
  ASSERT_NE(nullptr, nestedLink);

  gz::math::Pose3d parentModelPose(1, 2, 3, 0, 0, GZ_PI/2);
  gz::math::Pose3d parentLinkPose(0, 1, 0, GZ_PI/2, 0, 0);
  gz::math::Pose3d nestedModelPose(1, 0, 0, 0, 0, -GZ_PI/2);
  gz::math::Pose3d nestedLinkPose(0, 0, 2, 0, GZ_PI/2, 0);

  gz::math::Pose3d expectedNestedLinkPoseInWorld =
      parentModelPose * nestedModelPose * nestedLinkPose;

  EXPECT_NEAR(
      expectedNestedLinkPoseInWorld.Pos().X(), nestedLink->pos[0], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInWorld.Pos().Y(), nestedLink->pos[1], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInWorld.Pos().Z(), nestedLink->pos[2], 1e-6);

  EXPECT_NEAR(
      expectedNestedLinkPoseInWorld.Rot().W(), nestedLink->quat[0], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInWorld.Rot().X(), nestedLink->quat[1], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInWorld.Rot().Y(), nestedLink->quat[2], 1e-6);
  EXPECT_NEAR(
      expectedNestedLinkPoseInWorld.Rot().Z(), nestedLink->quat[3], 1e-6);

  gz::math::Pose3d expectedParentLinkPoseInWorld =
      parentModelPose * parentLinkPose;
  gz::math::Pose3d expectedParentLinkPoseInParent =
      expectedNestedLinkPoseInWorld.Inverse() * expectedParentLinkPoseInWorld;

  EXPECT_NEAR(
      expectedParentLinkPoseInParent.Pos().X(), parentLink->pos[0], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInParent.Pos().Y(), parentLink->pos[1], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInParent.Pos().Z(), parentLink->pos[2], 1e-6);

  EXPECT_NEAR(
      expectedParentLinkPoseInParent.Rot().W(), parentLink->quat[0], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInParent.Rot().X(), parentLink->quat[1], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInParent.Rot().Y(), parentLink->quat[2], 1e-6);
  EXPECT_NEAR(
      expectedParentLinkPoseInParent.Rot().Z(), parentLink->quat[3], 1e-6);

  // Verify the joint was added
  auto revJoint = mjs_asJoint(mjs_findElement(
      spec, mjtObj::mjOBJ_JOINT,
      Base::JoinNames("parent_model", "nested_to_parent_joint").c_str()));
  ASSERT_NE(nullptr, revJoint);
  EXPECT_EQ(mjtJoint::mjJNT_HINGE, revJoint->type);
}


/////////////////////////////////////////////////
// Test self-collision exclusions count and presence for nested models.
TEST_P(SDFFeatures_TEST, NestedModelSelfCollideExclusions)
{
  WorldPtr world = this->LoadWorld(
      common_test::worlds::kNestedModelSelfCollideSdf);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());
  auto *spec = worldInfo->mjSpecObj;
  ASSERT_NE(nullptr, spec);

  std::set<std::pair<std::string, std::string>> exclusions;
  for (mjsElement *elem = mjs_firstElement(spec, mjOBJ_EXCLUDE); elem;
       elem = mjs_nextElement(spec, elem))
  {
    mjsExclude *exclude = mjs_asExclude(elem);
    ASSERT_NE(nullptr, exclude);
    std::string b1 = mjs_getString(exclude->bodyname1);
    std::string b2 = mjs_getString(exclude->bodyname2);
    if (b1 < b2)
    {
      exclusions.insert({b1, b2});
    }
    else
    {
      exclusions.insert({b2, b1});
    }
  }

  // Expect 12 exclusions total:
  // Case 1: 0 (parent) + 0 (child) = 0
  // Case 2: 0 (parent) + 3 (child: CC platform, CC dropper, PC dropper) = 3
  // Case 3: 3 (parent: platform_pp, dropper_pp, platform_pc) + 0 (child) = 3
  // Case 4: 3 (parent: platform_pp, dropper_pp, platform_pc) +
  //         3 (child: CC platform, CC dropper, PC dropper) = 6
  // Total = 0 + 3 + 3 + 6 = 12
  EXPECT_EQ(12u, exclusions.size());

  auto hasExclusion = [&](const std::string &b1, const std::string &b2) {
    if (b1 < b2)
      return exclusions.find({b1, b2}) != exclusions.end();
    else
      return exclusions.find({b2, b1}) != exclusions.end();
  };

  // Case 2 exclusions (only 1 within child_model)
  EXPECT_TRUE(hasExclusion(
      "case2_parent_true_child_false::child_model::child_platform_cc",
      "case2_parent_true_child_false::child_model::child_dropper_cc"));

  // Case 3 exclusions (only within parent)
  EXPECT_TRUE(hasExclusion(
      "case3_parent_false_child_true::parent_platform_pp",
      "case3_parent_false_child_true::parent_dropper_pp"));
  EXPECT_TRUE(hasExclusion(
      "case3_parent_false_child_true::parent_platform_pp",
      "case3_parent_false_child_true::parent_platform_pc"));
  EXPECT_TRUE(hasExclusion(
      "case3_parent_false_child_true::parent_dropper_pp",
      "case3_parent_false_child_true::parent_platform_pc"));

  // Case 4 exclusions (within parent)
  EXPECT_TRUE(hasExclusion(
      "case4_parent_false_child_false::parent_platform_pp",
      "case4_parent_false_child_false::parent_dropper_pp"));
  EXPECT_TRUE(hasExclusion(
      "case4_parent_false_child_false::parent_platform_pp",
      "case4_parent_false_child_false::parent_platform_pc"));
  EXPECT_TRUE(hasExclusion(
      "case4_parent_false_child_false::parent_dropper_pp",
      "case4_parent_false_child_false::parent_platform_pc"));
  // Case 4 exclusions (within child_model)
  EXPECT_TRUE(hasExclusion(
      "case4_parent_false_child_false::child_model::child_platform_cc",
      "case4_parent_false_child_false::child_model::child_dropper_cc"));
  EXPECT_TRUE(hasExclusion(
      "case4_parent_false_child_false::child_model::child_platform_cc",
      "case4_parent_false_child_false::child_model::child_dropper_pc"));
  EXPECT_TRUE(hasExclusion(
      "case4_parent_false_child_false::child_model::child_dropper_cc",
      "case4_parent_false_child_false::child_model::child_dropper_pc"));

  // NO cross-boundary exclusions should exist!
  EXPECT_FALSE(hasExclusion(
      "case3_parent_false_child_true::parent_platform_pc",
      "case3_parent_false_child_true::child_model::child_dropper_pc"));
}

/////////////////////////////////////////////////
TEST_P(SDFFeatures_TEST, ConstructSdfCollision)
{
  const std::string worldStr = R"(
  <sdf version="1.6">
    <world name="default">
      <model name="m1">
        <link name="l1">
          <collision name="c1">
            <geometry>
              <box><size>1 1 1</size></box>
            </geometry>
          </collision>
        </link>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto model = world->GetModel("m1");
  ASSERT_NE(nullptr, model);

  auto link = model->GetLink("l1");
  ASSERT_NE(nullptr, link);

  EXPECT_EQ(1u, link->GetShapeCount());

  sdf::Collision col;
  col.SetName("c1");
  auto shape = link->ConstructCollision(col);
  ASSERT_NE(nullptr, shape);
  EXPECT_EQ("c1", shape->GetName());

  sdf::Collision nonExistentCol;
  nonExistentCol.SetName("non_existent");
  EXPECT_EQ(nullptr, link->ConstructCollision(nonExistentCol));

  EXPECT_NE(nullptr, link->GetShape("c1"));
  EXPECT_EQ(nullptr, link->GetShape("non_existent"));
}

/////////////////////////////////////////////////
// Verify that loading a world with thousands of static bodies (high nbody,
// nv = 0) allocates sufficient arena memory for broadphase collision detection
// and does not fail with mj_stackAlloc out of memory.
TEST_P(SDFFeatures_TEST, ManyStaticModels)
{
  std::ostringstream sdfStream;
  sdfStream << "<sdf version='1.6'><world name='static_shapes_world'>\n";
  constexpr std::size_t kNumStaticModels = 3000;
  for (std::size_t i = 0; i < kNumStaticModels; ++i)
  {
    sdfStream << "<model name='static_box_" << i << "'>\n"
              << "  <static>true</static>\n"
              << "  <pose>" << (i * 2.0) << " 0 0.5 0 0 0</pose>\n"
              << "  <link name='link'>\n"
              << "    <collision name='collision'>\n"
              << "      <geometry><box><size>1 1 1</size></box></geometry>\n"
              << "    </collision>\n"
              << "  </link>\n"
              << "</model>\n";
  }
  sdfStream << "</world></sdf>";

  WorldPtr world = this->LoadWorldString(sdfStream.str());
  ASSERT_NE(nullptr, world);
  EXPECT_EQ(kNumStaticModels, world->GetModelCount());

  physics::ForwardStep::Output output;
  physics::ForwardStep::State state;
  physics::ForwardStep::Input input;
  world->Step(output, state, input);
}

/////////////////////////////////////////////////
// Collisions that use the same mesh file share one MuJoCo mesh asset, and
// another scale of the file gets its own. MuJoCo requires unique asset names,
// and the compile of a spec with repeated names fails and leaves an empty
// model.
TEST_P(SDFFeatures_TEST, SameMeshFileInSeveralCollisions)
{
  const std::string uri = gz::physics::test::resources::kRotatedBoxObj;
  const std::string worldStr = R"(
  <sdf version="1.9">
    <world name="default">
      <model name="static_steps">
        <static>true</static>
        <link name="link">
          <collision name="step_a">
            <geometry><mesh><uri>)" + uri + R"(</uri></mesh></geometry>
          </collision>
          <collision name="step_b">
            <pose>2 0 0 0 0 0</pose>
            <geometry><mesh><uri>)" + uri + R"(</uri></mesh></geometry>
          </collision>
          <collision name="step_big">
            <pose>4 0 0 0 0 0</pose>
            <geometry>
              <mesh><uri>)" + uri + R"(</uri><scale>2 2 2</scale></mesh>
            </geometry>
          </collision>
        </link>
      </model>
      <model name="body">
        <pose>0 0 3 0 0 0</pose>
        <link name="link">
          <inertial>
            <mass>1</mass>
            <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>
          </inertial>
          <collision name="box">
            <geometry><mesh><uri>)" + uri + R"(</uri></mesh></geometry>
          </collision>
        </link>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());
  const mjModel *m = worldInfo->mjModelObj;
  ASSERT_NE(nullptr, m);

  EXPECT_EQ(4, m->ngeom);
  EXPECT_EQ(2, m->nmesh);

  const int stepA = mj_name2id(m, mjOBJ_GEOM, "static_steps::link::step_a");
  const int stepB = mj_name2id(m, mjOBJ_GEOM, "static_steps::link::step_b");
  const int stepBig =
      mj_name2id(m, mjOBJ_GEOM, "static_steps::link::step_big");
  const int box = mj_name2id(m, mjOBJ_GEOM, "body::link::box");
  for (const int id : {stepA, stepB, stepBig, box})
  {
    ASSERT_GE(id, 0);
    EXPECT_EQ(mjGEOM_MESH, m->geom_type[id]);
  }

  // The geoms with scale 1 use the same mesh and the scaled one another.
  EXPECT_EQ(m->geom_dataid[stepA], m->geom_dataid[stepB]);
  EXPECT_EQ(m->geom_dataid[stepA], m->geom_dataid[box]);
  EXPECT_NE(m->geom_dataid[stepA], m->geom_dataid[stepBig]);
  EXPECT_NEAR(2.0 * m->geom_rbound[stepA], m->geom_rbound[stepBig], 1e-6);

  physics::ForwardStep::Output output;
  physics::ForwardStep::State state;
  physics::ForwardStep::Input input;
  world->Step(output, state, input);
}

/////////////////////////////////////////////////
// A mesh file that is new to the world, used by several collisions of a model
// constructed after the world was compiled, must still get one asset.
TEST_P(SDFFeatures_TEST, MeshAssetsAddedAfterCompile)
{
  const std::string worldStr = R"(
  <sdf version="1.9">
    <world name="default">
      <model name="a">
        <static>true</static>
        <link name="link">
          <collision name="c">
            <geometry><mesh><uri>)" +
      gz::physics::test::resources::kVShapeObj + R"(</uri></mesh></geometry>
          </collision>
        </link>
      </model>
    </world>
  </sdf>)";

  const std::string modelStr = R"(
  <sdf version="1.9">
    <model name="b">
      <static>true</static>
      <link name="link">
        <collision name="c1">
          <geometry><mesh><uri>)" +
      gz::physics::test::resources::kRotatedBoxObj + R"(</uri></mesh></geometry>
        </collision>
        <collision name="c2">
          <pose>2 0 0 0 0 0</pose>
          <geometry><mesh><uri>)" +
      gz::physics::test::resources::kRotatedBoxObj + R"(</uri></mesh></geometry>
        </collision>
      </link>
    </model>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);
  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());

  physics::ForwardStep::Output output;
  physics::ForwardStep::State state;
  physics::ForwardStep::Input input;
  world->Step(output, state, input);
  ASSERT_NE(nullptr, worldInfo->mjModelObj);
  EXPECT_EQ(1, worldInfo->mjModelObj->ngeom);
  EXPECT_EQ(1, worldInfo->mjModelObj->nmesh);

  sdf::Root root;
  const sdf::Errors &errors = root.LoadSdfString(modelStr);
  EXPECT_EQ(0u, errors.size());
  const sdf::Model *sdfModel = root.Model();
  ASSERT_NE(nullptr, sdfModel);

  // Construct the model, remove it, and construct it again. The mesh asset
  // stays in the spec when the model is removed.
  for (int i = 0; i < 2; ++i)
  {
    ASSERT_NE(nullptr, world->ConstructModel(*sdfModel));
    world->Step(output, state, input);

    const mjModel *m = worldInfo->mjModelObj;
    ASSERT_NE(nullptr, m);
    EXPECT_EQ(3, m->ngeom);
    EXPECT_EQ(2, m->nmesh);
    const int c1 = mj_name2id(m, mjOBJ_GEOM, "b::link::c1");
    const int c2 = mj_name2id(m, mjOBJ_GEOM, "b::link::c2");
    ASSERT_GE(c1, 0);
    ASSERT_GE(c2, 0);
    EXPECT_EQ(m->geom_dataid[c1], m->geom_dataid[c2]);

    ASSERT_TRUE(world->RemoveModel("b"));
    world->Step(output, state, input);
  }
}

/////////////////////////////////////////////////
// Cone collisions with the same name in different links, and cones of the same
// size, must not give repeated MuJoCo mesh asset names.
TEST_P(SDFFeatures_TEST, ConesInSeveralLinks)
{
  const std::string worldStr = R"(
  <sdf version="1.9">
    <world name="default">
      <model name="m1">
        <static>true</static>
        <link name="l1">
          <collision name="cone">
            <geometry><cone><radius>0.5</radius><length>1</length></cone>
            </geometry>
          </collision>
        </link>
        <link name="l2">
          <collision name="cone">
            <geometry><cone><radius>0.5</radius><length>1</length></cone>
            </geometry>
          </collision>
        </link>
      </model>
      <model name="m2">
        <static>true</static>
        <link name="l1">
          <collision name="cone">
            <geometry><cone><radius>0.25</radius><length>2</length></cone>
            </geometry>
          </collision>
        </link>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());
  const mjModel *m = worldInfo->mjModelObj;
  ASSERT_NE(nullptr, m);

  EXPECT_EQ(3, m->ngeom);
  EXPECT_EQ(2, m->nmesh);

  const int m1l1 = mj_name2id(m, mjOBJ_GEOM, "m1::l1::cone");
  const int m1l2 = mj_name2id(m, mjOBJ_GEOM, "m1::l2::cone");
  const int m2l1 = mj_name2id(m, mjOBJ_GEOM, "m2::l1::cone");
  for (const int id : {m1l1, m1l2, m2l1})
  {
    ASSERT_GE(id, 0);
    EXPECT_EQ(mjGEOM_MESH, m->geom_type[id]);
  }
  EXPECT_EQ(m->geom_dataid[m1l1], m->geom_dataid[m1l2]);
  EXPECT_NE(m->geom_dataid[m1l1], m->geom_dataid[m2l1]);
}

/////////////////////////////////////////////////
// A collision whose mesh file can't be loaded is left out, without leaving a
// mesh asset behind, and the rest of the model still compiles.
TEST_P(SDFFeatures_TEST, MissingMeshFile)
{
  const std::string worldStr = R"(
  <sdf version="1.9">
    <world name="default">
      <model name="m1">
        <static>true</static>
        <link name="link">
          <collision name="missing">
            <geometry>
              <mesh><uri>file:///nonexistent/missing_mesh.obj</uri></mesh>
            </geometry>
          </collision>
          <collision name="valid">
            <geometry><mesh><uri>)" +
      gz::physics::test::resources::kRotatedBoxObj + R"(</uri></mesh></geometry>
          </collision>
        </link>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);

  auto *worldInfo = static_cast<physics::mujoco::WorldInfo *>(
      world->FullIdentity().ref.get());
  const mjModel *m = worldInfo->mjModelObj;
  ASSERT_NE(nullptr, m);

  EXPECT_EQ(1, m->ngeom);
  EXPECT_EQ(1, m->nmesh);
  EXPECT_EQ(1u, worldInfo->meshAssets.size());
  EXPECT_EQ(-1, mj_name2id(m, mjOBJ_GEOM, "m1::link::missing"));
  const int valid = mj_name2id(m, mjOBJ_GEOM, "m1::link::valid");
  ASSERT_GE(valid, 0);
  EXPECT_EQ(mjGEOM_MESH, m->geom_type[valid]);

  physics::ForwardStep::Output output;
  physics::ForwardStep::State state;
  physics::ForwardStep::Input input;
  world->Step(output, state, input);
}

/////////////////////////////////////////////////
TEST_P(SDFFeatures_TEST, JointVelocityLimits)
{
  const std::string worldStr = R"(
  <sdf version="1.7">
    <world name="joint_velocity_limits">
      <gravity>0 0 0</gravity>
      <model name="m1">
        <link name="base"><inertial><mass>10.0</mass></inertial></link>
        <link name="rev_link">
          <pose>1 0 0 0 0 0</pose>
          <inertial><mass>1.0</mass></inertial>
        </link>
        <link name="univ_link">
          <pose>-1 0 0 0 0 0</pose>
          <inertial><mass>1.0</mass></inertial>
        </link>
        <joint name="base_fixed" type="fixed">
          <parent>world</parent>
          <child>base</child>
        </joint>
        <joint name="rev_joint" type="revolute">
          <parent>base</parent>
          <child>rev_link</child>
          <axis>
            <xyz>0 0 1</xyz>
            <limit><velocity>-1.0</velocity></limit>
          </axis>
        </joint>
        <joint name="univ_joint" type="universal">
          <parent>base</parent>
          <child>univ_link</child>
          <axis>
            <xyz>1 0 0</xyz>
            <limit><velocity>0.4</velocity></limit>
          </axis>
          <axis2>
            <xyz>0 1 0</xyz>
            <limit><velocity>0.8</velocity></limit>
          </axis2>
        </joint>
      </model>
    </world>
  </sdf>)";

  WorldPtr world = this->LoadWorldString(worldStr);
  ASSERT_NE(nullptr, world);
  auto model = world->GetModel("m1");
  ASSERT_NE(nullptr, model);

  auto revJoint = model->GetJoint("rev_joint");
  auto univJoint = model->GetJoint("univ_joint");
  auto baseFixed = model->GetJoint("base_fixed");
  ASSERT_NE(nullptr, revJoint);
  ASSERT_NE(nullptr, univJoint);
  ASSERT_NE(nullptr, baseFixed);

  physics::ForwardStep::Output output;
  physics::ForwardStep::State state;
  physics::ForwardStep::Input input;

  // Negative SDF <velocity> is unlimited; universal joint DOFs clamp
  // independently to their respective SDF axis limits.
  for (std::size_t i = 0; i < 50; ++i)
  {
    revJoint->SetVelocityCommand(0, 5.0);
    univJoint->SetVelocityCommand(0, 2.0);
    univJoint->SetVelocityCommand(1, -2.0);
    world->Step(output, state, input);
  }
  EXPECT_NEAR(5.0, revJoint->GetVelocity(0), 1e-6);
  EXPECT_NEAR(0.4, univJoint->GetVelocity(0), 1e-5);
  EXPECT_NEAR(-0.8, univJoint->GetVelocity(1), 1e-5);

  // Runtime per-DOF updates on universal joint affect only the target DOF.
  univJoint->SetMaxVelocity(0, 0.2);
  univJoint->SetMinVelocity(1, -0.3);
  for (std::size_t i = 0; i < 50; ++i)
  {
    univJoint->SetVelocityCommand(0, 2.0);
    univJoint->SetVelocityCommand(1, -2.0);
    world->Step(output, state, input);
  }
  EXPECT_NEAR(0.2, univJoint->GetVelocity(0), 1e-5);
  EXPECT_NEAR(-0.3, univJoint->GetVelocity(1), 1e-5);

  // Invalid inputs (fixed joint, invalid DOF, +inf min / -inf max) are
  // ignored without modifying active limits.
  revJoint->SetMinVelocity(0, -0.5);
  revJoint->SetMaxVelocity(0, 0.5);
  common::Console::SetVerbosity(0);
  baseFixed->SetMinVelocity(0, -1.0);
  baseFixed->SetMaxVelocity(0, 1.0);
  revJoint->SetMinVelocity(1, -1.0);
  revJoint->SetMaxVelocity(1, 1.0);
  revJoint->SetMinVelocity(0, std::numeric_limits<double>::infinity());
  revJoint->SetMaxVelocity(0, -std::numeric_limits<double>::infinity());
  for (std::size_t i = 0; i < 50; ++i)
  {
    revJoint->SetVelocityCommand(0, 2.0);
    world->Step(output, state, input);
  }
  EXPECT_NEAR(0.5, revJoint->GetVelocity(0), 1e-6);

  // Inverted limits (min > max) ignore velocity commands until restored.
  for (std::size_t i = 0; i < 50; ++i)
  {
    revJoint->SetVelocityCommand(0, 0.0);
    world->Step(output, state, input);
  }
  revJoint->SetMinVelocity(0, 1.0);
  revJoint->SetMaxVelocity(0, 0.5);
  revJoint->SetVelocityCommand(0, 0.75);
  world->Step(output, state, input);
  EXPECT_NEAR(0.0, revJoint->GetVelocity(0), 1e-6);

  revJoint->SetMaxVelocity(0, 1.5);
  common::Console::SetVerbosity(4);
  for (std::size_t i = 0; i < 50; ++i)
  {
    revJoint->SetVelocityCommand(0, 3.0);
    world->Step(output, state, input);
  }
  EXPECT_NEAR(1.5, revJoint->GetVelocity(0), 1e-6);
}

INSTANTIATE_TEST_SUITE_P(LoadWorld, SDFFeatures_TEST,
                        ::testing::Values(LoaderType::Whole));
