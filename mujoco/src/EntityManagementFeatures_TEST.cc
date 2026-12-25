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

#include <string>

#include <gz/physics/ConstructEmpty.hh>
#include <gz/physics/FeatureList.hh>
#include <gz/physics/FreeGroup.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/RemoveEntities.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/sdf/ConstructWorld.hh>
#include <gz/plugin/Loader.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

struct EntityLookupFeatures : public gz::physics::FeatureList<
    gz::physics::ConstructEmptyWorldFeature,
    gz::physics::FindFreeGroupFeature,
    gz::physics::GetEngineInfo,
    gz::physics::GetWorldFromEngine,
    gz::physics::GetModelFromWorld,
    gz::physics::GetNestedModelFromModel,
    gz::physics::GetLinkFromModel,
    gz::physics::GetJointFromModel,
    gz::physics::GetShapeFromLink,
    gz::physics::RemoveEntities,
    gz::physics::sdf::ConstructSdfWorld>
{
};

namespace
{
gz::physics::Engine3dPtr<EntityLookupFeatures> LoadEngine(
    gz::plugin::Loader &_loader)
{
  _loader.LoadLib(mujoco_plugin_LIB);
  auto plugin = _loader.Instantiate("gz::physics::mujoco::Plugin");
  if (!plugin)
  {
    return nullptr;
  }
  return gz::physics::RequestEngine3d<EntityLookupFeatures>::From(plugin);
}
}  // namespace

/////////////////////////////////////////////////
TEST(EntityManagementFeatures, EmptyAndMissingWorldLookupsReturnNull)
{
  gz::plugin::Loader loader;
  auto engine = LoadEngine(loader);
  ASSERT_NE(nullptr, engine);

  EXPECT_EQ(0u, engine->GetWorldCount());
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, engine->GetWorld(0)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, engine->GetWorld("missing")));

  auto emptyWorld = engine->ConstructEmptyWorld("empty_world");
  ASSERT_NE(nullptr, emptyWorld);
  EXPECT_EQ(1u, engine->GetWorldCount());
  EXPECT_EQ(emptyWorld, engine->GetWorld(0));
  EXPECT_EQ(emptyWorld, engine->GetWorld("empty_world"));

  EXPECT_NO_THROW(EXPECT_EQ(nullptr, engine->GetWorld(1)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, engine->GetWorld("missing")));

  EXPECT_EQ(0u, emptyWorld->GetModelCount());
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, emptyWorld->GetModel(0)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, emptyWorld->GetModel("missing_model")));
  EXPECT_NO_THROW(EXPECT_FALSE(emptyWorld->RemoveModel(0)));
  EXPECT_NO_THROW(EXPECT_FALSE(emptyWorld->RemoveModel("missing_model")));
}

/////////////////////////////////////////////////
TEST(EntityManagementFeatures, EmptyAndMissingChildEntityLookupsReturnNull)
{
  gz::plugin::Loader loader;
  auto engine = LoadEngine(loader);
  ASSERT_NE(nullptr, engine);

  const std::string sdfString = R"(
<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="lookup_world">
    <model name="jointless_shapeless_model">
      <link name="bare_link"/>
    </model>
    <model name="container_only_model">
      <model name="nested_model">
        <link name="nested_link">
          <collision name="box_col">
            <geometry>
              <box><size>1 1 1</size></box>
            </geometry>
          </collision>
        </link>
      </model>
    </model>
  </world>
</sdf>)";

  sdf::Root root;
  ASSERT_TRUE(root.LoadSdfString(sdfString).empty());
  const sdf::World *sdfWorld = root.WorldByIndex(0);
  ASSERT_NE(nullptr, sdfWorld);

  auto world = engine->ConstructWorld(*sdfWorld);
  ASSERT_NE(nullptr, world);
  EXPECT_EQ(2u, world->GetModelCount());

  // Out-of-range and absent model lookups on populated world.
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, world->GetModel(2)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, world->GetModel("missing_model")));

  // Model with a single bare link: no joints, no shapes, no nested models.
  auto jointlessModel = world->GetModel("jointless_shapeless_model");
  ASSERT_NE(nullptr, jointlessModel);
  EXPECT_EQ(0u, jointlessModel->GetJointCount());
  EXPECT_EQ(0u, jointlessModel->GetNestedModelCount());
  EXPECT_EQ(1u, jointlessModel->GetLinkCount());

  EXPECT_NO_THROW(EXPECT_EQ(nullptr, jointlessModel->GetJoint(0)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, jointlessModel->GetJoint("missing")));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, jointlessModel->GetNestedModel(0)));
  EXPECT_NO_THROW(
      EXPECT_EQ(nullptr, jointlessModel->GetNestedModel("missing")));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, jointlessModel->GetLink(1)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, jointlessModel->GetLink("missing")));

  auto shapelessLink = jointlessModel->GetLink(0);
  ASSERT_NE(nullptr, shapelessLink);
  EXPECT_EQ(0u, shapelessLink->GetShapeCount());
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, shapelessLink->GetShape(0)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, shapelessLink->GetShape("missing")));

  // Parent model with only a nested model and zero direct links.
  auto containerModel = world->GetModel("container_only_model");
  ASSERT_NE(nullptr, containerModel);
  EXPECT_EQ(0u, containerModel->GetLinkCount());
  EXPECT_EQ(0u, containerModel->GetJointCount());
  EXPECT_EQ(1u, containerModel->GetNestedModelCount());

  EXPECT_NO_THROW(EXPECT_EQ(nullptr, containerModel->GetLink(0)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, containerModel->GetLink("missing")));
  EXPECT_NO_THROW(
      EXPECT_EQ(nullptr, containerModel->GetLink("nested_model::nested_link")));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, containerModel->GetJoint(0)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, containerModel->GetNestedModel(1)));

  // Valid nested model and shape lookups still succeed; out-of-range is null.
  auto nestedModel = containerModel->GetNestedModel(0);
  ASSERT_NE(nullptr, nestedModel);
  auto nestedLink = nestedModel->GetLink(0);
  ASSERT_NE(nullptr, nestedLink);
  ASSERT_EQ(1u, nestedLink->GetShapeCount());
  EXPECT_NE(nullptr, nestedLink->GetShape(0));
  EXPECT_NE(nullptr, nestedLink->GetShape("box_col"));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, nestedLink->GetShape(1)));
  EXPECT_NO_THROW(EXPECT_EQ(nullptr, nestedLink->GetShape("missing")));
}
