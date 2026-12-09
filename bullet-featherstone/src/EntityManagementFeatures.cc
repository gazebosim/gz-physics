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

#include <btBulletDynamicsCommon.h>
#include <LinearMath/btScalar.h>

#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>

#include "EntityManagementFeatures.hh"
#include <BulletCollision/Gimpact/btGImpactCollisionAlgorithm.h>

#include <gz/common/Profiler.hh>

namespace gz {
namespace physics {
namespace bullet_featherstone {

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetLinkCount(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(_modelID)->linkEntityIds.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetLink(
  const Identity &_modelID, std::size_t _linkIndex) const
{
  GZ_PROFILE("EntityManagementFeatures::GetLink(Index)");
  const auto *model = this->ReferenceInterface<ModelInfo>(_modelID);
  if (_linkIndex >= model->linkEntityIds.size())
    return this->GenerateInvalidId();

  const auto linkID = model->linkEntityIds[_linkIndex];
  return this->GenerateIdentity(linkID, this->links.at(linkID));
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetLink(
    const Identity &_modelID, const std::string &_linkName) const
{
  GZ_PROFILE("EntityManagementFeatures::GetLink(Name)");
  // TODO(MXG): Consider using a hashmap with the link names as a key to speed
  // this up
  const auto *model = this->ReferenceInterface<ModelInfo>(_modelID);
  const auto it = model->linkNameToEntityId.find(_linkName);
  if (it == model->linkNameToEntityId.end())
    return this->GenerateInvalidId();

  return this->GenerateIdentity(it->second, this->links.at(it->second));
}

/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetLinkName(
    const Identity &_linkID) const
{
  return this->ReferenceInterface<LinkInfo>(_linkID)->name;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetLinkIndex(
    const Identity &_linkID) const
{
  // The root link does not have an index, so we give it an index of 0 and bump
  // the rest up by one when providing an index to gazebo
  const auto index = this->ReferenceInterface<LinkInfo>(_linkID)->indexInModel;
  if (index.has_value())
    return static_cast<std::size_t>(*index+1);

  return 0;
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModelOfLink(const Identity &_linkID) const
{
  return this->ReferenceInterface<LinkInfo>(_linkID)->model;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetJointCount(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(_modelID)->jointEntityIds.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetJoint(
  const Identity &_modelID,
  std::size_t _jointIndex) const
{
  GZ_PROFILE("EntityManagementFeatures::GetJoint(Index)");
  const auto *model = this->ReferenceInterface<ModelInfo>(_modelID);
  if (_jointIndex >= model->jointEntityIds.size())
    return this->GenerateInvalidId();

  const auto jointID = model->jointEntityIds[_jointIndex];
  return this->GenerateIdentity(jointID, this->joints.at(jointID));
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetJoint(
  const Identity &_modelID,
  const std::string &_jointName) const
{
  GZ_PROFILE("EntityManagementFeatures::GetJoint(Name)");
  const auto *model = this->ReferenceInterface<ModelInfo>(_modelID);
  const auto it = model->jointNameToEntityId.find(_jointName);
  if (it == model->jointNameToEntityId.end())
    return this->GenerateInvalidId();

  return this->GenerateIdentity(it->second, this->joints.at(it->second));
}

/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetJointName(
  const Identity &_jointID) const
{
  return this->ReferenceInterface<JointInfo>(_jointID)->name;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetJointIndex(
  const Identity &_jointID) const
{
  return this->ReferenceInterface<JointInfo>(_jointID)->indexInGzModel;
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModelOfJoint(
  const Identity &_jointID) const
{
  return this->ReferenceInterface<JointInfo>(_jointID)->model;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetShapeCount(
  const Identity &_linkID) const
{
  return this->ReferenceInterface<LinkInfo>(_linkID)->collisionEntityIds.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetShape(
  const Identity &_linkID, std::size_t _shapeIndex) const
{
  GZ_PROFILE("EntityManagementFeatures::GetShape(Index)");
  const auto *link = this->ReferenceInterface<LinkInfo>(_linkID);
  if (_shapeIndex >= link->collisionEntityIds.size())
    return this->GenerateInvalidId();

  const auto shapeID = link->collisionEntityIds[_shapeIndex];
  return this->GenerateIdentity(shapeID, this->collisions.at(shapeID));
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetShape(
  const Identity &_linkID, const std::string &_shapeName) const
{
  GZ_PROFILE("EntityManagementFeatures::GetShape(Name)");
  const auto *link = this->ReferenceInterface<LinkInfo>(_linkID);
  const auto it = link->collisionNameToEntityId.find(_shapeName);
  if (it == link->collisionNameToEntityId.end())
    return this->GenerateInvalidId();

  return this->GenerateIdentity(it->second, this->collisions.at(it->second));
}

/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetShapeName(
  const Identity &_shapeID) const
{
  return this->ReferenceInterface<CollisionInfo>(_shapeID)->name;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetShapeIndex(
  const Identity &_shapeID) const
{
  return static_cast<std::size_t>(
      this->ReferenceInterface<CollisionInfo>(_shapeID)->indexInLink);
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetLinkOfShape(
  const Identity &_shapeID) const
{
  return this->ReferenceInterface<CollisionInfo>(_shapeID)->link;
}

/////////////////////////////////////////////////
void EntityManagementFeatures::SetCollisionFilterMask(
    const Identity &_shapeID, uint16_t _mask)
{
  auto *colInfo = this->ReferenceInterface<CollisionInfo>(_shapeID);
  auto *linkInfo = this->ReferenceInterface<LinkInfo>(colInfo->link);

  if (_mask != linkInfo->collider->collideBitmask)
  {
    linkInfo->collider->collideBitmask = _mask;

    // Mark dirty if new collision flags are set so that new contacts are
    // generated with up-to-date collision flags.
    auto *modelInfo = this->ReferenceInterface<ModelInfo>(linkInfo->model);
    auto *world = this->ReferenceInterface<WorldInfo>(modelInfo->world);
    world->collisionMasksDirty = true;
  }
}

/////////////////////////////////////////////////
uint16_t EntityManagementFeatures::GetCollisionFilterMask(
    const Identity &_shapeID) const
{
  auto *colInfo = this->ReferenceInterface<CollisionInfo>(_shapeID);
  auto *linkInfo = this->ReferenceInterface<LinkInfo>(colInfo->link);
  return linkInfo->collider->collideBitmask;
}

/////////////////////////////////////////////////
void EntityManagementFeatures::RemoveCollisionFilterMask(
    const Identity &_shapeID)
{
  // Reset to default value
  this->SetCollisionFilterMask(_shapeID, std::numeric_limits<uint16_t>::max());
}

/////////////////////////////////////////////////
void EntityManagementFeatures::SetCategoryFilterMask(
    const Identity &_shapeID, uint16_t _mask)
{
  auto *colInfo = this->ReferenceInterface<CollisionInfo>(_shapeID);
  auto *linkInfo = this->ReferenceInterface<LinkInfo>(colInfo->link);

  if (_mask != linkInfo->collider->categoryBitmask)
  {
    linkInfo->collider->categoryBitmask = _mask;

    // Mark dirty if new collision flags are set so that new contacts are
    // generated with up-to-date collision flags.
    auto *modelInfo = this->ReferenceInterface<ModelInfo>(linkInfo->model);
    auto *world = this->ReferenceInterface<WorldInfo>(modelInfo->world);
    world->collisionMasksDirty = true;
  }
}

/////////////////////////////////////////////////
uint16_t EntityManagementFeatures::GetCategoryFilterMask(
    const Identity &_shapeID) const
{
  auto *colInfo = this->ReferenceInterface<CollisionInfo>(_shapeID);
  auto *linkInfo = this->ReferenceInterface<LinkInfo>(colInfo->link);
  // For backward compatibility, if category bitmask is not set, it
  // defaults to the same value as collide bitmask.
  return linkInfo->collider->categoryBitmask.has_value() ?
      linkInfo->collider->categoryBitmask.value() :
      linkInfo->collider->collideBitmask;
}

/////////////////////////////////////////////////
void EntityManagementFeatures::RemoveCategoryFilterMask(
    const Identity &_shapeID)
{
  auto *colInfo = this->ReferenceInterface<CollisionInfo>(_shapeID);
  auto *linkInfo = this->ReferenceInterface<LinkInfo>(colInfo->link);
  linkInfo->collider->categoryBitmask.reset();

  auto *modelInfo = this->ReferenceInterface<ModelInfo>(linkInfo->model);
  auto *world = this->ReferenceInterface<WorldInfo>(modelInfo->world);
  world->collisionMasksDirty = true;
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::ConstructEmptyWorld(
    const Identity &/*_engineID*/, const std::string &_name)
{
  // Create bullet empty multibody dynamics world
  return this->AddWorld(WorldInfo(_name));
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveModel(const Identity &_modelID)
{
  auto *model = this->ReferenceInterface<ModelInfo>(_modelID);
  if (!model)
    return false;
  // A nested model is removed from its parent model, not from the world.
  if (model->parentModelId.has_value())
    return this->RemoveModelImpl(*model->parentModelId, _modelID);
  return this->RemoveModelImpl(model->world, _modelID);
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::ModelRemoved(
    const Identity &_modelID) const
{
  GZ_PROFILE("EntityManagementFeatures::ModelRemoved");
  return this->models.find(_modelID) == this->models.end();
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveModelByIndex(
    const Identity & _worldID, std::size_t _modelIndex)
{
  GZ_PROFILE("EntityManagementFeatures::RemoveModelByIndex");
  auto *world = this->ReferenceInterface<WorldInfo>(_worldID);
  const auto it =
      world->modelIndexToEntityId.find(static_cast<int>(_modelIndex));
  if (it == world->modelIndexToEntityId.end())
    return false;

  return this->RemoveModel(
    this->GenerateIdentity(it->second, this->models.at(it->second)));
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveModelByName(
    const Identity & _worldID, const std::string & _modelName )
{
  GZ_PROFILE("EntityManagementFeatures::RemoveModelByName");
  // Check if there is a model with the requested name
  auto *world = this->ReferenceInterface<WorldInfo>(_worldID);
  const auto it = world->modelNameToEntityId.find(_modelName);
  if (it == world->modelNameToEntityId.end())
    return false;

  return this->RemoveModel(
    this->GenerateIdentity(it->second, this->models.at(it->second)));
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveNestedModelByIndex(
    const Identity &_modelID, std::size_t _nestedModelIndex)
{
  GZ_PROFILE("EntityManagementFeatures::RemoveNestedModelByIndex");
  auto *model = this->ReferenceInterface<ModelInfo>(_modelID);
  if (!model)
    return false;
  if (_nestedModelIndex >= model->nestedModelEntityIds.size())
    return false;
  const auto nestedModelID = model->nestedModelEntityIds[_nestedModelIndex];

  auto modelIt =  this->models.find(nestedModelID);
  if (modelIt != this->models.end())
  {
    return RemoveModelImpl(_modelID,
        this->GenerateIdentity(modelIt->first, modelIt->second));
  }
  return false;
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveNestedModelByName(const Identity &_modelID,
    const std::string &_modelName)
{
  GZ_PROFILE("EntityManagementFeatures::RemoveNestedModelByName");
  auto *model = this->ReferenceInterface<ModelInfo>(_modelID);
  if (!model)
    return false;

  unsigned int nestedModelID = 0u;
  auto nestedModelIt =  model->nestedModelNameToEntityId.find(_modelName);
  if (nestedModelIt != model->nestedModelNameToEntityId.end())
  {
    nestedModelID = nestedModelIt->second;
  }
  else
  {
    return false;
  }

  auto modelIt =  this->models.find(nestedModelID);
  if (modelIt != this->models.end())
  {
    return RemoveModelImpl(_modelID,
        this->GenerateIdentity(modelIt->first, modelIt->second));
  }
  return false;
}


/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetEngineName(
  const Identity &) const
{
  static const std::string engineName = "bullet-featherstone";
  return engineName;
}

const gz::math::SemanticVersion &EntityManagementFeatures::GetEngineVersion(
  const Identity &) const
{
  return this->engineVersion;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetEngineIndex(const Identity &) const
{
  return 0;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetWorldCount(
    const Identity &) const
{
  return worlds.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetWorld(
    const Identity &, const std::size_t _requestedWorldIndex) const
{
  GZ_PROFILE("EntityManagementFeatures::GetWorld");
  // _worldIndex is not the same as a WorldID. The value of _worldIndex should
  // range from 0 to GetWorldCount()-1. The most efficient implementation
  // would be to maintain a std::vector of WorldIDs, but then we'd have to
  // manage that data when worlds are added and removed.
  std::size_t currentWorldIndex = 0;
  for (const auto &[worldID, world] : this->worlds)
  {
    if (currentWorldIndex == _requestedWorldIndex)
      return this->GenerateIdentity(worldID, world);
  }

  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetWorld(
    const Identity &, const std::string &_requestedWorldName) const
{
  GZ_PROFILE("EntityManagementFeatures::GetWorld(name)");
  // We could speed this up by maintaining a hashmap from world name to world ID
  for (const auto &[worldID, world] : this->worlds)
  {
    if (world->name == _requestedWorldName)
      return this->GenerateIdentity(worldID, world);
  }

  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetWorldName(
    const Identity &_worldID) const
{
  return this->ReferenceInterface<WorldInfo>(_worldID)->name;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetWorldIndex(
    const Identity &) const
{
  return 0;
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetEngineOfWorld(
    const Identity &) const
{
  return this->GenerateIdentity(0);
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetModelCount(
    const Identity &_worldID) const
{
  GZ_PROFILE("EntityManagementFeatures::GetModelCount");
  // Get world model and return its nested model count
  auto modelIt = this->models.find(_worldID);
  if (modelIt != this->models.end())
  {
    return modelIt->second->nestedModelEntityIds.size();
  }
  return 0u;
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModel(
    const Identity &_worldID, std::size_t _modelIndex) const
{
  GZ_PROFILE("EntityManagementFeatures::GetModel(Index)");
  const auto *world = this->ReferenceInterface<WorldInfo>(_worldID);
  const auto it =
      world->modelIndexToEntityId.find(static_cast<int>(_modelIndex));
  if (it == world->modelIndexToEntityId.end())
    return this->GenerateInvalidId();

  return this->GenerateIdentity(it->second, this->models.at(it->second));
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModel(
    const Identity &_worldID, const std::string &_modelName) const
{
  GZ_PROFILE("EntityManagementFeatures::GetModel(Name)");
  // A "::"-scoped name refers to a nested model. Resolve its parent first.
  const auto pos = _modelName.rfind("::");
  if (pos != std::string::npos)
  {
    const auto parentID = this->GetModel(_worldID, _modelName.substr(0, pos));
    if (!parentID)
      return this->GenerateInvalidId();
    return this->GetNestedModel(parentID, _modelName.substr(pos + 2));
  }
  const auto *world = this->ReferenceInterface<WorldInfo>(_worldID);
  const auto it = world->modelNameToEntityId.find(_modelName);
  if (it == world->modelNameToEntityId.end())
    return this->GenerateInvalidId();

  return this->GenerateIdentity(it->second, this->models.at(it->second));
}

/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetModelName(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(_modelID)->name;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetModelIndex(
    const Identity &_modelID) const
{
  const auto index = this->ReferenceInterface<ModelInfo>(
    _modelID)->indexInWorld;
  if (index < 0)
  {
    // Model proxy of a world (indexInWorld == -1) returns 0.
    return 0;
  }
  return static_cast<std::size_t>(index);
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetWorldOfModel(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(_modelID)->world;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetNestedModelCount(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(
      _modelID)->nestedModelEntityIds.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetNestedModel(
    const Identity &_modelID, const std::size_t _modelIndex) const
{
  GZ_PROFILE("EntityManagementFeatures::GetNestedModel(Index)");
  const auto modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  if (_modelIndex >= modelInfo->nestedModelEntityIds.size())
  {
    return this->GenerateInvalidId();
  }

  const auto nestedModelID = modelInfo->nestedModelEntityIds[_modelIndex];

  // If the model doesn't exist in "models", it means the containing entity has
  // been removed.
  if (this->models.find(nestedModelID) != this->models.end())
  {
    return this->GenerateIdentity(nestedModelID,
                                  this->models.at(nestedModelID));
  }
  else
  {
    return this->GenerateInvalidId();
  }
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetNestedModel(
    const Identity &_modelID, const std::string &_modelName) const
{
  GZ_PROFILE("EntityManagementFeatures::GetNestedModel(name)");
  const auto modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  auto modelIt = modelInfo->nestedModelNameToEntityId.find(_modelName);
  if (modelIt == modelInfo->nestedModelNameToEntityId.end())
    return this->GenerateInvalidId();
  auto nestedModelID = modelIt->second;
  return this->GenerateIdentity(nestedModelID,
      this->models.at(nestedModelID));
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetWorldModel(const Identity &_worldID) const
{
  GZ_PROFILE("EntityManagementFeatures::GetWorldModel");
  return this->GenerateIdentity(_worldID, this->models.at(_worldID));
}

}  // namespace bullet_featherstone
}  // namespace physics
}  // namespace gz
