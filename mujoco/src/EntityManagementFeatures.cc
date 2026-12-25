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

#include "EntityManagementFeatures.hh"

#include <mujoco/mujoco.h>

#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gz/physics/Entity.hh>
#include <sdf/Types.hh>

#include "Base.hh"

namespace gz
{
namespace physics
{
namespace mujoco
{
namespace
{
template <typename StorageT>
auto FindByIndex(const StorageT &_storage, std::size_t _containerId,
                 std::size_t _index)
    -> std::optional<std::pair<
        std::size_t, typename decltype(_storage.idToObject)::mapped_type>>
{
  auto it = _storage.indexInContainerToID.find(_containerId);
  if (it == _storage.indexInContainerToID.end() || _index >= it->second.size())
  {
    return std::nullopt;
  }
  const std::size_t id = it->second[_index];
  if (auto obj = _storage.MaybeAt(id); obj && *obj)
  {
    return std::make_pair(id, *obj);
  }
  return std::nullopt;
}

template <typename StorageT, typename KeyT>
auto FindByKey(const StorageT &_storage, const KeyT &_key)
    -> std::optional<std::pair<
        std::size_t, typename decltype(_storage.idToObject)::mapped_type>>
{
  auto it = _storage.objectToID.find(_key);
  if (it == _storage.objectToID.end())
  {
    return std::nullopt;
  }
  if (auto obj = _storage.MaybeAt(it->second); obj && *obj)
  {
    return std::make_pair(it->second, *obj);
  }
  return std::nullopt;
}
}  // namespace

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetWorldCount(
    const Identity & /*_engineID*/) const
{
  return this->worlds.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetWorld(const Identity &,
                                            std::size_t _worldIndex) const
{
  if (this->worlds.indexInContainerToID.empty())
  {
    return this->GenerateInvalidId();
  }
  const std::size_t containerId =
      this->worlds.indexInContainerToID.begin()->first;
  if (auto entry = FindByIndex(this->worlds, containerId, _worldIndex))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetWorld(const Identity &,
                                            const std::string &_worldName) const
{
  if (auto entry = FindByKey(this->worlds, _worldName))
  {
    return this->GenerateIdentity(entry->first, entry->second);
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
    const Identity &_worldID) const
{
  return this->worlds.idToIndexInContainer.at(_worldID);
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetEngineOfWorld(
    const Identity & /*_worldID*/) const
{
  return this->GenerateIdentity(0);
}
Identity EntityManagementFeatures::ConstructEmptyWorld(
    const Identity & /*_engineID*/, const std::string &_name)
{
  auto worldInfo = std::make_shared<WorldInfo>();
  worldInfo->entityId = this->GetNextEntity();
  this->worlds.AddEntity(worldInfo->entityId, worldInfo, _name, 0);

  mjSpec *spec = mj_makeSpec();
  worldInfo->mjSpecObj = spec;
  worldInfo->mjSpecObj->option.timestep = 0.001;
  // The Mujoco docs recommend the implicitfast integrator
  worldInfo->mjSpecObj->option.integrator = mjtIntegrator::mjINT_IMPLICITFAST;
  worldInfo->mjSpecObj->compiler.degree = false;
  worldInfo->mjModelObj = mj_compile(spec, nullptr);
  worldInfo->mjDataObj = mj_makeData(worldInfo->mjModelObj);
  worldInfo->body = mjs_findBody(spec, "world");

  // We record the name of the world, but we don't change the name in the
  // worldbody so that it is easy to find it with mjs_findBody(s, "world")
  // elsewhere.
  worldInfo->name = _name;
  return this->GenerateIdentity(worldInfo->entityId, worldInfo);
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetModelCount(
    const Identity &_worldID) const
{
  const auto *worldInfo = this->ReferenceInterface<WorldInfo>(_worldID);
  // GetModelCount should only return the number of top-level models that are
  // direct children of the world. So, we cannot simply return
  // worldInfo->models.size(), because that returns the total count of all
  // models (including recursively nested submodels).
  const auto &indexMap = worldInfo->models.indexInContainerToID;
  auto it = indexMap.find(_worldID);
  if (it == indexMap.end())
  {
    return 0u;
  }
  return it->second.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModel(const Identity &_worldID,
                                            std::size_t _modelIndex) const
{
  const auto *worldInfo = this->ReferenceInterface<WorldInfo>(_worldID);
  if (auto entry = FindByIndex(worldInfo->models, _worldID, _modelIndex))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}
/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModel(const Identity &_worldID,
                                            const std::string &_modelName) const
{
  const auto *worldInfo = this->ReferenceInterface<WorldInfo>(_worldID);
  const std::string scopedName = this->JoinNames(worldInfo->name, _modelName);
  if (auto entry = FindByKey(worldInfo->models, scopedName))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetModelName(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(_modelID)->localName;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetModelIndex(
    const Identity &_modelID) const
{
  const auto *worldInfo =
      this->ReferenceInterface<ModelInfo>(_modelID)->worldInfo;
  return worldInfo->models.idToIndexInContainer.at(_modelID);
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetWorldOfModel(
    const Identity &_modelID) const
{
  const auto *worldInfo =
      this->ReferenceInterface<ModelInfo>(_modelID)->worldInfo;
  if (!worldInfo)
  {
    return this->GenerateInvalidId();
  }
  if (auto worldPtr = this->worlds.MaybeAt(worldInfo->entityId);
      worldPtr && *worldPtr)
  {
    return this->GenerateIdentity((*worldPtr)->entityId, *worldPtr);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetNestedModelCount(
    const Identity &_modelID) const
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  const auto &indexMap = modelInfo->worldInfo->models.indexInContainerToID;
  auto it = indexMap.find(_modelID);
  if (it == indexMap.end())
  {
    return 0u;
  }
  return it->second.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetNestedModel(
    const Identity &_modelID, const std::size_t _modelIndex) const
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  if (auto entry = FindByIndex(modelInfo->worldInfo->models, _modelID,
                               _modelIndex))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetNestedModel(
    const Identity &_modelID, const std::string &_modelName) const
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  auto it = modelInfo->nestedModelNameToEntityId.find(_modelName);
  if (it == modelInfo->nestedModelNameToEntityId.end())
  {
    return this->GenerateInvalidId();
  }
  if (auto model = modelInfo->worldInfo->models.MaybeAt(it->second);
      model && *model)
  {
    return this->GenerateIdentity(it->second, *model);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetLinkCount(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(_modelID)->links.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetLink(const Identity &_modelID,
                                           std::size_t _linkIndex) const
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  if (auto entry = FindByIndex(modelInfo->links, _modelID, _linkIndex))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetLink(const Identity &_modelID,
                                           const std::string &_linkName) const
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  if (!modelInfo->parentBody)
  {
    return this->GenerateInvalidId();
  }
  const auto *child =
      mjs_findChild(modelInfo->parentBody,
                    ::sdf::JoinName(modelInfo->name, _linkName).c_str());

  if (!child)
  {
    return this->GenerateInvalidId();
  }

  if (auto entry = FindByKey(modelInfo->links, child))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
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
  const auto modelInfo =
      this->ReferenceInterface<LinkInfo>(_linkID)->modelInfo.lock();
  return modelInfo->links.idToIndexInContainer.at(_linkID);
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModelOfLink(const Identity &_linkID) const
{
  const auto modelInfo =
      this->ReferenceInterface<LinkInfo>(_linkID)->modelInfo.lock();

  return this->GenerateIdentity(modelInfo->entityId, modelInfo);
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveModel(const Identity &_modelID)
{
  if (this->ModelRemoved(_modelID))
  {
    return false;
  }

  const auto *worldInfo =
      this->ReferenceInterface<ModelInfo>(_modelID)->worldInfo;
  return this->RemoveModelImpl(worldInfo->entityId, _modelID);
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::ModelRemoved(const Identity &_modelID) const
{
  const auto *worldInfo =
      this->ReferenceInterface<ModelInfo>(_modelID)->worldInfo;
  return !worldInfo->models.HasEntity(_modelID);
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetJointCount(
    const Identity &_modelID) const
{
  return this->ReferenceInterface<ModelInfo>(_modelID)->joints.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetJoint(
    const Identity &_modelID, const std::size_t _jointIndex) const
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  if (auto entry = FindByIndex(modelInfo->joints, _modelID, _jointIndex))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetJoint(
    const Identity &_modelID, const std::string &_jointName) const
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  if (auto entry = FindByKey(modelInfo->joints, _jointName))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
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
  const auto modelInfo =
      this->ReferenceInterface<JointInfo>(_jointID)->modelInfo.lock();
  return modelInfo->joints.idToIndexInContainer.at(_jointID);
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetModelOfJoint(
    const Identity &_jointID) const
{
  auto modelInfo =
      this->ReferenceInterface<JointInfo>(_jointID)->modelInfo.lock();
  if (modelInfo)
  {
    return this->GenerateIdentity(modelInfo->entityId, modelInfo);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetShapeCount(
  const Identity &_linkID) const
{
  return this->ReferenceInterface<LinkInfo>(_linkID)->shapes.size();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetShape(
  const Identity &_linkID, std::size_t _shapeIndex) const
{
  const auto *linkInfo = this->ReferenceInterface<LinkInfo>(_linkID);
  if (auto entry = FindByIndex(linkInfo->shapes, _linkID, _shapeIndex))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetShape(
  const Identity &_linkID, const std::string &_shapeName) const
{
  const auto *linkInfo = this->ReferenceInterface<LinkInfo>(_linkID);
  if (!linkInfo->body || !linkInfo->worldInfo ||
      !linkInfo->worldInfo->mjSpecObj)
  {
    return this->GenerateInvalidId();
  }
  const char *bodyName = mjs_getString(mjs_getName(linkInfo->body->element));
  if (!bodyName)
  {
    return this->GenerateInvalidId();
  }
  const auto *child = mjs_asGeom(mjs_findElement(linkInfo->worldInfo->mjSpecObj,
      mjOBJ_GEOM, JoinNames(bodyName, _shapeName).c_str()));

  if (!child)
  {
    return this->GenerateInvalidId();
  }

  if (auto entry = FindByKey(linkInfo->shapes, child))
  {
    return this->GenerateIdentity(entry->first, entry->second);
  }
  return this->GenerateInvalidId();
}

/////////////////////////////////////////////////
const std::string &EntityManagementFeatures::GetShapeName(
  const Identity &_shapeID) const
{
  return this->ReferenceInterface<ShapeInfo>(_shapeID)->name;
}

/////////////////////////////////////////////////
std::size_t EntityManagementFeatures::GetShapeIndex(
  const Identity &_shapeID) const
{
  const auto linkInfo =
      this->ReferenceInterface<ShapeInfo>(_shapeID)->linkInfo.lock();
  return linkInfo->shapes.idToIndexInContainer.at(_shapeID);
}

/////////////////////////////////////////////////
Identity EntityManagementFeatures::GetLinkOfShape(
  const Identity &_shapeID) const
{
  auto linkInfo =
      this->ReferenceInterface<ShapeInfo>(_shapeID)->linkInfo.lock();
  if (!linkInfo)
    return this->GenerateInvalidId();
  return this->GenerateIdentity(linkInfo->entityId, linkInfo);
}

/////////////////////////////////////////////////
void EntityManagementFeatures::SetCollisionFilterMask(
    const Identity &_shapeID, uint16_t _mask)
{
  auto shapeInfo = this->ReferenceInterface<ShapeInfo>(_shapeID);
  if (shapeInfo && shapeInfo->geom)
  {
    shapeInfo->geom->conaffinity = static_cast<int>(_mask);

    // For backward compatibility, if category bitmask is not set, it
    // defaults to the same value as collide bitmask. So update contype
    // as well
    if (!shapeInfo->categoryMask.has_value())
    {
      shapeInfo->geom->contype = static_cast<int>(_mask);
    }

    // Update the model directly for immediate effect
    if (shapeInfo->worldInfo)
    {
      if (shapeInfo->worldInfo->mjModelObj)
      {
        int geomId = mjs_getId(shapeInfo->geom->element);
        if (geomId >= 0 && geomId < shapeInfo->worldInfo->mjModelObj->ngeom)
        {
          shapeInfo->worldInfo->mjModelObj->geom_conaffinity[geomId] =
              static_cast<int>(_mask);
          if (!shapeInfo->categoryMask.has_value())
          {
            shapeInfo->worldInfo->mjModelObj->geom_contype[geomId] =
                static_cast<int>(_mask);
          }
        }
      }
    }
  }
}

/////////////////////////////////////////////////
uint16_t EntityManagementFeatures::GetCollisionFilterMask(
    const Identity &_shapeID) const
{
  auto shapeInfo = this->ReferenceInterface<ShapeInfo>(_shapeID);
  return static_cast<uint16_t>(shapeInfo->geom->conaffinity);
}

/////////////////////////////////////////////////
void EntityManagementFeatures::RemoveCollisionFilterMask(
    const Identity &_shapeID)
{
  this->SetCollisionFilterMask(_shapeID, std::numeric_limits<uint16_t>::max());
}

/////////////////////////////////////////////////
void EntityManagementFeatures::SetCategoryFilterMask(
    const Identity &_shapeID, uint16_t _mask)
{
  auto shapeInfo = this->ReferenceInterface<ShapeInfo>(_shapeID);
  if (shapeInfo && shapeInfo->geom)
  {
    shapeInfo->categoryMask = _mask;
    shapeInfo->geom->contype = static_cast<int>(_mask);

    // Update the model directly for immediate effect
    if (shapeInfo->worldInfo)
    {
      if (shapeInfo->worldInfo->mjModelObj)
      {
        int geomId = mjs_getId(shapeInfo->geom->element);
        if (geomId >= 0 && geomId < shapeInfo->worldInfo->mjModelObj->ngeom)
        {
          shapeInfo->worldInfo->mjModelObj->geom_contype[geomId] =
              static_cast<int>(_mask);
        }
      }
    }
  }
}

/////////////////////////////////////////////////
uint16_t EntityManagementFeatures::GetCategoryFilterMask(
    const Identity &_shapeID) const
{
  auto shapeInfo = this->ReferenceInterface<ShapeInfo>(_shapeID);
  if (shapeInfo && shapeInfo->geom)
  {
    return static_cast<uint16_t>(shapeInfo->geom->contype);
  }
  return std::numeric_limits<uint16_t>::max();
}

/////////////////////////////////////////////////
void EntityManagementFeatures::RemoveCategoryFilterMask(
    const Identity &_shapeID)
{
  auto shapeInfo = this->ReferenceInterface<ShapeInfo>(_shapeID);
  if (!shapeInfo || !shapeInfo->geom)
    return;
  // Removing categority bitmask means setting it to the same value as
  // collide bitmask
  // Do this by calling SetCategoryFilterMask so both the spec and the model
  // are updated. Make sure to reset the categoryMask optional var afterwards.
  this->SetCategoryFilterMask(
      _shapeID, static_cast<uint16_t>(shapeInfo->geom->conaffinity));
  shapeInfo->categoryMask.reset();
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveModelByIndex(
    const Identity &_worldID, std::size_t _modelIndex)
{
  const auto *worldInfo = this->ReferenceInterface<WorldInfo>(_worldID);
  auto it = worldInfo->models.indexInContainerToID.find(_worldID);
  if (it == worldInfo->models.indexInContainerToID.end() ||
      _modelIndex >= it->second.size())
  {
    return false;
  }

  const std::size_t modelId = it->second[_modelIndex];
  return this->RemoveModelImpl(_worldID, modelId);
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveModelByName(
    const Identity &_worldID, const std::string &_modelName)
{
  const Identity modelId = this->GetModel(_worldID, _modelName);
  if (!modelId)
  {
    return false;
  }
  return this->RemoveModelImpl(_worldID.id, modelId);
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveNestedModelByIndex(
    const Identity &_modelID, std::size_t _nestedModelIndex)
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  const auto *worldInfo = modelInfo->worldInfo;
  auto it = worldInfo->models.indexInContainerToID.find(_modelID);
  if (it == worldInfo->models.indexInContainerToID.end() ||
      _nestedModelIndex >= it->second.size())
  {
    return false;
  }

  const std::size_t nestedModelId = it->second[_nestedModelIndex];
  return this->RemoveModelImpl(worldInfo->entityId, nestedModelId);
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveNestedModelByName(
    const Identity &_modelID, const std::string &_modelName)
{
  const auto *modelInfo = this->ReferenceInterface<ModelInfo>(_modelID);
  auto it = modelInfo->nestedModelNameToEntityId.find(_modelName);
  if (it == modelInfo->nestedModelNameToEntityId.end())
  {
    return false;
  }

  return this->RemoveModelImpl(modelInfo->worldInfo->entityId, it->second);
}

/////////////////////////////////////////////////
bool EntityManagementFeatures::RemoveModelImpl(const std::size_t _worldID,
                                               const std::size_t _modelID)
{
  auto worldOpt = this->worlds.MaybeAt(_worldID);
  if (!worldOpt || !*worldOpt)
  {
    return false;
  }
  auto worldInfo = *worldOpt;
  auto modelOpt = worldInfo->models.MaybeAt(_modelID);
  if (!modelOpt || !*modelOpt)
  {
    return false;
  }

  auto modelInfo = *modelOpt;
  const std::string scopedName =
      this->JoinNames(worldInfo->name, modelInfo->name);

  // Recursively remove nested models first.
  // Copy entity IDs to a vector to avoid iterator invalidation when nested
  // models erase themselves from parentModelInfo->nestedModelNameToEntityId.
  std::vector<std::size_t> nestedEntityIds;
  nestedEntityIds.reserve(modelInfo->nestedModelNameToEntityId.size());
  for (const auto &[nestedName, nestedEntityId] :
       modelInfo->nestedModelNameToEntityId)
  {
    nestedEntityIds.push_back(nestedEntityId);
  }

  for (std::size_t nestedEntityId : nestedEntityIds)
  {
    this->RemoveModelImpl(_worldID, nestedEntityId);
  }
  modelInfo->nestedModelNameToEntityId.clear();

  // If this is a nested model, remove it from its parent model's nested map
  if (modelInfo->parentModelInfo)
  {
    modelInfo->parentModelInfo->nestedModelNameToEntityId.erase(
        modelInfo->localName);
  }

  for (const auto &[linkId, linkInfo] : modelInfo->links.idToObject)
  {
    for (const auto &[shapeId, shapeInfo] : linkInfo->shapes.idToObject)
    {
      this->frames.erase(shapeId);
    }
    this->frames.erase(linkId);
  }

  for (const auto &[jointId, jointInfo] : modelInfo->joints.idToObject)
  {
    this->frames.erase(jointId);
  }

  this->frames.erase(_modelID);

  // Remove the body from mjSpec
  if (modelInfo->body)
  {
    mjs_delete(worldInfo->mjSpecObj, modelInfo->body->element);
  }

  worldInfo->models.RemoveEntity(scopedName);
  worldInfo->specDirty = true;

  return true;
}
}  // namespace mujoco
}  // namespace physics
}  // namespace gz
