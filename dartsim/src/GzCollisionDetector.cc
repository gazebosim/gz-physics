/*
 * Copyright (C) 2024 Open Source Robotics Foundation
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

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <dart/collision/CollisionFilter.hpp>
#include <dart/collision/CollisionObject.hpp>
#include <dart/collision/bullet/BulletCollisionGroup.hpp>
#include <dart/collision/ode/OdeCollisionGroup.hpp>
#include <dart/collision/ode/OdeCollisionObject.hpp>
#include <dart/dynamics/BodyNode.hpp>
#include <dart/dynamics/ShapeNode.hpp>
#include <dart/dynamics/Skeleton.hpp>
#include <gz/common/Console.hh>

#include <BulletCollision/CollisionDispatch/btCollisionWorld.h>

#include <gz/common/Profiler.hh>

#include "GzCollisionDetector.hh"

using namespace dart;
using namespace collision;

/////////////////////////////////////////////////
GzCollisionDetector::GzCollisionDetector()
{
}

/////////////////////////////////////////////////
void GzCollisionDetector::SetCollisionPairMaxContacts(
    std::size_t _maxContacts)
{
  this->maxCollisionPairContacts = _maxContacts;
}

/////////////////////////////////////////////////
std::size_t GzCollisionDetector::GetCollisionPairMaxContacts() const
{
  return this->maxCollisionPairContacts;
}

/////////////////////////////////////////////////
void GzCollisionDetector::LimitCollisionPairMaxContacts(
    CollisionResult *_result)
{
  GZ_PROFILE("GzCollisionDetector::LimitCollisionPairMaxContacts");
  if (this->maxCollisionPairContacts ==
    std::numeric_limits<std::size_t>::max())
    return;

  auto allContacts = _result->getContacts();
  _result->clear();


  if (this->maxCollisionPairContacts == 0u)
    return;

  // A map of collision pairs and their contact info
  // Contact info is stored in std::pair. The elements are:
  // <contact count, index of last contact point (in _result)>
  std::unordered_map<dart::collision::CollisionObject *,
      std::unordered_map<dart::collision::CollisionObject *,
      std::pair<std::size_t, std::size_t>>>
      contactMap;

  for (auto &contact : allContacts)
  {
    auto &[count, lastContactIdx] =
        contactMap[contact.collisionObject1][contact.collisionObject2];
    count++;
    auto &[otherCount, otherLastContactIdx] =
      contactMap[contact.collisionObject2][contact.collisionObject1];

    std::size_t total =  count + otherCount;
    if (total <= this->maxCollisionPairContacts)
    {
      if (total == this->maxCollisionPairContacts)
      {
        lastContactIdx = _result->getNumContacts();
        otherLastContactIdx = lastContactIdx;
      }
      _result->addContact(contact);
    }
    else
    {
      // If too many contacts were generated, replace the last contact point
      // of the collision pair with one that has a larger penetration depth
      auto &c = _result->getContact(lastContactIdx);
      if (contact.penetrationDepth > c.penetrationDepth)
      {
        c = contact;
      }
    }
  }
}

/////////////////////////////////////////////////
bool GzCollisionDetector::BatchRaycast(
    CollisionGroup */*_group*/,
    const std::vector<GzRay> &/*_rays*/,
    std::vector<GzRayResult> &/*_output*/) const
{
  static bool warned = false;
  if (!warned)
  {
    warned = true;
    gzwarn << "BatchRaycast: collision detector does not support batch "
           << "raycasting. All ray results will be NaN." << std::endl;
  }
  return false;
}

/////////////////////////////////////////////////
GzOdeCollisionDetector::GzOdeCollisionDetector()
  : OdeCollisionDetector(), GzCollisionDetector()
{
}

/////////////////////////////////////////////////
GzOdeCollisionDetector::Registrar<GzOdeCollisionDetector>
    GzOdeCollisionDetector::mRegistrar{
        GzOdeCollisionDetector::getStaticType(),
        []() -> std::shared_ptr<GzOdeCollisionDetector> {
          return GzOdeCollisionDetector::create();
        }};

/////////////////////////////////////////////////
std::shared_ptr<GzOdeCollisionDetector> GzOdeCollisionDetector::create()
{
  // GzOdeCollisionDetector constructor calls the OdeCollisionDetector
  // constructor, that calls the non-thread safe dInitODE2(0).
  // To mitigate this problem, we use a static mutex to ensure that
  // each GzOdeCollisionDetector constructor is called not at the same time.
  // See https://github.com/gazebosim/gz-sim/issues/18 for more info.
  static std::mutex odeInitMutex;
  std::unique_lock<std::mutex> lock(odeInitMutex);
  return std::shared_ptr<GzOdeCollisionDetector>(new GzOdeCollisionDetector());
}

/// \brief An ODE collision object whose pose is not sent to ODE again when its
/// group already did.
class GzOdeCollisionObject : public OdeCollisionObject
{
  /// \brief Constructor
  /// \param[in] _detector The detector that creates the object
  /// \param[in] _shapeFrame The frame of its shape
  /// \param[in] _posesSent True while the poses of the group being checked
  /// have been sent. Owned by the detector.
  public: GzOdeCollisionObject(
      OdeCollisionDetector *_detector,
      const dynamics::ShapeFrame *_shapeFrame,
      const bool &_posesSent)
    : OdeCollisionObject(_detector, _shapeFrame), posesSent(_posesSent)
  {
  }

  /// \brief The ODE geom of the object
  /// \return The geom
  public: dGeomID Geom() const
  {
    return this->getOdeGeomId();
  }

  /// \brief Send the pose to ODE, which marks the geom as moved
  public: void SendPose()
  {
    OdeCollisionObject::updateEngineData();
  }

  // Documentation inherited
  protected: void updateEngineData() override
  {
    if (!this->posesSent)
      this->SendPose();
  }

  /// \brief True while the poses of the group being checked have been sent
  private: const bool &posesSent;
};

/// \brief An ODE collision group that leaves out of the collision check the
/// geoms of static models with nothing that moves near them.
///
/// Two static models never collide (dart::collision::BodyNodeCollisionFilter),
/// but ODE asks the filter only after it has moved every geom and paired those
/// whose bounding boxes overlap. In a world with many static models that is
/// most of a step. This group keeps the bounding boxes of the static geoms,
/// and enables in ODE only those that overlap the box of a model that moves.
class GzOdeCollisionGroup : public OdeCollisionGroup
{
  /// \brief Constructor
  public: using OdeCollisionGroup::OdeCollisionGroup;

  public: using OdeCollisionGroup::getOdeSpaceId;

  /// \brief Send to ODE the poses it needs, and enable only the geoms that
  /// move and the static ones near them.
  public: void EnableNearby();

  /// \brief Enable every geom: raycasts and the checks without the filter
  /// need them all.
  public: void EnableAll();

  // Documentation inherited
  protected: void removeCollisionObjectFromEngine(
      CollisionObject *_object) override
  {
    this->Forget();
    OdeCollisionGroup::removeCollisionObjectFromEngine(_object);
  }

  // Documentation inherited
  protected: void removeAllCollisionObjectsFromEngine() override
  {
    this->Forget();
    OdeCollisionGroup::removeAllCollisionObjectsFromEngine();
  }

  /// \brief An axis aligned box as ODE's: min x, max x, min y, max y, min z
  /// and max z
  private: using Box = std::array<dReal, 6>;

  /// \brief An object of the group
  private: struct Item
  {
    /// \brief The object
    GzOdeCollisionObject *object;

    /// \brief Its place in `boxes` and `poses` if it is static, else that of
    /// its model in `movingBoxes`
    std::size_t index;

    /// \brief Whether its model is static
    bool isStatic;
  };

  /// \brief Enable every geom and forget the objects, before one is removed.
  /// One that is added shows in the size of the group.
  private: void Forget()
  {
    this->EnableAll();
    this->items.clear();
    this->bodies.clear();
  }

  /// \brief Sort the objects of the group into static and moving, and send
  /// all their poses to ODE.
  private: void Classify();

  /// \brief Whether the objects are sorted, and none changed since
  /// \return False if they have to be sorted
  private: bool Classified() const;

  /// \brief Whether something that moves is near a box
  /// \param[in] _box The box
  /// \return True if it overlaps the box of a moving model
  private: bool Nearby(const Box &_box) const;

  /// \brief The objects, in the order of the group. Empty when they have to be
  /// classified.
  private: std::vector<Item> items;

  /// \brief The bodies of the objects, and whether their model is static
  private: std::vector<std::pair<const dynamics::BodyNode *, bool>> bodies;

  /// \brief The bounding boxes of the static objects
  private: std::vector<Box> boxes;

  /// \brief The poses of the static objects those boxes are for
  private: std::vector<Eigen::Isometry3d,
      Eigen::aligned_allocator<Eigen::Isometry3d>> poses;

  /// \brief The bounding box of each model that moves
  private: std::vector<Box> movingBoxes;

  /// \brief Whether a geom is disabled
  private: bool anyDisabled{false};
};

/////////////////////////////////////////////////
void GzOdeCollisionGroup::EnableAll()
{
  if (!this->anyDisabled)
    return;
  for (const auto &item : this->items)
    dGeomEnable(item.object->Geom());
  this->anyDisabled = false;
}

/////////////////////////////////////////////////
bool GzOdeCollisionGroup::Classified() const
{
  // A model can be made static, or movable, at any time
  return this->items.size() == this->mObjectInfoList.size() &&
      std::all_of(this->bodies.begin(), this->bodies.end(),
      [](const auto &_body)
      {
        return _body.first->getSkeleton()->isMobile() != _body.second;
      });
}

/////////////////////////////////////////////////
void GzOdeCollisionGroup::Classify()
{
  this->Forget();
  this->boxes.clear();
  this->poses.clear();
  std::unordered_set<const dynamics::BodyNode *> seen;
  std::unordered_map<const dynamics::Skeleton *, std::size_t> moving;
  for (const auto &info : this->mObjectInfoList)
  {
    auto *object = static_cast<GzOdeCollisionObject *>(info->mObject.get());
    const auto *node = object->getShapeFrame()->asShapeNode();
    // The frames without a body, if any, are taken as one model that moves
    const dynamics::Skeleton *model = nullptr;
    bool isStatic = false;
    if (node)
    {
      const auto body = node->getBodyNodePtr();
      model = body->getSkeleton().get();
      isStatic = !model->isMobile();
      if (seen.insert(body.get()).second)
        this->bodies.emplace_back(body.get(), isStatic);
    }
    object->SendPose();
    if (isStatic)
    {
      this->items.push_back({object, this->boxes.size(), true});
      this->poses.push_back(object->getTransform());
      dGeomGetAABB(object->Geom(), this->boxes.emplace_back().data());
    }
    else
    {
      const auto index = moving.emplace(model, moving.size()).first->second;
      this->items.push_back({object, index, false});
    }
  }
  this->movingBoxes.resize(moving.size());
}

/////////////////////////////////////////////////
bool GzOdeCollisionGroup::Nearby(const Box &_box) const
{
  return std::any_of(this->movingBoxes.begin(), this->movingBoxes.end(),
      [&](const Box &_moving)
      {
        return _box[0] <= _moving[1] && _moving[0] <= _box[1] &&
            _box[2] <= _moving[3] && _moving[2] <= _box[3] &&
            _box[4] <= _moving[5] && _moving[4] <= _box[5];
      });
}

/////////////////////////////////////////////////
void GzOdeCollisionGroup::EnableNearby()
{
  if (!this->Classified())
  {
    // Check every geom this time. ODE's list has the ones added since the last
    // check in an order of their own, and this way it stays the same.
    this->Classify();
    return;
  }

  const dReal inf = std::numeric_limits<dReal>::infinity();
  this->movingBoxes.assign(
      this->movingBoxes.size(), {inf, -inf, inf, -inf, inf, -inf});
  for (const auto &item : this->items)
  {
    if (item.isStatic)
    {
      // A static model only moves when the user moves it
      const auto &pose = item.object->getTransform();
      if (pose.matrix() != this->poses[item.index].matrix())
      {
        this->poses[item.index] = pose;
        item.object->SendPose();
        dGeomGetAABB(item.object->Geom(), this->boxes[item.index].data());
      }
      continue;
    }
    Box box;
    item.object->SendPose();
    dGeomGetAABB(item.object->Geom(), box.data());
    auto &model = this->movingBoxes[item.index];
    for (std::size_t i = 0; i < box.size(); i += 2)
    {
      model[i] = std::min(model[i], box[i]);
      model[i + 1] = std::max(model[i + 1], box[i + 1]);
    }
  }

  // The order of the contacts, which the solver depends on, is that of ODE's
  // list. When every pose is sent the list ends up in the inverse order of the
  // group, as each geom that moves goes first. Adding the enabled geoms again
  // leaves them in that same order. They have to be marked as moved too, as
  // ODE stops looking at its list at the first geom that did not.
  this->anyDisabled = false;
  for (const auto &item : this->items)
  {
    const dGeomID geom = item.object->Geom();
    if (item.isStatic)
    {
      if (!this->Nearby(this->boxes[item.index]))
      {
        dGeomDisable(geom);
        this->anyDisabled = true;
        continue;
      }
      dGeomEnable(geom);
      item.object->SendPose();
    }
    dSpaceRemove(this->mSpaceId, geom);
    dSpaceAdd(this->mSpaceId, geom);
  }
}

/////////////////////////////////////////////////
std::unique_ptr<CollisionGroup> GzOdeCollisionDetector::createCollisionGroup()
{
  return std::make_unique<GzOdeCollisionGroup>(shared_from_this());
}

/////////////////////////////////////////////////
bool GzOdeCollisionDetector::collide(
    CollisionGroup *_group,
    const CollisionOption &_option,
    CollisionResult *_result)
{
  auto *group = static_cast<GzOdeCollisionGroup *>(_group);
  // Only this filter ignores the pairs of static models
  if (dynamic_cast<const BodyNodeCollisionFilter *>(
      _option.collisionFilter.get()))
  {
    group->EnableNearby();
    this->posesSent = true;
  }
  else
  {
    group->EnableAll();
  }
  bool ret = OdeCollisionDetector::collide(_group, _option, _result);
  this->posesSent = false;
  this->LimitCollisionPairMaxContacts(_result);
  return ret;
}

/////////////////////////////////////////////////
std::unique_ptr<CollisionObject> GzOdeCollisionDetector::createCollisionObject(
    const dynamics::ShapeFrame *_shapeFrame)
{
  return std::make_unique<GzOdeCollisionObject>(
      this, _shapeFrame, this->posesSent);
}

/////////////////////////////////////////////////
bool GzOdeCollisionDetector::collide(
    CollisionGroup *_group1,
    CollisionGroup *_group2,
    const CollisionOption &_option,
    CollisionResult *_result)
{
  static_cast<GzOdeCollisionGroup *>(_group1)->EnableAll();
  static_cast<GzOdeCollisionGroup *>(_group2)->EnableAll();
  bool ret = OdeCollisionDetector::collide(_group1, _group2, _option, _result);
  this->LimitCollisionPairMaxContacts(_result);
  return ret;
}

struct ODERayCastData
{
  RaycastResult* result;
  const Eigen::Vector3d *origin;
  double curContactDistSqr = std::numeric_limits<double>::max();
};

void NearCallbackODE(void *_data, dGeomID _o1, dGeomID _o2)
{
  // Check space
  if (dGeomIsSpace(_o1) || dGeomIsSpace(_o2))
  {
    dSpaceCollide2(_o1, _o2, _data, &NearCallbackODE);
    return;
  }

  // Identify the ray
  dGeomID ray = nullptr;
  dGeomID other = nullptr;

  if (dGeomGetClass(_o1) == dRayClass)
  {
    ray = _o1;
    other = _o2;
  }
  if (dGeomGetClass(_o2) == dRayClass)
  {
    ray = _o2;
    other = _o1;
  }

  if(ray == nullptr)
  {
    // should not happen, but to be safe...
    return;
  }

  dContactGeom contact;

  ODERayCastData* data = static_cast<ODERayCastData*>(_data);

  auto setResult = [&](dart::collision::RayHit &rayHit)
  {

      auto geomData = dGeomGetData(other);
      rayHit.mNormal = Eigen::Vector3d(contact.normal[0], contact.normal[1],
                                       contact.normal[2]);
      rayHit.mPoint = Eigen::Vector3d(contact.pos[0], contact.pos[1],
                                      contact.pos[2]);
      rayHit.mCollisionObject =
        static_cast<dart::collision::CollisionObject*>(geomData);
  };

  // param 3 makes sure that we only generate one collision per call
  if(dCollide(ray, other, 1, &contact, sizeof(dContactGeom)) > 0)
  {
    Eigen::Vector3d contactPoint(contact.pos[0], contact.pos[1],
                                 contact.pos[2]);

    const double sqrDist = (*data->origin - contactPoint).squaredNorm();
    if(sqrDist > data->curContactDistSqr)
    {
      // ignore farther contacts
      return;
    }

    if(data->result->mRayHits.empty())
    {
      setResult(data->result->mRayHits.emplace_back());

    }
    else
    {
      setResult(data->result->mRayHits.front());
    }
    data->curContactDistSqr = sqrDist;
  }
}

static void doSingleRaycastODE(const Eigen::Vector3d& origin,
      const Eigen::Vector3d& target,
      RaycastResult* result,
      const dGeomID &rayId,
      const dSpaceID &spaceId)
{
  const Eigen::Vector3d dirNonNormalized(target - origin);
  const double length = dirNonNormalized.norm();
  result->clear();
  if(length < 1e-7)
  {
    return;
  }

  const Eigen::Vector3d dir(dirNonNormalized / length);

  dGeomRaySet(rayId, origin.x(), origin.y(), origin.z(),
              dir.x(), dir.y(), dir.z());
  dGeomRaySetLength(rayId, length);

  ODERayCastData data;
  data.result = result;
  data.origin = &origin;

  dSpaceCollide2(rayId,
                  reinterpret_cast<dGeomID>(spaceId),
                  &data, &NearCallbackODE);

  if(!result->mRayHits.empty())
  {
    // compute fraction, we need to do it here, as we need
    // length and orgin
    RayHit &rayHit(result->mRayHits.front());
    rayHit.mFraction = (rayHit.mPoint - origin).norm() / length;
  }
}

bool GzOdeCollisionDetector::raycast(
      CollisionGroup* group,
      const Eigen::Vector3d& from,
      const Eigen::Vector3d& to,
      const RaycastOption& option,
      RaycastResult* result)
{
  if(!result)
  {
    return false;
  }

  if(option.mEnableAllHits)
  {
      gzwarn << "raycast multihit support is not"
             << " implemented for ODE" << std::endl;
      return false;
  }

  auto odeGroup = static_cast<GzOdeCollisionGroup *>(group);
  odeGroup->EnableAll();
  const dSpaceID spaceId = odeGroup->getOdeSpaceId();

  const dGeomID rayId = dCreateRay(nullptr, 1.0);
  dGeomRaySetClosestHit(rayId, 1);

  doSingleRaycastODE(from, to, result, rayId, spaceId);

  dGeomDestroy(rayId);

  // near callback updated our ray hit result now (or not)
  return !result->mRayHits.empty();
}

bool GzOdeCollisionDetector::BatchRaycast(
      CollisionGroup *_group,
      const std::vector<GzRay> &_rays,
      std::vector<GzRayResult> &_results) const
{
  auto odeGroup = static_cast<GzOdeCollisionGroup *>(_group);
  odeGroup->EnableAll();
  const dSpaceID spaceId = odeGroup->getOdeSpaceId();

  const dGeomID rayId = dCreateRay(nullptr, 1.0);
  dGeomRaySetClosestHit(rayId, 1);

  _results.clear();
  _results.reserve(_rays.size());
  RaycastResult result;
  for(const GzRay &ray : _rays)
  {
    doSingleRaycastODE(ray.origin, ray.target, &result, rayId, spaceId);

    // near callback updated our ray hit result now (or not)
    if(result.hasHit())
    {
      RayHit &rayHit(result.mRayHits.front());
      _results.emplace_back(GzRayResult{rayHit.mPoint, rayHit.mFraction,
                            rayHit.mNormal});
    }
    else
    {
      _results.emplace_back(GzRayResult{
          Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()),
          std::numeric_limits<double>::infinity(),
          Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())});
    }
  }

  dGeomDestroy(rayId);

  return true;
}

/// \brief Exposes BulletCollisionGroup::getBulletCollisionWorld() which
/// is protected in the base class.
class GzBulletCollisionGroup : public dart::collision::BulletCollisionGroup
{
  public: explicit GzBulletCollisionGroup(
      const dart::collision::CollisionDetectorPtr &_detector);

  /// \brief Return the underlying btCollisionWorld
  public: const btCollisionWorld *getCollisionWorld() const;
};

/////////////////////////////////////////////////
GzBulletCollisionGroup::GzBulletCollisionGroup(
    const dart::collision::CollisionDetectorPtr &_detector)
  : dart::collision::BulletCollisionGroup(_detector)
{
}

/////////////////////////////////////////////////
const btCollisionWorld *GzBulletCollisionGroup::getCollisionWorld() const
{
  // getBulletCollisionWorld() is protected in BulletCollisionGroup.
  return this->getBulletCollisionWorld();
}

/////////////////////////////////////////////////
GzBulletCollisionDetector::GzBulletCollisionDetector()
  : BulletCollisionDetector(), GzCollisionDetector()
{
}

/////////////////////////////////////////////////
std::unique_ptr<dart::collision::CollisionGroup>
GzBulletCollisionDetector::createCollisionGroup()
{
  return std::make_unique<GzBulletCollisionGroup>(this->shared_from_this());
}

/////////////////////////////////////////////////
GzBulletCollisionDetector::Registrar<GzBulletCollisionDetector>
    GzBulletCollisionDetector::mRegistrar{
        GzBulletCollisionDetector::getStaticType(),
        []() -> std::shared_ptr<GzBulletCollisionDetector> {
          return GzBulletCollisionDetector::create();
        }};

/////////////////////////////////////////////////
std::shared_ptr<GzBulletCollisionDetector> GzBulletCollisionDetector::create()
{
  return std::shared_ptr<GzBulletCollisionDetector>(
      new GzBulletCollisionDetector());
}

/////////////////////////////////////////////////
bool GzBulletCollisionDetector::collide(
    CollisionGroup *_group,
    const CollisionOption &_option,
    CollisionResult *_result)
{
  bool ret = BulletCollisionDetector::collide(_group, _option, _result);
  this->LimitCollisionPairMaxContacts(_result);
  return ret;
}

/////////////////////////////////////////////////
bool GzBulletCollisionDetector::collide(
    CollisionGroup *_group1,
    CollisionGroup *_group2,
    const CollisionOption &_option,
    CollisionResult *_result)
{
  bool ret = BulletCollisionDetector::collide(
      _group1, _group2, _option, _result);
  this->LimitCollisionPairMaxContacts(_result);
  return ret;
}

/////////////////////////////////////////////////
bool GzBulletCollisionDetector::BatchRaycast(
    CollisionGroup *_group,
    const std::vector<GzRay> &_rays,
    std::vector<GzRayResult> &_output) const
{
  auto *gzGroup = dynamic_cast<GzBulletCollisionGroup *>(_group);
  if (!gzGroup)
    return false;

  const btCollisionWorld *btWorld = gzGroup->getCollisionWorld();
  if (!btWorld)
    return false;

  _output.clear();
  _output.reserve(_rays.size());

  for (const auto &ray : _rays)
  {
    const btVector3 btFrom(
      static_cast<btScalar>(ray.origin.x()),
      static_cast<btScalar>(ray.origin.y()),
      static_cast<btScalar>(ray.origin.z()));
    const btVector3 btTo(
      static_cast<btScalar>(ray.target.x()),
      static_cast<btScalar>(ray.target.y()),
      static_cast<btScalar>(ray.target.z()));

    btCollisionWorld::ClosestRayResultCallback rayCallback(btFrom, btTo);
    btWorld->rayTest(btFrom, btTo, rayCallback);

    GzRayResult &result = _output.emplace_back();
    if (rayCallback.hasHit())
    {
      const btVector3 &hp = rayCallback.m_hitPointWorld;
      const btVector3 &hn = rayCallback.m_hitNormalWorld;
      result.point << hp.x(), hp.y(), hp.z();
      result.normal << hn.x(), hn.y(), hn.z();
      result.fraction = static_cast<double>(rayCallback.m_closestHitFraction);
    }
    else
    {
      // No object in range: fraction is +INF per REP-117.
      // point and normal are undefined (NaN) when there is no hit.
      constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
      result.point = Eigen::Vector3d::Constant(kNaN);
      result.fraction = std::numeric_limits<double>::infinity();
      result.normal = Eigen::Vector3d::Constant(kNaN);
    }
  }

  return true;
}
