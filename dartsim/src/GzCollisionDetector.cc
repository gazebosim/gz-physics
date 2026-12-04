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
#include <cmath>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>

#include <dart/collision/CollisionObject.hpp>
#include <dart/collision/bullet/BulletCollisionGroup.hpp>
#include <dart/collision/ode/OdeCollisionGroup.hpp>
#include <gz/common/Console.hh>

#include <BulletCollision/CollisionDispatch/btCollisionWorld.h>
#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btCylinderShape.h>
#include <BulletCollision/CollisionShapes/btSphereShape.h>
#include <LinearMath/btAabbUtil2.h>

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

class GzOdeCollisionGroup : public OdeCollisionGroup
{
  friend class GzOdeCollisionDetector;
public:
  /// Constructor
  using OdeCollisionGroup::OdeCollisionGroup;

  using OdeCollisionGroup::getOdeSpaceId;
};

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
  bool ret = OdeCollisionDetector::collide(_group, _option, _result);
  this->LimitCollisionPairMaxContacts(_result);
  return ret;
}

/////////////////////////////////////////////////
bool GzOdeCollisionDetector::collide(
    CollisionGroup *_group1,
    CollisionGroup *_group2,
    const CollisionOption &_option,
    CollisionResult *_result)
{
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

/// \brief Closest ray hit that lies on the object it was reported for.
/// Bullet's default ray test against convex shapes (btSubsimplexConvexCast)
/// is approximate: it also reports hits for rays that only pass close to a
/// shape (within a couple of centimetres), at points up to metres past it,
/// where there is nothing. Such a point is outside the object's bounding box.
class ClosestOnObjectRayResultCallback
  : public btCollisionWorld::ClosestRayResultCallback
{
  public: using btCollisionWorld::ClosestRayResultCallback::
      ClosestRayResultCallback;

  public: btScalar addSingleResult(
      btCollisionWorld::LocalRayResult &_rayResult,
      bool _normalInWorldSpace) override
  {
    const btCollisionObject *object = _rayResult.m_collisionObject;
    btVector3 aabbMin, aabbMax;
    object->getCollisionShape()->getAabb(
        object->getWorldTransform(), aabbMin, aabbMax);
    // True hits can also land a few millimetres off the surface
    const btVector3 tolerance(btScalar(0.01), btScalar(0.01), btScalar(0.01));
    btVector3 point;
    point.setInterpolate3(this->m_rayFromWorld, this->m_rayToWorld,
        _rayResult.m_hitFraction);
    if (!TestPointAgainstAabb2(aabbMin - tolerance, aabbMax + tolerance, point))
      return this->m_closestHitFraction;
    return btCollisionWorld::ClosestRayResultCallback::addSingleResult(
        _rayResult, _normalInWorldSpace);
  }
};

/// \brief Exact ray test against a box, a sphere or a Z cylinder: the
/// shapes DART uses for SDF boxes, spheres, cylinders and planes (a large
/// box). Bullet's own test casts a point at each convex shape with an
/// iterative GJK, which was most of the cost of a CPU lidar, and is
/// approximate (see ClosestOnObjectRayResultCallback).
/// Like Bullet's, it ignores a shape the ray starts in, or within 1 cm of:
/// lidar rays start inside, or at, their robot's collision boxes.
/// \param[in] _object Object to test
/// \param[in] _from Start of the ray, world frame
/// \param[in] _to End of the ray, world frame
/// \param[out] _fraction Fraction of the ray at the hit, if any
/// \param[out] _normal Normal at the hit, world frame, if any
/// \return 1 for a hit, 0 for a miss, -1 for another type of shape (not
/// tested)
static int ExactRayTest(const btCollisionObject *_object,
    const btVector3 &_from, const btVector3 &_to,
    btScalar &_fraction, btVector3 &_normal)
{
  const btCollisionShape *shape = _object->getCollisionShape();
  const int type = shape->getShapeType();
  if (type != BOX_SHAPE_PROXYTYPE && type != SPHERE_SHAPE_PROXYTYPE &&
      (type != CYLINDER_SHAPE_PROXYTYPE ||
       static_cast<const btCylinderShape *>(shape)->getUpAxis() != 2))
  {
    return -1;
  }

  constexpr btScalar kTolerance = btScalar(0.01);
  const btTransform &tf = _object->getWorldTransform();
  // The ray in the shape's frame: o + t d, t in [0, 1]
  const btVector3 o = tf.invXform(_from);
  const btVector3 d = tf.invXform(_to) - o;
  // Entry into the shape: the latest entry into the slabs, sphere or tube
  // that make it up, before the earliest exit
  btScalar enter = -BT_LARGE_FLOAT;
  btScalar exit = BT_LARGE_FLOAT;
  btVector3 n(0, 0, 0);

  // Entry and exit of the slab |o[_i] + t d[_i]| <= _h, false if missed
  auto slab = [&](int _i, btScalar _h, bool &_entered)
  {
    _entered = false;
    if (btFabs(d[_i]) < SIMD_EPSILON)
      return btFabs(o[_i]) <= _h;
    btScalar t1 = (-_h - o[_i]) / d[_i];
    btScalar t2 = (_h - o[_i]) / d[_i];
    if (t1 > t2)
      std::swap(t1, t2);
    if (t1 > enter)
    {
      enter = t1;
      _entered = true;
    }
    exit = std::min(exit, t2);
    return true;
  };

  if (type == BOX_SHAPE_PROXYTYPE)
  {
    const btVector3 h =
        static_cast<const btBoxShape *>(shape)->getHalfExtentsWithMargin();
    if (btFabs(o.x()) <= h.x() + kTolerance &&
        btFabs(o.y()) <= h.y() + kTolerance &&
        btFabs(o.z()) <= h.z() + kTolerance)
    {
      return 0;
    }
    for (int i = 0; i < 3; ++i)
    {
      bool entered;
      if (!slab(i, h[i], entered))
        return 0;
      if (entered)
      {
        n.setZero();
        n[i] = d[i] > 0 ? btScalar(-1) : btScalar(1);
      }
    }
  }
  else
  {
    // Sphere: |o + t d| = r. Cylinder: the tube x^2 + y^2 = r^2, between
    // the slab of its caps.
    const bool sphere = type == SPHERE_SHAPE_PROXYTYPE;
    btScalar r;
    btScalar a, b, c;
    if (sphere)
    {
      r = static_cast<const btSphereShape *>(shape)->getRadius();
      if (o.length2() <= (r + kTolerance) * (r + kTolerance))
        return 0;
      a = d.length2();
      b = o.dot(d);
      c = o.length2() - r * r;
    }
    else
    {
      const btVector3 h = static_cast<const btCylinderShape *>(shape)
          ->getHalfExtentsWithMargin();
      r = h.x();
      if (o.x() * o.x() + o.y() * o.y() <=
              (r + kTolerance) * (r + kTolerance) &&
          btFabs(o.z()) <= h.z() + kTolerance)
      {
        return 0;
      }
      bool entered;
      if (!slab(2, h.z(), entered))
        return 0;
      if (entered)
        n = btVector3(0, 0, d.z() > 0 ? btScalar(-1) : btScalar(1));
      a = d.x() * d.x() + d.y() * d.y();
      b = o.x() * d.x() + o.y() * d.y();
      c = o.x() * o.x() + o.y() * o.y() - r * r;
    }
    if (a < SIMD_EPSILON)
    {
      // Along the cylinder's axis: inside the tube or not
      if (sphere || c > 0)
        return 0;
    }
    else
    {
      const btScalar disc = b * b - a * c;
      if (disc < 0)
        return 0;
      const btScalar root = btSqrt(disc);
      const btScalar t1 = (-b - root) / a;
      if (t1 > enter)
      {
        enter = t1;
        n = o + d * t1;
        if (!sphere)
          n.setZ(0);
        n.normalize();
      }
      exit = std::min(exit, (-b + root) / a);
    }
  }

  if (enter > exit || enter < 0 || enter > 1)
    return 0;
  _fraction = enter;
  _normal = tf.getBasis() * n;
  return 1;
}

/// \brief Ray test of one ray: Bullet's broadphase calls process() for each
/// object whose bounding box the ray crosses. Unlike btCollisionWorld's own
/// ray test, it skips the objects whose box the ray enters only beyond the
/// closest hit so far, and tests boxes, spheres and Z cylinders exactly.
class RayTest : public btBroadphaseRayCallback
{
  /// \brief Constructor
  /// \param[in] _result Ray (from, to) and closest hit
  public: explicit RayTest(btCollisionWorld::ClosestRayResultCallback &_result)
    : result(_result)
  {
    // As btCollisionWorld::rayTest: unit direction, lengths in metres
    btVector3 dir = _result.m_rayToWorld - _result.m_rayFromWorld;
    this->m_lambda_max = dir.length();
    dir /= this->m_lambda_max;
    for (int i = 0; i < 3; ++i)
    {
      this->m_rayDirectionInverse[i] = std::fpclassify(dir[i]) == FP_ZERO ?
          btScalar(BT_LARGE_FLOAT) : 1 / dir[i];
      this->m_signs[i] = this->m_rayDirectionInverse[i] < 0;
    }
    this->from.setIdentity();
    this->from.setOrigin(_result.m_rayFromWorld);
    this->to.setIdentity();
    this->to.setOrigin(_result.m_rayToWorld);
  }

  // Documentation inherited
  public: bool process(const btBroadphaseProxy *_proxy) override
  {
    auto *object = static_cast<btCollisionObject *>(_proxy->m_clientObject);
    if (!this->result.needsCollision(object->getBroadphaseHandle()))
      return true;

    const btVector3 bounds[2] = {_proxy->m_aabbMin, _proxy->m_aabbMax};
    btScalar enter;
    if (!btRayAabb2(this->result.m_rayFromWorld, this->m_rayDirectionInverse,
            this->m_signs, bounds, enter, 0,
            this->m_lambda_max * this->result.m_closestHitFraction))
    {
      return true;
    }

    btScalar fraction;
    btVector3 normal;
    const int hit = ExactRayTest(object, this->result.m_rayFromWorld,
        this->result.m_rayToWorld, fraction, normal);
    if (hit < 0)
    {
      btCollisionWorld::rayTestSingle(this->from, this->to, object,
          object->getCollisionShape(), object->getWorldTransform(),
          this->result);
    }
    else if (hit > 0 && fraction < this->result.m_closestHitFraction)
    {
      btCollisionWorld::LocalRayResult local(object, nullptr, normal,
          fraction);
      this->result.addSingleResult(local, true);
    }
    return true;
  }

  /// \brief Ray and closest hit
  private: btCollisionWorld::ClosestRayResultCallback &result;

  /// \brief Start and end of the ray, for Bullet's own test
  private: btTransform from, to;
};

/// \brief Exposes BulletCollisionGroup::getBulletCollisionWorld() which
/// is protected in the base class.
class GzBulletCollisionGroup : public dart::collision::BulletCollisionGroup
{
  public: explicit GzBulletCollisionGroup(
      const dart::collision::CollisionDetectorPtr &_detector);

  /// \brief Return the underlying btCollisionWorld
  public: btCollisionWorld *getCollisionWorld();
};

/////////////////////////////////////////////////
GzBulletCollisionGroup::GzBulletCollisionGroup(
    const dart::collision::CollisionDetectorPtr &_detector)
  : dart::collision::BulletCollisionGroup(_detector)
{
}

/////////////////////////////////////////////////
btCollisionWorld *GzBulletCollisionGroup::getCollisionWorld()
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

  btCollisionWorld *btWorld = gzGroup->getCollisionWorld();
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

    ClosestOnObjectRayResultCallback rayCallback(btFrom, btTo);
    if (btFrom != btTo)
    {
      RayTest rayTest(rayCallback);
      btWorld->getBroadphase()->rayTest(btFrom, btTo, rayTest);
    }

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
