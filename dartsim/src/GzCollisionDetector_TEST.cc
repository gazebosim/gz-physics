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

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <dart/collision/CollisionFilter.hpp>
#include <dart/collision/CollisionGroup.hpp>
#include <dart/collision/CollisionObject.hpp>
#include <dart/collision/CollisionResult.hpp>
#include <dart/collision/ode/OdeCollisionDetector.hpp>
#include <dart/dynamics/BoxShape.hpp>
#include <dart/dynamics/FreeJoint.hpp>
#include <dart/dynamics/ShapeNode.hpp>
#include <dart/dynamics/Skeleton.hpp>

#include "GzCollisionDetector.hh"

using namespace dart;
using namespace collision;
using namespace dynamics;

namespace
{
/// \brief How many static boxes there are, in a row along x.
constexpr int kStatic = 40;

/// \brief The filter of a world, which also counts the pairs of static models
/// it is asked about.
class CountingFilter : public BodyNodeCollisionFilter
{
  // Documentation inherited
  public: bool ignoresCollision(const CollisionObject *_object1,
      const CollisionObject *_object2) const override
  {
    const auto isStatic = [](const CollisionObject *_object)
    {
      return !_object->getShapeFrame()->asShapeNode()->getSkeleton()
          ->isMobile();
    };
    if (isStatic(_object1) && isStatic(_object2))
      ++this->staticPairs;
    return BodyNodeCollisionFilter::ignoresCollision(_object1, _object2);
  }

  /// \brief The pairs of static models it was asked about
  public: mutable std::size_t staticPairs{0};
};

/// \brief A contact, as compared between detectors
struct FoundContact
{
  /// \brief The names of the models
  std::string model1, model2;

  /// \brief Where it is, its normal, and its depth
  Eigen::Matrix<double, 7, 1> geometry;

  /// \brief Exact comparison
  bool operator==(const FoundContact &_other) const
  {
    return this->model1 == _other.model1 && this->model2 == _other.model2 &&
        this->geometry == _other.geometry;
  }
};

/// \brief Boxes of 1 m in a collision group: a row of static ones, each over
/// the next by 0.1 m, and two that move.
class Boxes
{
  /// \brief Constructor
  /// \param[in] _detector The detector under test
  public: explicit Boxes(const CollisionDetectorPtr &_detector)
    : group(_detector->createCollisionGroup())
  {
    // The moving ones are neither the first nor the last of the group
    for (int i = 0; i < kStatic; ++i)
    {
      if (i == kStatic / 4 || i == kStatic / 2)
        this->moving.push_back(this->Add("moving", true));
      this->fixed.push_back(this->Add("static", false));
      this->Move(this->fixed.back(), {0.9 * i, 0, 0});
    }
    this->Move(this->moving[0], {0, 0, 10});
    this->Move(this->moving[1], {0, 0, 20});
  }

  /// \brief Add a box to the group
  /// \param[in] _name What its name starts with
  /// \param[in] _mobile Whether it moves
  /// \return Its model
  public: SkeletonPtr Add(const std::string &_name, bool _mobile)
  {
    auto model = Skeleton::create(_name + std::to_string(this->count++));
    auto body = model->createJointAndBodyNodePair<FreeJoint>().second;
    body->createShapeNodeWith<CollisionAspect>(
        std::make_shared<BoxShape>(Eigen::Vector3d::Ones()));
    model->setMobile(_mobile);
    this->group->subscribeTo(model);
    return model;
  }

  /// \brief Move a box
  /// \param[in] _model The model
  /// \param[in] _position Where to
  public: void Move(const SkeletonPtr &_model, const Eigen::Vector3d &_position)
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = _position;
    FreeJoint::setTransformOf(_model->getRootBodyNode(), pose);
  }

  /// \brief The contacts there are now
  /// \param[in] _filter The filter, by default this object's
  /// \return The contacts, in the order they were found
  public: std::vector<FoundContact> Contacts(
      const std::shared_ptr<CollisionFilter> &_filter)
  {
    CollisionResult result;
    this->group->collide(CollisionOption(true, 10000u, _filter), &result);
    std::vector<FoundContact> contacts;
    const auto name = [](const CollisionObject *_object)
    {
      return _object->getShapeFrame()->asShapeNode()->getSkeleton()->getName();
    };
    for (const auto &contact : result.getContacts())
    {
      contacts.push_back({name(contact.collisionObject1),
          name(contact.collisionObject2), Eigen::Matrix<double, 7, 1>::Zero()});
      contacts.back().geometry << contact.point, contact.normal,
          contact.penetrationDepth;
    }
    return contacts;
  }

  // Documentation inherited
  public: std::vector<FoundContact> Contacts()
  {
    return this->Contacts(this->filter);
  }

  /// \brief The filter
  public: std::shared_ptr<CountingFilter> filter =
      std::make_shared<CountingFilter>();

  /// \brief The static models
  public: std::vector<SkeletonPtr> fixed;

  /// \brief The models that move
  public: std::vector<SkeletonPtr> moving;

  /// \brief The group. Destroyed before the models.
  public: std::unique_ptr<CollisionGroup> group;

  /// \brief How many boxes were added
  private: int count{0};
};

/// \brief The same boxes in the detector under test and in DART's, which
/// checks every geom.
class GzOdeCollisionDetectorTest : public ::testing::Test
{
  // Documentation inherited
  protected: void SetUp() override
  {
    // Every geom is checked after the models change. From the next check on
    // the static ones are left out, as nothing moves near them.
    EXPECT_EQ(0u, this->ExpectSameContacts());
    EXPECT_EQ(0u, this->ExpectSameContacts());
  }

  /// \brief Do something to both sets of boxes
  /// \param[in] _action What to do
  protected: template <typename Action> void Both(const Action &_action)
  {
    _action(this->boxes);
    _action(this->reference);
  }

  /// \brief Expect the contacts of DART's detector, in the same order
  /// \return How many there are
  protected: std::size_t ExpectSameContacts()
  {
    const auto contacts = this->boxes.Contacts();
    const auto expected = this->reference.Contacts();
    EXPECT_EQ(expected.size(), contacts.size());
    EXPECT_TRUE(expected == contacts);
    return contacts.size();
  }

  /// \brief The boxes in the detector under test
  protected: Boxes boxes{GzOdeCollisionDetector::create()};

  /// \brief The boxes in DART's detector
  protected: Boxes reference{OdeCollisionDetector::create()};
};
}  // namespace

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, LeavesOutStaticModelsFarFromWhatMoves)
{
  this->Both([](Boxes &_boxes) { _boxes.filter->staticPairs = 0; });

  // The boxes of the row are over each other, but nothing moves near them
  EXPECT_EQ(0u, this->ExpectSameContacts());
  EXPECT_EQ(0u, this->boxes.filter->staticPairs);
  EXPECT_LE(static_cast<std::size_t>(kStatic - 1),
      this->reference.filter->staticPairs);

  // On the 11th box: only that one and those at its sides are checked
  this->Both([](Boxes &_boxes)
  {
    _boxes.Move(_boxes.moving[0], {9.0, 0, 0.95});
    _boxes.filter->staticPairs = 0;
  });
  EXPECT_LT(0u, this->ExpectSameContacts());
  EXPECT_LE(this->boxes.filter->staticPairs, 3u);
  EXPECT_LE(static_cast<std::size_t>(kStatic - 1),
      this->reference.filter->staticPairs);
}

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, SameContactsInTheSameOrder)
{
  // Both slide along the row in opposite directions, meet, and leave it
  std::size_t contacts = 0;
  for (int i = 0; i < 400; ++i)
  {
    SCOPED_TRACE(i);
    this->Both([&](Boxes &_boxes)
    {
      const double x = -3.0 + 0.11 * i;
      _boxes.Move(_boxes.moving[0], {x, 0.2, 0.95});
      _boxes.Move(_boxes.moving[1],
          {0.9 * kStatic - x, -0.3, i % 7 == 0 ? 5.0 : 0.97});
    });
    contacts += this->ExpectSameContacts();
  }
  EXPECT_LT(1000u, contacts);
}

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, StaticModelThatIsMoved)
{
  // One the group had left out goes under the box that moves, and away
  this->Both([](Boxes &_boxes)
  {
    _boxes.Move(_boxes.fixed[30], {0.3, 0, 9.05});
  });
  EXPECT_LT(0u, this->ExpectSameContacts());
  this->Both([](Boxes &_boxes)
  {
    _boxes.Move(_boxes.fixed[30], {0.3, 0, -9.05});
  });
  EXPECT_EQ(0u, this->ExpectSameContacts());
}

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, ModelMadeMovableOrStatic)
{
  this->Both([](Boxes &_boxes)
  {
    _boxes.Move(_boxes.moving[0], {9.0, 0, 0.95});
  });
  const std::size_t before = this->ExpectSameContacts();
  EXPECT_LT(0u, before);

  // It is over the boxes at its sides
  this->Both([](Boxes &_boxes) { _boxes.fixed[30]->setMobile(true); });
  EXPECT_LT(0u, this->ExpectSameContacts());
  this->Both([](Boxes &_boxes) { _boxes.fixed[30]->setMobile(false); });
  EXPECT_EQ(before, this->ExpectSameContacts());
}

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, ModelWithSeveralShapes)
{
  // A bar with a box at each end: both, and what is between them, count
  this->Both([](Boxes &_boxes)
  {
    for (const double x : {18.0, 9.0})
    {
      _boxes.moving[0]->getRootBodyNode()->createShapeNodeWith<
          CollisionAspect>(std::make_shared<BoxShape>(Eigen::Vector3d::Ones()))
          ->setRelativeTranslation({x, 0, 0});
    }
  });
  EXPECT_EQ(0u, this->ExpectSameContacts());
  std::size_t contacts = 0;
  for (int i = 0; i < 20; ++i)
  {
    SCOPED_TRACE(i);
    this->Both([&](Boxes &_boxes)
    {
      _boxes.Move(_boxes.moving[0], {0.4 * i, 0, 0.95});
    });
    contacts += this->ExpectSameContacts();
  }
  EXPECT_LT(200u, contacts);
}

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, ModelsAddedAndRemoved)
{
  this->Both([](Boxes &_boxes)
  {
    _boxes.group->unsubscribeFrom(_boxes.fixed[5].get());
    _boxes.group->unsubscribeFrom(_boxes.moving[1].get());
    _boxes.moving[1] = _boxes.Add("moving", true);
    _boxes.Move(_boxes.moving[1], {4.5, 0, 0.95});
  });
  EXPECT_LT(0u, this->ExpectSameContacts());

  this->Both([](Boxes &_boxes)
  {
    _boxes.group->subscribeTo(_boxes.fixed[5]);
    _boxes.fixed.push_back(_boxes.Add("static", false));
    _boxes.Move(_boxes.fixed.back(), {4.5, 0, 1.9});
  });
  EXPECT_LT(0u, this->ExpectSameContacts());

  this->Both([](Boxes &_boxes)
  {
    for (const auto &models : {_boxes.fixed, _boxes.moving})
    {
      for (const auto &model : models)
        _boxes.group->unsubscribeFrom(model.get());
    }
  });
  EXPECT_EQ(0u, this->ExpectSameContacts());
}

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, RaycastsHitWhatWasLeftOut)
{
  auto detector = this->boxes.group->getCollisionDetector();
  const Eigen::Vector3d from(27.0, 0, 5), to(27.0, 0, -5);
  RaycastResult result;
  EXPECT_TRUE(detector->raycast(
      this->boxes.group.get(), from, to, RaycastOption(), &result));
  ASSERT_EQ(1u, result.mRayHits.size());
  EXPECT_NEAR(0.5, result.mRayHits[0].mPoint.z(), 1e-6);

  EXPECT_EQ(0u, this->ExpectSameContacts());
  std::vector<GzRayResult> results;
  EXPECT_TRUE(std::dynamic_pointer_cast<GzOdeCollisionDetector>(detector)
      ->BatchRaycast(this->boxes.group.get(), {{from, to}}, results));
  ASSERT_EQ(1u, results.size());
  EXPECT_NEAR(0.5, results[0].point.z(), 1e-6);
}

/////////////////////////////////////////////////
TEST_F(GzOdeCollisionDetectorTest, OtherChecksSeeEveryModel)
{
  // Without the filter the static boxes touch each other
  const auto contacts = this->boxes.Contacts(nullptr);
  EXPECT_LE(static_cast<std::size_t>(kStatic - 1), contacts.size());
  EXPECT_TRUE(this->reference.Contacts(nullptr) == contacts);

  // And so does a box of another group
  EXPECT_EQ(0u, this->ExpectSameContacts());
  auto detector = this->boxes.group->getCollisionDetector();
  auto other = detector->createCollisionGroup();
  this->boxes.Move(this->boxes.moving[0], {27.0, 0, 0.95});
  other->addShapeFramesOf(this->boxes.moving[0].get());
  EXPECT_TRUE(detector->collide(this->boxes.group.get(), other.get(),
      CollisionOption(true, 100u, this->boxes.filter)));
}
