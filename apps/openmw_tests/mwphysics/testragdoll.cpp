#include <array>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "apps/openmw/mwphysics/ragdoll.hpp"
#include "apps/openmw/mwphysics/raycasting.hpp"

namespace
{
    class Floor final : public MWPhysics::RayCastingInterface
    {
    public:
        MWPhysics::RayCastingResult castRay(const osg::Vec3f&, const osg::Vec3f&,
            const std::vector<MWWorld::ConstPtr>&, const std::vector<MWWorld::Ptr>&, int, int) const override
        {
            return {};
        }

        MWPhysics::RayCastingResult castSphere(
            const osg::Vec3f& from, const osg::Vec3f& to, float radius, int mask, int) const override
        {
            EXPECT_EQ(mask & MWPhysics::CollisionType_Actor, 0);
            if (from.z() >= radius && to.z() < radius)
            {
                osg::Vec3f point = from + (to - from) * ((from.z() - radius) / (from.z() - to.z()));
                point.z() = 0.f;
                return { true, point, { 0.f, 0.f, 1.f }, {} };
            }
            return {};
        }

        bool getLineOfSight(const MWWorld::ConstPtr&, const MWWorld::ConstPtr&) const override { return false; }
    };

    TEST(Ragdoll, RejectsInvalidJoints)
    {
        std::array joints{ MWPhysics::RagdollJoint{ { 0, 0, 50 }, { 0, 12, 50 }, .25f, 1.f, .5f, .5f, -1 },
            MWPhysics::RagdollJoint{ { 0, 12, 50 }, { 0, 24, 50 }, .25f, 1.f, .5f, .5f, 1 } };
        EXPECT_FALSE(MWPhysics::Ragdoll::create(joints));
        joints[1].mParent = 0;
        joints[1].mEnd.z() = std::numeric_limits<float>::infinity();
        EXPECT_FALSE(MWPhysics::Ragdoll::create(joints));
    }

    TEST(Ragdoll, FallsAgainstWorldAndStopsAfterFixedStepBudget)
    {
        const std::array joints{ MWPhysics::RagdollJoint{ { 0, 0, 50 }, { 0, 12, 50 }, .25f, 1.f, .5f, .5f, -1 },
            MWPhysics::RagdollJoint{ { 0, 12, 50 }, { 0, 24, 50 }, .25f, 1.f, .5f, .5f, 0 } };
        auto ragdoll = MWPhysics::Ragdoll::create(joints);
        ASSERT_TRUE(ragdoll);
        const Floor floor;
        EXPECT_DOUBLE_EQ(ragdoll->bodyMatrix(0).getTrans().z(), 50.0);
        for (int i = 0; i < 100; ++i)
            ASSERT_TRUE(ragdoll->advance(1.f / 120.f, floor));
        EXPECT_NEAR(ragdoll->bodyMatrix(0).getTrans().z(), 3.02, .25);
        EXPECT_NEAR(ragdoll->bodyMatrix(1).getTrans().z(), 3.02, .25);
        for (int i = 100; i < 599; ++i)
            ASSERT_TRUE(ragdoll->advance(1.f / 120.f, floor));
        EXPECT_FALSE(ragdoll->advance(1.f / 120.f, floor));
        const auto pose = ragdoll->bodyMatrix(0);
        EXPECT_FALSE(ragdoll->advance(1.f, floor));
        EXPECT_EQ(ragdoll->bodyMatrix(0), pose);
    }
}
