#include "ragdoll.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <btBulletDynamicsCommon.h>

#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>

#include "raycasting.hpp"

namespace MWPhysics
{
    namespace
    {
        constexpr float Step = 1.f / 120.f;
        constexpr int MaxSteps = 8;
        constexpr int LifetimeSteps = 5 * 120;
        constexpr int EnvironmentMask = CollisionType_World | CollisionType_HeightMap | CollisionType_Door;

        bool finite(const osg::Vec3f& v)
        {
            return v.valid() && std::isfinite(v.length2());
        }
    }

    struct Ragdoll::Impl
    {
        struct Part
        {
            std::unique_ptr<btCapsuleShape> mShape;
            std::unique_ptr<btRigidBody> mBody;
        };

        btDefaultCollisionConfiguration mConfiguration;
        btCollisionDispatcher mDispatcher{ &mConfiguration };
        btDbvtBroadphase mBroadphase;
        btSequentialImpulseConstraintSolver mSolver;
        btDiscreteDynamicsWorld mWorld{ &mDispatcher, &mBroadphase, &mSolver, &mConfiguration };
        std::vector<Part> mParts;
        std::vector<std::unique_ptr<btConeTwistConstraint>> mJoints;
        float mAccumulated = 0.f;
        int mSteps = 0;

        Impl() { mWorld.setGravity(btVector3(0, 0, -Constants::GravityConst * Constants::UnitsPerMeter)); }

        ~Impl()
        {
            for (const auto& joint : mJoints)
                mWorld.removeConstraint(joint.get());
            for (const auto& part : mParts)
                mWorld.removeRigidBody(part.mBody.get());
        }

        void step(const RayCastingInterface& collision)
        {
            // The game world is not a dynamics participant. Query three points along each capsule's
            // axis and resolve the strongest blocking sweep. This is one-way, approximate contact.
            std::vector<btTransform> before;
            before.reserve(mParts.size());
            for (const auto& part : mParts)
                before.push_back(part.mBody->getWorldTransform());

            mWorld.stepSimulation(Step, 0);
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                const auto& part = mParts[i];
                btRigidBody& body = *part.mBody;
                auto transform = body.getWorldTransform();
                const float radius = static_cast<float>(part.mShape->getRadius());
                const auto halfHeight = part.mShape->getHalfHeight();
                float correction = 0.f;
                osg::Vec3f normal;
                for (const btScalar offset : { -halfHeight, btScalar(0), halfHeight })
                {
                    const btVector3 sample(0, offset, 0);
                    const osg::Vec3f from(Misc::Convert::toOsg(before[i] * sample));
                    const osg::Vec3f to(Misc::Convert::toOsg(transform * sample));
                    if ((to - from).length2() < 1e-8f)
                        continue;
                    const auto hit = collision.castSphere(from, to, radius, EnvironmentMask);
                    if (!hit.mHit || (to - from) * hit.mHitNormal >= 0.f)
                        continue;
                    const float depth = radius - (to - hit.mHitPos) * hit.mHitNormal + 0.02f;
                    if (depth > correction)
                    {
                        correction = depth;
                        normal = hit.mHitNormal;
                    }
                }
                if (correction == 0.f)
                    continue;

                const btVector3 n = Misc::Convert::toBullet(normal);
                transform.getOrigin() += correction * n;
                body.setCenterOfMassTransform(transform);
                mWorld.updateSingleAabb(&body);
                const auto velocity = body.getLinearVelocity();
                const auto normalSpeed = velocity.dot(n);
                body.setLinearVelocity((velocity - normalSpeed * n) * btScalar(0.85) + btMax(normalSpeed, btScalar(0)) * n);
                body.setAngularVelocity(body.getAngularVelocity() * btScalar(0.85));
            }
        }
    };

    Ragdoll::Ragdoll(std::unique_ptr<Impl> impl)
        : mImpl(std::move(impl))
    {
    }

    Ragdoll::~Ragdoll() = default;

    std::unique_ptr<Ragdoll> Ragdoll::create(std::span<const RagdollJoint> joints)
    {
        if (joints.empty())
            return {};
        auto impl = std::make_unique<Impl>();
        impl->mParts.reserve(joints.size());
        impl->mJoints.reserve(joints.size() - 1);
        for (std::size_t i = 0; i < joints.size(); ++i)
        {
            const auto& joint = joints[i];
            const auto delta = joint.mEnd - joint.mStart;
            const float length = delta.length();
            if (!finite(joint.mStart) || !finite(joint.mEnd) || !(length > 0.1f && length < 1024.f)
                || !(joint.mRadiusRatio > 0.f && joint.mRadiusRatio <= 0.5f) || !(joint.mMass > 0.f)
                || (i == 0 ? joint.mParent != -1 : joint.mParent < 0 || std::size_t(joint.mParent) >= i))
                return {};

            const float radius = length * joint.mRadiusRatio;
            auto shape = std::make_unique<btCapsuleShape>(radius, length - 2.f * radius);
            const auto orientation = shortestArcQuat(btVector3(0, 1, 0), Misc::Convert::toBullet(delta / length));
            const btTransform pose(orientation, Misc::Convert::toBullet(joint.mStart + delta * 0.5f));
            btVector3 inertia;
            shape->calculateLocalInertia(joint.mMass, inertia);
            btRigidBody::btRigidBodyConstructionInfo info(joint.mMass, nullptr, shape.get(), inertia);
            info.m_startWorldTransform = pose;
            info.m_linearDamping = 0.12f;
            info.m_angularDamping = 0.35f;
            auto body = std::make_unique<btRigidBody>(info);
            // No self-collision: closely spaced joints often start with overlapping capsules.
            impl->mParts.push_back({ std::move(shape), std::move(body) });
            auto& rigidBody = *impl->mParts.back().mBody;
            impl->mWorld.addRigidBody(&rigidBody, 1, 0);
            if (joint.mParent < 0)
                continue;

            auto& parent = *impl->mParts[joint.mParent].mBody;
            // Bullet cone-twist limits are around the frame's X axis, unlike capsule Y.
            const btTransform frame(shortestArcQuat(btVector3(1, 0, 0), Misc::Convert::toBullet(delta / length)),
                Misc::Convert::toBullet(joint.mStart));
            auto constraint = std::make_unique<btConeTwistConstraint>(parent, rigidBody,
                parent.getWorldTransform().inverse() * frame, pose.inverse() * frame);
            constraint->setLimit(joint.mSwing, joint.mSwing, joint.mTwist);
            impl->mJoints.push_back(std::move(constraint));
            impl->mWorld.addConstraint(impl->mJoints.back().get(), true);
        }
        return std::unique_ptr<Ragdoll>(new Ragdoll(std::move(impl)));
    }

    bool Ragdoll::advance(float duration, const RayCastingInterface& collision)
    {
        if (std::isfinite(duration) && duration > 0.f)
            mImpl->mAccumulated += std::min(duration, MaxSteps * Step);
        for (int step = 0; step < MaxSteps && mImpl->mAccumulated >= Step && mImpl->mSteps < LifetimeSteps; ++step)
        {
            mImpl->mAccumulated -= Step;
            mImpl->step(collision);
            ++mImpl->mSteps;
        }
        return mImpl->mSteps < LifetimeSteps;
    }

    osg::Matrix Ragdoll::bodyMatrix(std::size_t index) const
    {
        const auto& transform = mImpl->mParts[index].mBody->getWorldTransform();
        osg::Matrix result(Misc::Convert::toOsg(transform.getRotation()));
        result.setTrans(Misc::Convert::toOsg(transform.getOrigin()));
        return result;
    }
}
