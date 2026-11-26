#include "object.hpp"
#include "mtphysics.hpp"

#include <components/bullethelpers/collisionobject.hpp>
#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>
#include <components/nifosg/particle.hpp>
#include <components/resource/bulletshape.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btCompoundShape.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>

#include <LinearMath/btTransform.h>

namespace MWPhysics
{
    Object::Object(const MWWorld::Ptr& ptr, osg::ref_ptr<Resource::BulletShapeInstance> shapeInstance,
        osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler, float mass)
        : PtrHolder(ptr, osg::Vec3f())
        , mShapeInstance(std::move(shapeInstance))
        , mSolid(true)
        , mScale(ptr.getCellRef().getScale(), ptr.getCellRef().getScale(), ptr.getCellRef().getScale())
        , mPosition(ptr.getRefData().getPosition().asVec3())
        , mRotation(rotation)
        , mTaskScheduler(scheduler)
        , mCollidedWith(ScriptedCollisionType_None)
    {
        mShapeInstance->setLocalScaling(mScale);
        if (mass > 0.f)
        {
            btVector3 min, max;
            mShapeInstance->mCollisionShape->getAabb(btTransform::getIdentity(), min, max);
            const auto extents = (max - min) * 0.5;
            if (extents.length2() > 0 && extents.length2() < 1000.0 * 1000.0)
            {
                mLocalCenter = (min + max) * 0.5;
                auto half = extents;
                half.setMax(btVector3(0.5, 0.5, 0.5));
                mDynamicShape = std::make_unique<btBoxShape>(half);
                mMass = mass;
                btVector3 inertia;
                mDynamicShape->calculateLocalInertia(mMass, inertia);
                auto body = std::make_unique<btRigidBody>(mMass, nullptr, mDynamicShape.get(), inertia);
                const auto quat = Misc::Convert::toBullet(rotation);
                body->setCenterOfMassTransform(btTransform(quat,
                    Misc::Convert::toBullet(mPosition) + quatRotate(quat, mLocalCenter)));
                body->setDamping(0.12, 0.35);
                body->setFriction(0.7);
                body->setRestitution(0.2);
                body->setSleepingThresholds(4, 0.4);
                const btScalar radius = half[half.minAxis()] * 0.8;
                body->setCcdSweptSphereRadius(radius);
                body->setCcdMotionThreshold(radius);
                body->setUserPointer(this);
                mTaskScheduler->addRigidBody(body.get(), CollisionType_World | CollisionType_Dynamic,
                    CollisionType_World | CollisionType_HeightMap | CollisionType_Door | CollisionType_Dynamic
                        | CollisionType_Actor | CollisionType_Projectile);
                mCollisionObject = std::move(body);
                return;
            }
        }

        mCollisionObject = BulletHelpers::makeCollisionObject(mShapeInstance->mCollisionShape.get(),
            Misc::Convert::toBullet(mPosition), Misc::Convert::toBullet(rotation));
        mCollisionObject->setUserPointer(this);
        mTaskScheduler->addCollisionObject(mCollisionObject.get(), collisionType,
            CollisionType_Actor | CollisionType_HeightMap | CollisionType_Projectile | CollisionType_Dynamic);
    }

    Object::~Object()
    {
        mTaskScheduler->removeCollisionObject(mCollisionObject.get());
        mCollisionObject.reset();
    }

    const Resource::BulletShapeInstance* Object::getShapeInstance() const
    {
        return mShapeInstance.get();
    }

    void Object::setScale(float scale)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mScale = { scale, scale, scale };
        mScaleUpdatePending = true;
    }

    void Object::setRotation(osg::Quat quat)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mRotation = quat;
        mTransformUpdatePending = true;
    }

    void Object::updatePosition()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mPosition = mPtr.getRefData().getPosition().asVec3();
        mTransformUpdatePending = true;
    }

    void Object::commitPositionChange()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        auto* body = btRigidBody::upcast(mCollisionObject.get());
        if (mScaleUpdatePending)
        {
            mShapeInstance->setLocalScaling(mScale);
            if (body)
            {
                btVector3 min, max;
                mShapeInstance->mCollisionShape->getAabb(btTransform::getIdentity(), min, max);
                mLocalCenter = (min + max) * 0.5;
                auto half = (max - min) * 0.5;
                half.setMax(btVector3(0.5, 0.5, 0.5));
                mDynamicShape->setImplicitShapeDimensions(half - btVector3(1, 1, 1) * mDynamicShape->getMargin());
                btVector3 inertia;
                mDynamicShape->calculateLocalInertia(mMass, inertia);
                body->setMassProps(mMass, inertia);
                body->updateInertiaTensor();
                mTransformUpdatePending = true;
            }
            mScaleUpdatePending = false;
        }
        if (mTransformUpdatePending)
        {
            btTransform trans;
            trans.setOrigin(Misc::Convert::toBullet(mPosition));
            trans.setRotation(Misc::Convert::toBullet(mRotation));
            if (body)
            {
                trans.getOrigin() += trans.getBasis() * mLocalCenter;
                body->setCenterOfMassTransform(trans);
                body->setInterpolationWorldTransform(trans);
                body->activate();
            }
            else
                mCollisionObject->setWorldTransform(trans);
            mTransformUpdatePending = false;
        }
        if (body && (!mPendingImpulse.isZero() || !mPendingAngularImpulse.isZero()))
        {
            body->activate();
            body->applyCentralImpulse(mPendingImpulse);
            body->applyTorqueImpulse(mPendingAngularImpulse);
            mPendingImpulse.setZero();
            mPendingAngularImpulse.setZero();
        }
    }

    bool Object::syncDynamicTransform()
    {
        std::unique_lock lock(mPositionMutex);
        if (!isDynamic() || mTransformUpdatePending)
            return false;
        const auto& transform = mCollisionObject->getWorldTransform();
        const auto position = Misc::Convert::toOsg(transform * -mLocalCenter);
        const auto rotation = Misc::Convert::toOsg(transform.getRotation());
        if (position == mPosition && rotation == mRotation)
            return false;
        mPosition = position;
        mRotation = rotation;
        return true;
    }

    void Object::applyBuoyancy(float waterLevel, float gravity)
    {
        auto* body = btRigidBody::upcast(mCollisionObject.get());
        btVector3 min, max;
        body->getAabb(min, max);
        if (waterLevel <= min.z())
            return;
        const btScalar fraction = std::min<btScalar>(1, (waterLevel - min.z()) / (max.z() - min.z()));
        const auto velocity = body->getLinearVelocity();
        if (!body->isActive() && fraction < 0.65)
            return;
        body->activate();
        body->applyCentralForce(btVector3(0, 0, mMass * gravity * 1.5 * fraction)
            - velocity * (mMass * 3 * fraction));
        body->applyTorque(-body->getAngularVelocity() * (mMass * fraction));
    }

    void Object::applyImpulse(const btVector3& impulse, const btVector3& angularImpulse)
    {
        std::unique_lock lock(mPositionMutex);
        mPendingImpulse += impulse;
        mPendingAngularImpulse += angularImpulse;
    }

    btTransform Object::getTransform() const
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        btTransform trans;
        trans.setOrigin(Misc::Convert::toBullet(mPosition));
        trans.setRotation(Misc::Convert::toBullet(mRotation));
        return trans;
    }

    bool Object::isSolid() const
    {
        return mSolid;
    }

    void Object::setSolid(bool solid)
    {
        mSolid = solid;
    }

    bool Object::isAnimated() const
    {
        return !isDynamic() && mShapeInstance->isAnimated();
    }

    bool Object::animateCollisionShapes()
    {
        if (mShapeInstance->mAnimatedShapes.empty())
            return false;

        if (!mPtr.getRefData().getBaseNode())
            return false;

        assert(mShapeInstance->mCollisionShape->isCompound());

        btCompoundShape* compound = static_cast<btCompoundShape*>(mShapeInstance->mCollisionShape.get());
        bool result = false;
        for (const auto& [recordIndex, shapeIndex] : mShapeInstance->mAnimatedShapes)
        {
            auto nodePathFound = mRecordIndexToNodePath.find(recordIndex);
            if (nodePathFound == mRecordIndexToNodePath.end())
            {
                NifOsg::FindGroupByRecordIndex visitor(recordIndex);
                mPtr.getRefData().getBaseNode()->accept(visitor);
                if (!visitor.mFound)
                {
                    Log(Debug::Warning) << "Warning: animateCollisionShapes can't find node " << recordIndex << " for "
                                        << mPtr.getCellRef().getRefId();

                    // Remove nonexistent nodes from animated shapes map and early out
                    mShapeInstance->mAnimatedShapes.erase(recordIndex);
                    return false;
                }
                osg::NodePath nodePath = visitor.mFoundPath;
                nodePath.erase(nodePath.begin());
                nodePathFound = mRecordIndexToNodePath.emplace(recordIndex, nodePath).first;
            }

            osg::NodePath& nodePath = nodePathFound->second;
            osg::Matrixf matrix = osg::computeLocalToWorld(nodePath);
            btVector3 scale = Misc::Convert::toBullet(matrix.getScale());
            matrix.orthoNormalize(matrix);

            btTransform transform;
            transform.setOrigin(Misc::Convert::toBullet(matrix.getTrans()) * compound->getLocalScaling());
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    transform.getBasis()[i][j] = matrix(j, i); // NB column/row major difference

            btCollisionShape* childShape = compound->getChildShape(shapeIndex);
            btVector3 newScale = compound->getLocalScaling() * scale;

            if (childShape->getLocalScaling() != newScale)
            {
                childShape->setLocalScaling(newScale);
                result = true;
            }

            if (!(transform == compound->getChildTransform(shapeIndex)))
            {
                compound->updateChildTransform(shapeIndex, transform);
                result = true;
            }
        }
        return result;
    }

    bool Object::collidedWith(ScriptedCollisionType type) const
    {
        return mCollidedWith & type;
    }

    void Object::addCollision(ScriptedCollisionType type)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mCollidedWith |= type;
    }

    void Object::resetCollisions()
    {
        mCollidedWith = ScriptedCollisionType_None;
    }
}
