#ifndef OPENMW_MWPHYSICS_OBJECT_H
#define OPENMW_MWPHYSICS_OBJECT_H

#include "ptrholder.hpp"

#include <LinearMath/btTransform.h>
#include <osg/Node>

#include <map>
#include <mutex>
#include <optional>

class btBoxShape;

namespace Resource
{
    class BulletShapeInstance;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;

    enum ScriptedCollisionType : char
    {
        ScriptedCollisionType_None = 0,
        ScriptedCollisionType_Actor = 1,
        // Note that this isn't 3, colliding with a player doesn't count as colliding with an actor
        ScriptedCollisionType_Player = 2
    };

    class Object final : public PtrHolder
    {
    public:
        Object(const MWWorld::Ptr& ptr, osg::ref_ptr<Resource::BulletShapeInstance> shapeInstance, osg::Quat rotation,
            int collisionType, PhysicsTaskScheduler* scheduler, float mass = 0.f);
        ~Object() override;

        const Resource::BulletShapeInstance* getShapeInstance() const;
        void setScale(float scale);
        void setRotation(osg::Quat quat);
        void updatePosition();
        void commitPositionChange();
        btTransform getTransform() const;
        btTransform getDynamicBodyTransform(const osg::Vec3f& position) const;
        bool isDynamic() const { return mDynamicShape != nullptr; }
        // Dynamics-step only (main thread, workers idle): velocity-drive the reference origin toward a target.
        void driveTowards(const osg::Vec3f& originTarget, float dt);
        void stopDriving();
        // Queued until applyPendingProperties(); values must already be validated.
        void setPendingProperties(std::optional<float> mass, std::optional<float> bounce);
        void applyPendingProperties();
        osg::Vec3f getLinearVelocity() const;
        bool isSleeping() const;
        float getDynamicMass() const;
        float getBounce() const;
        bool syncDynamicTransform();
        void applyBuoyancy(float waterLevel, float gravity);
        void applyImpulse(const btVector3& impulse, const btVector3& angularImpulse);
        /// Return solid flag. Not used by the object itself, true by default.
        bool isSolid() const;
        void setSolid(bool solid);
        bool isAnimated() const;
        /// @brief update object shape
        /// @return true if shape changed
        bool animateCollisionShapes();
        bool collidedWith(ScriptedCollisionType type) const;
        void addCollision(ScriptedCollisionType type);
        void resetCollisions();

    private:
        osg::ref_ptr<Resource::BulletShapeInstance> mShapeInstance;
        std::unique_ptr<btBoxShape> mDynamicShape;
        btVector3 mLocalCenter{ 0, 0, 0 };
        float mMass = 0.f;
        btVector3 mPendingImpulse{ 0, 0, 0 };
        btVector3 mPendingAngularImpulse{ 0, 0, 0 };
        std::optional<float> mPendingMass;
        std::optional<float> mPendingBounce;
        std::map<int, osg::NodePath> mRecordIndexToNodePath;
        bool mSolid;
        btVector3 mScale;
        osg::Vec3f mPosition;
        osg::Quat mRotation;
        bool mScaleUpdatePending = false;
        bool mTransformUpdatePending = false;
        mutable std::mutex mPositionMutex;
        PhysicsTaskScheduler* mTaskScheduler;
        char mCollidedWith;
    };
}

#endif
