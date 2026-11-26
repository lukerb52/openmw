#ifndef OPENMW_MWPHYSICS_RAGDOLL_H
#define OPENMW_MWPHYSICS_RAGDOLL_H

#include <memory>
#include <span>

#include <osg/Matrix>

namespace MWPhysics
{
    class RayCastingInterface;

    // Physics-only joint samples. The root comes first; each other joint names an earlier parent.
    struct RagdollJoint
    {
        osg::Vec3f mStart;
        osg::Vec3f mEnd;
        float mRadiusRatio;
        float mMass;
        float mSwing;
        float mTwist;
        int mParent;
    };

    // Isolated stock Bullet dynamics. Only read-only queries cross into the game collision world.
    class Ragdoll
    {
    public:
        static std::unique_ptr<Ragdoll> create(std::span<const RagdollJoint> joints);
        ~Ragdoll();

        // Returns false after the simulation budget expires; the last transforms are still readable.
        bool advance(float duration, const RayCastingInterface& collision);
        osg::Matrix bodyMatrix(std::size_t index) const;

    private:
        struct Impl;
        explicit Ragdoll(std::unique_ptr<Impl> impl);
        std::unique_ptr<Impl> mImpl;
    };
}

#endif
