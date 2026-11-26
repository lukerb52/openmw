#ifndef OPENMW_MWRENDER_RAGDOLLPOSEBRIDGE_H
#define OPENMW_MWRENDER_RAGDOLLPOSEBRIDGE_H

#include <memory>

namespace MWPhysics
{
    class RayCastingInterface;
}

namespace MWRender
{
    class Animation;

    // Owns transient pose overrides for one render skeleton; never retains a world or actor pointer.
    class RagdollPoseBridge
    {
    public:
        static std::unique_ptr<RagdollPoseBridge> create(Animation& animation);
        ~RagdollPoseBridge();

        // False if the original skeleton was replaced or disconnected.
        bool update(Animation& animation, float duration, const MWPhysics::RayCastingInterface& collision);

    private:
        struct Impl;
        explicit RagdollPoseBridge(std::unique_ptr<Impl> impl);
        std::unique_ptr<Impl> mImpl;
    };
}

#endif
