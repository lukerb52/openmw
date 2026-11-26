#ifndef OPENMW_MWRENDER_VERLETCLOTHCONTROLLER_H
#define OPENMW_MWRENDER_VERLETCLOTHCONTROLLER_H

#include <components/sceneutil/nodecallback.hpp>

#include <osg/MatrixTransform>
#include <osg/observer_ptr>

#include <functional>
#include <optional>
#include <vector>

namespace MWRender
{
    /// Hair and cloth only. Each controller simulates the chains under one parent bone.
    class VerletClothController : public SceneUtil::NodeCallback<VerletClothController>
    {
    public:
        struct Parameters
        {
            bool mEnabled = true;
            bool mWater = true;
            float mReactionSpeed = 1.f;
            float mRootBlend = 0.6f;
        };

        struct Environment
        {
            std::function<Parameters()> mParameters;
            std::function<std::optional<float>()> mWaterLevel;
            std::function<std::optional<float>(const osg::Vec3f&)> mFloorLevel;
        };

        /// Rescan the live actor skeleton after creation or equipment changes. Returns the number of
        /// live groups. This does not inject bones; the supplied tree must already contain them.
        /// Like the donor, this writes before child traversal: author the free bones without translation tracks.
        static std::size_t attach(osg::Node& actorRoot, Environment environment = {});
        /// Call before adding jiggle callbacks; use this to skip bones owned by Verlet.
        static bool controlsBone(const osg::Node& bone);

        void operator()(osg::Node* node, osg::NodeVisitor* visitor);

    private:
        struct Particle
        {
            osg::observer_ptr<osg::MatrixTransform> mBone;
            osg::Vec3f mAnimatedLocal;
            osg::Vec3f mWrittenLocal;
            osg::Vec3f mTarget;
            osg::Vec3f mPosition;
            osg::Vec3f mPrevious;
            float mMaxDistance = 0.f;
            bool mWritten = false;
        };

        struct Chain
        {
            std::vector<Particle> mParticles;
            std::size_t mPinCount;
        };

        struct Link
        {
            std::size_t mA, mB;
            std::vector<float> mLengths;
        };

        struct Capsule
        {
            osg::observer_ptr<osg::MatrixTransform> mA, mB;
            float mRadius;
            osg::Vec3f mStart, mEnd;
        };

        explicit VerletClothController(std::vector<Chain> chains, Environment environment);
        void restorePose();
        void readPose(const osg::NodePath& path);
        void reset();
        void step(float dt, float rootBlend, std::optional<float> floor, std::optional<float> water);
        void writePose(const osg::NodePath& path);

        std::vector<Chain> mChains;
        std::vector<Link> mLinks;
        std::vector<Capsule> mCapsules;
        Environment mEnvironment;
        double mLastTime = -1.;
        float mAccumulator = 0.f;
        float mLastReaction = 1.f;
        bool mInitialized = false;
    };
}

#endif
