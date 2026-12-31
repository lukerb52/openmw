#ifndef OPENMW_MWRENDER_JIGGLEBONECONTROLLER_H
#define OPENMW_MWRENDER_JIGGLEBONECONTROLLER_H

#include <components/esm/formid.hpp>
#include <components/sceneutil/nodecallback.hpp>

#include <osg/Matrix>
#include <osg/Node>
#include <osg/Vec3f>

#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace osg
{
    class MatrixTransform;
}

namespace MWRender
{
    /// Where an auto-rigged jiggle bone sits on the body, in its parent bone's space (see JiggleAutoRig).
    struct JiggleBoneFrame
    {
        /// The breast tip / buttock surface the bone moves. The spring runs here rather than at the parent joint,
        /// so it feels the body turning, and left and right respond separately.
        osg::Vec3f mAnchor;
        /// The body's left, up and forward axes, unit length.
        osg::Vec3f mLeft{ 0.f, 1.f, 0.f };
        osg::Vec3f mUp{ 0.f, 0.f, 1.f };
        osg::Vec3f mForward{ 1.f, 0.f, 0.f };
        /// Straight out of the body at the anchor: forward for a breast or thigh, backward for a buttock.
        osg::Vec3f mOutward{ 1.f, 0.f, 0.f };
        /// How far the anchor stands out of the body (game units); 0 when unknown.
        float mProtrusion = 0.f;
        /// 1 / the largest weight painted for the bone: the bone has to move this much further than the flesh at
        /// the anchor.
        float mWeightGain = 1.f;
        bool mLeftSide = true;
    };

    struct NatuPyBone;

    /// Applies a lightweight procedural spring-damper secondary-motion effect to a
    /// bone (e.g. breast/butt "jiggle bones" on body-replacer meshes), simulating
    /// physical lag as its parent bone moves. This is NOT rigid-body physics - no
    /// collision, no Jolt/Havok involvement - just a cheap per-frame calculation
    /// applied on top of whatever pose the bone's own animation already set this
    /// frame. Matches the same technique used by "jiggle bone"/CBP/HDT-style
    /// systems in other games.
    ///
    /// The bone is expected to have no animation controller of its own (it's a
    /// rigid, undriven child bone) - its NIF bind-pose local transform is treated
    /// as the "rest" position the spring continuously pulls back toward.
    ///
    /// In the "natupy" jiggle mode, auto-rigged breast bones are driven by NatuPy (components/natupy) instead of the
    /// spring: a model fitted to finite element analysis, fed with the motion of the chest.
    class JiggleBoneController : public SceneUtil::NodeCallback<JiggleBoneController, osg::MatrixTransform*>
    {
    public:
        /// @param debug when true, logs bone-lookup and per-frame displacement info
        /// (throttled). Controlled by the "jiggle bone debug" setting in [Game].
        /// @param isPlayer when true, this bone belongs to the player character.
        /// @param actorName the NPC display name, matched against "jiggle npc enabled names".
        /// @param refNum the actor's RefNum, for script overrides (Misc::JigglePolicy::overrides()).
        /// @param forcePreviewJiggle bypasses live enable checks for this preview bone.
        explicit JiggleBoneController(bool debug = false, bool isPlayer = false, std::string actorName = {},
            ESM::FormId refNum = {}, bool forcePreviewJiggle = false);
        ~JiggleBoneController();

        void operator()(osg::MatrixTransform* node, osg::NodeVisitor* nv);

        /// Set by the auto-rigger whenever it (re)computes the bone's anchor. Bones without a frame (pre-rigged
        /// NIF bones) keep their own rest offset and always use the spring.
        void setFrame(const JiggleBoneFrame& frame);

    private:
        // The breast/butt Z offset for this bone: the stored per-mesh tuning for this actor's body,
        // else the live slider value. The stored lookup parses setting strings, so it is cached and
        // redone only when Misc::JiggleZOffset::generation() changes.
        float zOffsetFor(const std::string& boneName);

        void resetMotion(const osg::Vec3f& restWorldPos, double simTime);

        // NatuPy's displacement of the bone (world), or nothing when NatuPy does not drive this bone.
        std::optional<osg::Vec3f> natuPyDisplacement(osg::MatrixTransform* node, const osg::NodePath& nodePath,
            const osg::Matrix& parentWorld, double realDt, double dt);

        enum class BoneKind
        {
            Unknown,
            Other,
            Breast,
            Butt,
        };
        BoneKind mBoneKind = BoneKind::Unknown;
        unsigned mZGeneration = ~0u;
        std::optional<std::pair<float, float>> mStoredZ;
        // Reused every frame for the parent's node path, so the update does not allocate.
        osg::NodePath mParentPath;

        std::optional<JiggleBoneFrame> mFrame;
        // Added to the rest translation to place the simulated point: the anchor of an auto-rigged bone.
        osg::Vec3f mSimulationOffset;
        bool mResetPending = false;
        std::unique_ptr<NatuPyBone> mNatuPy;

        osg::Vec3f mOffset; // simulated offset of the bone from its rest point (world axes)
        osg::Vec3f mVelocity; // its velocity relative to the body
        osg::Vec3f mRestVelocity; // the rest point's velocity last frame
        bool mHasRestVelocity = false;
        osg::Vec3f mPreviousRestWorldPos;
        osg::Matrix mRestLocalMatrix;
        bool mInitialized;
        double mLastSimTime;
        bool mDebug;
        bool mIsPlayer;
        std::string mActorName;
        ESM::FormId mRefNum;
        const bool mForcePreviewJiggle;
        int mDebugCounter = 0;
        double mLastSkipLog = -10.0;
        // Debug only: per-second summary of the rendered displacement (see operator()).
        struct DebugStats
        {
            int mFrames = 0;
            int mClamped = 0;
            float mSum = 0.f;
            float mMax = 0.f;
            float mTravel = 0.f;
            float mLagAlong = 0.f; // swing along the body's direction of travel (negative = trailing)
            float mSpeed = 0.f;
            osg::Vec3f mLast;
            double mStart = -1.0;
        } mStats;
    };
}

#endif
