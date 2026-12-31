#include "jigglebonecontroller.hpp"

#include <components/debug/debuglog.hpp>
#include <components/files/istreamptr.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/jigglepolicy.hpp>
#include <components/misc/jigglezoffset.hpp>
#include <components/natupy/drive.hpp>
#include <components/natupy/swaymodel.hpp>
#include <components/nifosg/matrixtransform.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/settings/values.hpp>
#include <components/vfs/manager.hpp>
#include <components/vfs/pathutil.hpp>

#include <osg/Math>
#include <osg/MatrixTransform>
#include <osg/NodeVisitor>
#include <osg/Vec3d>
#include <osg/observer_ptr>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "../mwbase/environment.hpp"

#include "jiggleglute.hpp"

namespace MWRender
{
    namespace
    {
        // dt is clamped regardless of settings, so a hitch/pause doesn't blow up the spring.
        constexpr double sMaxDeltaTime = 0.1;
        // A one-frame jump this large is a teleport/cell transition, not normal character motion.
        // Reset instead of feeding it into the spring and carrying a huge velocity into later frames.
        constexpr float sTeleportResetDistance = 128.f;
        // Cap on the body acceleration fed to the springs (game units/s^2).
        constexpr float sMaxRestAccel = 6000.f;

        // Lever arm (game units) used to turn the Naturalis glute angle offsets into a rest-position
        // shift - roughly the auto-rigger's butt weight-cone radius.
        constexpr float sGluteLever = 9.f;

        bool isLeftGlute(const std::string& boneName)
        {
            return Misc::StringUtils::ciFind(boneName, "l butt") != std::string::npos;
        }

        // World matrix of the actor's skeleton root. Skinned body meshes (and the auto-rigger's
        // anchors) live in this space: +X forward, +Y left, +Z up.
        std::optional<osg::Matrix> findSkeletonWorld(const osg::NodePath& path)
        {
            for (std::size_t i = path.size(); i-- > 0;)
            {
                if (dynamic_cast<SceneUtil::Skeleton*>(path[i]) != nullptr)
                {
                    osg::NodePath skeletonPath(path.begin(), path.begin() + i + 1);
                    return osg::computeLocalToWorld(skeletonPath);
                }
            }
            return std::nullopt;
        }

        // Static rest shift from Naturalis's glute Up/Down and Left/Right angle offsets.
        osg::Vec3f gluteRestOffset(const std::string& boneName, const std::optional<osg::Matrix>& skeletonWorld)
        {
            if (!skeletonWorld)
                return osg::Vec3f();
            const float upDown = osg::DegreesToRadians(Settings::game().mJiggleGluteUpDownAngle.get());
            const float leftRight = osg::DegreesToRadians(Settings::game().mJiggleGluteLeftRightAngle.get());
            // Positive left/right pushes the glutes together: toward -Y for the left glute, +Y for the right.
            const float inward = isLeftGlute(boneName) ? -1.f : 1.f;
            const osg::Vec3f local(0.f, inward * sGluteLever * std::sin(leftRight), sGluteLever * std::sin(upDown));
            return osg::Matrix::transform3x3(local, *skeletonWorld);
        }

        // Longest spring step. One step per frame is unstable for a stiff, strongly damped spring at a low frame rate
        // (semi-implicit Euler needs k dt^2 + 2 c dt < 4); steps of 4 ms keep every setting stable. OpenOPPAI's
        // physics.js steps its springs the same way.
        constexpr double sMaxSubstep = 0.004;

        // An auto-rigged bone sits on its parent joint, so its size hint is how far its anchor stands out of the
        // body: this many units count as much as a pre-rigged bone resting 12 units from its joint.
        constexpr float sUnitMassProtrusion = 4.f;

        // NatuPy's 400 mL coefficients, used when a body's size cannot be measured.
        constexpr std::size_t sNatuPyDefaultVolume = 3;
        // Lag on the accelerations of the animated motion fed to NatuPy (the chest relative to the actor's root).
        constexpr double sNatuPyAnimationSmoothing = 0.025;

        // The coefficients of one NatuPy size and condition, read once from resources/vfs/natupy (files/data/natupy in
        // the source). A missing or broken file is reported once and gives nullptr.
        std::shared_ptr<const NatuPy::Coefficients> natuPyCoefficients(std::size_t volume, std::string_view condition)
        {
            static std::map<std::string, std::shared_ptr<const NatuPy::Coefficients>, std::less<>> sCache;
            std::string key = std::string(NatuPy::sVolumeNames[volume]) + '_' + std::string(condition);
            if (const auto found = sCache.find(key); found != sCache.end())
                return found->second;
            std::shared_ptr<const NatuPy::Coefficients> coefficients;
            const VFS::Path::Normalized path("natupy/" + key + ".json");
            try
            {
                if (Files::IStreamPtr stream = MWBase::Environment::get().getResourceSystem()->getVFS()->find(path))
                {
                    const std::string text{ std::istreambuf_iterator<char>(*stream), std::istreambuf_iterator<char>() };
                    coefficients = NatuPy::parseCoefficients(text);
                }
                else
                    Log(Debug::Warning) << "NatuPy: " << path << " not found, so breasts keep the spring";
            }
            catch (const std::exception& e)
            {
                Log(Debug::Error) << "NatuPy: cannot read " << path << ": " << e.what();
            }
            sCache.emplace(std::move(key), coefficients);
            return coefficients;
        }

        // The NatuPy size whose tip stands out of the chest (N3 ahead of the top row, T1/T2) by the amount closest
        // to @p protrusion (m); 400 mL when it is unknown.
        std::size_t natuPyVolumeFor(double protrusion, std::string_view condition)
        {
            if (!(protrusion > 0.0))
                return sNatuPyDefaultVolume;
            static std::map<std::string, std::array<double, NatuPy::sVolumeCount>, std::less<>> sTables;
            auto table = sTables.find(condition);
            if (table == sTables.end())
            {
                std::array<double, NatuPy::sVolumeCount> tips;
                for (std::size_t v = 0; v < NatuPy::sVolumeCount; ++v)
                {
                    const std::shared_ptr<const NatuPy::Coefficients> coefficients = natuPyCoefficients(v, condition);
                    if (!coefficients)
                        return sNatuPyDefaultVolume;
                    const std::array<NatuPy::Vec3, NatuPy::sPointCount> rest = NatuPy::restPositions(*coefficients);
                    tips[v] = rest[NatuPy::sTip][2] - std::max(rest[0][2], rest[1][2]);
                }
                table = sTables.emplace(std::string(condition), tips).first;
            }
            std::size_t best = 0;
            for (std::size_t v = 1; v < NatuPy::sVolumeCount; ++v)
                if (std::abs(table->second[v] - protrusion) < std::abs(table->second[best] - protrusion))
                    best = v;
            return best;
        }

        osg::MatrixTransform* findDescendant(osg::Node& node, std::string_view name, int depth = 0)
        {
            osg::Group* group = node.asGroup();
            if (!group || depth > 12)
                return nullptr;
            for (unsigned int i = 0; i < group->getNumChildren(); ++i)
            {
                osg::Node* child = group->getChild(i);
                osg::Transform* transform = child->asTransform();
                if (transform && transform->asMatrixTransform() && Misc::StringUtils::ciEqual(child->getName(), name))
                    return transform->asMatrixTransform();
                if (osg::MatrixTransform* found = findDescendant(*child, name, depth + 1))
                    return found;
            }
            return nullptr;
        }

        // Where @p node's origin is in the space of its ancestor @p ancestor.
        std::optional<osg::Vec3d> originIn(const osg::Node* node, const osg::Node* ancestor)
        {
            osg::Matrix toAncestor;
            for (int depth = 0; node && depth < 16; ++depth)
            {
                if (node == ancestor)
                    return toAncestor.getTrans();
                if (const osg::Transform* transform = node->asTransform())
                    if (const osg::MatrixTransform* matrixTransform = transform->asMatrixTransform())
                        toAncestor = toAncestor * matrixTransform->getMatrix();
                node = node->getNumParents() > 0 ? node->getParent(0) : nullptr;
            }
            return std::nullopt;
        }
    }

    // NatuPy state of one breast bone.
    struct NatuPyBone
    {
        std::unique_ptr<NatuPy::SwayModel> mModel; // null when the coefficients are missing
        bool mLoaded = false;
        std::size_t mVolume = 0;
        std::string mCondition;
        float mSoftness = 1.f;
        float mDamping = 1.f;

        // The motion of the thorax, as NatuPy's input; last frame's origin (world units), to spot teleports.
        NatuPy::DriveTracker mTracker;
        bool mHasPose = false;
        osg::Vec3d mOrigin;

        // Upper arm and forearm, left then right, for the arm swing.
        std::array<osg::observer_ptr<osg::MatrixTransform>, 4> mArms;
        bool mArmsSearched = false;
        int mDebugCounter = 0;

        void resetMotion()
        {
            mTracker.reset();
            mHasPose = false;
            if (mModel)
                mModel->reset();
        }
    };

    JiggleBoneController::JiggleBoneController(
        bool debug, bool isPlayer, std::string actorName, ESM::FormId refNum, bool forcePreviewJiggle)
        : mOffset(0, 0, 0)
        , mVelocity(0, 0, 0)
        , mPreviousRestWorldPos(0, 0, 0)
        , mInitialized(false)
        , mLastSimTime(-1.0)
        , mDebug(debug)
        , mIsPlayer(isPlayer)
        , mActorName(std::move(actorName))
        , mRefNum(refNum)
        , mForcePreviewJiggle(forcePreviewJiggle)
    {
    }

    JiggleBoneController::~JiggleBoneController() = default;

    void JiggleBoneController::setFrame(const JiggleBoneFrame& frame)
    {
        // A new anchor moves the simulated point; starting again from rest there keeps that from reading as a jump of
        // the body.
        if (!mFrame || (mFrame->mAnchor - frame.mAnchor).length2() > 0.01f)
            mResetPending = true;
        mFrame = frame;
    }

    void JiggleBoneController::resetMotion(const osg::Vec3f& restWorldPos, double simTime)
    {
        mOffset = osg::Vec3f(0, 0, 0);
        mVelocity = osg::Vec3f(0, 0, 0);
        mHasRestVelocity = false;
        mPreviousRestWorldPos = restWorldPos;
        mLastSimTime = simTime;
        mResetPending = false;
        if (mNatuPy)
            mNatuPy->resetMotion();
    }

    float JiggleBoneController::zOffsetFor(const std::string& boneName)
    {
        if (mBoneKind == BoneKind::Unknown)
        {
            // Case-insensitive: auto-rigged bones are "Bip01 L Breast", some NIFs use lowercase.
            if (Misc::StringUtils::ciFind(boneName, "breast") != std::string::npos)
                mBoneKind = BoneKind::Breast;
            else if (Misc::StringUtils::ciFind(boneName, "butt") != std::string::npos)
                mBoneKind = BoneKind::Butt;
            else
                mBoneKind = BoneKind::Other;
        }
        if (mBoneKind == BoneKind::Other)
            return 0.f;

        const unsigned generation = Misc::JiggleZOffset::generation();
        if (generation != mZGeneration)
        {
            mZGeneration = generation;
            mStoredZ.reset();
            const std::string meshFile = Misc::JiggleZOffset::currentActorMesh(mIsPlayer, mActorName);
            if (!meshFile.empty())
                mStoredZ = Misc::JiggleZOffset::lookupForActor(mIsPlayer, mActorName, meshFile);
        }
        if (mStoredZ)
            return mBoneKind == BoneKind::Breast ? mStoredZ->first : mStoredZ->second;
        return mBoneKind == BoneKind::Breast ? Settings::game().mJiggleBoneBreastZOffset.get()
                                             : Settings::game().mJiggleBoneButtZOffset.get();
    }

    std::optional<osg::Vec3f> JiggleBoneController::natuPyDisplacement(osg::MatrixTransform* node,
        const osg::NodePath& nodePath, const osg::Matrix& parentWorld, double realDt, double dt)
    {
        if (!mFrame || mBoneKind != BoneKind::Breast || Settings::game().mJiggleMode.get() != "natupy")
        {
            mNatuPy.reset();
            return std::nullopt;
        }
        if (!mNatuPy)
            mNatuPy = std::make_unique<NatuPyBone>();
        NatuPyBone& n = *mNatuPy;

        // Size and support. The size is the setting, or picked from how far the anchor stands out of the chest.
        const std::string condition = Settings::game().mJiggleNatuPyCondition.get();
        const float volumeSetting = Settings::game().mJiggleNatuPyVolume.get();
        const std::size_t volume = volumeSetting > 0.f
            ? NatuPy::nearestVolume(volumeSetting)
            : natuPyVolumeFor(mFrame->mProtrusion / Constants::UnitsPerMeter, condition);
        const float softness = Settings::game().mJiggleNatuPySoftness.get();
        const float damping = Settings::game().mJiggleNatuPyDamping.get();
        if (!n.mLoaded || volume != n.mVolume || condition != n.mCondition)
        {
            n.mLoaded = true;
            n.mVolume = volume;
            n.mCondition = condition;
            n.mSoftness = softness;
            n.mDamping = damping;
            n.mModel.reset();
            if (const std::shared_ptr<const NatuPy::Coefficients> coefficients = natuPyCoefficients(volume, condition))
                n.mModel = std::make_unique<NatuPy::SwayModel>(coefficients, mFrame->mLeftSide, softness, damping);
            n.resetMotion();
            if (mDebug)
                Log(Debug::Warning) << "Jiggle NatuPy: node=" << node->getName() << " size "
                                    << NatuPy::sVolumeNames[volume] << " mL, " << condition
                                    << (n.mModel ? "" : " (no data)") << ", protrusion " << mFrame->mProtrusion;
        }
        if (!n.mModel)
            return std::nullopt;
        if (softness != n.mSoftness || damping != n.mDamping)
        {
            n.mModel->tune(softness, damping);
            n.mSoftness = softness;
            n.mDamping = damping;
        }

        // The thorax follows the parent bone (Spine2), with the body axes the auto-rigger found. NatuPy's origin is
        // on the midline of the trunk, placed so that the model's tip (N3) is at the anchor.
        std::array<osg::Vec3d, 3> axes = { osg::Matrix::transform3x3(osg::Vec3d(mFrame->mLeft), parentWorld),
            osg::Matrix::transform3x3(osg::Vec3d(mFrame->mUp), parentWorld),
            osg::Matrix::transform3x3(osg::Vec3d(mFrame->mForward), parentWorld) };
        const double scale = axes[0].length();
        for (osg::Vec3d& axis : axes)
            if (axis.normalize() < 1e-6)
                return std::nullopt;
        const double toWorld = Constants::UnitsPerMeter * scale; // the model's metres to world units
        const NatuPy::Vec3& tipRest = n.mModel->rest()[NatuPy::sTip];
        const osg::Vec3d anchor = osg::Vec3d(mFrame->mAnchor) * parentWorld;
        const osg::Vec3d origin
            = anchor - (axes[0] * tipRest[0] + axes[1] * tipRest[1] + axes[2] * tipRest[2]) * toWorld;

        // NatuPy's input, in the thorax frame (x left, y up, z forward): the specific force (gravity minus
        // acceleration), the angular velocity and the angular acceleration. Positions are measured in metres scaled so
        // that the game's gravity (8.96 m/s^2 at 69.99 units per metre) reads as NatuPy's 9.81 m/s^2: standing still
        // is then exactly NatuPy's rest, and a jump exactly weightless. The base is the actor's root, which the game's
        // physics moves (a stair step, a take-off or a landing takes one frame there); the rest is animation.
        if (n.mHasPose && (origin - n.mOrigin).length2() > sTeleportResetDistance * sTeleportResetDistance)
            n.resetMotion();
        n.mOrigin = origin;
        n.mHasPose = true;
        const auto toNatuPy
            = [](const osg::Vec3d& v, double k) { return NatuPy::Vec3{ v.x() * k, v.y() * k, v.z() * k }; };
        const std::optional<osg::Matrix> skeletonWorld = findSkeletonWorld(nodePath);
        const osg::Vec3d base = skeletonWorld ? osg::Vec3d(skeletonWorld->getTrans()) : origin;
        const double toNatuPyUnits = NatuPy::sGravity / (Constants::GravityConst * Constants::UnitsPerMeter);
        const std::array<NatuPy::Vec3, 3> thoraxAxes
            = { toNatuPy(axes[0], 1.0), toNatuPy(axes[1], 1.0), toNatuPy(axes[2], 1.0) };
        n.mTracker.setSmoothing(
            sNatuPyAnimationSmoothing, Settings::game().mJiggleNatuPyStepSoftening.get() / 1000.0);
        const NatuPy::ThoraxMotion motion = n.mTracker.track(
            realDt, toNatuPy(base, toNatuPyUnits), toNatuPy(origin - base, toNatuPyUnits), thoraxAxes);
        // Motion, gravity and sag are scaled apart (NatuPy::makeDrive): gravity only counts as it turns away from
        // upright, so standing still always shows the modelled shape whatever the sliders, and sag is a steady
        // extra pull that turns with the body.
        NatuPy::DriveScales scales;
        scales.mMotion = Settings::game().mJiggleNatuPyMotion.get();
        scales.mGravity = Settings::game().mJiggleNatuPyGravity.get();
        scales.mSag = Settings::game().mJiggleNatuPySag.get();
        const NatuPy::Drive drive = NatuPy::makeDrive(motion, thoraxAxes, scales);

        // The arm swing (arm_swing() in NatuPy's drive.py) from the forward swing of the two upper arms. The arm
        // bones hang below the parent bone (Spine2 > Neck > Clavicle > UpperArm).
        double armSwing = 0.0;
        osg::Node* parent = nodePath.size() > 1 ? nodePath[nodePath.size() - 2] : nullptr;
        if (parent && !n.mArmsSearched)
        {
            static constexpr std::array<std::string_view, 4> sArmBones
                = { "bip01 l upperarm", "bip01 l forearm", "bip01 r upperarm", "bip01 r forearm" };
            for (std::size_t i = 0; i < sArmBones.size(); ++i)
                n.mArms[i] = findDescendant(*parent, sArmBones[i]);
            n.mArmsSearched = true;
        }
        std::array<double, 2> armAngles{};
        bool armsFound = parent != nullptr;
        for (std::size_t side = 0; side < 2 && armsFound; ++side)
        {
            osg::ref_ptr<osg::MatrixTransform> upperArm, forearm;
            std::optional<osg::Vec3d> shoulder, elbow;
            if (n.mArms[2 * side].lock(upperArm) && n.mArms[2 * side + 1].lock(forearm))
            {
                shoulder = originIn(upperArm.get(), parent);
                elbow = originIn(forearm.get(), parent);
            }
            if (!shoulder || !elbow)
            {
                armsFound = false;
                break;
            }
            const osg::Vec3d arm = *elbow - *shoulder;
            const double up = arm * osg::Vec3d(mFrame->mUp);
            const double forward = arm * osg::Vec3d(mFrame->mForward);
            // An arm held out sideways has no meaningful forward swing; fade it out.
            const double sagittal = std::sqrt(up * up + forward * forward) / std::max(arm.length(), 1e-6);
            armAngles[side]
                = osg::RadiansToDegrees(std::atan2(forward, -up)) * std::clamp((sagittal - 0.3) / 0.3, 0.0, 1.0);
        }
        if (armsFound)
            armSwing = std::clamp(
                NatuPy::armSwing(armAngles[0], armAngles[1]) * Settings::game().mJiggleNatuPyArmSwing.get(), -1.0, 1.0);

        // As fitted (to finite element analysis of one body), NatuPy rings at several Hz: a quiver. At a lower tempo
        // its time runs slower than the game's, so it rings tempo times as fast and 1 / tempo times as long. It also
        // meets the game's motion 1 / tempo times faster, so the size changes too: walking sways more, a one-frame
        // jolt less.
        const double tempo = Settings::game().mJiggleNatuPyTempo.get();
        const NatuPy::Vec3& tip = n.mModel->step(dt * tempo, drive, armSwing)[NatuPy::sTip];
        // The bone moves the flesh at the anchor by the weight painted there, so it has to move 1 / weight as far.
        const double gain = toWorld * mFrame->mWeightGain;
        osg::Vec3d displacement = (axes[0] * tip[0] + axes[1] * tip[1] + axes[2] * tip[2]) * gain;
        // Soft-limited so that the flesh at the anchor moves at most the range: NatuPy's own limit lets its tip move
        // 14-17 cm (10-12 units), and a jerky animation or a frame hitch fed into it flung the breasts far out of
        // shape. Bigger sizes get more room, with the square root of the volume, as measured running motion grows with
        // cup size (Wood et al. 2012, about 4 cm for A to 10 cm for G cups, peak to peak).
        const double range = Settings::game().mJiggleNatuPyRange.get()
            * std::sqrt(NatuPy::sVolumesMl[n.mVolume] / NatuPy::sVolumesMl[sNatuPyDefaultVolume]) * scale;
        const double limit = range * mFrame->mWeightGain;
        const double length = displacement.length();
        if (limit <= 0.0)
            displacement = osg::Vec3d();
        else if (length > 1e-9)
            displacement *= limit * std::tanh(length / limit) / length;
        if (mDebug && (n.mDebugCounter++ % 60) == 0)
            Log(Debug::Warning) << "Jiggle NatuPy: node=" << node->getName() << " force=" << drive[0] << "," << drive[1]
                                << "," << drive[2] << " spin=" << drive[3] << "," << drive[4] << "," << drive[5]
                                << " arm=" << armSwing << " tipMm=" << tip[0] * 1000 << "," << tip[1] * 1000 << ","
                                << tip[2] * 1000 << " range=" << range;
        return osg::Vec3f(displacement);
    }

    void JiggleBoneController::operator()(osg::MatrixTransform* node, osg::NodeVisitor* nv)
    {
        // The offset is computed in the PARENT's space, not the bone's own (about to be modified).
        // The visitor's current path ends with `node`; drop it, reusing one buffer, instead of
        // node->getParentalNodePaths(), which allocated a list of paths every frame.
        osg::Matrix parentWorldMatrix;
        const osg::NodePath& nodePath = nv->getNodePath();
        if (nodePath.size() > 1)
        {
            mParentPath.assign(nodePath.begin(), nodePath.end() - 1);
            parentWorldMatrix = osg::computeLocalToWorld(mParentPath);
        }

        // Naturalis-style glute physics applies to butt bones of body Jiggle.
        zOffsetFor(node->getName()); // classifies the bone on the first frame
        const bool glute = mBoneKind == BoneKind::Butt && Settings::game().mJiggleGlutePhysics;
        std::optional<osg::Matrix> skeletonWorld;
        if (glute && !nodePath.empty())
            skeletonWorld = findSkeletonWorld(nodePath);
        const osg::Vec3f gluteOffset = glute ? gluteRestOffset(node->getName(), skeletonWorld) : osg::Vec3f();

        const double simTime = nv->getFrameStamp() ? nv->getFrameStamp()->getSimulationTime() : 0.0;
        // Debug: say (every few seconds) when the spring is skipped, and why.
        auto logSkip = [&](const char* reason) {
            if (!mDebug || simTime - mLastSkipLog < 3.0)
                return;
            mLastSkipLog = simTime;
            Log(Debug::Warning) << "Jiggle bone skipped: actor=" << (mIsPlayer ? std::string("player") : mActorName)
                                << " ref=" << mRefNum.toString() << " node=" << node->getName() << " reason=" << reason;
        };

        if (!mInitialized)
        {
            // Cache the true NIF bind-pose local matrix exactly once. We must not
            // re-read node->getMatrix() on later frames: this same function just
            // wrote the jiggled position into that matrix, so re-reading it would
            // mean "rest" drifts to wherever the spring last left off, collapsing
            // the restoring force to ~0 after the very first frame.
            mRestLocalMatrix = node->getMatrix();
            mInitialized = true;
            mResetPending = true;
        }

        // An auto-rigged bone is an identity child of its parent joint. Its spring runs at the anchor the auto-rigger
        // found on the body (the breast tip, the buttock): there it feels the body turn, and the two sides respond
        // separately, which they cannot at the joint they share. The offset is taken off again when the bone is
        // written, so the bone itself still moves only by the Z offset and the swing.
        const osg::Vec3f simulationOffset = mFrame ? mFrame->mAnchor : osg::Vec3f(0.f, 0.f, 0.f);
        const osg::Vec3f restTranslation = mRestLocalMatrix.getTrans();
        osg::Vec3f restWorldPos = (restTranslation + simulationOffset) * parentWorldMatrix;
        restWorldPos.z() += zOffsetFor(node->getName());
        restWorldPos += gluteOffset;

        // Places the bone so that its simulated point is at worldPos.
        auto writeBone = [&](const osg::Vec3f& worldPos) {
            const osg::Vec3f newLocalTranslation
                = worldPos * osg::Matrix::inverse(parentWorldMatrix) - simulationOffset;
            if (auto* nifTransform = dynamic_cast<NifOsg::MatrixTransform*>(node))
                nifTransform->setTranslation(newLocalTranslation);
            else
            {
                osg::Matrix newMatrix = mRestLocalMatrix;
                newMatrix.setTrans(newLocalTranslation);
                node->setMatrix(newMatrix);
            }
            return newLocalTranslation;
        };

        // The first frame, or the auto-rigger moved the anchor: start from rest at the new point.
        if (mResetPending)
        {
            resetMotion(restWorldPos, simTime);
            writeBone(restWorldPos);
            traverse(node, nv);
            return;
        }

        // Actor-specific Jiggle rules are live.
        if (!mForcePreviewJiggle && !Misc::JigglePolicy::actorEnabled(mIsPlayer, mActorName, mRefNum))
        {
            logSkip("actor not enabled");
            resetMotion(restWorldPos, simTime);
            writeBone(restWorldPos);
            traverse(node, nv);
            return;
        }

        const osg::Vec3f restStep = restWorldPos - mPreviousRestWorldPos;
        mPreviousRestWorldPos = restWorldPos;

        if (restStep.length2() > sTeleportResetDistance * sTeleportResetDistance)
        {
            logSkip("teleport");
            // Fast travel, cell transitions and scripted teleports can move an actor hundreds or
            // thousands of units in one update. Treat that as a discontinuity: snap the simulated
            // point to the new animated rest target and clear momentum so the cape cannot slingshot.
            resetMotion(restWorldPos, simTime);
            writeBone(restWorldPos);
            traverse(node, nv);
            return;
        }

        // Live master off-switch: the "jiggle auto rig" toggle freezes spring motion, but must
        // leave the manual NIF bone mover active. This lets the Jiggle-tab breast slider position
        // an existing .nif breast bone live even when procedural auto-rigging is disabled.
        if (!mForcePreviewJiggle && !Settings::game().mJiggleAutoRig)
        {
            logSkip("auto rig off");
            resetMotion(restWorldPos, simTime);
            writeBone(restWorldPos);
            traverse(node, nv);
            return;
        }

        double dt = simTime - mLastSimTime;
        mLastSimTime = simTime;
        if (dt <= 0.0)
        {
            logSkip("no time step");
            traverse(node, nv);
            return;
        }
        // How fast the rest point (the body) moved this frame, over the real frame time, and how sharply that
        // changed: the body's acceleration is what throws the bone about (its inertia, felt in the body's frame).
        const osg::Vec3f restVelocity = restStep / static_cast<float>(dt);
        osg::Vec3f restAccel;
        if (mHasRestVelocity)
        {
            restAccel = (restVelocity - mRestVelocity) / static_cast<float>(dt);
            // a single hitch (a stair step, a frame spike) must not fling the bone across the screen
            if (restAccel.length2() > sMaxRestAccel * sMaxRestAccel)
            {
                restAccel.normalize();
                restAccel *= sMaxRestAccel;
            }
        }
        mRestVelocity = restVelocity;
        mHasRestVelocity = true;
        const double realDt = dt;
        if (dt > sMaxDeltaTime)
            dt = sMaxDeltaTime;
        const float fdt = static_cast<float>(dt);

        // NatuPy drives auto-rigged breasts when it is on and its data is installed; the spring does the rest.
        if (const std::optional<osg::Vec3f> natuPy = natuPyDisplacement(node, nodePath, parentWorldMatrix, realDt, dt))
        {
            mOffset = osg::Vec3f(0, 0, 0);
            mVelocity = osg::Vec3f(0, 0, 0);
            writeBone(restWorldPos + *natuPy);
            traverse(node, nv);
            return;
        }

        const float baseStiffness = Settings::game().mJiggleBoneStiffness;
        const float baseDamping = Settings::game().mJiggleBoneDamping;
        float maxDisplacement = Settings::game().mJiggleBoneMaxDisplacement;
        const float intensity = Settings::game().mJiggleBoneIntensity;

        // --- TittyMagic-style feel: softness / quickness / per-bone mass modulate the base
        // spring, and a real world-space gravity term makes the bone sag + swing. ---
        // Softness (0..1): softer -> looser spring and less damping (freer, bouncier, slower to
        // settle). Mirrors TittyMagic's breastSoftness driving spring & damper down together.
        const float softness = std::clamp(Settings::game().mJiggleBoneSoftness / 100.f, 0.f, 1.f);
        // Quickness (0..1): snappier -> stiffer spring so it reacts and returns faster
        // (TittyMagic's breastQuickness offsets the joint spring up/down around its base).
        const float quickness = std::clamp(Settings::game().mJiggleBoneQuickness / 100.f, 0.f, 1.f);
        const float massResponse = Settings::game().mJiggleBoneMassResponse;

        // Per-bone "mass" proxy standing in for the breast volume/mass TittyMagic measures. Two
        // size hints, whichever is larger: (1) how far the bone rests from its parent joint - real
        // for externally/pre-rigged NIFs whose breast/butt bone carries an offset - or, for an
        // auto-rigged bone (an identity child of Spine2/Pelvis, rest offset 0), how far its anchor
        // stands out of the body, scaled to the same reference; (2) the magnitude of the user's
        // manual Z bulge offset. Normalised against a reference (~12 units) and capped, then scaled
        // by mass-response. TittyMagic's InvertMass: heavier -> softer spring, more damping (and
        // thus more sag under gravity).
        const float restProtrusion = mFrame ? mFrame->mProtrusion * (12.f / sUnitMassProtrusion)
                                            : mRestLocalMatrix.getTrans().length();
        const float sizeHint = std::max(restProtrusion, std::abs(zOffsetFor(node->getName())));
        const float normalizedMass = std::clamp(sizeHint / 12.f, 0.f, 1.5f);
        const float massEffect = massResponse * normalizedMass;

        // lerp(1 -> 0.40) as softness rises; lerp(0.75 -> 1.6) as quickness rises; heavier softens.
        float stiffnessMult = (1.f - 0.60f * softness) * (0.75f + 0.85f * quickness) * (1.f - 0.30f * massEffect);
        // lerp(1 -> 0.55) as softness rises; heavier damps more.
        float dampingMult = (1.f - 0.45f * softness) * (1.f + 0.50f * massEffect);
        float stiffness = baseStiffness * std::max(0.05f, stiffnessMult);
        float damping = baseDamping * std::max(0.f, dampingMult);

        // Gravity as a real world-space acceleration (down = world -Z). Because the spring solves
        // in world space, the resulting droop stays world-down and, when converted back into the
        // (rotating) parent's local frame, becomes an orientation-dependent forward/back/side shift
        // - reproducing TittyMagic's whole up/down/forward/back/left-right gravity family from one
        // physical term. Heavier+softer bones sag more since equilibrium droop = gravity/stiffness.
        float gravity = Settings::game().mJiggleBoneGravity;
        float mass = 1.f;

        // Straight out of the body at an auto-rigged bone, from the auto-rigger's frame of the mesh:
        // out of the chest for a breast or thigh, out of the buttocks for a glute.
        std::optional<osg::Vec3f> outwardAxis;
        if (mFrame)
        {
            osg::Vec3f outward = osg::Matrix::transform3x3(mFrame->mOutward, parentWorldMatrix);
            if (outward.normalize() > 1e-6f)
                outwardAxis = outward;
        }

        // Glute depth axis: straight out of the buttocks (the frame's outward axis, else skeleton -X,
        // i.e. backwards), falling back to the radial from the parent joint for pre-rigged bones that
        // carry a rest offset.
        std::optional<osg::Vec3f> depthAxis = outwardAxis;
        if (!depthAxis && glute && skeletonWorld)
        {
            osg::Vec3f back = osg::Matrix::transform3x3(osg::Vec3f(-1.f, 0.f, 0.f), *skeletonWorld);
            if (back.normalize() > 1e-6f)
                depthAxis = back;
        }
        if (!depthAxis)
        {
            osg::Vec3f radial = restWorldPos - parentWorldMatrix.getTrans();
            if (radial.normalize() > 1e-3f)
                depthAxis = radial;
        }

        // Naturalis BootyMagic joint model: separate swing (rotation spring/damper) and in/out
        // (depth spring/damper) response, glute mass, and depth in/out force multipliers. Replaces
        // the shared breast softness/quickness/mass-response shaping for butt bones.
        const bool gluteResponse = glute;
        JiggleGlute::Response gluteParams;
        float depthStiffness = stiffness;
        float depthDamping = damping;
        if (gluteResponse)
        {
            const float gluteMass = Settings::game().mJiggleGluteAutoMass
                ? std::clamp(sizeHint / 12.f, 0.f, 1.f)
                : JiggleGlute::inverseLerp(
                    JiggleGlute::sMassMin, JiggleGlute::sMassMax, Settings::game().mJiggleGluteMass);
            gluteParams = JiggleGlute::computeResponse(
                gluteMass, Settings::game().mJiggleGluteSoftness, Settings::game().mJiggleGluteQuickness);
            stiffness = baseStiffness * gluteParams.mTangentialStiffness;
            damping = baseDamping * gluteParams.mTangentialDamping;
            depthStiffness = baseStiffness * gluteParams.mDepthStiffness;
            depthDamping = baseDamping * gluteParams.mDepthDamping;
            mass *= gluteParams.mMass;
            gravity *= Settings::game().mJiggleGluteGravity;
            maxDisplacement *= gluteParams.mMaxDisplacement;
        }
        // Gravity never pulls the bone further down than max displacement at rest (the steady sag, gravity /
        // stiffness, is capped there), so a soft spring hangs at the limit and swings freely around it instead of
        // straining against it.
        if (gravity > 0.f && gravity / std::max(stiffness, 1e-3f) > maxDisplacement)
            gravity = maxDisplacement * stiffness;
        const osg::Vec3f gravityAccel(0.f, 0.f, -gravity);

        // The spring runs in the body's frame: mOffset is the bone's offset from its rest point and mVelocity its
        // velocity relative to the body. (It used to run on world positions, stepping the bone one frame ahead
        // and comparing it with this frame's rest point, which left it a frame's worth of movement ahead of the
        // body - pressed against the limit in any fast motion - and damped world velocity, which dragged it back
        // by about as much at walking pace.)
        // Self/body-collision containment: don't let the bone sink into the body past the limit, and
        // stop its inward velocity at that wall. Bone-space analog of TittyMagic's soft self-collision
        // + distance limit. Inward is against the auto-rigger's outward axis, else towards the parent
        // joint (or, for glutes, along the depth axis), so it needs no knowledge of the skeleton's
        // axis convention.
        std::optional<osg::Vec3f> collisionAxis;
        if (Settings::game().mJiggleBoneSelfCollision)
        {
            osg::Vec3f outwardWorld = restWorldPos - parentWorldMatrix.getTrans();
            if (outwardAxis)
                outwardWorld = *outwardAxis;
            else if (glute && depthAxis)
                outwardWorld = *depthAxis;
            if (outwardWorld.normalize() > 1e-3f)
                collisionAxis = outwardWorld;
        }
        const float selfCollisionLimit = Settings::game().mJiggleBoneSelfCollisionLimit;

        // Fixed sub-steps of at most sMaxSubstep, with this frame's body acceleration held throughout.
        const int substeps = std::max(1, static_cast<int>(std::ceil(dt / sMaxSubstep - 1e-9)));
        const float h = fdt / static_cast<float>(substeps);
        for (int substep = 0; substep < substeps; ++substep)
        {
            osg::Vec3f springForce = mOffset * -stiffness;
            osg::Vec3f damperForce = mVelocity * -damping;
            if (gluteResponse && depthAxis)
            {
                // Split into the depth (in/out) component and the swing (tangential) remainder.
                const osg::Vec3f depthDisp = *depthAxis * (mOffset * *depthAxis);
                const osg::Vec3f depthVel = *depthAxis * (mVelocity * *depthAxis);
                springForce = (mOffset - depthDisp) * -stiffness + depthDisp * -depthStiffness;
                damperForce = (mVelocity - depthVel) * -damping + depthVel * -depthDamping;
            }
            const osg::Vec3f acceleration = (springForce + damperForce + gravityAccel) / mass - restAccel;
            mVelocity += acceleration * h;
            mOffset += mVelocity * h;

            if (collisionAxis)
            {
                const float inward = -(mOffset * *collisionAxis); // >0 when moving toward the body
                if (inward > selfCollisionLimit)
                {
                    mOffset += *collisionAxis * (inward - selfCollisionLimit);
                    const float inwardVel = -(mVelocity * *collisionAxis);
                    if (inwardVel > 0.f)
                        mVelocity += *collisionAxis * inwardVel; // cancel the into-body velocity
                }
            }
        }

        osg::Vec3f displacement = mOffset;

        // Max displacement limits the swing around where gravity lets the bone hang, not the hang plus the
        // swing: the steady sag (the spring's equilibrium, gravity / stiffness, capped above) gets its own
        // allowance. Measuring the limit from the rest pose let the sag use up most of it, so in motion (walking,
        // running, animations) the bone sat pressed against the limit and the stiffness/softness/damping sliders
        // made no visible difference.
        const osg::Vec3f sag = gravityAccel / std::max(stiffness, 1e-3f);
        osg::Vec3f swing = displacement - sag;
        // The simulation itself may overshoot the limit (up to twice it, a safety bound) so the bounce keeps its
        // energy; only the rendered swing is limited, softly (see below).
        const float hardLimit = 2.f * maxDisplacement;
        if (swing.length2() > hardLimit * hardLimit)
        {
            swing.normalize();
            swing *= hardLimit;
            mOffset = sag + swing;
        }
        // Soft limit: the rendered swing eases towards max displacement (max * tanh(swing / max)): close to the
        // simulated swing for small motion, and never stopping dead against a wall, so a bigger swing always shows
        // as a bigger one (fast animations no longer all look the same, pressed against the limit).
        const float swingLen = swing.length();
        const bool clamped = swingLen > 0.8f * maxDisplacement;
        if (maxDisplacement <= 0.f)
            swing = osg::Vec3f();
        else if (swingLen > 1e-6f)
            swing *= maxDisplacement * std::tanh(swingLen / maxDisplacement) / swingLen;
        displacement = sag + swing;

        // Naturalis glute force physics: how strongly motion pushes the glute into the body (depth
        // in) or pulls it out (depth out). Shapes the rendered displacement along the depth axis.
        if (gluteResponse && depthAxis)
        {
            const float along = displacement * *depthAxis;
            const float scale = along >= 0.f
                ? gluteParams.mDepthOut * Settings::game().mJiggleGluteDepthOut
                : gluteParams.mDepthIn * Settings::game().mJiggleGluteDepthIn;
            displacement += *depthAxis * (along * (scale - 1.f));
        }

        // "Side sway" scales the horizontal (world XY) part of the jiggle relative to the
        // vertical bounce, so side-to-side / forward-back motion can be emphasised or damped
        // independently of up-down. 1.0 = uniform (old behaviour); 0 = vertical bounce only.
        const float side = Settings::game().mJiggleBoneSide;
        const osg::Vec3f shapedDisplacement(displacement.x() * side, displacement.y() * side, displacement.z());
        const osg::Vec3f visualWorldPos = restWorldPos + shapedDisplacement * intensity;

        const osg::Vec3f newLocalTranslation = writeBone(visualWorldPos);

        // Per-second summary: how far the bone sits from rest on average, how far it swings (travel of the
        // rendered offset per second) and how often the simulated swing is past 80% of max displacement.
        if (mDebug)
        {
            DebugStats& st = mStats;
            if (st.mStart < 0.0)
                st.mStart = simTime;
            const float len = displacement.length();
            if (st.mFrames > 0)
                st.mTravel += (displacement - st.mLast).length();
            st.mLast = displacement;
            ++st.mFrames;
            st.mSum += len;
            st.mMax = std::max(st.mMax, len);
            st.mClamped += clamped ? 1 : 0;
            const float speed = restVelocity.length();
            st.mSpeed += speed;
            if (speed > 1.f)
                st.mLagAlong += (displacement - sag) * (restVelocity / speed);
            if (simTime - st.mStart >= 1.0)
            {
                Log(Debug::Warning) << "Jiggle bone stats: actor=" << (mIsPlayer ? std::string("player") : mActorName)
                                    << " ref=" << mRefNum.toString() << " pos=" << restWorldPos.x() << ","
                                    << restWorldPos.y() << "," << restWorldPos.z() << " node=" << node->getName()
                                    << " frames=" << st.mFrames << " meanDisp=" << st.mSum / st.mFrames
                                    << " maxDisp=" << st.mMax << " clampedPct=" << 100 * st.mClamped / st.mFrames
                                    << " travelPerSec=" << st.mTravel / (simTime - st.mStart)
                                    << " max=" << maxDisplacement << " lagAlong=" << st.mLagAlong / st.mFrames
                                    << " speed=" << st.mSpeed / st.mFrames;
                st = DebugStats();
                st.mLast = displacement;
            }
        }
        // Runtime proof that the final transform which drives skinned cape vertices actually moved,
        // after displacement clamp, side shaping and visual intensity have all been applied.
        if (mDebug && (mDebugCounter++ % 60) == 0)
        {
            Log(Debug::Warning) << "Jiggle bone debug: node=" << node->getName() << " dt=" << dt
                                << " restWorldPos=" << restWorldPos.x() << "," << restWorldPos.y() << ","
                                << restWorldPos.z() << " offset=" << mOffset.x() << "," << mOffset.y() << ","
                                << mOffset.z() << " displacementLen=" << displacement.length()
                                << " newLocalTranslation=" << newLocalTranslation.x() << "," << newLocalTranslation.y()
                                << "," << newLocalTranslation.z();
        }

        traverse(node, nv);
    }
}
