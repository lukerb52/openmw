#include "ragdollposebridge.hpp"

#include <algorithm>
#include <vector>

#include <osg/NodeCallback>
#include <osg/Transform>
#include <osg/observer_ptr>

#include <components/nifosg/matrixtransform.hpp>

#include "../mwphysics/ragdoll.hpp"

#include "animation.hpp"

namespace MWRender
{
    namespace
    {
        // Reduced parent-first BIP01 layout from the donor. Accessory bones follow their parents.
        struct Link
        {
            const char* mBone;
            const char* mTip;
            int mParent;
            float mRadiusRatio;
            float mMass;
            float mSwing;
            float mTwist;
        };

        constexpr Link Links[] = {
            { "bip01 pelvis", "bip01 spine", -1, .48f, 15, 0, 0 },
            { "bip01 spine", "bip01 spine1", 0, .48f, 12, .35f, .30f },
            { "bip01 spine1", "bip01 neck", 1, .42f, 16, .35f, .30f },
            { "bip01 neck", "bip01 head", 2, .36f, 2, .35f, .30f },
            { "bip01 head", nullptr, 3, .48f, 5, .55f, .40f },
            { "bip01 l upperarm", "bip01 l forearm", 2, .24f, 4, 1.25f, .85f },
            { "bip01 l forearm", "bip01 l hand", 5, .23f, 3, 1.25f, .30f },
            { "bip01 r upperarm", "bip01 r forearm", 2, .24f, 4, 1.25f, .85f },
            { "bip01 r forearm", "bip01 r hand", 7, .23f, 3, 1.25f, .30f },
            { "bip01 l thigh", "bip01 l calf", 0, .28f, 8, .85f, .50f },
            { "bip01 l calf", "bip01 l foot", 9, .22f, 5, 1.10f, .25f },
            { "bip01 r thigh", "bip01 r calf", 0, .28f, 8, .85f, .50f },
            { "bip01 r calf", "bip01 r foot", 11, .22f, 5, 1.10f, .25f },
        };

        osg::NodePath uniquePath(osg::Node& node)
        {
            // Bones with ambiguous or excessively deep ancestry are not safe to drive.
            osg::NodePath path{ &node };
            while (path.back()->getNumParents() == 1 && path.size() < 128)
                path.push_back(path.back()->getParent(0));
            if (path.back()->getNumParents() != 0)
                return {};
            std::reverse(path.begin(), path.end());
            return path;
        }

        class PoseOverride final : public osg::NodeCallback
        {
        public:
            osg::Matrix mWorld;

            void apply(NifOsg::MatrixTransform& bone, osg::NodePath path) const
            {
                if (path.empty() || path.back() != &bone)
                    return;
                path.pop_back();
                osg::Matrix inverse;
                if (!inverse.invert(osg::computeLocalToWorld(path)))
                    return;
                const osg::Matrix local = mWorld * inverse;
                // Strip the inherited uniform NIF scale before extracting the rotation.
                osg::Matrix rotation = local;
                const double scale = osg::Vec3d(local(0, 0), local(0, 1), local(0, 2)).length();
                if (!(scale > 1e-6))
                    return;
                for (int row = 0; row < 3; ++row)
                    for (int col = 0; col < 3; ++col)
                        rotation(row, col) /= scale;
                bone.setRotation(rotation.getRotate());
                bone.setTranslation(osg::Vec3f(local.getTrans()));
            }

            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                apply(static_cast<NifOsg::MatrixTransform&>(*node), uniquePath(*node));
                traverse(node, visitor);
            }
        };
    }

    struct RagdollPoseBridge::Impl
    {
        struct Bone
        {
            osg::observer_ptr<NifOsg::MatrixTransform> mNode;
            osg::ref_ptr<PoseOverride> mOverride;
            osg::Matrix mBodyToBone;
            osg::Matrix mOriginal;
            Nif::Matrix3 mOriginalRotation;
            float mOriginalScale;
        };

        osg::observer_ptr<osg::Group> mRoot;
        osg::Vec3d mLastOrigin;
        std::unique_ptr<MWPhysics::Ragdoll> mSimulation;
        std::vector<Bone> mBones;

        ~Impl()
        {
            for (const auto& bone : mBones)
            {
                osg::ref_ptr<NifOsg::MatrixTransform> node;
                if (!bone.mOverride || !bone.mNode.lock(node))
                    continue;
                node->removeUpdateCallback(bone.mOverride.get());
                node->setMatrix(bone.mOriginal);
                node->mRotationScale = bone.mOriginalRotation;
                node->mScale = bone.mOriginalScale;
            }
        }
    };

    RagdollPoseBridge::RagdollPoseBridge(std::unique_ptr<Impl> impl)
        : mImpl(std::move(impl))
    {
    }

    RagdollPoseBridge::~RagdollPoseBridge() = default;

    std::unique_ptr<RagdollPoseBridge> RagdollPoseBridge::create(Animation& animation)
    {
        auto impl = std::make_unique<Impl>();
        auto* root = animation.getObjectRoot();
        if (!root || root->getNumParents() != 1)
            return {};
        impl->mRoot = root;
        const auto rootPath = uniquePath(*root);
        if (rootPath.empty())
            return {};
        impl->mLastOrigin = osg::computeLocalToWorld(rootPath).getTrans();

        std::vector<MWPhysics::RagdollJoint> joints;
        std::vector<osg::Matrix> worldMatrices;
        for (const auto& link : Links)
        {
            // The animation node accessor is const; the mutable object root owns these same nodes.
            const auto* found = dynamic_cast<const NifOsg::MatrixTransform*>(animation.getNode(link.mBone));
            auto* bone = const_cast<NifOsg::MatrixTransform*>(found);
            if (!bone)
                return {};
            const auto path = uniquePath(*bone);
            if (std::find(path.begin(), path.end(), root) == path.end())
                return {};
            const auto& world = worldMatrices.emplace_back(osg::computeLocalToWorld(path));
            const osg::Vec3f start(world.getTrans());
            osg::Vec3f end;
            if (link.mTip)
            {
                auto* tip = const_cast<osg::Node*>(animation.getNode(link.mTip));
                if (!tip)
                    return {};
                const auto tipPath = uniquePath(*tip);
                if (std::find(tipPath.begin(), tipPath.end(), root) == tipPath.end())
                    return {};
                end = osg::Vec3f(osg::computeLocalToWorld(tipPath).getTrans());
            }
            else
                end = start + (start - joints[link.mParent].mStart) * 1.4f;

            joints.push_back({ start, end, link.mRadiusRatio, link.mMass, link.mSwing, link.mTwist, link.mParent });
            impl->mBones.push_back({ bone, nullptr, {}, bone->getMatrix(), bone->mRotationScale, bone->mScale });
        }
        impl->mSimulation = MWPhysics::Ragdoll::create(joints);
        if (!impl->mSimulation)
            return {};

        for (std::size_t i = 0; i < impl->mBones.size(); ++i)
        {
            auto& bone = impl->mBones[i];
            // OSG composes local-to-world matrices using row vectors.
            bone.mBodyToBone = worldMatrices[i] * osg::Matrix::inverse(impl->mSimulation->bodyMatrix(i));
            bone.mOverride = new PoseOverride;
            bone.mOverride->mWorld = worldMatrices[i];
            bone.mNode->addUpdateCallback(bone.mOverride.get());
        }
        return std::unique_ptr<RagdollPoseBridge>(new RagdollPoseBridge(std::move(impl)));
    }

    bool RagdollPoseBridge::update(Animation& animation, float duration, const MWPhysics::RayCastingInterface& collision)
    {
        auto* root = animation.getObjectRoot();
        if (!root || mImpl->mRoot.get() != root || root->getNumParents() != 1)
            return false;
        const auto path = uniquePath(*root);
        if (path.empty())
            return false;
        const auto origin = osg::computeLocalToWorld(path).getTrans();
        if ((origin - mImpl->mLastOrigin).length2() > 128.0 * 128.0)
            return false;
        mImpl->mLastOrigin = origin;

        // Check every binding before writing any pose, including same-root skeleton changes.
        std::vector<osg::NodePath> paths;
        paths.reserve(mImpl->mBones.size());
        for (const auto& bone : mImpl->mBones)
        {
            if (!bone.mNode.valid())
                return false;
            auto& bonePath = paths.emplace_back(uniquePath(*bone.mNode));
            if (std::find(bonePath.begin(), bonePath.end(), root) == bonePath.end())
                return false;
        }
        std::vector<std::size_t> order;
        order.reserve(paths.size());
        for (std::size_t i = 0; i < paths.size(); ++i)
            order.push_back(i);
        std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
            return paths[a].size() < paths[b].size();
        });

        const bool keepSimulating = mImpl->mSimulation && mImpl->mSimulation->advance(duration, collision);
        for (const std::size_t i : order)
        {
            const auto& bone = mImpl->mBones[i];
            if (mImpl->mSimulation)
                bone.mOverride->mWorld = bone.mBodyToBone * mImpl->mSimulation->bodyMatrix(i);
            // Active animation groups can append new callbacks after ours. Keep the override last.
            if (bone.mOverride->getNestedCallback())
            {
                bone.mNode->removeUpdateCallback(bone.mOverride.get());
                bone.mOverride->setNestedCallback(nullptr);
                bone.mNode->addUpdateCallback(bone.mOverride.get());
            }
            // Pre-apply before any rig reads the skeleton; the callback also wins over keyframes.
            bone.mOverride->apply(*bone.mNode, std::move(paths[i]));
        }
        if (!keepSimulating)
            mImpl->mSimulation.reset();
        return true;
    }
}
