#include "jiggleautorig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <unordered_map>
#include <vector>

#include <osg/Geometry>
#include <osg/MatrixTransform>
#include <osg/NodeVisitor>
#include <osg/ValueObject>

#include <components/debug/debuglog.hpp>
#include <components/misc/strings/lower.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/settings/values.hpp>

#include "jigglebonecontroller.hpp"

namespace MWRender::JiggleAutoRig
{
    namespace
    {
        using Rig = SceneUtil::RigGeometry;
        using RestMatrices = std::unordered_map<std::string, osg::Matrixf>;
        constexpr const char* sAutoRigMarker = "openmw_autorig";

        struct Region
        {
            const char* mName;
            const char* mParent;
            float mSide, mLow, mHigh, mForward;
        };

        constexpr std::array<Region, 4> sRegions = { {
            { "bip01 l breast", "bip01 spine2", 1.f, -10.f, 14.f, 1.f },
            { "bip01 r breast", "bip01 spine2", -1.f, -10.f, 14.f, 1.f },
            { "bip01 l butt", "bip01 pelvis", 1.f, -7.f, 9.f, -1.f },
            { "bip01 r butt", "bip01 pelvis", -1.f, -7.f, 9.f, -1.f },
        } };

        class CollectRigs : public osg::NodeVisitor
        {
        public:
            CollectRigs()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
            }

            void apply(osg::Group& node) override
            {
                if (auto* skeleton = dynamic_cast<SceneUtil::Skeleton*>(&node))
                {
                    if (mSkeleton && mSkeleton != skeleton)
                        return;
                    mSkeleton = skeleton;
                }
                traverse(node);
            }

            void apply(osg::Drawable& drawable) override
            {
                if (auto* rig = dynamic_cast<Rig*>(&drawable); rig && mSkeleton)
                    mRigs.push_back(rig);
            }

            SceneUtil::Skeleton* mSkeleton = nullptr;
            std::vector<Rig*> mRigs;
        };

        void collectRestMatrices(const osg::Node& node, osg::Matrixf matrix, RestMatrices& rest)
        {
            if (const auto* transform = node.asTransform(); transform && transform->asMatrixTransform())
            {
                matrix.preMult(transform->asMatrixTransform()->getMatrix());
                rest.try_emplace(Misc::StringUtils::lowerCase(node.getName()), matrix);
            }
            if (const auto* group = node.asGroup())
                for (unsigned i = 0; i < group->getNumChildren(); ++i)
                    collectRestMatrices(*group->getChild(i), matrix, rest);
        }

        struct Mesh
        {
            Rig* mRig;
            std::vector<Rig::BoneInfo> mBones;
            std::vector<Rig::BoneWeights> mWeights;
            std::vector<osg::Vec3f> mPositions;
            std::array<std::optional<std::size_t>, sRegions.size()> mParents;
            bool mPainted = false;
        };

        std::optional<Mesh> loadMesh(Rig& rig, const RestMatrices& rest)
        {
            const auto geometry = rig.getSourceGeometry();
            const auto* source = geometry ? dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray()) : nullptr;
            if (!source || source->empty())
                return std::nullopt;

            Mesh mesh{ &rig, rig.getBoneInfoList(), rig.getPerVertexInfluences(source->size()), {}, {} };
            std::vector<std::optional<osg::Matrixf>> toRest(mesh.mBones.size());
            for (std::size_t i = 0; i < mesh.mBones.size(); ++i)
            {
                const auto& bone = mesh.mBones[i];
                const auto name = Misc::StringUtils::lowerCase(bone.mName);
                for (std::size_t r = 0; r < sRegions.size(); ++r)
                {
                    if (name == sRegions[r].mName)
                        mesh.mPainted = true;
                    if (name == sRegions[r].mParent)
                        mesh.mParents[r] = i;
                }
                if (const auto found = rest.find(name); found != rest.end())
                    toRest[i] = bone.mInvBindMatrix * found->second;
            }
            if (std::none_of(mesh.mParents.begin(), mesh.mParents.end(), [](const auto& p) { return p.has_value(); }))
                return std::nullopt;

            // Stock parts may not be authored in skeleton space. Use the original
            // skeleton, not the current animated pose, to compare their vertices.
            mesh.mPositions.reserve(source->size());
            for (std::size_t i = 0; i < source->size(); ++i)
            {
                osg::Vec3f sum;
                float total = 0.f;
                for (const auto& [bone, weight] : mesh.mWeights[i])
                    if (bone < toRest.size() && toRest[bone] && weight > 0.f)
                    {
                        sum += (*source)[i] * *toRest[bone] * weight;
                        total += weight;
                    }
                mesh.mPositions.push_back(total > 1e-4f ? sum / total : (*source)[i]);
            }
            return mesh;
        }

        float weightOn(const Rig::BoneWeights& weights, std::size_t index)
        {
            float result = 0.f;
            for (const auto& [bone, weight] : weights)
                if (bone == index)
                    result += weight;
            return result;
        }
    }

    void run(osg::Group& root, const osg::Node& restSkeleton)
    {
        CollectRigs visitor;
        root.accept(visitor);
        if (!visitor.mSkeleton || visitor.mRigs.empty())
            return;
        auto& skeleton = *visitor.mSkeleton;

        RestMatrices rest;
        collectRestMatrices(restSkeleton, osg::Matrixf(), rest);
        std::vector<Mesh> meshes;
        for (auto* rig : visitor.mRigs)
            if (auto mesh = loadMesh(*rig, rest))
                meshes.push_back(std::move(*mesh));

        // Stock and custom skeletons can face along different horizontal axes.
        osg::Vec3f left(0.f, 1.f, 0.f);
        const auto lThigh = rest.find("bip01 l thigh");
        const auto rThigh = rest.find("bip01 r thigh");
        if (lThigh != rest.end() && rThigh != rest.end())
        {
            osg::Vec3f separation = lThigh->second.getTrans() - rThigh->second.getTrans();
            separation.z() = 0.f;
            if (separation.normalize() > 1e-4f)
                left = separation;
        }
        const osg::Vec3f forward(left.y(), -left.x(), 0.f);

        bool added = false;
        for (std::size_t r = 0; r < sRegions.size(); ++r)
        {
            const auto& region = sRegions[r];
            const auto landmark = rest.find(region.mParent);
            auto* parent = skeleton.getBone(region.mParent);
            if (landmark == rest.end() || !parent)
                continue;
            auto* existing = skeleton.getBone(region.mName);
            bool synthetic = false;
            if (existing && (!existing->mNode->getUserValue(sAutoRigMarker, synthetic) || !synthetic))
                continue;

            const osg::Vec3f origin = landmark->second.getTrans();
            std::vector<osg::Vec3f> candidates;
            for (const auto& mesh : meshes)
            {
                if (!mesh.mParents[r])
                    continue;
                for (std::size_t i = 0; i < mesh.mPositions.size(); ++i)
                {
                    const auto& p = mesh.mPositions[i];
                    const auto offset = p - origin;
                    if (!p.isNaN() && offset.z() >= region.mLow && offset.z() <= region.mHigh
                        && offset * left * region.mSide > 0.5f && weightOn(mesh.mWeights[i], *mesh.mParents[r]) > 0.f)
                        candidates.push_back(p);
                }
            }
            if (candidates.empty())
                continue;

            // Donor heuristic: average the most protruding points in the landmark band.
            const auto count = std::min<std::size_t>(12, candidates.size());
            const auto frontmost = [&](const auto& a, const auto& b) {
                return (a * forward) * region.mForward > (b * forward) * region.mForward;
            };
            std::partial_sort(candidates.begin(), candidates.begin() + count, candidates.end(), frontmost);
            osg::Vec3f anchor;
            for (std::size_t i = 0; i < count; ++i)
                anchor += candidates[i];
            anchor /= static_cast<float>(count);

            bool painted = false;
            for (auto& mesh : meshes)
            {
                if (mesh.mPainted || !mesh.mParents[r])
                    continue;
                const auto parentIndex = *mesh.mParents[r];
                const auto newIndex = mesh.mBones.size();
                bool changed = false;
                for (std::size_t i = 0; i < mesh.mPositions.size(); ++i)
                {
                    const auto delta = mesh.mPositions[i] - anchor;
                    const float horizontal = delta.x() * delta.x() + delta.y() * delta.y();
                    const float falloff = 1.f - std::sqrt(horizontal / 81.f + delta.z() * delta.z() / 36.f);
                    if (!(falloff > 0.f))
                        continue;
                    float moved = 0.f;
                    for (auto& [bone, weight] : mesh.mWeights[i])
                        if (bone == parentIndex && weight > 0.f)
                        {
                            const float amount = weight * falloff * 0.25f;
                            weight -= amount;
                            moved += amount;
                        }
                    if (moved > 0.f)
                    {
                        mesh.mWeights[i].emplace_back(newIndex, moved);
                        changed = true;
                    }
                }
                if (changed)
                {
                    auto bone = mesh.mBones[parentIndex];
                    bone.mName = region.mName;
                    mesh.mBones.push_back(std::move(bone));
                    painted = true;
                }
            }
            if (!painted)
                continue;
            if (!existing)
            {
                // Identity child + parent's inverse bind preserves the bind pose.
                osg::ref_ptr<osg::MatrixTransform> bone = new osg::MatrixTransform;
                bone->setName(region.mName);
                bone->setUserValue(sAutoRigMarker, true);
                bone->addUpdateCallback(new JiggleBoneController(Settings::game().mJiggleBoneDebug));
                parent->mNode->addChild(bone);
                added = true;
            }
            if (Settings::game().mJiggleAutoRigDebug)
                Log(Debug::Info) << "Jiggle auto-rig: painted " << region.mName << " at " << anchor.x() << ", "
                                 << anchor.y() << ", " << anchor.z();
        }
        if (added)
            skeleton.markDirty();
        for (auto& mesh : meshes)
            if (mesh.mBones.size() != mesh.mRig->getBoneInfoList().size())
            {
                mesh.mRig->replaceSkin(std::move(mesh.mBones), mesh.mWeights);
                if (Settings::game().mJiggleSeamWelding)
                    mesh.mRig->applyJiggleSeamFeather(Settings::game().mJiggleSeamWeldThreshold);
            }
    }
}
