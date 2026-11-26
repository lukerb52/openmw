#include "verletclothcontroller.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string_view>

#include <osg/NodeVisitor>

#include <components/misc/strings/algorithm.hpp>
#include <components/nifosg/matrixtransform.hpp>

namespace MWRender
{
    namespace
    {
        constexpr float sStep = 1.f / 60.f;
        constexpr float sGravity = 9.81f * 72.5f;
        constexpr float sRadius = 0.75f;
        constexpr float sEpsilon = 1e-5f;
        constexpr unsigned sMaxChainLength = 128;

        struct RootInfo
        {
            bool mEnabled = false;
            int mCount = 0;
            int mPins = 3;
        };

        std::string_view trim(std::string_view text)
        {
            const auto first = text.find_first_not_of(" \t\r\n");
            if (first == std::string_view::npos)
                return {};
            return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
        }

        void parseInt(std::string_view text, int& value)
        {
            if (text.empty())
                return;
            int parsed;
            const auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), parsed);
            if (ec == std::errc{} && ptr == text.data() + text.size())
                value = parsed;
        }

        RootInfo rootInfo(const osg::Node& node)
        {
            using Misc::StringUtils::ciEqual;
            RootInfo info;
            if (!node.getUserValue("verlet_cloth", info.mEnabled))
                node.getUserValue("verlet_active", info.mEnabled);
            node.getUserValue("verlet_count", info.mCount);
            node.getUserValue("verlet_pin_count", info.mPins);
            for (const auto& description : node.getDescriptions())
            {
                std::string_view remaining(description);
                while (!remaining.empty())
                {
                    const auto end = remaining.find_first_of(";\n,\r");
                    const auto token = trim(remaining.substr(0, end));
                    const auto split = token.find_first_of("=:");
                    if (ciEqual(token, "OPENMW_VERLET_CLOTH"))
                        info.mEnabled = true;
                    else if (split != std::string_view::npos)
                    {
                        const auto key = trim(token.substr(0, split));
                        const auto value = trim(token.substr(split + 1));
                        if (ciEqual(key, "verlet_count"))
                            parseInt(value, info.mCount);
                        else if (ciEqual(key, "verlet_pin_count"))
                            parseInt(value, info.mPins);
                        else if (ciEqual(key, "verlet_cloth") || ciEqual(key, "verlet_active"))
                        {
                            if (ciEqual(value, "true") || value == "1" || ciEqual(value, "yes") || ciEqual(value, "on"))
                                info.mEnabled = true;
                            else if (ciEqual(value, "false") || value == "0" || ciEqual(value, "no")
                                || ciEqual(value, "off"))
                                info.mEnabled = false;
                        }
                    }
                    if (end == std::string_view::npos)
                        break;
                    remaining.remove_prefix(end + 1);
                }
            }
            return info;
        }

        class BoneVisitor : public osg::NodeVisitor
        {
        public:
            BoneVisitor()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
                setNodeMaskOverride(~0u);
            }

            void apply(osg::Transform& node) override
            {
                if (auto* bone = node.asMatrixTransform())
                {
                    mBones.try_emplace(Misc::StringUtils::lowerCase(bone->getName()), bone);
                    if (mUnique.insert(bone).second)
                        mOrder.push_back(bone);
                }
                traverse(node);
            }

            std::map<std::string, osg::MatrixTransform*, std::less<>> mBones;
            std::vector<osg::MatrixTransform*> mOrder;
            std::set<osg::MatrixTransform*> mUnique;
        };

        void setTranslation(osg::MatrixTransform& bone, const osg::Vec3f& translation)
        {
            if (auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(&bone))
                nif->setTranslation(translation);
            else
            {
                osg::Matrix matrix = bone.getMatrix();
                matrix.setTrans(translation);
                bone.setMatrix(matrix);
            }
        }

        osg::Vec3f position(const osg::MatrixTransform& bone)
        {
            const auto paths = bone.getParentalNodePaths();
            return paths.empty() ? osg::Vec3f(bone.getMatrix().getTrans())
                                 : osg::Vec3f(osg::computeLocalToWorld(paths.front()).getTrans());
        }

        void constrain(osg::Vec3f& a, osg::Vec3f& b, float limit, bool pinA, bool pinB)
        {
            if (pinA && pinB)
                return;
            const osg::Vec3f delta = b - a;
            const float distance = delta.length();
            if (distance > std::max(limit, sEpsilon))
            {
                const auto pull = delta * ((distance - limit) / (distance * (pinA || pinB ? 1.f : 2.f)));
                if (!pinA)
                    a += pull;
                if (!pinB)
                    b -= pull;
            }
        }
    }

    std::size_t VerletClothController::attach(osg::Node& actorRoot, Environment environment)
    {
        BoneVisitor visitor;
        actorRoot.accept(visitor);
        std::map<osg::Group*, std::vector<Chain>> groups;
        std::set<osg::MatrixTransform*> claimed;
        for (auto* root : visitor.mOrder)
        {
            const auto info = rootInfo(*root);
            if (!info.mEnabled || info.mCount < 2 || info.mCount > static_cast<int>(sMaxChainLength)
                || root->getNumParents() != 1)
                continue;

            const auto& name = root->getName();
            const auto prefixLength = name.find_last_not_of("0123456789") + 1;
            const auto width = name.size() - prefixLength;
            if (width == 0)
                continue;
            int start = -1;
            parseInt(std::string_view(name).substr(prefixLength), start);
            if (start < 0 || start > std::numeric_limits<int>::max() - info.mCount)
                continue;

            Chain chain;
            chain.mPinCount = std::clamp(info.mPins, 1, info.mCount);
            auto* parent = root->getParent(0);
            const auto prefix = Misc::StringUtils::lowerCase(name.substr(0, prefixLength));
            for (int i = 0; i < info.mCount; ++i)
            {
                auto* bone = root;
                if (i != 0)
                {
                    const auto number = std::to_string(start + i);
                    const auto boneName
                        = prefix + std::string(width > number.size() ? width - number.size() : 0, '0') + number;
                    bone = nullptr;
                    for (unsigned child = 0; child < parent->getNumChildren(); ++child)
                    {
                        auto* candidate = parent->getChild(child)->asTransform();
                        auto* matrix = candidate ? candidate->asMatrixTransform() : nullptr;
                        if (matrix && Misc::StringUtils::ciEqual(matrix->getName(), boneName))
                        {
                            bone = matrix;
                            break;
                        }
                    }
                }
                // The donor writes the bones in parent-to-child order; reject ambiguous/branched chains.
                if (!bone || bone->getReferenceFrame() != osg::Transform::RELATIVE_RF || bone->getNumParents() != 1
                    || bone->getParent(0) != parent || claimed.contains(bone))
                    break;
                Particle particle;
                particle.mBone = bone;
                chain.mParticles.push_back(particle);
                parent = bone;
            }
            if (chain.mParticles.size() != static_cast<std::size_t>(info.mCount))
                continue;
            for (const auto& particle : chain.mParticles)
                claimed.insert(particle.mBone.get());
            groups[root->getParent(0)].push_back(std::move(chain));
        }

        // Also visit former hosts with no chains left (e.g. when a cape was removed).
        class HostVisitor : public osg::NodeVisitor
        {
        public:
            HostVisitor()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
                setNodeMaskOverride(~0u);
            }
            void apply(osg::Node& node) override
            {
                for (auto* callback = node.getUpdateCallback(); callback; callback = callback->getNestedCallback())
                    if (auto* controller = dynamic_cast<VerletClothController*>(callback))
                    {
                        mHosts.emplace_back(&node, controller);
                        break;
                    }
                traverse(node);
            }
            std::vector<std::pair<osg::Node*, osg::ref_ptr<VerletClothController>>> mHosts;
        } hosts;
        actorRoot.accept(hosts);
        const auto result = groups.size();
        for (auto& [host, controller] : hosts.mHosts)
        {
            const auto found = groups.find(host->asGroup());
            if (found != groups.end()
                && std::equal(found->second.begin(), found->second.end(), controller->mChains.begin(),
                    controller->mChains.end(), [](const Chain& a, const Chain& b) {
                        return a.mPinCount == b.mPinCount
                            && std::equal(a.mParticles.begin(), a.mParticles.end(), b.mParticles.begin(),
                                b.mParticles.end(),
                                [](const Particle& p, const Particle& q) { return p.mBone.get() == q.mBone.get(); });
                    }))
            {
                controller->mEnvironment = environment;
                groups.erase(found);
                continue;
            }
            controller->restorePose();
            host->removeUpdateCallback(controller);
        }

        const auto addCapsules
            = [&](VerletClothController& controller, std::initializer_list<std::string_view> names, float radius) {
                  osg::MatrixTransform* previous = nullptr;
                  for (const auto name : names)
                  {
                      const auto found = visitor.mBones.find(name);
                      if (found == visitor.mBones.end())
                          continue;
                      if (previous)
                          controller.mCapsules.push_back({ previous, found->second, radius, {}, {} });
                      previous = found->second;
                  }
              };
        for (auto& [host, chains] : groups)
        {
            osg::ref_ptr<VerletClothController> controller(new VerletClothController(std::move(chains), environment));
            addCapsules(
                *controller, { "bip01 pelvis", "bip01 spine", "bip01 spine1", "bip01 spine2", "bip01 neck" }, 13.5f);
            for (const std::string side : { "bip01 l ", "bip01 r " })
            {
                addCapsules(*controller, { side + "thigh", side + "calf" }, 8.7f);
                addCapsules(*controller, { side + "calf", side + "foot" }, 6.5f);
            }
            host->addUpdateCallback(controller);
        }
        return result;
    }

    bool VerletClothController::controlsBone(const osg::Node& bone)
    {
        for (const auto* ancestor = &bone; ancestor;
            ancestor = ancestor->getNumParents() == 1 ? ancestor->getParent(0) : nullptr)
            for (auto* callback = ancestor->getUpdateCallback(); callback; callback = callback->getNestedCallback())
                if (const auto* controller = dynamic_cast<const VerletClothController*>(callback))
                    for (const auto& chain : controller->mChains)
                        for (const auto& particle : chain.mParticles)
                            if (particle.mBone.get() == &bone)
                                return true;
        return false;
    }

    VerletClothController::VerletClothController(std::vector<Chain> chains, Environment environment)
        : mChains(std::move(chains))
        , mEnvironment(std::move(environment))
    {
    }

    void VerletClothController::restorePose()
    {
        for (auto& chain : mChains)
            for (auto& particle : chain.mParticles)
            {
                if (auto* bone = particle.mBone.get();
                    bone && particle.mWritten && osg::Vec3f(bone->getMatrix().getTrans()) == particle.mWrittenLocal)
                    setTranslation(*bone, particle.mAnimatedLocal);
                particle.mWritten = false;
            }
    }

    void VerletClothController::readPose(const osg::NodePath& path)
    {
        const auto parent = osg::computeLocalToWorld(path);
        for (auto& chain : mChains)
        {
            auto matrix = parent;
            for (auto& particle : chain.mParticles)
            {
                const auto& local = particle.mBone->getMatrix();
                particle.mAnimatedLocal = local.getTrans();
                matrix = local * matrix;
                particle.mTarget = matrix.getTrans();
            }
        }
        for (auto& capsule : mCapsules)
            if (capsule.mA.valid() && capsule.mB.valid())
            {
                capsule.mStart = position(*capsule.mA);
                capsule.mEnd = position(*capsule.mB);
            }
    }

    void VerletClothController::reset()
    {
        mAccumulator = 0.f;
        for (auto& chain : mChains)
        {
            auto& particles = chain.mParticles;
            for (std::size_t i = 0; i < particles.size(); ++i)
            {
                auto& p = particles[i];
                p.mPosition = p.mPrevious = p.mTarget;
                if (i != 0)
                    p.mMaxDistance = (p.mTarget - particles[i - 1].mTarget).length();
            }
        }

        // Like the donor, link each chain to its two nearest siblings (once per reset).
        mLinks.clear();
        std::set<std::pair<std::size_t, std::size_t>> pairs;
        const auto probe
            = [](const Chain& c) { return c.mParticles[std::min(c.mPinCount, c.mParticles.size() - 1)].mTarget; };
        for (std::size_t a = 0; a < mChains.size(); ++a)
        {
            std::vector<std::pair<float, std::size_t>> neighbors;
            for (std::size_t b = 0; b < mChains.size(); ++b)
                if (a != b)
                    neighbors.emplace_back((probe(mChains[a]) - probe(mChains[b])).length2(), b);
            std::sort(neighbors.begin(), neighbors.end());
            for (std::size_t i = 0; i < std::min<std::size_t>(2, neighbors.size()); ++i)
                pairs.emplace(std::min(a, neighbors[i].second), std::max(a, neighbors[i].second));
        }
        for (auto [a, b] : pairs)
        {
            Link link{ a, b, {} };
            const auto& left = mChains[a].mParticles;
            const auto& right = mChains[b].mParticles;
            for (std::size_t i = 0; i < std::min(left.size(), right.size()); ++i)
                link.mLengths.push_back(1.1f * (right[i].mTarget - left[i].mTarget).length());
            mLinks.push_back(std::move(link));
        }
    }

    void VerletClothController::step(float dt, float rootBlend, std::optional<float> floor, std::optional<float> water)
    {
        for (auto& chain : mChains)
            for (std::size_t i = chain.mPinCount; i < chain.mParticles.size(); ++i)
            {
                auto& p = chain.mParticles[i];
                const bool submerged = water && p.mPosition.z() < *water;
                const auto velocity = (p.mPosition - p.mPrevious) * (submerged ? 0.88f : 1.f);
                p.mPrevious = p.mPosition;
                p.mPosition += velocity + osg::Vec3f(0.f, 0.f, (submerged ? 0.12f : -1.f) * sGravity * dt * dt);
                if (submerged && p.mPosition.z() > *water - 0.5f)
                    p.mPosition.z() = std::max(p.mPrevious.z(), *water - 0.5f);
            }

        const auto collideWorld = [&](osg::Vec3f& p) {
            for (const auto& capsule : mCapsules)
            {
                if (!capsule.mA.valid() || !capsule.mB.valid())
                    continue;
                const auto axis = capsule.mEnd - capsule.mStart;
                const auto length2 = axis.length2();
                const float t
                    = length2 > sEpsilon ? std::clamp(((p - capsule.mStart) * axis) / length2, 0.f, 1.f) : 0.f;
                const auto closest = capsule.mStart + axis * t;
                auto delta = p - closest;
                const float length = delta.normalize();
                const float limit = capsule.mRadius + sRadius;
                if (length < limit)
                {
                    if (length < sEpsilon)
                    {
                        delta = axis ^ osg::Vec3f(0.f, 0.f, 1.f);
                        if (delta.normalize() < sEpsilon)
                            delta.set(1.f, 0.f, 0.f);
                    }
                    p = closest + delta * limit;
                }
            }
            if (floor)
                p.z() = std::max(p.z(), *floor + sRadius);
        };

        for (int iteration = 0; iteration < 10; ++iteration)
        {
            for (std::size_t a = 0; a < mChains.size(); ++a)
            {
                auto& left = mChains[a];
                for (std::size_t i = 0; i < left.mParticles.size(); ++i)
                {
                    auto& p = left.mParticles[i].mPosition;
                    const bool pinP = i < left.mPinCount;
                    for (std::size_t b = a; b < mChains.size(); ++b)
                    {
                        auto& right = mChains[b];
                        for (std::size_t j = b == a ? i + 1 : 0; j < right.mParticles.size(); ++j)
                        {
                            auto& q = right.mParticles[j].mPosition;
                            const bool pinQ = j < right.mPinCount;
                            if (pinP && pinQ)
                                continue;
                            auto direction = q - p;
                            const float distance2 = direction.length2();
                            if (distance2 >= 4.f * sRadius * sRadius)
                                continue;
                            const float distance = direction.normalize();
                            if (distance < sEpsilon)
                                direction.set(1.f, 0.f, 0.f);
                            const auto push = direction * ((2.f * sRadius - distance) / (pinP || pinQ ? 1.f : 2.f));
                            if (!pinP)
                                p -= push;
                            if (!pinQ)
                                q += push;
                        }
                    }
                    if (!pinP)
                        collideWorld(p);
                }
                for (std::size_t i = 0; i < left.mPinCount; ++i)
                    left.mParticles[i].mPosition = left.mParticles[i].mTarget;
                for (std::size_t i = left.mPinCount; i < left.mParticles.size(); ++i)
                {
                    auto& parent = left.mParticles[i - 1];
                    auto& child = left.mParticles[i];
                    constrain(parent.mPosition, child.mPosition, child.mMaxDistance, i == left.mPinCount, false);
                }
            }
            for (const auto& link : mLinks)
            {
                auto& a = mChains[link.mA];
                auto& b = mChains[link.mB];
                for (std::size_t i = 0; i < link.mLengths.size(); ++i)
                    constrain(a.mParticles[i].mPosition, b.mParticles[i].mPosition, link.mLengths[i], i < a.mPinCount,
                        i < b.mPinCount);
            }
        }

        for (auto& chain : mChains)
        {
            const auto free = chain.mParticles.size() - chain.mPinCount;
            const auto span = free > 0 ? std::min<std::size_t>(8, free - 1) : 0;
            for (std::size_t i = 0; i < span; ++i)
            {
                auto& p = chain.mParticles[chain.mPinCount + i];
                const float t = static_cast<float>(i + 1) / static_cast<float>(span + 1);
                const float smooth = t * t * t * (t * (t * 6.f - 15.f) + 10.f);
                const float strength = rootBlend * (1.f - smooth) * (water && p.mPosition.z() < *water ? 0.15f : 1.f);
                const auto delta = (p.mTarget - p.mPosition) * strength;
                p.mPosition += delta;
                p.mPrevious += delta;
            }
            for (std::size_t i = chain.mPinCount; i < chain.mParticles.size(); ++i)
                collideWorld(chain.mParticles[i].mPosition);
        }
    }

    void VerletClothController::writePose(const osg::NodePath& path)
    {
        const auto parent = osg::computeLocalToWorld(path);
        for (auto& chain : mChains)
        {
            auto matrix = parent;
            for (std::size_t i = 0; i < chain.mParticles.size(); ++i)
            {
                auto& particle = chain.mParticles[i];
                if (i >= chain.mPinCount)
                {
                    osg::Matrix inverse;
                    if (!inverse.invert(matrix))
                        break;
                    particle.mWrittenLocal = particle.mPosition * inverse;
                    setTranslation(*particle.mBone, particle.mWrittenLocal);
                    particle.mWritten = true;
                }
                matrix = particle.mBone->getMatrix() * matrix;
            }
        }
    }

    void VerletClothController::operator()(osg::Node* node, osg::NodeVisitor* visitor)
    {
        restorePose();
        const auto parameters = mEnvironment.mParameters ? mEnvironment.mParameters() : Parameters{};
        const auto* stamp = visitor->getFrameStamp();
        const bool complete = std::all_of(mChains.begin(), mChains.end(), [](const Chain& chain) {
            return std::all_of(
                chain.mParticles.begin(), chain.mParticles.end(), [](const Particle& p) { return p.mBone.valid(); });
        });
        if (!parameters.mEnabled || !stamp || !complete)
        {
            mInitialized = false;
            traverse(node, visitor);
            return;
        }

        const auto& path = visitor->getNodePath();
        readPose(path);
        const double time = stamp->getSimulationTime();
        const double elapsed = time - mLastTime;
        mLastTime = time;
        const bool teleported = std::any_of(mChains.begin(), mChains.end(), [](const Chain& c) {
            const auto& root = c.mParticles.front();
            return (root.mTarget - root.mPosition).length2() > 128.f * 128.f;
        });
        if (!mInitialized || teleported || elapsed < 0. || elapsed > 0.25)
        {
            reset();
            mInitialized = true;
            traverse(node, visitor);
            return;
        }
        const float reaction
            = std::isfinite(parameters.mReactionSpeed) ? std::clamp(parameters.mReactionSpeed, 0.2f, 2.5f) : 1.f;
        if (reaction != mLastReaction)
            for (auto& chain : mChains)
                for (auto& p : chain.mParticles)
                    p.mPrevious = p.mPosition - (p.mPosition - p.mPrevious) * (reaction / mLastReaction);
        mLastReaction = reaction;
        for (auto& chain : mChains)
            for (std::size_t i = 0; i < chain.mPinCount; ++i)
                chain.mParticles[i].mPosition = chain.mParticles[i].mTarget;

        mAccumulator = std::min(mAccumulator + static_cast<float>(elapsed), 4.f * sStep);
        if (mAccumulator >= sStep)
        {
            const float blend
                = std::isfinite(parameters.mRootBlend) ? std::clamp(parameters.mRootBlend, 0.f, 1.f) : 0.6f;
            const auto water
                = parameters.mWater && mEnvironment.mWaterLevel ? mEnvironment.mWaterLevel() : std::nullopt;
            const auto floor = mEnvironment.mFloorLevel
                ? mEnvironment.mFloorLevel(mChains.front().mParticles.front().mTarget)
                : std::nullopt;
            for (; mAccumulator >= sStep; mAccumulator -= sStep)
                step(sStep * reaction, blend, floor, water);
        }
        writePose(path);
        traverse(node, visitor);
    }
}
