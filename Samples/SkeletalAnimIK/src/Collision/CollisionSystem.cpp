#include <Collision/CollisionSystem.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <unordered_set>

#include <fmt/format.h>
#include <glm/gtc/constants.hpp>
#include <glm/gtc/quaternion.hpp>

#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
#include <Model/UsdModelLoader.h>

namespace RAnimation
{
    namespace
    {
        inline double MicrosSince(std::chrono::steady_clock::time_point t0)
        {
            return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        }

        // Rotation of a world matrix that may carry (non-uniform) scale: normalise the basis columns first.
        glm::quat RotationOf(const glm::mat4& m)
        {
            glm::mat3 r(m);
            for (int c = 0; c < 3; ++c)
            {
                const float len = glm::length(r[c]);
                if (len > 1e-8f)
                {
                    r[c] /= len;
                }
            }
            return glm::normalize(glm::quat_cast(r));
        }

        const glm::vec3 kWhite(0.92f, 0.92f, 0.92f);
        const glm::vec3 kCyan(0.20f, 0.85f, 1.0f);
        const glm::vec3 kRed(1.0f, 0.2f, 0.2f);
        const glm::vec3 kWallRed(1.0f, 0.18f, 0.18f);
        const glm::vec3 kGroundBlue(0.15f, 0.55f, 1.0f);
        const glm::vec3 kContact(1.0f, 0.55f, 0.1f);
        constexpr int kRingSegments = 16;
        constexpr int kArcSegments = 8;
        constexpr float kTerrainTriNormalOffset = 0.005f;

        uint64_t HashTerrainTriangle(const TerrainTriangleHit& t)
        {
            auto q = [](float v) -> uint64_t
            {
                return static_cast<uint64_t>(static_cast<int64_t>(std::llround(v * 200.0f)) & 0x1FFFFF);
            };
            const glm::vec3 c = (t.v0 + t.v1 + t.v2) * (1.0f / 3.0f);
            uint64_t h = (q(c.x) << 42) ^ (q(c.y) << 21) ^ q(c.z);
            h ^= static_cast<uint64_t>(t.isGround ? 1u : 0u) << 63;
            return h;
        }
    } // namespace

    bool CollisionSystem::Init(uint32_t maxBodies, const CollisionThreadingPolicy& threading, std::string& outError)
    {
        if (!mWorld.Init(maxBodies, threading, outError))
        {
            return false;
        }
        mSlotToInstance.assign(maxBodies, nullptr);
        mFreeSlots.clear();
        mFreeSlots.reserve(maxBodies);
        for (uint32_t i = maxBodies; i > 0; --i)
        {
            mFreeSlots.push_back(i - 1); // pop_back hands out slot 0 first
        }
        return true;
    }

    void CollisionSystem::Shutdown()
    {
        mMerger.Clear();
        mEvents.clear();
        mPendingEvents.clear();
        mStaticTags.clear();
        mStaticRamps.clear();
        mStaticsSignature.clear();
        mLodPathsSignature.clear();
        mAvailableLods.clear();
        mRayTerrainTris.clear();
        mLastTerrainTrianglesDrawn = 0;
        mInstances.clear();
        mModels.clear();
        mModelStatus.clear();
        mSlotToInstance.clear();
        mFreeSlots.clear();
        mWorld.Shutdown();
    }

    const CollisionSystem::ModelEntry& CollisionSystem::EnsureModel(const std::shared_ptr<Model>& model)
    {
        auto it = mModels.find(model.get());
        if (it != mModels.end())
        {
            return it->second;
        }
        ModelEntry entry;
        const std::string path = CollisionProfile::PathForModel(*model);
        auto profile = std::make_shared<CollisionProfile>();
        std::string error;
        if (!CollisionProfile::Load(path, *profile, error))
        {
            entry.status = fmt::format("no collision profile ({})", error);
        }
        else if (!profile->Resolve(*model, error))
        {
            // Partial profiles still work: shapes whose bone is missing are skipped by AddBody.
            entry.profile = profile;
            entry.status = fmt::format("{} shapes, some bones missing: {}", profile->shapes.size(), error);
        }
        else
        {
            entry.profile = profile;
            entry.status = fmt::format("{} shapes from {}", profile->shapes.size(), path);
        }
        mModelStatus[model.get()] = entry.status;
        return mModels.emplace(model.get(), std::move(entry)).first->second;
    }

    void CollisionSystem::Sync(ModelAndInstanceData& scene)
    {
        if (!mWorld.IsInitialized())
        {
            return;
        }
        ++mFrame;
        uint32_t perBoneCount = 0;
        uint32_t rootCapsuleCount = 0;
        uint32_t noneCount = 0;

        for (const std::shared_ptr<ModelInstance>& instance : scene.miModelInstances)
        {
            if (instance == nullptr || !scene.IsCharacterInstance(instance.get()))
            {
                continue;
            }
            const CollisionLevel level = instance->GetCollisionLevel();
            if (level == CollisionLevel::None)
            {
                ++noneCount;
                continue; // not marked seen -> existing body (if any) will be removed below
            }

            const CollisionBodyKind desiredKind =
                    (level == CollisionLevel::RootCapsule) ? CollisionBodyKind::RootCapsule : CollisionBodyKind::PerBone;
            const float safeScale = std::max(0.05f, instance->GetScale());
            auto fillRootCapsuleDesc = [](const CollisionProfile& profile, float scale, CollisionShapeDesc& dst)
            {
                const float baseHh = (profile.hasWholeBody && profile.wholeBodyHalfHeight > 1e-3f) ? profile.wholeBodyHalfHeight : 0.55f;
                const float baseR = (profile.hasWholeBody && profile.wholeBodyRadius > 1e-3f) ? profile.wholeBodyRadius : 0.30f;
                dst.type = CollisionShapeDesc::Type::Capsule;
                dst.halfHeight = baseHh * scale;
                dst.radius = baseR * scale;
            };

            auto it = mInstances.find(instance.get());
            if (it == mInstances.end())
            {
                std::shared_ptr<Model> model = instance->GetModel();
                if (model == nullptr)
                {
                    continue;
                }
                const ModelEntry& modelEntry = EnsureModel(model);
                if (modelEntry.profile == nullptr || mFreeSlots.empty())
                {
                    continue;
                }
                InstanceEntry entry;
                entry.slot = mFreeSlots.back();
                entry.kind = desiredKind;
                entry.model = model;
                entry.modelEntry = &modelEntry;
                for (const CollisionShapeDesc& d : modelEntry.profile->shapes)
                {
                    if (d.nodeIndex >= 0)
                    {
                        entry.shapes.push_back(&d);
                    }
                }
                entry.rootCapsuleScale = safeScale;
                fillRootCapsuleDesc(*modelEntry.profile, safeScale, entry.rootCapsuleDesc);

                std::string error;
                if (!mWorld.AddBody(entry.slot, *modelEntry.profile, desiredKind, instance->GetWorldPosition(), error, safeScale))
                {
                    fmt::print(stderr, "CollisionSystem: {}\n", error);
                    continue;
                }
                mFreeSlots.pop_back();
                mSlotToInstance[entry.slot] = instance.get();
                entry.worldPoses.resize(entry.shapes.size());
                it = mInstances.emplace(instance.get(), std::move(entry)).first;
                if (desiredKind == CollisionBodyKind::PerBone)
                {
                    InitPerBoneEntryPose(instance.get(), it->second);
                }
            }
            else if (it->second.kind != desiredKind ||
                     (desiredKind == CollisionBodyKind::RootCapsule && std::abs(it->second.rootCapsuleScale - safeScale) > 1e-4f))
            {
                // Switch PerBone <-> RootCapsule (or rescale RootCapsule) in place without destroying the BodyID,
                // avoiding spurious ContactMerger End/Begin events on tier transitions or scale edits.
                std::string error;
                if (mWorld.SetBodyKind(it->second.slot, *it->second.modelEntry->profile, desiredKind, error, safeScale))
                {
                    it->second.kind = desiredKind;
                    it->second.rootCapsuleScale = safeScale;
                    fillRootCapsuleDesc(*it->second.modelEntry->profile, safeScale, it->second.rootCapsuleDesc);
                    if (desiredKind == CollisionBodyKind::PerBone)
                    {
                        InitPerBoneEntryPose(instance.get(), it->second);
                    }
                }
                else
                {
                    fmt::print(stderr, "CollisionSystem: SetBodyKind failed: {}\n", error);
                }
            }

            it->second.frameSeen = mFrame;
            if (it->second.kind == CollisionBodyKind::PerBone)
            {
                ++perBoneCount;
            }
            else
            {
                ++rootCapsuleCount;
            }
        }

        // Instances that disappeared from the scene or dropped to CollisionLevel::None release their body.
        for (auto it = mInstances.begin(); it != mInstances.end();)
        {
            if (it->second.frameSeen != mFrame)
            {
                RemoveInstanceBody(it->second.slot);
                it = mInstances.erase(it);
            }
            else
            {
                ++it;
            }
        }

        mTiming.perBoneBodies = perBoneCount;
        mTiming.rootCapsuleBodies = rootCapsuleCount;
        mTiming.noCollisionCount = noneCount;
    }

    void CollisionSystem::PosePerBoneEntry(ModelInstance* instance,
                                           InstanceEntry& entry,
                                           const Pose& pose,
                                           double& outPoseUs,
                                           double& outWriteUs)
    {
        const auto tp = std::chrono::steady_clock::now();
        entry.model->ComputeNodeGlobals(pose, instance->GetLocalTransformMatrix(), mScratchGlobals);
        mScratchPoses.resize(entry.shapes.size());
        for (size_t i = 0; i < entry.shapes.size(); ++i)
        {
            const CollisionShapeDesc& d = *entry.shapes[i];
            const glm::mat4& joint = mScratchGlobals[static_cast<size_t>(d.nodeIndex)];
            CollisionShapePose& p = mScratchPoses[i];
            // The joint matrices carry the asset's bind scale (UAL: 100 in the 3x3, translation already in
            // metres), so the shape offset must go through the normalised rotation only, never the raw matrix.
            const glm::quat jointRotation = RotationOf(joint);
            p.position = glm::vec3(joint[3]) + jointRotation * d.center;
            p.rotation = jointRotation * d.rotation;
        }
        entry.worldPoses = mScratchPoses;
        outPoseUs += MicrosSince(tp);

        const auto tw = std::chrono::steady_clock::now();
        mWorld.SetBodyPose(entry.slot, instance->GetWorldPosition(), mScratchPoses);
        outWriteUs += MicrosSince(tw);
    }

    void CollisionSystem::InitPerBoneEntryPose(ModelInstance* instance, InstanceEntry& entry)
    {
        if (instance == nullptr || entry.model == nullptr || entry.shapes.empty())
        {
            return;
        }
        double dummyPoseUs = 0.0;
        double dummyWriteUs = 0.0;
        if (instance->IsCpuAuthoritative() && instance->HasCleanCpuPose())
        {
            PosePerBoneEntry(instance, entry, instance->GetCpuPose(), dummyPoseUs, dummyWriteUs);
            return;
        }
        // On frame 0 or immediately after a B -> A transition (before AnimationSystem::Update runs),
        // initialize the PerBone compound shapes from static bind pose so they never collide piled at the feet.
        const std::vector<Transform>& bind = entry.model->GetBindPose();
        if (!bind.empty())
        {
            Pose bindView;
            bindView.bones = const_cast<Transform*>(bind.data());
            bindView.count = static_cast<uint32_t>(bind.size());
            PosePerBoneEntry(instance, entry, bindView, dummyPoseUs, dummyWriteUs);
        }
    }

    void CollisionSystem::UpdateRootBodies(ModelAndInstanceData&)
    {
        if (!mWorld.IsInitialized())
        {
            return;
        }
        const auto t0 = std::chrono::steady_clock::now();
        for (auto& [instancePtr, entry] : mInstances)
        {
            const glm::vec3 pos = instancePtr->GetWorldPosition();
            mWorld.SetBodyRootPosition(entry.slot, pos);
            if (entry.kind == CollisionBodyKind::RootCapsule)
            {
                entry.rootCapsulePose.position =
                        pos + glm::vec3(0.0f, entry.rootCapsuleDesc.halfHeight + entry.rootCapsuleDesc.radius, 0.0f);
                entry.rootCapsulePose.rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            }
        }
        mTiming.rootWriteUs = MicrosSince(t0);
        mTiming.writeUs = mTiming.rootWriteUs + mTiming.perBoneWriteUs;
    }

    void CollisionSystem::SyncPushedInstance(ModelInstance* instance, const glm::vec3& appliedDelta)
    {
        if (!mWorld.IsInitialized() || instance == nullptr)
        {
            return;
        }
        auto it = mInstances.find(instance);
        if (it == mInstances.end())
        {
            return;
        }
        InstanceEntry& entry = it->second;
        const glm::vec3 pos = instance->GetWorldPosition();
        mWorld.SetBodyRootPosition(entry.slot, pos);
        if (entry.kind == CollisionBodyKind::RootCapsule)
        {
            entry.rootCapsulePose.position =
                    pos + glm::vec3(0.0f, entry.rootCapsuleDesc.halfHeight + entry.rootCapsuleDesc.radius, 0.0f);
            entry.rootCapsulePose.rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        }
        else
        {
            for (CollisionShapePose& p : entry.worldPoses)
            {
                p.position += appliedDelta;
            }
        }
    }

    void CollisionSystem::UpdatePerBoneBodies(ModelAndInstanceData&)
    {
        if (!mWorld.IsInitialized())
        {
            return;
        }
        double poseUs = 0.0;
        double writeUs = 0.0;
        for (auto& [instancePtr, entry] : mInstances)
        {
            if (entry.kind != CollisionBodyKind::PerBone)
            {
                continue;
            }
            ModelInstance* instance = instancePtr;
            // Safety guard: TierScheduler promotes PerBone instances to CPU-auth Tier A (Decision R1A).
            if (!instance->IsCpuAuthoritative())
            {
                const auto tw = std::chrono::steady_clock::now();
                mWorld.SetBodyRootPosition(entry.slot, instance->GetWorldPosition());
                writeUs += MicrosSince(tw);
                continue;
            }
            // Reuses the single authoritative mCpuPose produced by AnimationSystem (zero re-eval).
            PosePerBoneEntry(instance, entry, instance->GetCpuPose(), poseUs, writeUs);
        }
        mTiming.poseUs = poseUs;
        mTiming.perBoneWriteUs = writeUs;
        mTiming.writeUs = mTiming.rootWriteUs + mTiming.perBoneWriteUs;
    }

    void CollisionSystem::UpdateBodies(ModelAndInstanceData& scene)
    {
        if (!mWorld.IsInitialized())
        {
            return;
        }
        // Single-pass update (used by --collision-bench): write RootCapsule bodies once and PerBone
        // bodies once (avoiding redundant SetPositionAndRotation on PerBone bodies).
        const auto t0 = std::chrono::steady_clock::now();
        bool anyRootCapsule = false;
        for (auto& [instancePtr, entry] : mInstances)
        {
            if (entry.kind != CollisionBodyKind::RootCapsule)
            {
                continue;
            }
            anyRootCapsule = true;
            const glm::vec3 pos = instancePtr->GetWorldPosition();
            mWorld.SetBodyRootPosition(entry.slot, pos);
            entry.rootCapsulePose.position =
                    pos + glm::vec3(0.0f, entry.rootCapsuleDesc.halfHeight + entry.rootCapsuleDesc.radius, 0.0f);
            entry.rootCapsulePose.rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        }
        mTiming.rootWriteUs = anyRootCapsule ? MicrosSince(t0) : 0.0;
        UpdatePerBoneBodies(scene);
    }

    void CollisionSystem::Step(float deltaTime)
    {
        if (!mWorld.IsInitialized())
        {
            return;
        }
        mWorld.SetTerrainParams({mSettings.maxSlopeAngleDeg, mSettings.maxStepHeight});
        mWorld.Step(deltaTime);
        // D19: worker-thread records -> merged per entity pair on the main thread. Ends raised by body removals
        // since the last step come first.
        const std::vector<RawContactEvent> raw = mWorld.TakeContactEvents();
        mEvents = std::move(mPendingEvents);
        mPendingEvents.clear();
        mMerger.Apply(raw, [this](uint32_t owner) { return OwnerInfo(owner); }, mEvents);
    }

    bool CollisionSystem::RayCastTerrain(const glm::vec3& from,
                                         const glm::vec3& to,
                                         TerrainRayHit& outHit,
                                         bool recordForDebug,
                                         bool includeRamps)
    {
        if (!mWorld.IsInitialized())
        {
            outHit = TerrainRayHit{};
            return false;
        }
        if (!mWorld.RayCastTerrain(from, to, outHit, includeRamps))
        {
            return false;
        }
        if (recordForDebug && outHit.hasTriangle && mRayTerrainTris.size() < 256)
        {
            const float minGroundNormalY = std::cos(glm::radians(std::clamp(mSettings.maxSlopeAngleDeg, 0.0f, 89.0f)));
            TerrainTriangleHit tri;
            tri.v0 = outHit.v0;
            tri.v1 = outHit.v1;
            tri.v2 = outHit.v2;
            tri.normal = outHit.normal;
            tri.isGround = outHit.normal.y >= minGroundNormalY;
            mRayTerrainTris.push_back(tri);
        }
        return true;
    }

    bool CollisionSystem::SphereCastTerrain(const glm::vec3& from,
                                            const glm::vec3& to,
                                            float radius,
                                            TerrainRayHit& outHit,
                                            bool includeRamps) const
    {
        if (!mWorld.IsInitialized())
        {
            outHit = TerrainRayHit{};
            return false;
        }
        return mWorld.SphereCastTerrain(from, to, radius, outHit, includeRamps);
    }

    bool CollisionSystem::QueryGroundSupport(const glm::vec3& from,
                                             const glm::vec3& to,
                                             TerrainRayHit& outHit,
                                             bool recordForDebug,
                                             bool includeRamps)
    {
        if (!mWorld.IsInitialized())
        {
            outHit = TerrainRayHit{};
            return false;
        }
        if (!mWorld.QueryGroundSupport(from, to, mSettings.maxSlopeAngleDeg, outHit, includeRamps))
        {
            return false;
        }
        if (recordForDebug && outHit.hasTriangle && mRayTerrainTris.size() < 256)
        {
            const float minGroundNormalY = std::cos(glm::radians(std::clamp(mSettings.maxSlopeAngleDeg, 0.0f, 89.0f)));
            TerrainTriangleHit tri;
            tri.v0 = outHit.v0;
            tri.v1 = outHit.v1;
            tri.v2 = outHit.v2;
            tri.normal = outHit.normal;
            tri.isGround = outHit.normal.y >= minGroundNormalY;
            mRayTerrainTris.push_back(tri);
        }
        return true;
    }

    void CollisionSystem::CapsuleSweepMove(const glm::vec3& startFootPos,
                                           const glm::vec3& desiredDeltaXZ,
                                           float radius,
                                           float totalHeight,
                                           float maxStepHeight,
                                           float maxSlopeAngleDeg,
                                           bool grounded,
                                           CapsuleSweepResult& out) const
    {
        if (!mWorld.IsInitialized())
        {
            out = CapsuleSweepResult{};
            out.endFootPos = startFootPos + glm::vec3(desiredDeltaXZ.x, 0.0f, desiredDeltaXZ.z);
            return;
        }
        mWorld.CapsuleSweepMove(startFootPos, desiredDeltaXZ, radius, totalHeight, maxStepHeight, maxSlopeAngleDeg, grounded, out);
    }

    ContactOwnerInfo CollisionSystem::OwnerInfo(uint32_t owner) const
    {
        ContactOwnerInfo info;
        if ((owner & kStaticOwnerBit) != 0)
        {
            const uint32_t payload = owner & ~kStaticOwnerBit;
            constexpr uint32_t kDynamicObstacleBit = 0x20000000u;
            if ((payload & kDynamicObstacleBit) != 0)
            {
                info.valid = true;
                info.isStatic = true;
                info.tag = StaticColliderTag::Obstacle;
                return info;
            }
            info.valid = payload < mStaticTags.size();
            info.isStatic = true;
            info.tag = info.valid ? mStaticTags[payload] : StaticColliderTag::Obstacle;
            return info;
        }
        const ModelInstance* instance = InstanceForSlot(owner);
        info.valid = instance != nullptr;
        info.entity = instance != nullptr ? const_cast<ModelInstance*>(instance)->GetEntityId() : kInvalidEntityId;
        return info;
    }

    // The body leaves now: End for its pairs right away (7.3), then the slot is freed.
    void CollisionSystem::RemoveInstanceBody(uint32_t slot)
    {
        mMerger.RemoveOwner(slot, [this](uint32_t owner) { return OwnerInfo(owner); }, mPendingEvents);
        mWorld.RemoveBody(slot);
        mSlotToInstance[slot] = nullptr;
        mFreeSlots.push_back(slot);
    }

    void CollisionSystem::SyncStatics(const ModelAndInstanceData& scene)
    {
        if (!mWorld.IsInitialized())
        {
            return;
        }

        std::string pathsSig;
        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            pathsSig += layer.path + ";";
        }
        if (pathsSig != mLodPathsSignature)
        {
            mLodPathsSignature = pathsSig;
            mAvailableLods.clear();
            for (const StaticLayer& layer : scene.miStaticLayers)
            {
                if (layer.model == nullptr)
                {
                    continue;
                }
                for (const std::string& v : QueryUsdLodVariants(layer.path))
                {
                    if (std::find(mAvailableLods.begin(), mAvailableLods.end(), v) == mAvailableLods.end())
                    {
                        mAvailableLods.push_back(v);
                    }
                }
            }
            if (mAvailableLods.empty())
            {
                const bool hasTerrainLayer = std::any_of(scene.miStaticLayers.begin(),
                                                         scene.miStaticLayers.end(),
                                                         [](const StaticLayer& l) { return l.model != nullptr; });
                if (hasTerrainLayer)
                {
                    mAvailableLods.push_back("LOD0");
                }
            }
            // Default to LOD0 (original mesh) when switching scenes.
            auto itLod0 = std::find(mAvailableLods.begin(), mAvailableLods.end(), "LOD0");
            mSettings.terrainLodIndex = itLod0 != mAvailableLods.end()
                                                ? static_cast<int>(std::distance(mAvailableLods.begin(), itLod0))
                                                : 0;
        }

        if (!mAvailableLods.empty())
        {
            mSettings.terrainLodIndex = std::clamp(mSettings.terrainLodIndex, 0, static_cast<int>(mAvailableLods.size()) - 1);
        }
        else
        {
            mSettings.terrainLodIndex = 0;
        }
        const std::string selectedLod = mAvailableLods.empty() ? std::string() : mAvailableLods[static_cast<size_t>(mSettings.terrainLodIndex)];

        std::string signature;
        size_t boxCount = 0;
        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            signature += layer.path + "|" + std::to_string(layer.statics.colliders.size()) + "|m" +
                         (layer.model != nullptr ? "1" : "0") + ";";
            boxCount += layer.statics.colliders.size();
        }
        signature += "lod=" + selectedLod;
        if (signature == mStaticsSignature)
        {
            return;
        }
        mStaticsSignature = signature;
        // old static owners: their pairs end (indices are about to be reused)
        for (uint32_t i = 0; i < mStaticTags.size(); ++i)
        {
            mMerger.RemoveOwner(kStaticOwnerBit | i, [this](uint32_t owner) { return OwnerInfo(owner); }, mPendingEvents);
        }

        std::vector<StaticBoxDesc> boxes;
        std::vector<StaticMeshDesc> meshes;
        mStaticTags.clear();
        mStaticRamps.clear();
        boxes.reserve(boxCount);
        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            for (const StaticCollider& c : layer.statics.colliders)
            {
                StaticBoxDesc b;
                b.center = c.box.center;
                b.rotation = c.box.rotation;
                b.halfExtents = c.box.halfExtents;
                b.isRamp = (c.tag == StaticColliderTag::StairRamp);
                if (b.isRamp)
                {
                    mStaticRamps.push_back(b);
                }
                boxes.push_back(b);
                mStaticTags.push_back(c.tag);
            }
        }
        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            if (layer.model == nullptr)
            {
                continue;
            }
            UsdCollisionMesh colMesh;
            if (LoadUsdCollisionMesh(layer.path, selectedLod, colMesh))
            {
                StaticMeshDesc m;
                m.vertices = std::move(colMesh.vertices);
                m.indices = std::move(colMesh.indices);
                meshes.push_back(std::move(m));
                mStaticTags.push_back(StaticColliderTag::Obstacle);
            }
        }

        std::string error;
        if (!mWorld.SetStaticScene(boxes, meshes, error))
        {
            fmt::print(stderr, "CollisionSystem: static level: {}\n", error);
            mStaticTags.clear();
            mStaticRamps.clear();
            return;
        }
        fmt::print("CollisionSystem: {} static box(es) ({} stair ramp(s)), {} terrain mesh(es) [{} | {} tris | {:.2f} ms]\n",
                   boxes.size(),
                   mStaticRamps.size(),
                   meshes.size(),
                   selectedLod.empty() ? "none" : selectedLod,
                   mWorld.StaticTriangleCount(),
                   mWorld.LastStaticBuildMs());
    }

    void CollisionSystem::SyncDynamicObstacles(std::span<const StaticBoxDesc> boxes)
    {
        if (!mWorld.IsInitialized())
        {
            return;
        }
        mWorld.SyncDynamicObstacles(boxes);
    }

    std::span<const CollisionPush> CollisionSystem::Resolve()
    {
        if (!mWorld.IsInitialized())
        {
            return {};
        }
        std::span<const CollisionPush> pushes = mWorld.Resolve();
        const CollisionStepTiming& t = mWorld.LastTiming();
        mTiming.writeUs = mTiming.rootWriteUs + mTiming.perBoneWriteUs;
        mTiming.updateUs = t.updateUs;
        mTiming.resolveUs = t.resolveUs;
        mTiming.usedThreadPool = t.usedThreadPool;
        mTiming.bodies = t.bodies;
        mTiming.manifolds = t.manifolds;
        mTiming.pushes = static_cast<uint32_t>(pushes.size());
        return pushes;
    }

    ModelInstance* CollisionSystem::InstanceForSlot(uint32_t slot) const
    {
        return slot < mSlotToInstance.size() ? mSlotToInstance[slot] : nullptr;
    }

    bool CollisionSystem::GetInstanceBounds(ModelInstance* instance, glm::vec3& outMin, glm::vec3& outMax) const
    {
        const auto it = mInstances.find(instance);
        return it != mInstances.end() && mWorld.GetBodyBounds(it->second.slot, outMin, outMax);
    }

    void CollisionSystem::AppendShapeWireframe(DebugLineList& out, const CollisionShapeDesc& shape, const CollisionShapePose& pose, const glm::vec3& color)
    {
        const glm::mat3 R = glm::mat3_cast(pose.rotation);
        const glm::vec3 X = R[0];
        const glm::vec3 Y = R[1];
        const glm::vec3 Z = R[2];
        const glm::vec3 C = pose.position;
        const float twoPi = glm::two_pi<float>();

        auto ring = [&](const glm::vec3& centre, const glm::vec3& u, const glm::vec3& v, float r)
        {
            glm::vec3 prev = centre + u * r;
            for (int i = 1; i <= kRingSegments; ++i)
            {
                const float a = twoPi * static_cast<float>(i) / kRingSegments;
                const glm::vec3 p = centre + (u * std::cos(a) + v * std::sin(a)) * r;
                out.Line(prev, p, color);
                prev = p;
            }
        };
        // Half circle from +u through +axis to -u, in the (u, axis) plane.
        auto arc = [&](const glm::vec3& centre, const glm::vec3& u, const glm::vec3& axis, float r)
        {
            glm::vec3 prev = centre + u * r;
            for (int i = 1; i <= kArcSegments; ++i)
            {
                const float a = glm::pi<float>() * static_cast<float>(i) / kArcSegments;
                const glm::vec3 p = centre + (u * std::cos(a) + axis * std::sin(a)) * r;
                out.Line(prev, p, color);
                prev = p;
            }
        };

        switch (shape.type)
        {
            case CollisionShapeDesc::Type::Sphere:
                ring(C, X, Z, shape.radius);
                ring(C, X, Y, shape.radius);
                ring(C, Y, Z, shape.radius);
                break;
            case CollisionShapeDesc::Type::Capsule:
            {
                const float h = shape.halfHeight;
                const float r = shape.radius;
                const glm::vec3 top = C + Y * h;
                const glm::vec3 bottom = C - Y * h;
                ring(top, X, Z, r);
                ring(bottom, X, Z, r);
                out.Line(top + X * r, bottom + X * r, color);
                out.Line(top - X * r, bottom - X * r, color);
                out.Line(top + Z * r, bottom + Z * r, color);
                out.Line(top - Z * r, bottom - Z * r, color);
                arc(top, X, Y, r);
                arc(top, Z, Y, r);
                arc(bottom, X, -Y, r);
                arc(bottom, Z, -Y, r);
                break;
            }
            case CollisionShapeDesc::Type::Box:
            {
                const glm::vec3 e = shape.halfExtents;
                glm::vec3 c[8];
                for (int i = 0; i < 8; ++i)
                {
                    const float sx = (i & 1) ? 1.0f : -1.0f;
                    const float sy = (i & 2) ? 1.0f : -1.0f;
                    const float sz = (i & 4) ? 1.0f : -1.0f;
                    c[i] = C + X * (sx * e.x) + Y * (sy * e.y) + Z * (sz * e.z);
                }
                static constexpr int edges[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
                for (const auto& edge : edges)
                {
                    out.Line(c[edge[0]], c[edge[1]], color);
                }
                break;
            }
        }
    }

    void CollisionSystem::BuildDebugLines(DebugLineList& out)
    {
        out.Clear();
        mLinesDropped = 0;
        mLastTerrainTrianglesDrawn = 0;
        mTiming.drawUs = 0.0;
        if (!mWorld.IsInitialized() ||
            (!mSettings.showAABB && !mSettings.showShapes && !mSettings.showRootCapsules &&
             !mSettings.showTerrainTriangles && !mSettings.showStairRamps))
        {
            return;
        }
        const auto t0 = std::chrono::steady_clock::now();

        if (mSettings.showAABB || mSettings.showShapes || mSettings.showRootCapsules)
        {
            for (const auto& [instancePtr, entry] : mInstances)
            {
                if (out.vertices.size() + 4096 > kMaxLineVertices)
                {
                    ++mLinesDropped;
                    continue;
                }
                if (mSettings.showAABB)
                {
                    glm::vec3 mn, mx;
                    if (mWorld.GetBodyBounds(entry.slot, mn, mx))
                    {
                        const bool paired = mWorld.BroadPhaseOverlapsOthers(entry.slot);
                        out.Box(mn, mx, paired ? kRed : kWhite);
                    }
                }
                if (entry.kind == CollisionBodyKind::PerBone && mSettings.showShapes)
                {
                    const uint32_t mask = mWorld.ContactShapeMask(entry.slot);
                    for (size_t i = 0; i < entry.shapes.size(); ++i)
                    {
                        const bool hit = i < 32 && (mask & (1u << i)) != 0;
                        AppendShapeWireframe(out, *entry.shapes[i], entry.worldPoses[i], hit ? kRed : kWhite);
                    }
                }
                else if (entry.kind == CollisionBodyKind::RootCapsule && (mSettings.showShapes || mSettings.showRootCapsules))
                {
                    const bool hit = mWorld.ContactShapeMask(entry.slot) != 0;
                    AppendShapeWireframe(out, entry.rootCapsuleDesc, entry.rootCapsulePose, hit ? kRed : kCyan);
                }
            }
        }
        if (mSettings.showShapes)
        {
            // Penetration vectors: contact point on A, along the normal by the depth, with a small cross at the tip.
            for (const CollisionContactDebug& c : mWorld.Contacts())
            {
                if (out.vertices.size() + 8 > kMaxLineVertices)
                {
                    ++mLinesDropped;
                    break;
                }
                const glm::vec3 tip = c.point + c.normal * c.depth;
                out.Line(c.point, tip, kContact);
                const glm::vec3 side = glm::length(glm::cross(c.normal, glm::vec3(0, 1, 0))) > 1e-3f
                                               ? glm::normalize(glm::cross(c.normal, glm::vec3(0, 1, 0)))
                                               : glm::vec3(1, 0, 0);
                const glm::vec3 up = glm::normalize(glm::cross(side, c.normal));
                out.Line(tip - side * 0.02f, tip + side * 0.02f, kContact);
                out.Line(tip - up * 0.02f, tip + up * 0.02f, kContact);
            }
        }
        if (mSettings.showTerrainTriangles)
        {
            std::unordered_set<uint64_t> seen;
            auto drawTri = [&](const TerrainTriangleHit& tri)
            {
                if (out.vertices.size() + 6 > kMaxLineVertices)
                {
                    ++mLinesDropped;
                    return;
                }
                if (!seen.insert(HashTerrainTriangle(tri)).second)
                {
                    return;
                }
                const glm::vec3 offset = tri.normal * kTerrainTriNormalOffset;
                const glm::vec3 a = tri.v0 + offset;
                const glm::vec3 b = tri.v1 + offset;
                const glm::vec3 c = tri.v2 + offset;
                const glm::vec3 color = tri.isGround ? kGroundBlue : kWallRed;
                out.Line(a, b, color);
                out.Line(b, c, color);
                out.Line(c, a, color);
                ++mLastTerrainTrianglesDrawn;
            };
            for (const TerrainTriangleHit& tri : mWorld.ContactTerrainTriangles())
            {
                drawTri(tri);
            }
            for (const TerrainTriangleHit& tri : mRayTerrainTris)
            {
                drawTri(tri);
            }
        }
        if (mSettings.showStairRamps && !mStaticRamps.empty())
        {
            const glm::vec3 rampColor(0.10f, 0.95f, 0.65f);
            for (const StaticBoxDesc& ramp : mStaticRamps)
            {
                if (out.vertices.size() + 24 > kMaxLineVertices)
                {
                    ++mLinesDropped;
                    break;
                }
                CollisionShapeDesc desc;
                desc.type = CollisionShapeDesc::Type::Box;
                desc.halfExtents = ramp.halfExtents;
                CollisionShapePose pose;
                pose.position = ramp.center;
                pose.rotation = ramp.rotation;
                AppendShapeWireframe(out, desc, pose, rampColor);
            }
        }
        mTiming.drawUs = MicrosSince(t0);
    }
} // namespace RAnimation
