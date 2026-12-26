#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include <AnimGraph/TierPolicy.h>
#include <Collision/CollisionProfile.h>
#include <Collision/CollisionWorld.h>
#include <Collision/ContactEvent.h>
#include <Tools/DebugLines.h>

struct ModelAndInstanceData;

namespace RAnimation
{
    class Model;
    class ModelInstance;
    struct Pose;

    // Per-frame timing of the whole collision stage (CollisionWorld's numbers plus the pose work this
    // layer does). Microseconds; one frame.
    struct CollisionFrameTiming
    {
        double rootWriteUs = 0.0;    // Phase 1: root-only SetBodyRootPosition total
        double perBoneWriteUs = 0.0; // Phase 2: PerBone Jolt SetBodyPose total
        double poseUs = 0.0;         // Phase 2: PerBone ComputeNodeGlobals + shape poses (reads clean mCpuPose)
        double writeUs = 0.0;        // rootWriteUs + perBoneWriteUs (no cross-frame bleed)
        double updateUs = 0.0;       // PhysicsSystem::Update
        double resolveUs = 0.0;      // CollisionWorld::Resolve
        double drawUs = 0.0;         // debug line generation (0 when all toggles are off)
        bool usedThreadPool = false;
        uint32_t bodies = 0;
        uint32_t perBoneBodies = 0;
        uint32_t rootCapsuleBodies = 0;
        uint32_t noCollisionCount = 0;
        uint32_t manifolds = 0;
        uint32_t pushes = 0;
    };

    // Character-vs-character collision on top of CollisionWorld: maps ModelInstances to body slots, feeds the
    // animated joints into the compound shapes, turns manifolds into per-instance pushes and builds the debug
    // lines. Lives in Application; the renderer only sees the resulting DebugLineList.
    class CollisionSystem final
    {
    public:
        struct Settings
        {
            bool enabled = true;
            CollisionMode mode = CollisionMode::Auto; // Auto follows per-instance CollisionLevel from TierScheduler
            bool pushApart = true;             // apply Resolve() deltas to the instances (half to each side)
            bool showAABB = false;             // body bounds (white; red when the broad phase pairs it with another body)
            bool showShapes = false;           // sub-shape wireframes (white; red when the shape has a manifold) + penetration vectors
            bool showRootCapsules = false;     // root capsule wireframes for B-tier (cyan; red on contact)
            bool showTerrainTriangles = true;  // contacted / raycast-hit terrain triangles (blue = ground, red = wall)
            bool showStairRamps = false;       // MoveOnly invisible stair ramp boxes (cyan-green wireframe)
            int terrainLodIndex = 0;           // index into AvailableTerrainLods() (0 = LOD0, default original mesh)
            float maxSlopeAngleDeg = 45.0f;    // max walkable slope angle in degrees (ground vs wall threshold)
            float maxStepHeight = 0.35f;       // max stair/step height in metres the character can step up
            float lineBudgetFraction = 1.0f;   // unused today; reserved for LOD of the wireframes
        };

        bool Init(uint32_t maxBodies, const CollisionThreadingPolicy& threading, std::string& outError);
        void Shutdown();
        bool IsInitialized() const { return mWorld.IsInitialized(); }

        // Two-phase frame flow (decision 1A):
        //   Phase 1 (before AnimationSystem::Update): Sync -> UpdateRootBodies -> Step -> Resolve -> apply root pushes
        //   Phase 2 (after  AnimationSystem::Update): UpdatePerBoneBodies -> BuildDebugLines
        // UpdateBodies() updates both RootCapsule and PerBone bodies in one call (used by --collision-bench).
        void Sync(ModelAndInstanceData& scene);
        void UpdateRootBodies(ModelAndInstanceData& scene);
        // Updates a body's Jolt position and cached debug pose immediately after push.delta is applied.
        void SyncPushedInstance(ModelInstance* instance, const glm::vec3& appliedDelta);
        void UpdatePerBoneBodies(ModelAndInstanceData& scene);
        void UpdateBodies(ModelAndInstanceData& scene);
        void Step(float deltaTime);
        // Pushes already mapped to instances (CollisionPush::slot is the body slot; use InstanceForSlot).
        std::span<const CollisionPush> Resolve();
        ModelInstance* InstanceForSlot(uint32_t slot) const;
        // World-space bounds of the instance's body after UpdateBodies (false when the instance has no body).
        bool GetInstanceBounds(ModelInstance* instance, glm::vec3& outMin, glm::vec3& outMax) const;

        // Clears and refills `out` according to Settings::showAABB / showShapes.
        void BuildDebugLines(DebugLineList& out);

        // ---- behaviour support (§7.2, §7.3) ----
        // Static level colliders -> static boxes; rebuilt only when the layers change.
        void SyncStatics(const ModelAndInstanceData& scene);
        // Dynamic obstacle boxes (e.g. articulated hinged DoorLeaf) updated in-place in Jolt.
        void SyncDynamicObstacles(std::span<const StaticBoxDesc> boxes);
        // Merged Begin / End events of the last Step (after Resolve); valid until the next Step, i.e. the
        // perception stage of the next frame reads them (one frame late on purpose).
        std::span<const ContactEvent> ContactEvents() const { return mEvents; }
        // Line of sight: true when a static body lies on the segment.
        bool LineBlocked(const glm::vec3& from, const glm::vec3& to) const { return mWorld.RayCastStatic(from, to); }
        // Top-down terrain raycast; includeRamps=false for Foot IK/camera, true for character movement.
        bool RayCastTerrain(const glm::vec3& from,
                            const glm::vec3& to,
                            TerrainRayHit& outHit,
                            bool recordForDebug = true,
                            bool includeRamps = false);
        // Front-face sphere sweep against static terrain (used by MidFootSphereCast Foot IK probe).
        bool SphereCastTerrain(const glm::vec3& from,
                               const glm::vec3& to,
                               float radius,
                               TerrainRayHit& outHit,
                               bool includeRamps = false) const;
        // Center raycast with 0.10 m foot-support sphere confirmation for character locomotion ground probing.
        bool QueryGroundSupport(const glm::vec3& from,
                                const glm::vec3& to,
                                TerrainRayHit& outHit,
                                bool recordForDebug = true,
                                bool includeRamps = true);
        // Solid character capsule horizontal sweep with Collide-and-Slide and grounded Step-Up.
        void CapsuleSweepMove(const glm::vec3& startFootPos,
                              const glm::vec3& desiredDeltaXZ,
                              float radius,
                              float totalHeight,
                              float maxStepHeight,
                              float maxSlopeAngleDeg,
                              bool grounded,
                              CapsuleSweepResult& out) const;
        void ClearRayTerrainHits() { mRayTerrainTris.clear(); }

        uint32_t StaticBodyCount() const { return mWorld.StaticCount(); }
        uint32_t StaticMeshCount() const { return mWorld.StaticMeshCount(); }
        uint32_t StaticRampCount() const { return static_cast<uint32_t>(mStaticRamps.size()); }
        uint32_t StaticTriangleCount() const { return mWorld.StaticTriangleCount(); }
        double LastStaticBuildMs() const { return mWorld.LastStaticBuildMs(); }
        bool HasTerrainMeshes() const { return mWorld.StaticMeshCount() > 0; }
        const std::vector<std::string>& AvailableTerrainLods() const { return mAvailableLods; }
        uint32_t DebugTerrainTriangleCount() const { return mLastTerrainTrianglesDrawn; }
        size_t TouchingPairs() const { return mMerger.TouchingOwnerPairs(); }

        Settings& GetSettings() { return mSettings; }
        const Settings& GetSettings() const { return mSettings; }
        CollisionWorld& World() { return mWorld; }
        const CollisionWorld& World() const { return mWorld; }
        const CollisionFrameTiming& LastTiming() const { return mTiming; }
        uint32_t BodyCount() const { return mWorld.BodyCount(); }
        uint32_t LinesDropped() const { return mLinesDropped; }

        // Status text per model ("18 shapes" / "no profile" / an error), for the UI.
        const std::map<const Model*, std::string>& ModelStatus() const { return mModelStatus; }

        // Exposed for the benchmark: how many microseconds the last UpdateBodies spent on CPU poses.
        static constexpr uint32_t kMaxLineVertices = 1u << 17;

    private:
        struct ModelEntry
        {
            std::shared_ptr<CollisionProfile> profile; // null when the model has no usable profile
            std::string status;
        };
        struct InstanceEntry
        {
            uint32_t slot = 0;
            CollisionBodyKind kind = CollisionBodyKind::PerBone;
            std::shared_ptr<Model> model;
            const ModelEntry* modelEntry = nullptr;
            std::vector<CollisionShapePose> worldPoses;    // last frame's shape poses (debug drawing)
            std::vector<const CollisionShapeDesc*> shapes; // profile shapes with nodeIndex >= 0, body order
            CollisionShapeDesc rootCapsuleDesc{};          // whole-body capsule geometry for debug wireframe
            CollisionShapePose rootCapsulePose{};          // last frame's world pose of the root capsule
            float rootCapsuleScale = 1.0f;                 // scale baked into the active Jolt RootCapsule shape
            uint32_t frameSeen = 0;
        };

        const ModelEntry& EnsureModel(const std::shared_ptr<Model>& model);
        void PosePerBoneEntry(ModelInstance* instance, InstanceEntry& entry, const Pose& pose, double& outPoseUs, double& outWriteUs);
        void InitPerBoneEntryPose(ModelInstance* instance, InstanceEntry& entry);
        ContactOwnerInfo OwnerInfo(uint32_t owner) const;
        void RemoveInstanceBody(uint32_t slot);
        void AppendShapeWireframe(DebugLineList& out, const CollisionShapeDesc& shape, const CollisionShapePose& pose, const glm::vec3& color);

        CollisionWorld mWorld;
        Settings mSettings;
        CollisionFrameTiming mTiming;
        std::map<const Model*, ModelEntry> mModels;
        std::map<ModelInstance*, InstanceEntry> mInstances;
        std::vector<ModelInstance*> mSlotToInstance;
        std::vector<uint32_t> mFreeSlots;
        std::vector<glm::mat4> mScratchGlobals;
        std::vector<CollisionShapePose> mScratchPoses;
        std::map<const Model*, std::string> mModelStatus;
        uint32_t mFrame = 0;
        uint32_t mLinesDropped = 0;

        ContactMerger mMerger;
        std::vector<ContactEvent> mEvents;
        std::vector<ContactEvent> mPendingEvents; // Ends from body removals, delivered with the next Step
        std::vector<StaticColliderTag> mStaticTags; // by static index
        std::vector<StaticBoxDesc> mStaticRamps;    // MoveOnly stair ramp boxes for debug wireframe rendering
        std::string mStaticsSignature;
        std::string mLodPathsSignature;
        std::vector<std::string> mAvailableLods;
        std::vector<TerrainTriangleHit> mRayTerrainTris;
        uint32_t mLastTerrainTrianglesDrawn = 0;
    };
} // namespace RAnimation
