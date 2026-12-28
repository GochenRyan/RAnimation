#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <Collision/CollisionProfile.h>
#include <Collision/ContactEvent.h>

namespace RAnimation
{
    // A static level box (§7.2): EMotionType::Static on the STATIC (or STATIC_RAMP) object layer.
    struct StaticBoxDesc
    {
        glm::vec3 center = glm::vec3(0.0f);
        glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::vec3 halfExtents = glm::vec3(0.5f);
        bool isRamp = false; // MoveOnly invisible stair ramp: capsule sweep & movement ray hit it; Foot IK / camera / LOS ignore it
    };

    // A static triangle mesh built into Jolt's BVH (MeshShape) on the STATIC object layer.
    struct StaticMeshDesc
    {
        std::vector<glm::vec3> vertices;
        std::vector<uint32_t> indices; // triplets (i0, i1, i2), CCW front face
    };

    // Runtime terrain traversal rules shared by Jolt wall-push filtering, ground raycast, and triangle debug draw.
    struct TerrainCollisionParams
    {
        float maxSlopeAngleDeg = 45.0f; // normal.y >= cos(maxSlopeAngleDeg) -> ground (blue); else -> wall (red)
        float maxStepHeight = 0.35f;    // vertical step height (metres) the character can climb without wall pushback
    };

    // One terrain triangle touched by a character shape contact or hit by a ground raycast.
    struct TerrainTriangleHit
    {
        glm::vec3 v0 = glm::vec3(0.0f);
        glm::vec3 v1 = glm::vec3(0.0f);
        glm::vec3 v2 = glm::vec3(0.0f);
        glm::vec3 normal = glm::vec3(0.0f, 1.0f, 0.0f);
        bool isGround = true;
    };

    // Result of a solid capsule horizontal sweep + Collide-and-Slide + Step-Up query against static geometry.
    struct CapsuleSweepResult
    {
        glm::vec3 endFootPos = glm::vec3(0.0f);
        bool hitWall = false;
        glm::vec3 wallNormal = glm::vec3(0.0f); // horizontal unit normal pointing away from the blocking wall
        bool steppedUp = false;
    };

    // Detailed result of a top-down raycast or sphere-cast against static terrain geometry.
    struct TerrainRayHit
    {
        bool hit = false;
        float fraction = 1.0f;
        glm::vec3 point = glm::vec3(0.0f);
        glm::vec3 normal = glm::vec3(0.0f, 1.0f, 0.0f);
        bool hasTriangle = false;
        glm::vec3 v0 = glm::vec3(0.0f);
        glm::vec3 v1 = glm::vec3(0.0f);
        glm::vec3 v2 = glm::vec3(0.0f);
    };
    // How PhysicsSystem::Update is scheduled. Two job systems stay resident; Auto picks the thread pool only
    // once the body count reaches joltThreshold (measured with --collision-bench, see CLAUDE.md).
    struct CollisionThreadingPolicy
    {
        enum class Mode : uint8_t
        {
            Auto,
            Single,
            Pool
        };
        Mode mode = Mode::Auto;
        int joltThreads = 0;      // thread pool size; 0 = hardware_concurrency - 1
        int joltThreshold = 32;   // Auto: bodies >= threshold -> thread pool (crossover from --collision-bench, 2026-11-09)
    };

    enum class CollisionBodyKind : uint8_t
    {
        PerBone = 0,
        RootCapsule
    };

    // World-space pose of one sub shape for SetBodyPose (same order as the profile's shapes with nodeIndex >= 0).
    struct CollisionShapePose
    {
        glm::vec3 position = glm::vec3(0.0f);
        glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    };

    // Per-body depenetration from Resolve: the sum over this body's manifolds of half the penetration vector
    // (the full vector against a static body, which never moves), with the vertical component removed (the
    // floor stays the controller's business).
    struct CollisionPush
    {
        uint32_t slot = 0;
        glm::vec3 delta = glm::vec3(0.0f);
    };

    // One manifold as seen by the contact listener (debug drawing only).
    struct CollisionContactDebug
    {
        uint32_t slotA = 0, slotB = 0;
        uint8_t shapeA = 0, shapeB = 0;
        glm::vec3 point = glm::vec3(0.0f);   // world-space contact point on A
        glm::vec3 normal = glm::vec3(0.0f);  // from A towards B
        float depth = 0.0f;
    };

    struct CollisionStepTiming
    {
        double writeUs = 0.0;    // SetBodyPose total (ModifyShapes + NotifyShapeChanged)
        double updateUs = 0.0;   // PhysicsSystem::Update
        double resolveUs = 0.0;  // Resolve
        bool usedThreadPool = false;
        uint32_t manifolds = 0;  // contact manifolds reported this step (depth > 0 only)
        uint32_t bodies = 0;
    };

    // Jolt behind a pimpl: one kinematic body per slot, each a MutableCompoundShape built from a
    // CollisionProfile. Instance-agnostic so the self test and the benchmark can drive it directly;
    // CollisionSystem maps ModelInstances onto slots. No Jolt type leaks through this header.
    class CollisionWorld final
    {
    public:
        CollisionWorld();
        ~CollisionWorld();
        CollisionWorld(const CollisionWorld&) = delete;
        CollisionWorld& operator=(const CollisionWorld&) = delete;

        bool Init(uint32_t maxBodies, const CollisionThreadingPolicy& threading, std::string& outError);
        void Shutdown();
        bool IsInitialized() const;

        // Bodies are addressed by caller-chosen slots in [0, maxBodies). Shapes with nodeIndex < 0 are skipped;
        // the body keeps the remaining shapes in profile order. `scale` scales RootCapsule dimensions.
        bool AddBody(uint32_t slot, const CollisionProfile& profile, const glm::vec3& position, std::string& outError);
        bool AddBody(uint32_t slot,
                     const CollisionProfile& profile,
                     CollisionBodyKind kind,
                     const glm::vec3& position,
                     std::string& outError,
                     float scale = 1.0f);
        // Switches a live body between PerBone and RootCapsule (or rescales RootCapsule) in place
        // (same BodyID, avoids spurious Contact End/Begin).
        bool SetBodyKind(uint32_t slot,
                         const CollisionProfile& profile,
                         CollisionBodyKind kind,
                         std::string& outError,
                         float scale = 1.0f);
        CollisionBodyKind BodyKind(uint32_t slot) const;
        void RemoveBody(uint32_t slot);

        // Static level boxes (replaces the previous set). Their contact owners are kStaticOwnerBit | index.
        bool SetStaticBoxes(std::span<const StaticBoxDesc> boxes, std::string& outError);
        // Static level boxes + static triangle meshes (Jolt MeshShape BVH). Replaces all previous static bodies.
        bool SetStaticScene(std::span<const StaticBoxDesc> boxes, std::span<const StaticMeshDesc> meshes, std::string& outError);
        // Lightweight dynamic obstacle boxes (e.g. hinged DoorLeaf) updated in-place on kLayerStatic without rebuilding static meshes.
        void SyncDynamicObstacles(std::span<const StaticBoxDesc> boxes);
        uint32_t DynamicObstacleCount() const;
        uint32_t StaticCount() const;
        uint32_t StaticMeshCount() const;
        uint32_t StaticTriangleCount() const;
        double LastStaticBuildMs() const;
        // Contact records since the last call (Added / Persisted / Removed, all layers), in callback order per
        // thread. Call after Step on the main thread.
        std::vector<RawContactEvent> TakeContactEvents();
        // First static body hit by the segment (STATIC terrain/obstacle layer only, ignores invisible StairRamps).
        bool RayCastStatic(const glm::vec3& from, const glm::vec3& to, float* outFraction = nullptr) const;
        // Detailed front-face raycast against static geometry. includeRamps=false for Foot IK/camera; true for movement.
        bool RayCastTerrain(const glm::vec3& from, const glm::vec3& to, TerrainRayHit& outHit, bool includeRamps = false) const;
        // Front-face sphere sweep against static geometry (used by MidFootSphereCast Foot IK probe).
        bool SphereCastTerrain(const glm::vec3& from, const glm::vec3& to, float radius, TerrainRayHit& outHit, bool includeRamps = false) const;
        // Center raycast with 0.10 m foot-support sphere confirmation on narrow bevel/seam facets (shared by movement & tests).
        bool QueryGroundSupport(const glm::vec3& from,
                                const glm::vec3& to,
                                float maxSlopeAngleDeg,
                                TerrainRayHit& outHit,
                                bool includeRamps = true) const;
        // Solid character capsule horizontal sweep with Collide-and-Slide and grounded Step-Up against static terrain + ramps.
        void CapsuleSweepMove(const glm::vec3& startFootPos,
                              const glm::vec3& desiredDeltaXZ,
                              float radius,
                              float totalHeight,
                              float maxStepHeight,
                              float maxSlopeAngleDeg,
                              bool grounded,
                              CapsuleSweepResult& out) const;

        void SetTerrainParams(const TerrainCollisionParams& params);
        const TerrainCollisionParams& TerrainParams() const;

        // Terrain triangles contacted during the last Step().
        std::span<const TerrainTriangleHit> ContactTerrainTriangles() const;
        bool HasBody(uint32_t slot) const;
        uint32_t BodyCount() const;
        uint32_t ShapeCount(uint32_t slot) const;
        void OptimizeBroadPhase();

        // Per frame, in this order. SetBodyPose takes world-space sub-shape poses; the body itself sits at
        // bodyPosition with identity rotation, so the compound's bounds are the exact union of the shapes'.
        void SetBodyPose(uint32_t slot, const glm::vec3& bodyPosition, std::span<const CollisionShapePose> worldShapePoses);
        // Lightweight root-only update (RootCapsule full update, or pre-animation PerBone root translation).
        void SetBodyRootPosition(uint32_t slot, const glm::vec3& bodyPosition);
        void Step(float deltaTime);
        std::span<const CollisionPush> Resolve();

        // Debug / telemetry (valid until the next Step)
        bool GetBodyBounds(uint32_t slot, glm::vec3& outMin, glm::vec3& outMax) const;
        bool BroadPhaseOverlapsOthers(uint32_t slot) const;   // BroadPhaseQuery::CollideAABox against the body's bounds
        uint32_t ContactShapeMask(uint32_t slot) const;        // bit i = shape i had a manifold with depth > 0
        std::span<const CollisionContactDebug> Contacts() const;
        const CollisionStepTiming& LastTiming() const;

        CollisionThreadingPolicy& Threading();
        const CollisionThreadingPolicy& Threading() const;
        int ThreadPoolSize() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> mImpl;
    };
} // namespace RAnimation
