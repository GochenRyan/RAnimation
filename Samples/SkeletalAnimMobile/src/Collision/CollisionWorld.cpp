#include <Collision/CollisionWorld.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <thread>
#include <unordered_map>

#include <fmt/format.h>

// Jolt.h must come first; everything else follows the library's own include order.
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>

namespace RAnimation
{
    namespace
    {
        // Process-wide Jolt bootstrap (allocator, factory, type registry), shared by every world.
        int gJoltUsers = 0;
        std::mutex gJoltBootstrapMutex;

        void JoltTrace(const char* fmtStr, ...)
        {
            va_list list;
            va_start(list, fmtStr);
            char buffer[1024];
            std::vsnprintf(buffer, sizeof(buffer), fmtStr, list);
            va_end(list);
            fmt::print("Jolt: {}\n", buffer);
        }

#ifdef JPH_ENABLE_ASSERTS
        bool JoltAssertFailed(const char* expression, const char* message, const char* file, JPH::uint line)
        {
            fmt::print(stderr, "Jolt assert {}:{}: ({}) {}\n", file, line, expression, message ? message : "");
            return true; // break
        }
#endif

        void AcquireJolt()
        {
            std::lock_guard<std::mutex> lock(gJoltBootstrapMutex);
            if (gJoltUsers++ == 0)
            {
                JPH::RegisterDefaultAllocator();
                JPH::Trace = JoltTrace;
                JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = JoltAssertFailed;)
                JPH::Factory::sInstance = new JPH::Factory();
                JPH::RegisterTypes();
            }
        }

        void ReleaseJolt()
        {
            std::lock_guard<std::mutex> lock(gJoltBootstrapMutex);
            if (--gJoltUsers == 0)
            {
                JPH::UnregisterTypes();
                delete JPH::Factory::sInstance;
                JPH::Factory::sInstance = nullptr;
            }
        }

        inline JPH::Vec3 ToJph(const glm::vec3& v) { return JPH::Vec3(v.x, v.y, v.z); }
        inline JPH::Quat ToJph(const glm::quat& q) { return JPH::Quat(q.x, q.y, q.z, q.w); }
        inline glm::vec3 ToGlm(JPH::Vec3Arg v) { return glm::vec3(v.GetX(), v.GetY(), v.GetZ()); }

        constexpr JPH::ObjectLayer kLayerCharacter = 0;
        constexpr JPH::ObjectLayer kLayerStatic = 1;
        constexpr JPH::ObjectLayer kLayerStaticRamp = 2;
        const JPH::BroadPhaseLayer kBpMoving(0);
        const JPH::BroadPhaseLayer kBpNonMoving(1);

        struct StaticChannelFilter final : public JPH::ObjectLayerFilter
        {
            bool includeRamps = false;
            explicit StaticChannelFilter(bool ramps) : includeRamps(ramps) {}
            bool ShouldCollide(JPH::ObjectLayer inLayer) const override
            {
                return inLayer == kLayerStatic || (includeRamps && inLayer == kLayerStaticRamp);
            }
        };
        constexpr uint32_t kMaxStaticBodies = 2048;
        constexpr uint32_t kMaxDebugContacts = 4096;
        constexpr uint32_t kMaxDebugTerrainTris = 4096;
        constexpr uint32_t kMaxShapesPerBody = 32; // ContactShapeMask is a uint32 bit set

        inline double MicrosSince(std::chrono::steady_clock::time_point t0)
        {
            return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        }

        inline void AtomicMaxFloat(std::atomic<float>& dst, float value)
        {
            float cur = dst.load(std::memory_order_relaxed);
            while (value > cur && !dst.compare_exchange_weak(cur, value, std::memory_order_relaxed))
            {
            }
        }

        inline void AtomicMinFloat(std::atomic<float>& dst, float value)
        {
            float cur = dst.load(std::memory_order_relaxed);
            while (value < cur && !dst.compare_exchange_weak(cur, value, std::memory_order_relaxed))
            {
            }
        }
    } // namespace

    struct CollisionWorld::Impl final : public JPH::ContactListener
    {
        struct Slot
        {
            bool used = false;
            JPH::BodyID body;
            CollisionBodyKind kind = CollisionBodyKind::PerBone;
            float rootCapsuleScale = 1.0f;
            uint32_t shapeCount = 0;
            uint32_t limbWallIgnoreMask = 0; // PerBone arm/foot extremities never shove the character root off static walls
            std::vector<CollisionShapeDesc::Type> shapeTypes; // for debugging / telemetry
        };

        // Written from the contact callbacks (any worker thread), read on the main thread after Update.
        struct Accumulator
        {
            std::atomic<float> dx{0.0f}, dy{0.0f}, dz{0.0f};
            // Max-per-direction wall pushes from static terrain MeshShapes (avoids multiplying depenetration
            // when several bone sub-shapes touch the same wall simultaneously).
            std::atomic<float> wallPosX{0.0f}, wallNegX{0.0f};
            std::atomic<float> wallPosZ{0.0f}, wallNegZ{0.0f};
            std::atomic<uint32_t> shapeMask{0};
            void Reset()
            {
                dx.store(0.0f, std::memory_order_relaxed);
                dy.store(0.0f, std::memory_order_relaxed);
                dz.store(0.0f, std::memory_order_relaxed);
                wallPosX.store(0.0f, std::memory_order_relaxed);
                wallNegX.store(0.0f, std::memory_order_relaxed);
                wallPosZ.store(0.0f, std::memory_order_relaxed);
                wallNegZ.store(0.0f, std::memory_order_relaxed);
                shapeMask.store(0, std::memory_order_relaxed);
            }
            void Add(const glm::vec3& v, uint32_t shapeBit)
            {
                dx.fetch_add(v.x, std::memory_order_relaxed);
                dy.fetch_add(v.y, std::memory_order_relaxed);
                dz.fetch_add(v.z, std::memory_order_relaxed);
                shapeMask.fetch_or(shapeBit, std::memory_order_relaxed);
            }
            void AddWallPush(const glm::vec3& v, uint32_t shapeBit)
            {
                if (v.x > 0.0f)
                {
                    AtomicMaxFloat(wallPosX, v.x);
                }
                else if (v.x < 0.0f)
                {
                    AtomicMinFloat(wallNegX, v.x);
                }
                if (v.z > 0.0f)
                {
                    AtomicMaxFloat(wallPosZ, v.z);
                }
                else if (v.z < 0.0f)
                {
                    AtomicMinFloat(wallNegZ, v.z);
                }
                shapeMask.fetch_or(shapeBit, std::memory_order_relaxed);
            }
        };

        bool initialized = false;
        CollisionThreadingPolicy threading;
        TerrainCollisionParams terrainParams;
        int poolThreads = 0;

        std::unique_ptr<JPH::TempAllocatorImpl> tempAllocator;
        std::unique_ptr<JPH::JobSystemSingleThreaded> jobsSingle;
        std::unique_ptr<JPH::JobSystemThreadPool> jobsPool;
        std::unique_ptr<JPH::BroadPhaseLayerInterfaceTable> bpLayers;
        std::unique_ptr<JPH::ObjectLayerPairFilterTable> objectPairFilter;
        std::unique_ptr<JPH::ObjectVsBroadPhaseLayerFilterTable> objectVsBpFilter;
        std::unique_ptr<JPH::PhysicsSystem> physics;

        std::vector<Slot> slots;
        std::vector<Accumulator> accum; // one per slot
        uint32_t bodyCount = 0;

        std::mutex contactMutex;
        std::vector<CollisionContactDebug> contacts;
        std::vector<TerrainTriangleHit> contactTerrainTris;

        // static level boxes & terrain meshes, and BodyID -> owner (slot or kStaticOwnerBit | index) for the
        // contact records. The map changes on the main thread only, never during Update, so the callbacks read
        // it without a lock.
        std::vector<JPH::BodyID> statics;
        std::vector<bool> staticIsMesh;
        std::vector<JPH::BodyID> dynamicObstacles;
        std::vector<glm::vec3> dynamicObstacleHalfExtents;
        std::vector<glm::vec3> dynamicObstacleCenters;
        std::vector<glm::quat> dynamicObstacleRots;
        uint32_t staticMeshCount = 0;
        uint32_t staticTriangleCount = 0;
        double lastStaticBuildMs = 0.0;
        std::unordered_map<uint32_t, uint32_t> ownerByBody;
        std::mutex eventMutex;
        std::vector<RawContactEvent> rawEvents;
        std::atomic<uint32_t> manifoldCount{0};

        std::vector<CollisionPush> pushes;
        CollisionStepTiming timing;

        // Scratch for SetBodyPose
        std::vector<JPH::Vec3> scratchPositions;
        std::vector<JPH::Quat> scratchRotations;

        ~Impl() override { ShutdownImpl(); }

        bool InitImpl(uint32_t maxBodies, const CollisionThreadingPolicy& policy, std::string& outError)
        {
            if (initialized)
            {
                outError = "CollisionWorld already initialized";
                return false;
            }
            if (maxBodies == 0)
            {
                outError = "maxBodies must be > 0";
                return false;
            }
            AcquireJolt();
            threading = policy;

            const int hw = static_cast<int>(std::thread::hardware_concurrency());
            poolThreads = policy.joltThreads > 0 ? policy.joltThreads : std::max(1, hw - 1);

            // PhysicsSystem::Update carves maxContactConstraints * ~1 KB out of the temp allocator every step
            // (ContactConstraintManager::PrepareConstraintBuffer), and the allocator returns null instead of
            // growing. Size both together: kinematic bodies never get a constraint solved, the budget only has to
            // cover the manifolds reported per step (18 shapes a side, a handful of neighbours).
            const JPH::uint maxBodyPairs = std::min<JPH::uint>(std::max<JPH::uint>(1024, maxBodies * 16), 65536);
            const JPH::uint maxContactConstraints = std::min<JPH::uint>(std::max<JPH::uint>(1024, maxBodies * 8), 16384);
            const size_t tempBytes = static_cast<size_t>(maxContactConstraints) * 2048 + 8 * 1024 * 1024;
            tempAllocator = std::make_unique<JPH::TempAllocatorImpl>(static_cast<JPH::uint>(tempBytes));
            jobsSingle = std::make_unique<JPH::JobSystemSingleThreaded>(JPH::cMaxPhysicsJobs);
            jobsPool = std::make_unique<JPH::JobSystemThreadPool>(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, poolThreads);

            // Three object layers (characters, static terrain/obstacles, static MoveOnly stair ramps) on two broad-phase
            // layers (MOVING / NON_MOVING): character-character and character-static collide in Step(); static ramps are
            // queried explicitly by capsule sweep & movement ground probes (ignored by Foot IK, camera, LOS, and PerBone contacts).
            bpLayers = std::make_unique<JPH::BroadPhaseLayerInterfaceTable>(3, 2);
            bpLayers->MapObjectToBroadPhaseLayer(kLayerCharacter, kBpMoving);
            bpLayers->MapObjectToBroadPhaseLayer(kLayerStatic, kBpNonMoving);
            bpLayers->MapObjectToBroadPhaseLayer(kLayerStaticRamp, kBpNonMoving);
            objectPairFilter = std::make_unique<JPH::ObjectLayerPairFilterTable>(3);
            objectPairFilter->EnableCollision(kLayerCharacter, kLayerCharacter);
            objectPairFilter->EnableCollision(kLayerCharacter, kLayerStatic);
            objectVsBpFilter = std::make_unique<JPH::ObjectVsBroadPhaseLayerFilterTable>(*bpLayers, 2, *objectPairFilter, 3);

            physics = std::make_unique<JPH::PhysicsSystem>();
            physics->Init(maxBodies + kMaxStaticBodies, 0, maxBodyPairs, maxContactConstraints, *bpLayers, *objectVsBpFilter, *objectPairFilter);
            physics->SetGravity(JPH::Vec3::sZero());
            physics->SetContactListener(this);

            slots.assign(maxBodies, Slot{});
            accum = std::vector<Accumulator>(maxBodies);
            contacts.reserve(256);
            initialized = true;
            return true;
        }

        void ShutdownImpl()
        {
            if (!initialized)
            {
                return;
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            for (Slot& s : slots)
            {
                if (s.used)
                {
                    bi.RemoveBody(s.body);
                    bi.DestroyBody(s.body);
                    s = Slot{};
                }
            }
            ClearStatics();
            ClearDynamicObstacles();
            ownerByBody.clear();
            rawEvents.clear();
            bodyCount = 0;
            physics.reset();
            objectVsBpFilter.reset();
            objectPairFilter.reset();
            bpLayers.reset();
            jobsPool.reset();
            jobsSingle.reset();
            tempAllocator.reset();
            initialized = false;
            ReleaseJolt();
        }

        static JPH::RefConst<JPH::Shape> MakeShape(const CollisionShapeDesc& d)
        {
            switch (d.type)
            {
                case CollisionShapeDesc::Type::Capsule:
                    // Jolt asserts a strictly positive cylinder half height.
                    return new JPH::CapsuleShape(std::max(d.halfHeight, 1e-3f), d.radius);
                case CollisionShapeDesc::Type::Sphere:
                    return new JPH::SphereShape(d.radius);
                case CollisionShapeDesc::Type::Box:
                {
                    const float minExtent = std::min({d.halfExtents.x, d.halfExtents.y, d.halfExtents.z});
                    const float convexRadius = std::min(JPH::cDefaultConvexRadius, 0.5f * minExtent);
                    return new JPH::BoxShape(ToJph(d.halfExtents), convexRadius);
                }
            }
            return nullptr;
        }

        static bool IsExtremityWallIgnoreBone(std::string_view boneName)
        {
            std::string lower;
            lower.reserve(boneName.size());
            for (char c : boneName)
            {
                lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
            }
            return lower.find("hand") != std::string::npos ||
                   lower.find("lowerarm") != std::string::npos ||
                   lower.find("forearm") != std::string::npos ||
                   lower.find("upperarm") != std::string::npos ||
                   lower.find("foot") != std::string::npos ||
                   lower.find("ball") != std::string::npos ||
                   lower.find("toe") != std::string::npos;
        }

        static JPH::ShapeSettings::ShapeResult BuildCompoundShape(const CollisionProfile& profile,
                                                                  std::vector<CollisionShapeDesc::Type>& outTypes,
                                                                  uint32_t& outLimbWallIgnoreMask,
                                                                  std::string& outError)
        {
            JPH::MutableCompoundShapeSettings settings;
            outTypes.clear();
            outLimbWallIgnoreMask = 0;
            for (const CollisionShapeDesc& d : profile.shapes)
            {
                if (d.nodeIndex < 0)
                {
                    continue;
                }
                if (outTypes.size() >= kMaxShapesPerBody)
                {
                    outError = fmt::format("'{}': more than {} shapes per body", profile.path, kMaxShapesPerBody);
                    return JPH::ShapeSettings::ShapeResult();
                }
                const uint32_t idx = static_cast<uint32_t>(outTypes.size());
                if (idx < 32 && IsExtremityWallIgnoreBone(d.bone))
                {
                    outLimbWallIgnoreMask |= (1u << idx);
                }
                settings.AddShape(ToJph(d.center), ToJph(d.rotation), MakeShape(d).GetPtr());
                outTypes.push_back(d.type);
            }
            if (outTypes.empty())
            {
                outError = fmt::format("'{}': no resolvable shapes", profile.path);
                return JPH::ShapeSettings::ShapeResult();
            }
            JPH::ShapeSettings::ShapeResult result = settings.Create();
            if (result.HasError())
            {
                outError = fmt::format("'{}': compound shape: {}", profile.path, result.GetError().c_str());
            }
            return result;
        }

        static JPH::ShapeSettings::ShapeResult BuildRootCapsuleShape(const CollisionProfile& profile,
                                                                     float scale,
                                                                     std::vector<CollisionShapeDesc::Type>& outTypes,
                                                                     std::string& outError)
        {
            const float safeScale = std::max(0.05f, scale);
            const float baseHh = (profile.hasWholeBody && profile.wholeBodyHalfHeight > 1e-3f) ? profile.wholeBodyHalfHeight : 0.55f;
            const float baseR = (profile.hasWholeBody && profile.wholeBodyRadius > 1e-3f) ? profile.wholeBodyRadius : 0.30f;
            const float hh = baseHh * safeScale;
            const float r = baseR * safeScale;
            // Offset upward by (halfHeight + radius) so body world position stays at feet origin (y = 0)
            // and charFootY step-up checks remain accurate.
            JPH::RefConst<JPH::Shape> capsule = new JPH::CapsuleShape(hh, r);
            JPH::RotatedTranslatedShapeSettings rtSettings(JPH::Vec3(0.0f, hh + r, 0.0f), JPH::Quat::sIdentity(), capsule);
            JPH::ShapeSettings::ShapeResult result = rtSettings.Create();
            if (result.HasError())
            {
                outError = fmt::format("'{}': root capsule shape: {}", profile.path, result.GetError().c_str());
                return result;
            }
            outTypes = {CollisionShapeDesc::Type::Capsule};
            return result;
        }

        bool AddBodyImpl(uint32_t slot,
                         const CollisionProfile& profile,
                         CollisionBodyKind kind,
                         const glm::vec3& position,
                         float scale,
                         std::string& outError)
        {
            if (!initialized || slot >= slots.size())
            {
                outError = fmt::format("slot {} out of range (max {})", slot, slots.size());
                return false;
            }
            if (slots[slot].used)
            {
                outError = fmt::format("slot {} already has a body", slot);
                return false;
            }

            const float safeScale = std::max(0.05f, scale);
            std::vector<CollisionShapeDesc::Type> types;
            uint32_t limbIgnoreMask = 0;
            JPH::ShapeSettings::ShapeResult result =
                    kind == CollisionBodyKind::RootCapsule
                            ? BuildRootCapsuleShape(profile, safeScale, types, outError)
                            : BuildCompoundShape(profile, types, limbIgnoreMask, outError);
            if (!result.IsValid() || result.HasError())
            {
                return false;
            }

            JPH::BodyCreationSettings bcs(result.Get(), ToJph(position), JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, kLayerCharacter);
            bcs.mCollideKinematicVsNonDynamic = true; // kinematic vs kinematic contacts are off by default
            bcs.mAllowSleeping = false;               // a still pose must not drop out of the active set
            bcs.mUserData = slot;
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            JPH::Body* body = bi.CreateBody(bcs);
            if (body == nullptr)
            {
                outError = "Jolt could not create a body (max bodies reached?)";
                return false;
            }
            bi.AddBody(body->GetID(), JPH::EActivation::Activate);
            ownerByBody[body->GetID().GetIndexAndSequenceNumber()] = slot;

            Slot& s = slots[slot];
            s.used = true;
            s.body = body->GetID();
            s.kind = kind;
            s.rootCapsuleScale = safeScale;
            s.shapeCount = static_cast<uint32_t>(types.size());
            s.limbWallIgnoreMask = limbIgnoreMask;
            s.shapeTypes = std::move(types);
            accum[slot].Reset();
            ++bodyCount;
            return true;
        }

        bool SetBodyKindImpl(uint32_t slot,
                             const CollisionProfile& profile,
                             CollisionBodyKind kind,
                             float scale,
                             std::string& outError)
        {
            if (!initialized || slot >= slots.size() || !slots[slot].used)
            {
                outError = fmt::format("slot {} has no active body", slot);
                return false;
            }
            const float safeScale = std::max(0.05f, scale);
            Slot& s = slots[slot];
            if (s.kind == kind &&
                (kind != CollisionBodyKind::RootCapsule || std::abs(s.rootCapsuleScale - safeScale) <= 1e-4f))
            {
                return true;
            }
            std::vector<CollisionShapeDesc::Type> types;
            uint32_t limbIgnoreMask = 0;
            JPH::ShapeSettings::ShapeResult result =
                    kind == CollisionBodyKind::RootCapsule
                            ? BuildRootCapsuleShape(profile, safeScale, types, outError)
                            : BuildCompoundShape(profile, types, limbIgnoreMask, outError);
            if (!result.IsValid() || result.HasError())
            {
                return false;
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            bi.SetShape(s.body, result.Get(), false, JPH::EActivation::Activate);
            s.kind = kind;
            s.rootCapsuleScale = safeScale;
            s.shapeCount = static_cast<uint32_t>(types.size());
            s.limbWallIgnoreMask = limbIgnoreMask;
            s.shapeTypes = std::move(types);
            return true;
        }

        void SetBodyRootPositionImpl(uint32_t slot, const glm::vec3& bodyPosition)
        {
            if (!initialized || slot >= slots.size() || !slots[slot].used)
            {
                return;
            }
            const auto t0 = std::chrono::steady_clock::now();
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            bi.SetPositionAndRotation(slots[slot].body, ToJph(bodyPosition), JPH::Quat::sIdentity(), JPH::EActivation::Activate);
            timing.writeUs += MicrosSince(t0);
        }

        void RemoveBodyImpl(uint32_t slot)
        {
            if (!initialized || slot >= slots.size() || !slots[slot].used)
            {
                return;
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            ownerByBody.erase(slots[slot].body.GetIndexAndSequenceNumber());
            bi.RemoveBody(slots[slot].body);
            bi.DestroyBody(slots[slot].body);
            slots[slot] = Slot{};
            accum[slot].Reset();
            --bodyCount;
        }

        void SetBodyPoseImpl(uint32_t slot, const glm::vec3& bodyPosition, std::span<const CollisionShapePose> poses)
        {
            if (!initialized || slot >= slots.size() || !slots[slot].used)
            {
                return;
            }
            Slot& s = slots[slot];
            if (s.kind != CollisionBodyKind::PerBone)
            {
                SetBodyRootPositionImpl(slot, bodyPosition);
                return;
            }
            const auto t0 = std::chrono::steady_clock::now();
            const uint32_t n = std::min<uint32_t>(s.shapeCount, static_cast<uint32_t>(poses.size()));
            scratchPositions.resize(n);
            scratchRotations.resize(n);
            for (uint32_t i = 0; i < n; ++i)
            {
                scratchPositions[i] = ToJph(poses[i].position - bodyPosition);
                scratchRotations[i] = ToJph(glm::normalize(poses[i].rotation));
            }

            JPH::Vec3 previousCom = JPH::Vec3::sZero();
            {
                // ModifyShapes is not thread safe: hold the write lock for exactly this call, release it before
                // touching the (locking) BodyInterface again.
                JPH::BodyLockWrite lock(physics->GetBodyLockInterface(), s.body);
                if (!lock.Succeeded())
                {
                    return;
                }
                JPH::Body& body = lock.GetBody();
                auto* compound = static_cast<JPH::MutableCompoundShape*>(const_cast<JPH::Shape*>(body.GetShape()));
                previousCom = compound->GetCenterOfMass();
                if (n > 0)
                {
                    compound->ModifyShapes(0, n, scratchPositions.data(), scratchRotations.data());
                }
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            bi.SetPositionAndRotation(s.body, ToJph(bodyPosition), JPH::Quat::sIdentity(), JPH::EActivation::Activate);
            bi.NotifyShapeChanged(s.body, previousCom, false, JPH::EActivation::Activate);
            timing.writeUs += MicrosSince(t0);
        }

        void StepImpl(float deltaTime)
        {
            if (!initialized)
            {
                return;
            }
            for (Accumulator& a : accum)
            {
                a.Reset();
            }
            {
                std::lock_guard<std::mutex> lock(contactMutex);
                contacts.clear();
                contactTerrainTris.clear();
            }
            manifoldCount.store(0, std::memory_order_relaxed);

            bool usePool = false;
            switch (threading.mode)
            {
                case CollisionThreadingPolicy::Mode::Single: usePool = false; break;
                case CollisionThreadingPolicy::Mode::Pool: usePool = true; break;
                case CollisionThreadingPolicy::Mode::Auto:
                    usePool = static_cast<int>(bodyCount) >= std::max(1, threading.joltThreshold);
                    break;
            }
            JPH::JobSystem* jobs = usePool ? static_cast<JPH::JobSystem*>(jobsPool.get()) : static_cast<JPH::JobSystem*>(jobsSingle.get());

            const auto t0 = std::chrono::steady_clock::now();
            physics->Update(std::max(deltaTime, 1.0f / 240.0f), 1, tempAllocator.get(), jobs);
            timing.updateUs = MicrosSince(t0);
            timing.usedThreadPool = usePool;
            timing.bodies = bodyCount;
            timing.manifolds = manifoldCount.load(std::memory_order_relaxed);
        }

        std::span<const CollisionPush> ResolveImpl()
        {
            const auto t0 = std::chrono::steady_clock::now();
            pushes.clear();
            for (uint32_t slot = 0; slot < slots.size(); ++slot)
            {
                if (!slots[slot].used)
                {
                    continue;
                }
                const Accumulator& a = accum[slot];
                if (a.shapeMask.load(std::memory_order_relaxed) == 0)
                {
                    continue;
                }
                glm::vec3 delta(a.dx.load(std::memory_order_relaxed) +
                                        a.wallPosX.load(std::memory_order_relaxed) +
                                        a.wallNegX.load(std::memory_order_relaxed),
                                0.0f,
                                a.dz.load(std::memory_order_relaxed) +
                                        a.wallPosZ.load(std::memory_order_relaxed) +
                                        a.wallNegZ.load(std::memory_order_relaxed));
                if (glm::dot(delta, delta) > 0.0f)
                {
                    pushes.push_back({slot, delta});
                }
            }
            timing.resolveUs = MicrosSince(t0);
            // writeUs accumulated across this frame's SetBodyPose calls; publish the frame and restart it.
            lastTiming = timing;
            timing.writeUs = 0.0;
            return pushes;
        }
        CollisionStepTiming lastTiming;

        void ClearStatics()
        {
            if (!physics)
            {
                return;
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            for (const JPH::BodyID& id : statics)
            {
                ownerByBody.erase(id.GetIndexAndSequenceNumber());
                bi.RemoveBody(id);
                bi.DestroyBody(id);
            }
            statics.clear();
            staticIsMesh.clear();
            staticMeshCount = 0;
            staticTriangleCount = 0;
            lastStaticBuildMs = 0.0;
        }

        void ClearDynamicObstacles()
        {
            if (!initialized || dynamicObstacles.empty())
            {
                return;
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            for (const JPH::BodyID id : dynamicObstacles)
            {
                ownerByBody.erase(id.GetIndexAndSequenceNumber());
                bi.RemoveBody(id);
                bi.DestroyBody(id);
            }
            dynamicObstacles.clear();
            dynamicObstacleHalfExtents.clear();
            dynamicObstacleCenters.clear();
            dynamicObstacleRots.clear();
        }

        void SyncDynamicObstaclesImpl(std::span<const StaticBoxDesc> boxes)
        {
            if (!initialized)
            {
                return;
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            bool needRebuild = (boxes.size() != dynamicObstacles.size());
            if (!needRebuild)
            {
                for (size_t i = 0; i < boxes.size(); ++i)
                {
                    const glm::vec3 half = glm::max(boxes[i].halfExtents, glm::vec3(0.01f));
                    if (glm::length(half - dynamicObstacleHalfExtents[i]) > 1e-4f)
                    {
                        needRebuild = true;
                        break;
                    }
                }
            }
            if (needRebuild)
            {
                ClearDynamicObstacles();
                constexpr uint32_t kDynamicObstacleBit = 0x20000000u;
                for (size_t i = 0; i < boxes.size(); ++i)
                {
                    const StaticBoxDesc& b = boxes[i];
                    const glm::vec3 half = glm::max(b.halfExtents, glm::vec3(0.01f));
                    const glm::quat rot = glm::normalize(b.rotation);
                    const float convexRadius = std::min(JPH::cDefaultConvexRadius, 0.5f * std::min({half.x, half.y, half.z}));
                    JPH::BodyCreationSettings bcs(
                            new JPH::BoxShape(ToJph(half), convexRadius),
                            ToJph(b.center),
                            ToJph(rot),
                            JPH::EMotionType::Static,
                            kLayerStatic);
                    const uint32_t owner = kStaticOwnerBit | kDynamicObstacleBit | static_cast<uint32_t>(i);
                    bcs.mUserData = owner;
                    JPH::Body* body = bi.CreateBody(bcs);
                    if (body == nullptr)
                    {
                        continue;
                    }
                    bi.AddBody(body->GetID(), JPH::EActivation::DontActivate);
                    dynamicObstacles.push_back(body->GetID());
                    dynamicObstacleHalfExtents.push_back(half);
                    dynamicObstacleCenters.push_back(b.center);
                    dynamicObstacleRots.push_back(rot);
                    ownerByBody[body->GetID().GetIndexAndSequenceNumber()] = owner;
                }
                return;
            }

            // Fast in-place pose update (only touches Jolt when the door actually moved).
            for (size_t i = 0; i < boxes.size(); ++i)
            {
                const glm::vec3 c = boxes[i].center;
                const glm::quat r = glm::normalize(boxes[i].rotation);
                if (glm::length(c - dynamicObstacleCenters[i]) > 1e-5f ||
                    std::fabs(glm::dot(r, dynamicObstacleRots[i])) < 1.0f - 1e-6f)
                {
                    bi.SetPositionAndRotation(dynamicObstacles[i], ToJph(c), ToJph(r), JPH::EActivation::DontActivate);
                    dynamicObstacleCenters[i] = c;
                    dynamicObstacleRots[i] = r;
                }
            }
        }

        bool SetStaticSceneImpl(std::span<const StaticBoxDesc> boxes, std::span<const StaticMeshDesc> meshes, std::string& outError)
        {
            if (!initialized)
            {
                outError = "CollisionWorld is not initialized";
                return false;
            }
            const auto t0 = std::chrono::steady_clock::now();
            ClearStatics();
            if (boxes.size() + meshes.size() > kMaxStaticBodies)
            {
                outError = fmt::format("{} static bodies (max {})", boxes.size() + meshes.size(), kMaxStaticBodies);
                return false;
            }
            JPH::BodyInterface& bi = physics->GetBodyInterface();
            for (size_t i = 0; i < boxes.size(); ++i)
            {
                const StaticBoxDesc& b = boxes[i];
                const glm::vec3 half = glm::max(b.halfExtents, glm::vec3(0.01f));
                const float convexRadius = std::min(JPH::cDefaultConvexRadius, 0.5f * std::min({half.x, half.y, half.z}));
                JPH::BodyCreationSettings bcs(new JPH::BoxShape(ToJph(half), convexRadius), ToJph(b.center), ToJph(glm::normalize(b.rotation)),
                                              JPH::EMotionType::Static, b.isRamp ? kLayerStaticRamp : kLayerStatic);
                const uint32_t owner = kStaticOwnerBit | static_cast<uint32_t>(statics.size());
                bcs.mUserData = owner;
                JPH::Body* body = bi.CreateBody(bcs);
                if (body == nullptr)
                {
                    outError = "Jolt could not create a static box body";
                    return false;
                }
                bi.AddBody(body->GetID(), JPH::EActivation::DontActivate);
                statics.push_back(body->GetID());
                staticIsMesh.push_back(false);
                ownerByBody[body->GetID().GetIndexAndSequenceNumber()] = owner;
            }
            for (size_t i = 0; i < meshes.size(); ++i)
            {
                const StaticMeshDesc& m = meshes[i];
                if (m.vertices.empty() || m.indices.size() < 3)
                {
                    continue;
                }
                JPH::VertexList jVerts;
                jVerts.reserve(m.vertices.size());
                for (const glm::vec3& v : m.vertices)
                {
                    jVerts.emplace_back(v.x, v.y, v.z);
                }
                JPH::IndexedTriangleList jTris;
                jTris.reserve(m.indices.size() / 3);
                for (size_t k = 0; k + 2 < m.indices.size(); k += 3)
                {
                    jTris.emplace_back(m.indices[k], m.indices[k + 1], m.indices[k + 2]);
                }
                JPH::MeshShapeSettings settings(std::move(jVerts), std::move(jTris));
                settings.mMaxTrianglesPerLeaf = 8;
                settings.mBuildQuality = JPH::MeshShapeSettings::EBuildQuality::FavorRuntimePerformance;
                JPH::ShapeSettings::ShapeResult result = settings.Create();
                if (result.HasError())
                {
                    outError = fmt::format("MeshShape[{}]: {}", i, result.GetError().c_str());
                    return false;
                }
                JPH::BodyCreationSettings bcs(result.Get(), JPH::RVec3::sZero(), JPH::Quat::sIdentity(),
                                              JPH::EMotionType::Static, kLayerStatic);
                const uint32_t owner = kStaticOwnerBit | static_cast<uint32_t>(statics.size());
                bcs.mUserData = owner;
                JPH::Body* body = bi.CreateBody(bcs);
                if (body == nullptr)
                {
                    outError = "Jolt could not create a static mesh body";
                    return false;
                }
                bi.AddBody(body->GetID(), JPH::EActivation::DontActivate);
                statics.push_back(body->GetID());
                staticIsMesh.push_back(true);
                ownerByBody[body->GetID().GetIndexAndSequenceNumber()] = owner;
                ++staticMeshCount;
                staticTriangleCount += static_cast<uint32_t>(m.indices.size() / 3);
            }
            physics->OptimizeBroadPhase();
            lastStaticBuildMs = MicrosSince(t0) * 0.001;
            return true;
        }

        bool RayCastStaticImpl(const glm::vec3& from, const glm::vec3& to, float* outFraction) const
        {
            if (!initialized || (statics.empty() && dynamicObstacles.empty()))
            {
                return false;
            }
            const JPH::RRayCast ray(JPH::RVec3(from.x, from.y, from.z), ToJph(to - from));
            JPH::RayCastResult hit;
            const JPH::SpecifiedBroadPhaseLayerFilter bpFilter(kBpNonMoving);
            const JPH::SpecifiedObjectLayerFilter layerFilter(kLayerStatic);
            if (!physics->GetNarrowPhaseQuery().CastRay(ray, hit, bpFilter, layerFilter))
            {
                return false;
            }
            if (outFraction != nullptr)
            {
                *outFraction = hit.mFraction;
            }
            return true;
        }

        bool RayCastTerrainImpl(const glm::vec3& from, const glm::vec3& to, TerrainRayHit& outHit, bool includeRamps) const
        {
            outHit = TerrainRayHit{};
            if (!initialized || (statics.empty() && dynamicObstacles.empty()))
            {
                return false;
            }
            const glm::vec3 dir = to - from;
            const JPH::RRayCast ray(JPH::RVec3(from.x, from.y, from.z), ToJph(dir));
            JPH::RayCastSettings settings;
            settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
            settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
            settings.mTreatConvexAsSolid = true;

            JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
            const JPH::SpecifiedBroadPhaseLayerFilter bpFilter(kBpNonMoving);
            const StaticChannelFilter layerFilter(includeRamps);
            physics->GetNarrowPhaseQuery().CastRay(ray, settings, collector, bpFilter, layerFilter);
            if (!collector.HadHit())
            {
                return false;
            }
            const JPH::RayCastResult& hit = collector.mHit;
            outHit.hit = true;
            outHit.fraction = hit.mFraction;
            outHit.point = from + dir * hit.mFraction;

            JPH::BodyLockRead lock(physics->GetBodyLockInterface(), hit.mBodyID);
            if (lock.Succeeded())
            {
                const JPH::Body& body = lock.GetBody();
                const JPH::Shape* shape = body.GetShape();
                if (shape != nullptr && shape->GetSubType() == JPH::EShapeSubType::Mesh)
                {
                    JPH::Shape::SupportingFace face;
                    shape->GetSupportingFace(hit.mSubShapeID2, JPH::Vec3::sZero(), JPH::Vec3::sOne(), JPH::Mat44::sIdentity(), face);
                    if (face.size() == 3)
                    {
                        outHit.hasTriangle = true;
                        outHit.v0 = ToGlm(face[0]);
                        outHit.v1 = ToGlm(face[1]);
                        outHit.v2 = ToGlm(face[2]);
                        const glm::vec3 cross = glm::cross(outHit.v1 - outHit.v0, outHit.v2 - outHit.v0);
                        const float len = glm::length(cross);
                        outHit.normal = len > 1e-8f ? cross / len : glm::vec3(0.0f, 1.0f, 0.0f);
                        return true;
                    }
                }
                const JPH::RVec3 worldPoint(outHit.point.x, outHit.point.y, outHit.point.z);
                outHit.normal = ToGlm(body.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, worldPoint));
            }
            return true;
        }

        bool SphereCastTerrainImpl(const glm::vec3& from,
                                   const glm::vec3& to,
                                   float radius,
                                   TerrainRayHit& outHit,
                                   bool includeRamps) const
        {
            outHit = TerrainRayHit{};
            if (!initialized || (statics.empty() && dynamicObstacles.empty()))
            {
                return false;
            }
            const float r = std::clamp(radius, 0.01f, 0.5f);
            const glm::vec3 dir = to - from;
            if (glm::dot(dir, dir) <= 1e-10f)
            {
                return false;
            }
            JPH::SphereShape sphere(r);
            const JPH::RShapeCast shapeCast = JPH::RShapeCast::sFromWorldTransform(
                    &sphere, JPH::Vec3::sOne(), JPH::RMat44::sTranslation(JPH::RVec3(from.x, from.y, from.z)), ToJph(dir));
            JPH::ShapeCastSettings settings;
            settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
            settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
            settings.mReturnDeepestPoint = true;

            JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
            const JPH::SpecifiedBroadPhaseLayerFilter bpFilter(kBpNonMoving);
            const StaticChannelFilter layerFilter(includeRamps);
            physics->GetNarrowPhaseQuery().CastShape(shapeCast, settings, JPH::RVec3::sZero(), collector, bpFilter, layerFilter);
            if (!collector.HadHit())
            {
                return false;
            }
            const JPH::ShapeCastResult& hit = collector.mHit;
            outHit.hit = true;
            outHit.fraction = hit.mFraction;
            outHit.point = ToGlm(hit.mContactPointOn2);
            const glm::vec3 penAxis = ToGlm(hit.mPenetrationAxis);
            const float penLen = glm::length(penAxis);
            outHit.normal = penLen > 1e-6f ? (-penAxis / penLen) : glm::vec3(0.0f, 1.0f, 0.0f);

            JPH::BodyLockRead lock(physics->GetBodyLockInterface(), hit.mBodyID2);
            if (lock.Succeeded())
            {
                const JPH::Body& body = lock.GetBody();
                const JPH::Shape* shape = body.GetShape();
                if (shape != nullptr && shape->GetSubType() == JPH::EShapeSubType::Mesh)
                {
                    JPH::Shape::SupportingFace face;
                    shape->GetSupportingFace(hit.mSubShapeID2, JPH::Vec3::sZero(), JPH::Vec3::sOne(), JPH::Mat44::sIdentity(), face);
                    if (face.size() == 3)
                    {
                        outHit.hasTriangle = true;
                        outHit.v0 = ToGlm(face[0]);
                        outHit.v1 = ToGlm(face[1]);
                        outHit.v2 = ToGlm(face[2]);
                        const glm::vec3 cross = glm::cross(outHit.v1 - outHit.v0, outHit.v2 - outHit.v0);
                        const float len = glm::length(cross);
                        if (len > 1e-8f)
                        {
                            outHit.normal = cross / len;
                        }
                    }
                }
            }
            return true;
        }

        void CapsuleSweepMoveImpl(const glm::vec3& startFootPos,
                                  const glm::vec3& desiredDeltaXZ,
                                  float radius,
                                  float totalHeight,
                                  float maxStepHeight,
                                  float maxSlopeAngleDeg,
                                  bool grounded,
                                  CapsuleSweepResult& out) const
        {
            out = CapsuleSweepResult{};
            out.endFootPos = startFootPos + glm::vec3(desiredDeltaXZ.x, 0.0f, desiredDeltaXZ.z);
            if (!initialized || (statics.empty() && dynamicObstacles.empty()))
            {
                return;
            }
            const float r = std::clamp(radius, 0.12f, 0.65f);
            constexpr float kFootClearance = 0.03f;
            const float safeHeight = std::max(totalHeight, 2.0f * r + kFootClearance + 0.10f);
            const float halfH = std::max(0.05f, 0.5f * (safeHeight - kFootClearance) - r);
            const float centerOffsetY = kFootClearance + r + halfH;
            const float minGroundNormalY = std::cos(glm::radians(std::clamp(maxSlopeAngleDeg, 0.0f, 89.0f)));

            JPH::CapsuleShape capsule(halfH, r);
            const JPH::SpecifiedBroadPhaseLayerFilter bpFilter(kBpNonMoving);
            const StaticChannelFilter layerFilter(/*includeRamps=*/true);

            glm::vec3 curFoot = startFootPos;

            // 0) Initial depenetration pass: when grounded on a walkable slope/ramp steeper than
            // arccos(r / (r + kFootClearance)) (~24.6 deg for r=0.30, c=0.03), lift vertically out of
            // the slope FIRST and re-query CollideShape before applying horizontal wall depenetration.
            // Otherwise, concrete stair noses buried just beneath a StairRamp get pushed horizontally
            // downhill (+Z) every frame before the ramp lift clears them, causing periodic speed drops
            // going upstairs and surges going downstairs.
            {
                JPH::CollideShapeSettings colSettings;
                colSettings.mBackFaceMode = JPH::EBackFaceMode::IgnoreBackFaces;
                colSettings.mMaxSeparationDistance = 0.0f;
                const float maxAllowedSlopeLift = std::max(maxStepHeight, r * 0.6f);

                auto runCollide = [&](const glm::vec3& foot,
                                      JPH::AllHitCollisionCollector<JPH::CollideShapeCollector>& collector)
                {
                    const JPH::RMat44 xf = JPH::RMat44::sTranslation(
                            JPH::RVec3(foot.x, foot.y + centerOffsetY, foot.z));
                    physics->GetNarrowPhaseQuery().CollideShape(
                            &capsule, JPH::Vec3::sOne(), xf, colSettings, JPH::RVec3::sZero(), collector, bpFilter, layerFilter);
                };

                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> colCollector;
                runCollide(curFoot, colCollector);

                float maxSlopeLift = 0.0f;
                glm::vec3 depenXZ(0.0f);
                for (const JPH::CollideShapeResult& cr : colCollector.mHits)
                {
                    if (cr.mPenetrationDepth <= 1e-4f)
                    {
                        continue;
                    }
                    const glm::vec3 penAxis = ToGlm(cr.mPenetrationAxis);
                    const float len = glm::length(penAxis);
                    if (len <= 1e-6f)
                    {
                        continue;
                    }
                    const glm::vec3 n = -penAxis / len;
                    if (n.y >= minGroundNormalY)
                    {
                        if (grounded)
                        {
                            const float lift = cr.mPenetrationDepth / std::max(n.y, 0.25f) + 0.005f;
                            maxSlopeLift = std::max(maxSlopeLift, std::min(lift, maxAllowedSlopeLift));
                        }
                        continue;
                    }
                    const glm::vec3 nXZ(n.x, 0.0f, n.z);
                    const float nXZLen = glm::length(nXZ);
                    if (nXZLen > 1e-4f)
                    {
                        const glm::vec3 push = (nXZ / nXZLen) * std::min(cr.mPenetrationDepth + 0.002f, r);
                        if (std::fabs(push.x) > std::fabs(depenXZ.x)) depenXZ.x = push.x;
                        if (std::fabs(push.z) > std::fabs(depenXZ.z)) depenXZ.z = push.z;
                    }
                }

                if (maxSlopeLift > 0.0f)
                {
                    curFoot.y += maxSlopeLift;
                    // Re-evaluate horizontal depenetration at the lifted position so stair noses
                    // cleared by the ramp lift never impart spurious downhill pushes.
                    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> liftedCollector;
                    runCollide(curFoot, liftedCollector);
                    depenXZ = glm::vec3(0.0f);
                    for (const JPH::CollideShapeResult& cr : liftedCollector.mHits)
                    {
                        if (cr.mPenetrationDepth <= 1e-4f)
                        {
                            continue;
                        }
                        const glm::vec3 penAxis = ToGlm(cr.mPenetrationAxis);
                        const float len = glm::length(penAxis);
                        if (len <= 1e-6f)
                        {
                            continue;
                        }
                        const glm::vec3 n = -penAxis / len;
                        if (n.y >= minGroundNormalY)
                        {
                            continue;
                        }
                        const glm::vec3 nXZ(n.x, 0.0f, n.z);
                        const float nXZLen = glm::length(nXZ);
                        if (nXZLen > 1e-4f)
                        {
                            const glm::vec3 push = (nXZ / nXZLen) * std::min(cr.mPenetrationDepth + 0.002f, r);
                            if (std::fabs(push.x) > std::fabs(depenXZ.x)) depenXZ.x = push.x;
                            if (std::fabs(push.z) > std::fabs(depenXZ.z)) depenXZ.z = push.z;
                        }
                    }
                }
                curFoot += depenXZ;
            }

            glm::vec3 remaining(desiredDeltaXZ.x, 0.0f, desiredDeltaXZ.z);
            JPH::ShapeCastSettings scSettings;
            scSettings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
            scSettings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
            scSettings.mReturnDeepestPoint = true;

            auto castHorizontal = [&](const glm::vec3& footPos, const glm::vec3& moveVec, JPH::ShapeCastResult& outRes) -> bool
            {
                const JPH::RMat44 startXf = JPH::RMat44::sTranslation(
                        JPH::RVec3(footPos.x, footPos.y + centerOffsetY, footPos.z));
                const JPH::RShapeCast sc = JPH::RShapeCast::sFromWorldTransform(&capsule, JPH::Vec3::sOne(), startXf, ToJph(moveVec));
                JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
                physics->GetNarrowPhaseQuery().CastShape(sc, scSettings, JPH::RVec3::sZero(), collector, bpFilter, layerFilter);
                if (!collector.HadHit())
                {
                    return false;
                }
                outRes = collector.mHit;
                return true;
            };

            constexpr float kSkin = 0.005f;
            for (int iter = 0; iter < 3; ++iter)
            {
                const float remLen = glm::length(remaining);
                if (remLen <= 1e-5f)
                {
                    break;
                }
                JPH::ShapeCastResult hit;
                if (!castHorizontal(curFoot, remaining, hit))
                {
                    curFoot += remaining;
                    remaining = glm::vec3(0.0f);
                    break;
                }

                const float safeT = std::max(0.0f, hit.mFraction - std::min(hit.mFraction, kSkin / remLen));
                curFoot += remaining * safeT;
                remaining *= (1.0f - safeT);

                const glm::vec3 penAxis = ToGlm(hit.mPenetrationAxis);
                const float penLen = glm::length(penAxis);
                const glm::vec3 penN = penLen > 1e-6f ? (-penAxis / penLen) : glm::vec3(0.0f, 1.0f, 0.0f);
                glm::vec3 n = penN;
                // Prefer exact geometric normal for MeshShape/BoxShape when available
                {
                    JPH::BodyLockRead lock(physics->GetBodyLockInterface(), hit.mBodyID2);
                    if (lock.Succeeded())
                    {
                        const glm::vec3 surfN = ToGlm(lock.GetBody().GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, hit.mContactPointOn2));
                        if (glm::length(surfN) > 1e-5f && glm::dot(surfN, n) > 0.25f)
                        {
                            n = glm::normalize(surfN);
                        }
                    }
                }

                // Walkable slope or StairRamp (grounded only): climb up along the ramp normal and keep sliding forward.
                // Require penN.y >= minGroundNormalY too, and exclude flat horizontal step-tops above startFootPos.y
                // (n.y > 0.95 && contactY > startFootPos.y + 0.01) so climbing a sharp 90-deg step edge routes through
                // Step-Up with headroom/height validation and sets out.steppedUp = true all the way onto the tread.
                const bool isHigherFlatStepCorner =
                        (n.y > 0.95f) && (static_cast<float>(hit.mContactPointOn2.GetY()) > startFootPos.y + 0.01f);
                if (grounded && n.y >= minGroundNormalY && penN.y >= minGroundNormalY && !isHigherFlatStepCorner)
                {
                    const float neededLift = std::max(0.0f, -(n.x * remaining.x + n.z * remaining.z) / std::max(n.y, 0.25f));
                    curFoot.y += std::min(neededLift + 0.012f, std::max(0.05f, maxStepHeight));
                    continue;
                }

                // Steep wall / riser: attempt grounded Step-Up first if headroom and height <= maxStepHeight.
                bool didStepUp = false;
                if (grounded && maxStepHeight > 0.02f && glm::length(remaining) > 1e-4f)
                {
                    const float wantLift = maxStepHeight + 0.02f;
                    float availLift = wantLift;
                    {
                        // Upward headroom check: use AllHitCollisionCollector so a t=0 graze against a side wall
                        // or lower step corner (upNy >= -0.1) never sets EarlyOutFraction=0 and masks a real
                        // low ceiling above.
                        const glm::vec3 upStart = curFoot + glm::vec3(0.0f, kSkin, 0.0f);
                        const float upTravel = std::max(0.0f, wantLift - kSkin);
                        if (upTravel > 1e-4f)
                        {
                            const JPH::RMat44 upXf = JPH::RMat44::sTranslation(
                                    JPH::RVec3(upStart.x, upStart.y + centerOffsetY, upStart.z));
                            const JPH::RShapeCast upSc = JPH::RShapeCast::sFromWorldTransform(
                                    &capsule, JPH::Vec3::sOne(), upXf, JPH::Vec3(0.0f, upTravel, 0.0f));
                            JPH::AllHitCollisionCollector<JPH::CastShapeCollector> upCollector;
                            physics->GetNarrowPhaseQuery().CastShape(
                                    upSc, scSettings, JPH::RVec3::sZero(), upCollector, bpFilter, layerFilter);
                            float minUpFrac = 1.0f;
                            bool hasCeiling = false;
                            for (const JPH::ShapeCastResult& uh : upCollector.mHits)
                            {
                                const glm::vec3 upPenAxis = ToGlm(uh.mPenetrationAxis);
                                const float upPenLen = glm::length(upPenAxis);
                                const float upNy = upPenLen > 1e-6f ? (-upPenAxis.y / upPenLen) : -1.0f;
                                // Only downward-facing ceiling/overhang normals restrict upward headroom;
                                // side-wall or floor grazes (upNy >= -0.05) must never block Step-Up.
                                if (upNy < -0.05f)
                                {
                                    hasCeiling = true;
                                    minUpFrac = std::min(minUpFrac, uh.mFraction);
                                }
                            }
                            if (hasCeiling)
                            {
                                availLift = std::max(0.0f, minUpFrac * upTravel);
                            }
                        }
                    }
                    if (availLift > 0.03f)
                    {
                        const glm::vec3 liftedFoot = curFoot + glm::vec3(0.0f, availLift, 0.0f);
                        JPH::ShapeCastResult liftedHit;
                        const bool blockedHigh = castHorizontal(liftedFoot, remaining, liftedHit);
                        const float remMag = glm::length(remaining);
                        const float advanceFrac = blockedHigh
                                                          ? std::max(0.0f, liftedHit.mFraction - std::min(liftedHit.mFraction, kSkin / remMag))
                                                          : 1.0f;
                        if (advanceFrac > 0.10f)
                        {
                            const glm::vec3 candXZ = curFoot + remaining * advanceFrac;
                            const glm::vec3 liftedCand = liftedFoot + remaining * advanceFrac;

                            // Probe 1: Validate the step/landing surface just past the riser contact point
                            // along the inward horizontal contact normal (independent of speed and framerate).
                            const glm::vec3 wnRawStep(penN.x, 0.0f, penN.z);
                            const float wnLenStep = glm::length(wnRawStep);
                            const glm::vec3 intoStepDir = (wnLenStep > 1e-5f) ? (-wnRawStep / wnLenStep) : (remaining / remMag);
                            const glm::vec3 contactPt = ToGlm(hit.mContactPointOn2);
                            const glm::vec3 stepProbeXZ(contactPt.x + intoStepDir.x * 0.03f, 0.0f, contactPt.z + intoStepDir.z * 0.03f);
                            TerrainRayHit stepTopHit;
                            const bool hasStepTop =
                                    RayCastTerrainImpl(glm::vec3(stepProbeXZ.x, curFoot.y + availLift, stepProbeXZ.z),
                                                       glm::vec3(stepProbeXZ.x, startFootPos.y - 0.05f, stepProbeXZ.z),
                                                       stepTopHit,
                                                       /*includeRamps=*/true) &&
                                    stepTopHit.normal.y >= minGroundNormalY &&
                                    stepTopHit.point.y > startFootPos.y + 1e-3f &&
                                    stepTopHit.point.y <= curFoot.y + availLift &&
                                    stepTopHit.point.y <= startFootPos.y + maxStepHeight + 0.04f;

                            // Probe 2: Walkable ground directly beneath the advanced capsule center
                            // (reach down by maxStepHeight + 0.05 m so climbing a tall un-ramped step still sees the lower tread).
                            TerrainRayHit centerHit;
                            const bool hasCenterGround =
                                    RayCastTerrainImpl(glm::vec3(candXZ.x, curFoot.y + availLift, candXZ.z),
                                                       glm::vec3(candXZ.x, startFootPos.y - (maxStepHeight + 0.05f), candXZ.z),
                                                       centerHit,
                                                       /*includeRamps=*/true) &&
                                    centerHit.normal.y >= minGroundNormalY &&
                                    centerHit.point.y <= curFoot.y + availLift;

                            const bool centerSteppedUp = hasCenterGround && centerHit.point.y > curFoot.y + 0.01f;
                            if (centerSteppedUp || (hasStepTop && hasCenterGround))
                            {
                                // Settle the lifted capsule downward onto supporting geometry using AllHit so a
                                // side-wall graze at t=0 (downNy ~ 0) never catapults the character to liftedCand.y.
                                float settledY = centerHit.point.y;
                                const float maxVerifiedStepY = std::max(
                                        centerHit.point.y,
                                        hasStepTop ? stepTopHit.point.y : centerHit.point.y);
                                const float downDist = availLift + 0.05f;
                                {
                                    const JPH::RMat44 downXf = JPH::RMat44::sTranslation(
                                            JPH::RVec3(liftedCand.x, liftedCand.y + centerOffsetY, liftedCand.z));
                                    const JPH::RShapeCast downSc = JPH::RShapeCast::sFromWorldTransform(
                                            &capsule, JPH::Vec3::sOne(), downXf, JPH::Vec3(0.0f, -downDist, 0.0f));
                                    JPH::AllHitCollisionCollector<JPH::CastShapeCollector> downCollector;
                                    physics->GetNarrowPhaseQuery().CastShape(
                                            downSc, scSettings, JPH::RVec3::sZero(), downCollector, bpFilter, layerFilter);
                                    const float maxAllowedDownY =
                                            std::min(curFoot.y + availLift + 0.01f, maxVerifiedStepY + 0.01f);
                                    float bestDownFrac = 2.0f;
                                    for (const JPH::ShapeCastResult& dh : downCollector.mHits)
                                    {
                                        const glm::vec3 dPenAxis = ToGlm(dh.mPenetrationAxis);
                                        const float dPenLen = glm::length(dPenAxis);
                                        const float dNy = dPenLen > 1e-6f ? (-dPenAxis.y / dPenLen) : 0.0f;
                                        if (dNy <= 0.15f)
                                        {
                                            continue;
                                        }
                                        if (dh.mFraction <= 0.0f && dNy < minGroundNormalY)
                                        {
                                            continue;
                                        }
                                        const float downY = liftedCand.y - dh.mFraction * downDist;
                                        if (downY > maxAllowedDownY)
                                        {
                                            continue;
                                        }
                                        bestDownFrac = std::min(bestDownFrac, dh.mFraction);
                                    }
                                    if (bestDownFrac <= 1.0f)
                                    {
                                        const float downY = liftedCand.y - bestDownFrac * downDist;
                                        settledY = std::max(settledY, downY);
                                    }
                                }
                                curFoot = glm::vec3(candXZ.x, settledY, candXZ.z);
                                remaining *= (1.0f - advanceFrac);
                                out.steppedUp = true;
                                didStepUp = true;
                            }
                        }
                    }
                }
                if (didStepUp)
                {
                    continue;
                }

                // Blocking wall: record normal and slide remaining horizontal displacement along wall plane.
                const glm::vec3 wnRaw(n.x, 0.0f, n.z);
                const float wnLen = glm::length(wnRaw);
                if (wnLen > 1e-5f)
                {
                    const glm::vec3 wn = wnRaw / wnLen;
                    out.hitWall = true;
                    out.wallNormal = wn;
                    const float into = glm::dot(remaining, wn);
                    if (into < 0.0f)
                    {
                        remaining -= wn * into;
                    }
                }
                else
                {
                    remaining = glm::vec3(0.0f);
                }
            }

            // If grounded and the horizontal sweep moved over a step edge in front of the character
            // (capsule bottom is flush with the upper tread while capsule center is still just behind the lip),
            // preserve the capsule's supporting height so ground-ray snapping cannot drop it back down into the
            // solid step. Filter out side-wall t=0 hits (no elevator bug), cap supY <= curFoot.y + 1e-3f, and
            // require contact ahead of motion direction (no coyote hover when walking down off a step).
            const glm::vec2 movedXZ(curFoot.x - startFootPos.x, curFoot.z - startFootPos.z);
            if (grounded && !out.steppedUp && glm::length(movedXZ) > 1e-5f)
            {
                const float probeDown = maxStepHeight + 0.05f;
                const glm::vec3 supStart = curFoot + glm::vec3(0.0f, 0.02f, 0.0f);
                const float supTravel = probeDown + 0.02f;
                const JPH::RMat44 supXf = JPH::RMat44::sTranslation(
                        JPH::RVec3(supStart.x, supStart.y + centerOffsetY, supStart.z));
                const JPH::RShapeCast supSc = JPH::RShapeCast::sFromWorldTransform(
                        &capsule, JPH::Vec3::sOne(), supXf, JPH::Vec3(0.0f, -supTravel, 0.0f));
                JPH::AllHitCollisionCollector<JPH::CastShapeCollector> supCollector;
                physics->GetNarrowPhaseQuery().CastShape(
                        supSc, scSettings, JPH::RVec3::sZero(), supCollector, bpFilter, layerFilter);

                float bestSupFrac = 2.0f;
                float bestSupY = 0.0f;
                for (const JPH::ShapeCastResult& sh : supCollector.mHits)
                {
                    const glm::vec3 sPenAxis = ToGlm(sh.mPenetrationAxis);
                    const float sPenLen = glm::length(sPenAxis);
                    const float sNy = sPenLen > 1e-6f ? (-sPenAxis.y / sPenLen) : 0.0f;
                    if (sNy <= 0.15f)
                    {
                        continue;
                    }
                    if (sh.mFraction <= 0.0f && sNy < minGroundNormalY)
                    {
                        continue;
                    }
                    const float supY = supStart.y - sh.mFraction * supTravel;
                    if (supY > curFoot.y + 1e-3f ||
                        supY <= startFootPos.y - 0.02f ||
                        supY > startFootPos.y + maxStepHeight + 0.04f)
                    {
                        continue;
                    }
                    const glm::vec3 supContact = ToGlm(sh.mContactPointOn2);
                    const glm::vec2 toContactXZ(supContact.x - curFoot.x, supContact.z - curFoot.z);
                    if (glm::dot(toContactXZ, movedXZ) <= 0.0f)
                    {
                        continue;
                    }
                    if (sh.mFraction < bestSupFrac)
                    {
                        bestSupFrac = sh.mFraction;
                        bestSupY = supY;
                    }
                }

                if (bestSupFrac <= 1.0f)
                {
                    TerrainRayHit cHit;
                    if (RayCastTerrainImpl(glm::vec3(curFoot.x, curFoot.y + 0.10f, curFoot.z),
                                           glm::vec3(curFoot.x, curFoot.y - probeDown, curFoot.z),
                                           cHit,
                                           /*includeRamps=*/true) &&
                        cHit.normal.y > 0.95f &&
                        bestSupY > cHit.point.y + 0.005f)
                    {
                        curFoot.y = bestSupY;
                        out.steppedUp = true;
                    }
                }
            }

            out.endFootPos = curFoot;
        }

        void RecordContact(const JPH::BodyID& b1, const JPH::BodyID& b2, uint32_t sub1, uint32_t sub2, bool touching, const glm::vec3& normal)
        {
            const auto o1 = ownerByBody.find(b1.GetIndexAndSequenceNumber());
            const auto o2 = ownerByBody.find(b2.GetIndexAndSequenceNumber());
            if (o1 == ownerByBody.end() || o2 == ownerByBody.end())
            {
                return; // a body removed before this Update (its End was emitted when it was removed)
            }
            RawContactEvent e;
            e.owner1 = o1->second;
            e.owner2 = o2->second;
            e.sub1 = sub1;
            e.sub2 = sub2;
            e.touching = touching;
            e.normal = normal;
            std::lock_guard<std::mutex> lock(eventMutex);
            rawEvents.push_back(e);
        }

        // ---- ContactListener (worker threads) --------------------------------------------------------------
        void Accumulate(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold)
        {
            const bool touching = manifold.mPenetrationDepth > 0.0f;
            RecordContact(body1.GetID(), body2.GetID(), manifold.mSubShapeID1.GetValue(), manifold.mSubShapeID2.GetValue(), touching,
                          ToGlm(manifold.mWorldSpaceNormal));
            // Speculative contacts come in with a negative depth; only real penetration counts.
            if (!touching)
            {
                return;
            }
            const uint32_t slot1 = static_cast<uint32_t>(body1.GetUserData());
            const uint32_t slot2 = static_cast<uint32_t>(body2.GetUserData());
            const bool static1 = (slot1 & kStaticOwnerBit) != 0;
            const bool static2 = (slot2 & kStaticOwnerBit) != 0;
            if ((!static1 && slot1 >= accum.size()) || (!static2 && slot2 >= accum.size()) || (static1 && static2))
            {
                return;
            }
            auto subShapeIndexOf = [](const JPH::Body& body, const JPH::SubShapeID& subId, bool isStatic) -> uint32_t
            {
                if (isStatic)
                {
                    return 0u;
                }
                const JPH::Shape* shape = body.GetShape();
                if (shape != nullptr && shape->GetType() == JPH::EShapeType::Compound)
                {
                    JPH::SubShapeID remainder;
                    return static_cast<const JPH::CompoundShape*>(shape)->GetSubShapeIndexFromID(subId, remainder);
                }
                return 0u;
            };
            const uint32_t shape1 = subShapeIndexOf(body1, manifold.mSubShapeID1, static1);
            const uint32_t shape2 = subShapeIndexOf(body2, manifold.mSubShapeID2, static2);

            // mWorldSpaceNormal points from body 1 to body 2: moving body 2 by normal * depth separates them.
            const glm::vec3 n = ToGlm(manifold.mWorldSpaceNormal);

            // Character vs static terrain MeshShape: record the hit triangle (ground = blue, wall = red)
            // and apply horizontal pushback ONLY for non-ground walls taller than maxStepHeight.
            const bool mesh1 = static1 && ((slot1 & ~kStaticOwnerBit) < staticIsMesh.size()) && staticIsMesh[slot1 & ~kStaticOwnerBit];
            const bool mesh2 = static2 && ((slot2 & ~kStaticOwnerBit) < staticIsMesh.size()) && staticIsMesh[slot2 & ~kStaticOwnerBit];
            if (mesh1 || mesh2)
            {
                const JPH::Body& terrainBody = mesh1 ? body1 : body2;
                const JPH::Body& charBody = mesh1 ? body2 : body1;
                const JPH::SubShapeID terrainSub = mesh1 ? manifold.mSubShapeID1 : manifold.mSubShapeID2;
                const uint32_t charSlot = mesh1 ? slot2 : slot1;
                const uint32_t charShape = mesh1 ? shape2 : shape1;
                const glm::vec3 pushDirOnChar = mesh1 ? n : -n;

                glm::vec3 triNormal = pushDirOnChar;
                float triMaxY = std::numeric_limits<float>::infinity();
                bool gotTri = false;
                TerrainTriangleHit triHit;

                JPH::Shape::SupportingFace face;
                terrainBody.GetShape()->GetSupportingFace(terrainSub, JPH::Vec3::sZero(), JPH::Vec3::sOne(), JPH::Mat44::sIdentity(), face);
                if (face.size() == 3)
                {
                    triHit.v0 = ToGlm(face[0]);
                    triHit.v1 = ToGlm(face[1]);
                    triHit.v2 = ToGlm(face[2]);
                    const glm::vec3 cross = glm::cross(triHit.v1 - triHit.v0, triHit.v2 - triHit.v0);
                    const float len = glm::length(cross);
                    if (len > 1e-8f)
                    {
                        triNormal = cross / len;
                    }
                    triMaxY = std::max({triHit.v0.y, triHit.v1.y, triHit.v2.y});
                    gotTri = true;
                }

                const float minGroundNormalY = std::cos(glm::radians(std::clamp(terrainParams.maxSlopeAngleDeg, 0.0f, 89.0f)));
                const bool isGround = triNormal.y >= minGroundNormalY;

                if (gotTri)
                {
                    triHit.normal = triNormal;
                    triHit.isGround = isGround;
                    std::lock_guard<std::mutex> lock(contactMutex);
                    if (contactTerrainTris.size() < kMaxDebugTerrainTris)
                    {
                        contactTerrainTris.push_back(triHit);
                    }
                }

                manifoldCount.fetch_add(1, std::memory_order_relaxed);
                if (isGround)
                {
                    return; // ground support is handled by top-down raycast; never push character down slopes
                }

                // Allow stepping up onto risers whose top edge sits within maxStepHeight above the character's feet.
                const float charFootY = charBody.GetPosition().GetY();
                if (gotTri && triMaxY <= charFootY + terrainParams.maxStepHeight + 0.02f)
                {
                    return;
                }

                // Reaching arm/foot extremities in PerBone mode intentionally touch walls, handrails, tables,
                // and stairs during IK interactions: record contact bit for telemetry/events, but never push
                // the character's locomotion root away from the wall (torso/core shapes & RootCapsule own wall blocking).
                const uint32_t charShapeBit = charShape < 32 ? (1u << charShape) : 0u;
                if (charSlot < slots.size() && (slots[charSlot].limbWallIgnoreMask & charShapeBit) != 0u)
                {
                    accum[charSlot].shapeMask.fetch_or(charShapeBit, std::memory_order_relaxed);
                    return;
                }

                const glm::vec3 push = pushDirOnChar * manifold.mPenetrationDepth;
                accum[charSlot].AddWallPush(push, charShapeBit);
                return;
            }

            // Character vs static/dynamic box obstacle: extremities (hands/arms/feet) in PerBone mode intentionally
            // touch doors, crates, and tables during IK interactions — record contact bit without shoving the
            // locomotion root away, and use max-per-direction AddWallPush so torso shapes never stack pushes.
            if (static1 || static2)
            {
                const uint32_t charSlot = static1 ? slot2 : slot1;
                const uint32_t charShape = static1 ? shape2 : shape1;
                const glm::vec3 pushDirOnChar = static1 ? n : -n;
                const uint32_t charShapeBit = charShape < 32 ? (1u << charShape) : 0u;
                manifoldCount.fetch_add(1, std::memory_order_relaxed);
                if (charSlot < slots.size() && (slots[charSlot].limbWallIgnoreMask & charShapeBit) != 0u)
                {
                    accum[charSlot].shapeMask.fetch_or(charShapeBit, std::memory_order_relaxed);
                    return;
                }
                const glm::vec3 push = pushDirOnChar * manifold.mPenetrationDepth;
                accum[charSlot].AddWallPush(push, charShapeBit);
                return;
            }

            // Character vs character: half each.
            const glm::vec3 push = n * (0.5f * manifold.mPenetrationDepth);
            accum[slot1].Add(-push, shape1 < 32 ? (1u << shape1) : 0u);
            accum[slot2].Add(push, shape2 < 32 ? (1u << shape2) : 0u);
            manifoldCount.fetch_add(1, std::memory_order_relaxed);

            CollisionContactDebug dbg;
            dbg.slotA = slot1;
            dbg.slotB = slot2;
            dbg.shapeA = static_cast<uint8_t>(std::min<uint32_t>(shape1, 255));
            dbg.shapeB = static_cast<uint8_t>(std::min<uint32_t>(shape2, 255));
            dbg.point = manifold.mRelativeContactPointsOn1.empty()
                                ? ToGlm(manifold.mBaseOffset)
                                : ToGlm(manifold.GetWorldSpaceContactPointOn1(0));
            dbg.normal = n;
            dbg.depth = manifold.mPenetrationDepth;
            std::lock_guard<std::mutex> lock(contactMutex);
            if (contacts.size() < kMaxDebugContacts)
            {
                contacts.push_back(dbg);
            }
        }

        void OnContactAdded(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold, JPH::ContactSettings&) override
        {
            Accumulate(body1, body2, manifold);
        }
        void OnContactPersisted(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold, JPH::ContactSettings&) override
        {
            Accumulate(body1, body2, manifold);
        }
        // The bodies may already be destroyed here: only the ids are used, owners come from ownerByBody.
        void OnContactRemoved(const JPH::SubShapeIDPair& pair) override
        {
            RecordContact(pair.GetBody1ID(), pair.GetBody2ID(), pair.GetSubShapeID1().GetValue(), pair.GetSubShapeID2().GetValue(), false,
                          glm::vec3(0.0f));
        }
    };

    // ---- public facade ----------------------------------------------------------------------------------

    CollisionWorld::CollisionWorld() : mImpl(std::make_unique<Impl>()) {}
    CollisionWorld::~CollisionWorld() = default;

    bool CollisionWorld::Init(uint32_t maxBodies, const CollisionThreadingPolicy& threading, std::string& outError)
    {
        return mImpl->InitImpl(maxBodies, threading, outError);
    }
    void CollisionWorld::Shutdown() { mImpl->ShutdownImpl(); }
    bool CollisionWorld::IsInitialized() const { return mImpl->initialized; }

    bool CollisionWorld::AddBody(uint32_t slot, const CollisionProfile& profile, const glm::vec3& position, std::string& outError)
    {
        return mImpl->AddBodyImpl(slot, profile, CollisionBodyKind::PerBone, position, 1.0f, outError);
    }
    bool CollisionWorld::AddBody(uint32_t slot,
                                 const CollisionProfile& profile,
                                 CollisionBodyKind kind,
                                 const glm::vec3& position,
                                 std::string& outError,
                                 float scale)
    {
        return mImpl->AddBodyImpl(slot, profile, kind, position, scale, outError);
    }
    bool CollisionWorld::SetBodyKind(uint32_t slot,
                                     const CollisionProfile& profile,
                                     CollisionBodyKind kind,
                                     std::string& outError,
                                     float scale)
    {
        return mImpl->SetBodyKindImpl(slot, profile, kind, scale, outError);
    }
    CollisionBodyKind CollisionWorld::BodyKind(uint32_t slot) const
    {
        return HasBody(slot) ? mImpl->slots[slot].kind : CollisionBodyKind::PerBone;
    }
    void CollisionWorld::RemoveBody(uint32_t slot) { mImpl->RemoveBodyImpl(slot); }
    bool CollisionWorld::SetStaticBoxes(std::span<const StaticBoxDesc> boxes, std::string& outError)
    {
        return mImpl->SetStaticSceneImpl(boxes, {}, outError);
    }
    bool CollisionWorld::SetStaticScene(std::span<const StaticBoxDesc> boxes, std::span<const StaticMeshDesc> meshes, std::string& outError)
    {
        return mImpl->SetStaticSceneImpl(boxes, meshes, outError);
    }
    void CollisionWorld::SyncDynamicObstacles(std::span<const StaticBoxDesc> boxes)
    {
        mImpl->SyncDynamicObstaclesImpl(boxes);
    }
    uint32_t CollisionWorld::DynamicObstacleCount() const { return static_cast<uint32_t>(mImpl->dynamicObstacles.size()); }
    uint32_t CollisionWorld::StaticCount() const { return static_cast<uint32_t>(mImpl->statics.size()); }
    uint32_t CollisionWorld::StaticMeshCount() const { return mImpl->staticMeshCount; }
    uint32_t CollisionWorld::StaticTriangleCount() const { return mImpl->staticTriangleCount; }
    double CollisionWorld::LastStaticBuildMs() const { return mImpl->lastStaticBuildMs; }
    std::vector<RawContactEvent> CollisionWorld::TakeContactEvents()
    {
        std::lock_guard<std::mutex> lock(mImpl->eventMutex);
        std::vector<RawContactEvent> out;
        out.swap(mImpl->rawEvents);
        return out;
    }
    bool CollisionWorld::RayCastStatic(const glm::vec3& from, const glm::vec3& to, float* outFraction) const
    {
        return mImpl->RayCastStaticImpl(from, to, outFraction);
    }
    bool CollisionWorld::RayCastTerrain(const glm::vec3& from, const glm::vec3& to, TerrainRayHit& outHit, bool includeRamps) const
    {
        return mImpl->RayCastTerrainImpl(from, to, outHit, includeRamps);
    }
    bool CollisionWorld::SphereCastTerrain(const glm::vec3& from,
                                           const glm::vec3& to,
                                           float radius,
                                           TerrainRayHit& outHit,
                                           bool includeRamps) const
    {
        return mImpl->SphereCastTerrainImpl(from, to, radius, outHit, includeRamps);
    }
    bool CollisionWorld::QueryGroundSupport(const glm::vec3& from,
                                            const glm::vec3& to,
                                            float maxSlopeAngleDeg,
                                            TerrainRayHit& outHit,
                                            bool includeRamps) const
    {
        if (!mImpl->RayCastTerrainImpl(from, to, outHit, includeRamps))
        {
            return false;
        }
        // If a zero-radius center ray lands on a narrow steep bevel / rock seam triangle
        // (normal steeper than maxSlopeAngleDeg), confirm macro foot support with a 0.10 m sphere sweep
        // (matched to the 0.12 m vertical tolerance so 0.10 * tan(49 deg) <= 0.12 m stays geometrically consistent).
        const float minGroundNormalY = std::cos(glm::radians(std::clamp(maxSlopeAngleDeg, 0.0f, 89.0f)));
        if (outHit.normal.y < minGroundNormalY)
        {
            constexpr float kFootConfirmRadius = 0.10f;
            TerrainRayHit sphereHit;
            const glm::vec3 sFrom = from + glm::vec3(0.0f, kFootConfirmRadius, 0.0f);
            if (mImpl->SphereCastTerrainImpl(sFrom, to, kFootConfirmRadius, sphereHit, includeRamps) &&
                sphereHit.normal.y >= minGroundNormalY &&
                sphereHit.point.y <= from.y &&
                std::fabs(sphereHit.point.y - outHit.point.y) <= 0.12f)
            {
                outHit.point.y = sphereHit.point.y;
                outHit.normal = sphereHit.normal;
            }
        }
        return true;
    }
    void CollisionWorld::CapsuleSweepMove(const glm::vec3& startFootPos,
                                          const glm::vec3& desiredDeltaXZ,
                                          float radius,
                                          float totalHeight,
                                          float maxStepHeight,
                                          float maxSlopeAngleDeg,
                                          bool grounded,
                                          CapsuleSweepResult& out) const
    {
        mImpl->CapsuleSweepMoveImpl(startFootPos, desiredDeltaXZ, radius, totalHeight, maxStepHeight, maxSlopeAngleDeg, grounded, out);
    }
    void CollisionWorld::SetTerrainParams(const TerrainCollisionParams& params) { mImpl->terrainParams = params; }
    const TerrainCollisionParams& CollisionWorld::TerrainParams() const { return mImpl->terrainParams; }
    std::span<const TerrainTriangleHit> CollisionWorld::ContactTerrainTriangles() const { return mImpl->contactTerrainTris; }
    bool CollisionWorld::HasBody(uint32_t slot) const
    {
        return mImpl->initialized && slot < mImpl->slots.size() && mImpl->slots[slot].used;
    }
    uint32_t CollisionWorld::BodyCount() const { return mImpl->bodyCount; }
    uint32_t CollisionWorld::ShapeCount(uint32_t slot) const { return HasBody(slot) ? mImpl->slots[slot].shapeCount : 0; }
    void CollisionWorld::OptimizeBroadPhase()
    {
        if (mImpl->initialized)
        {
            mImpl->physics->OptimizeBroadPhase();
        }
    }

    void CollisionWorld::SetBodyPose(uint32_t slot, const glm::vec3& bodyPosition, std::span<const CollisionShapePose> worldShapePoses)
    {
        mImpl->SetBodyPoseImpl(slot, bodyPosition, worldShapePoses);
    }
    void CollisionWorld::SetBodyRootPosition(uint32_t slot, const glm::vec3& bodyPosition)
    {
        mImpl->SetBodyRootPositionImpl(slot, bodyPosition);
    }
    void CollisionWorld::Step(float deltaTime) { mImpl->StepImpl(deltaTime); }
    std::span<const CollisionPush> CollisionWorld::Resolve() { return mImpl->ResolveImpl(); }

    bool CollisionWorld::GetBodyBounds(uint32_t slot, glm::vec3& outMin, glm::vec3& outMax) const
    {
        if (!HasBody(slot))
        {
            return false;
        }
        JPH::BodyLockRead lock(mImpl->physics->GetBodyLockInterface(), mImpl->slots[slot].body);
        if (!lock.Succeeded())
        {
            return false;
        }
        const JPH::AABox& box = lock.GetBody().GetWorldSpaceBounds();
        outMin = ToGlm(box.mMin);
        outMax = ToGlm(box.mMax);
        return true;
    }

    bool CollisionWorld::BroadPhaseOverlapsOthers(uint32_t slot) const
    {
        if (!HasBody(slot))
        {
            return false;
        }
        JPH::AABox box;
        {
            JPH::BodyLockRead lock(mImpl->physics->GetBodyLockInterface(), mImpl->slots[slot].body);
            if (!lock.Succeeded())
            {
                return false;
            }
            box = lock.GetBody().GetWorldSpaceBounds();
        }
        struct Collector final : public JPH::CollideShapeBodyCollector
        {
            JPH::BodyID self;
            bool hit = false;
            void AddHit(const JPH::BodyID& id) override
            {
                if (id != self)
                {
                    hit = true;
                    ForceEarlyOut();
                }
            }
        } collector;
        collector.self = mImpl->slots[slot].body;
        // characters only: the static level overlaps every body standing on it
        mImpl->physics->GetBroadPhaseQuery().CollideAABox(box, collector, JPH::SpecifiedBroadPhaseLayerFilter(kBpMoving),
                                                          JPH::SpecifiedObjectLayerFilter(kLayerCharacter));
        return collector.hit;
    }

    uint32_t CollisionWorld::ContactShapeMask(uint32_t slot) const
    {
        return HasBody(slot) ? mImpl->accum[slot].shapeMask.load(std::memory_order_relaxed) : 0u;
    }
    std::span<const CollisionContactDebug> CollisionWorld::Contacts() const { return mImpl->contacts; }
    const CollisionStepTiming& CollisionWorld::LastTiming() const { return mImpl->lastTiming; }

    CollisionThreadingPolicy& CollisionWorld::Threading() { return mImpl->threading; }
    const CollisionThreadingPolicy& CollisionWorld::Threading() const { return mImpl->threading; }
    int CollisionWorld::ThreadPoolSize() const { return mImpl->poolThreads; }
} // namespace RAnimation
