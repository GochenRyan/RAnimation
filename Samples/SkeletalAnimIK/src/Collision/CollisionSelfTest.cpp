#include <Collision/CollisionSelfTest.h>

#include <cmath>
#include <string>
#include <vector>

#include <fmt/base.h>
#include <fmt/format.h>

#include <Collision/CollisionProfile.h>
#include <Collision/CollisionWorld.h>
#include <Model/UsdModelLoader.h>

namespace RAnimation
{
    namespace
    {
        int gChecks = 0;
        int gFails = 0;

        void Check(bool condition, const std::string& what)
        {
            ++gChecks;
            if (!condition)
            {
                ++gFails;
            }
            fmt::print("  [{}] {}\n", condition ? " ok " : "FAIL", what);
        }

        bool Near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

        // A profile with one upright capsule on a fake bone (nodeIndex set by hand; no Model involved).
        CollisionProfile CapsuleProfile(float halfHeight, float radius)
        {
            CollisionProfile p;
            p.path = "<selftest>";
            CollisionShapeDesc d;
            d.bone = "root";
            d.type = CollisionShapeDesc::Type::Capsule;
            d.halfHeight = halfHeight;
            d.radius = radius;
            d.nodeIndex = 0;
            p.shapes.push_back(d);
            return p;
        }

        // Body at `position` with its single shape centred on the body (capsule axis = world Y).
        void PoseAt(CollisionWorld& world, uint32_t slot, const glm::vec3& position)
        {
            CollisionShapePose pose;
            pose.position = position;
            world.SetBodyPose(slot, position, std::span<const CollisionShapePose>(&pose, 1));
        }

        void TestProfileParsing()
        {
            fmt::print("\n-- collision.json parsing --\n");
            const std::string json = R"({
                "skeleton": "Test", "units": "m", "margin": 0.05,
                "wholeBody": {"type": "capsule", "halfHeight": 0.6, "radius": 0.35},
                "shapes": [
                    {"bone": "pelvis", "type": "box", "center": [0, 0.05, 0.03], "rotation": [0,0,0,1], "halfExtents": [0.14, 0.11, 0.12]},
                    {"bone": "Head", "type": "sphere", "center": [0, 0.08, 0.02], "radius": 0.15},
                    {"bone": "upperarm_l", "type": "capsule", "center": [0.1, 0, 0], "rotation": [0, 0, 0.7071068, 0.7071068],
                     "halfHeight": 0.1, "radius": 0.07, "merged": ["lowerarm_twist_l"]}
                ]})";
            CollisionProfile p;
            std::string error;
            const bool ok = CollisionProfile::Parse(json, "<inline>", p, error);
            Check(ok, "inline profile parses: " + error);
            Check(p.shapes.size() == 3, fmt::format("3 shapes ({})", p.shapes.size()));
            Check(p.skeleton == "Test" && Near(p.margin, 0.05f, 1e-6f), "skeleton + margin read");
            Check(p.hasWholeBody && Near(p.wholeBodyRadius, 0.35f, 1e-6f), "wholeBody read");
            if (p.shapes.size() == 3)
            {
                Check(p.shapes[0].type == CollisionShapeDesc::Type::Box && Near(p.shapes[0].halfExtents.y, 0.11f, 1e-6f), "box halfExtents");
                Check(p.shapes[1].type == CollisionShapeDesc::Type::Sphere && Near(p.shapes[1].radius, 0.15f, 1e-6f), "sphere radius");
                Check(p.shapes[2].type == CollisionShapeDesc::Type::Capsule && p.shapes[2].merged.size() == 1, "capsule + merged list");
                Check(Near(glm::length(p.shapes[2].rotation), 1.0f, 1e-5f) && Near(p.shapes[2].rotation.z, 0.7071068f, 1e-5f),
                      "rotation stored as glm::quat(w, x, y, z) from [x, y, z, w]");
                Check(p.shapes[0].nodeIndex == -1, "nodeIndex unresolved before Resolve()");
            }

            CollisionProfile bad;
            Check(!CollisionProfile::Parse(R"({"shapes": [{"bone": "a", "type": "cone", "radius": 1}]})", "<bad>", bad, error), "unknown type rejected: " + error);
            Check(!CollisionProfile::Parse(R"({"shapes": [{"bone": "a", "type": "capsule", "halfHeight": 0.1}]})", "<bad>", bad, error), "capsule without radius rejected");
            Check(!CollisionProfile::Parse(R"({"shapes": [{"bone": "a", "type": "box", "halfExtents": [1, 2]}]})", "<bad>", bad, error), "box with 2 extents rejected");
            Check(!CollisionProfile::Parse("not json", "<bad>", bad, error), "garbage rejected");

            // The shipped UAL profile: 18 shapes = 12 capsules + 5 boxes + 1 sphere.
            CollisionProfile ual;
            const std::string path = CollisionProfile::PathForStem("UAL_Mannequin");
            const bool loaded = CollisionProfile::Load(path, ual, error);
            Check(loaded, "UAL_Mannequin.collision.json loads from " + path + (loaded ? "" : ": " + error));
            if (loaded)
            {
                int capsules = 0, boxes = 0, spheres = 0;
                for (const CollisionShapeDesc& d : ual.shapes)
                {
                    capsules += d.type == CollisionShapeDesc::Type::Capsule;
                    boxes += d.type == CollisionShapeDesc::Type::Box;
                    spheres += d.type == CollisionShapeDesc::Type::Sphere;
                }
                Check(ual.shapes.size() == 18, fmt::format("18 shapes ({})", ual.shapes.size()));
                Check(capsules == 12 && boxes == 5 && spheres == 1, fmt::format("12 capsules / 5 boxes / 1 sphere ({}/{}/{})", capsules, boxes, spheres));
                Check(ual.skeleton == "UAL_Mannequin", "skeleton name");
            }
        }

        void TestWorldPushes(CollisionThreadingPolicy::Mode mode, const char* modeName)
        {
            fmt::print("\n-- CollisionWorld ({}) --\n", modeName);
            CollisionWorld world;
            CollisionThreadingPolicy policy;
            policy.mode = mode;
            std::string error;
            Check(world.Init(32, policy, error), std::string("Init: ") + error);

            const CollisionProfile capsule = CapsuleProfile(0.5f, 0.3f);
            Check(world.AddBody(0, capsule, glm::vec3(0.0f), error), "AddBody slot 0: " + error);
            Check(world.AddBody(1, capsule, glm::vec3(0.1f, 0.0f, 0.0f), error), "AddBody slot 1: " + error);
            Check(!world.AddBody(1, capsule, glm::vec3(0.0f), error), "AddBody on an occupied slot fails");
            Check(world.BodyCount() == 2 && world.ShapeCount(0) == 1, "2 bodies, 1 shape each");

            // Two capsules 0.1 m apart along X: penetration = 2r - 0.1 = 0.5 m, so each side moves 0.25 m.
            PoseAt(world, 0, glm::vec3(0.0f));
            PoseAt(world, 1, glm::vec3(0.1f, 0.0f, 0.0f));
            world.Step(1.0f / 60.0f);
            std::span<const CollisionPush> pushes = world.Resolve();
            Check(pushes.size() == 2, fmt::format("overlapping pair -> 2 pushes ({})", pushes.size()));
            if (pushes.size() == 2)
            {
                const CollisionPush& a = pushes[0].slot == 0 ? pushes[0] : pushes[1];
                const CollisionPush& b = pushes[0].slot == 0 ? pushes[1] : pushes[0];
                Check(a.slot == 0 && b.slot == 1, "pushes address slots 0 and 1");
                Check(a.delta.x < 0.0f && b.delta.x > 0.0f, fmt::format("pushed apart along X (a.x {:.3f}, b.x {:.3f})", a.delta.x, b.delta.x));
                Check(Near(glm::length(a.delta), 0.25f, 0.03f) && Near(glm::length(b.delta), 0.25f, 0.03f),
                      fmt::format("each side moves half the penetration (|a| {:.3f}, |b| {:.3f}, expected 0.25)", glm::length(a.delta), glm::length(b.delta)));
                Check(a.delta.y == 0.0f && b.delta.y == 0.0f, "vertical component removed");
                Check(Near(glm::length(a.delta + b.delta), 0.0f, 1e-4f), "pushes are equal and opposite");
            }
            Check(world.ContactShapeMask(0) == 1u && world.ContactShapeMask(1) == 1u, "shape 0 flagged on both bodies");
            Check(world.LastTiming().manifolds >= 1, fmt::format("manifolds reported ({})", world.LastTiming().manifolds));
            Check(world.LastTiming().usedThreadPool == (mode == CollisionThreadingPolicy::Mode::Pool), "job system matches the requested mode");
            Check(!world.Contacts().empty() && world.Contacts()[0].depth > 0.0f, "debug contact list carries a positive depth");
            Check(world.BroadPhaseOverlapsOthers(0) && world.BroadPhaseOverlapsOthers(1), "broad phase pairs the overlapping bodies");

            // Far apart: nothing.
            PoseAt(world, 1, glm::vec3(3.0f, 0.0f, 0.0f));
            world.Step(1.0f / 60.0f);
            pushes = world.Resolve();
            Check(pushes.empty(), fmt::format("separated pair -> no pushes ({})", pushes.size()));
            Check(!world.BroadPhaseOverlapsOthers(0), "broad phase: no pair when 3 m apart");
            glm::vec3 mn, mx;
            Check(world.GetBodyBounds(1, mn, mx) && Near(mn.x, 2.7f, 0.06f) && Near(mx.y, 0.8f, 0.06f),
                  fmt::format("body bounds follow the pose (min.x {:.3f}, max.y {:.3f})", mn.x, mx.y));

            // Diagonal offset: AABBs overlap (0.5 < 0.6 on each axis) but the capsules do not (0.707 > 0.6).
            PoseAt(world, 1, glm::vec3(0.5f, 0.0f, 0.5f));
            world.Step(1.0f / 60.0f);
            pushes = world.Resolve();
            Check(world.BroadPhaseOverlapsOthers(0) && pushes.empty(), "AABB pair without shape contact -> broad phase red, narrow phase empty");

            // Remove a body: the slot is free again and nothing refers to it.
            world.RemoveBody(1);
            Check(!world.HasBody(1) && world.BodyCount() == 1, "RemoveBody frees the slot");
            PoseAt(world, 0, glm::vec3(0.0f));
            world.Step(1.0f / 60.0f);
            Check(world.Resolve().empty(), "lone body -> no pushes");
            Check(world.AddBody(1, capsule, glm::vec3(0.0f), error), "slot reusable after RemoveBody");
            world.Shutdown();
            Check(!world.IsInitialized(), "Shutdown");
        }

        void TestPackedGroupSymmetry()
        {
            fmt::print("\n-- packed group, thread pool: push sum is zero --\n");
            CollisionWorld world;
            CollisionThreadingPolicy policy;
            policy.mode = CollisionThreadingPolicy::Mode::Pool;
            std::string error;
            Check(world.Init(64, policy, error), std::string("Init: ") + error);
            const CollisionProfile capsule = CapsuleProfile(0.4f, 0.25f);
            constexpr int n = 24;
            for (int i = 0; i < n; ++i)
            {
                // 6 x 4 grid at 0.3 m: every body overlaps several neighbours.
                const glm::vec3 pos(static_cast<float>(i % 6) * 0.3f, 0.0f, static_cast<float>(i / 6) * 0.3f);
                world.AddBody(static_cast<uint32_t>(i), capsule, pos, error);
            }
            Check(world.BodyCount() == n, fmt::format("{} bodies", n));
            glm::vec3 sum(0.0f);
            size_t pushCount = 0;
            for (int frame = 0; frame < 5; ++frame)
            {
                for (int i = 0; i < n; ++i)
                {
                    PoseAt(world, static_cast<uint32_t>(i), glm::vec3(static_cast<float>(i % 6) * 0.3f, 0.0f, static_cast<float>(i / 6) * 0.3f));
                }
                world.Step(1.0f / 60.0f);
                for (const CollisionPush& p : world.Resolve())
                {
                    sum += p.delta;
                    ++pushCount;
                }
            }
            Check(pushCount >= 5 * n - 10, fmt::format("almost every body is pushed every frame ({} pushes over 5 frames)", pushCount));
            Check(world.LastTiming().manifolds > n, fmt::format("many manifolds per frame ({})", world.LastTiming().manifolds));
            Check(glm::length(sum) < 1e-3f, fmt::format("sum of all pushes ~ 0 (|sum| {:.6f}): every manifold split half/half, accumulated from worker threads", glm::length(sum)));
            world.Shutdown();
        }
    } // namespace

    namespace
    {
        // D19 / §7.3 merging rules on synthetic records: owners 0 and 1 are characters (entities 10, 11),
        // kStaticOwnerBit | 0 a boundary wall.
        void TestContactMerger()
        {
            fmt::print("\n-- contact events: merging (D19, 7.3) --\n");
            ContactMerger merger;
            const auto resolve = [](uint32_t owner)
            {
                ContactOwnerInfo info;
                info.valid = true;
                if (owner & kStaticOwnerBit)
                {
                    info.isStatic = true;
                    info.tag = StaticColliderTag::Boundary;
                }
                else
                {
                    info.entity = 10 + owner;
                }
                return info;
            };
            auto raw = [](uint32_t o1, uint32_t o2, uint32_t s1, uint32_t s2, bool touching, glm::vec3 n = glm::vec3(1.0f, 0.0f, 0.0f))
            {
                RawContactEvent e;
                e.owner1 = o1;
                e.owner2 = o2;
                e.sub1 = s1;
                e.sub2 = s2;
                e.touching = touching;
                e.normal = n;
                return e;
            };
            std::vector<ContactEvent> out;
            std::vector<RawContactEvent> in = {raw(0, 1, 1, 2, false)};
            merger.Apply(in, resolve, out);
            Check(out.empty(), "a speculative contact (depth <= 0) does not begin anything");
            in = {raw(0, 1, 1, 2, true)};
            merger.Apply(in, resolve, out);
            Check(out.size() == 2 && out[0].begin && out[0].a == 10 && out[0].b == 11 && out[1].a == 11 && out[1].b == 10,
                  "the speculative pair starts touching (Persisted): Begin for both characters");
            Check(Near(out[0].normalOnA.x, -1.0f, 1e-5f) && Near(out[1].normalOnA.x, 1.0f, 1e-5f), "  normals point away from the other one");
            out.clear();
            in = {raw(1, 0, 4, 3, true)}; // second sub-shape pair, reported the other way round
            merger.Apply(in, resolve, out);
            Check(out.empty() && merger.TouchingOwnerPairs() == 1, "a second touching sub-shape pair of the same entities: no new event");
            in = {raw(0, 1, 1, 2, false)};
            merger.Apply(in, resolve, out);
            Check(out.empty(), "one of two sub-shape pairs ends: the entities still touch");
            in = {raw(0, 1, 3, 4, false)};
            merger.Apply(in, resolve, out);
            Check(out.size() == 2 && !out[0].begin && !out[1].begin && merger.TouchingOwnerPairs() == 0, "the last one ends: End for both");
            out.clear();
            in = {raw(0, kStaticOwnerBit | 0u, 5, 0, true, glm::vec3(0.0f, 0.0f, 1.0f))};
            merger.Apply(in, resolve, out);
            Check(out.size() == 1 && out[0].a == 10 && out[0].staticBody && out[0].tag == StaticColliderTag::Boundary &&
                          Near(out[0].normalOnA.z, -1.0f, 1e-5f),
                  "character vs boundary wall: one event, static, normal pointing back to the character");
            out.clear();
            in = {raw(0, 1, 1, 2, true)};
            merger.Apply(in, resolve, out);
            out.clear();
            merger.RemoveOwner(0, resolve, out);
            int ends = 0;
            for (const ContactEvent& e : out)
            {
                ends += e.begin ? 0 : 1;
            }
            Check(ends == 3 && merger.TouchingOwnerPairs() == 0, "removing a body ends all its pairs at once (2 for the character pair + 1 for the wall)");
            out.clear();
            in = {raw(0, 1, 1, 2, false)}; // Jolt's late OnContactRemoved after the removal
            merger.Apply(in, resolve, out);
            Check(out.empty(), "the late OnContactRemoved finds nothing and is ignored");
        }

        void TestStaticLayer()
        {
            fmt::print("\n-- static layer, full push, line of sight (7.2) --\n");
            CollisionWorld world;
            std::string error;
            CollisionThreadingPolicy single;
            single.mode = CollisionThreadingPolicy::Mode::Single;
            Check(world.Init(8, single, error), "world init");
            StaticBoxDesc wall;
            wall.center = glm::vec3(0.0f, 1.0f, -1.0f);
            wall.halfExtents = glm::vec3(3.0f, 1.0f, 0.25f);
            Check(world.SetStaticBoxes(std::span<const StaticBoxDesc>(&wall, 1), error) && world.StaticCount() == 1, "one static box");
            Check(world.RayCastStatic(glm::vec3(0.0f, 1.5f, 1.0f), glm::vec3(0.0f, 1.5f, -3.0f)), "a ray through the wall is blocked");
            Check(!world.RayCastStatic(glm::vec3(0.0f, 2.5f, 1.0f), glm::vec3(0.0f, 2.5f, -3.0f)), "a ray above the wall is not");
            Check(!world.RayCastStatic(glm::vec3(5.0f, 1.0f, 1.0f), glm::vec3(5.0f, 1.0f, -3.0f)), "a ray beside the wall is not");

            // capsule (radius 0.35) at z = -0.5: overlaps the wall face at z = -0.75 by 0.1
            CollisionProfile p = CapsuleProfile(0.6f, 0.35f);
            Check(world.AddBody(0, p, glm::vec3(0.0f, 0.95f, -0.5f), error), "character body next to the wall");
            PoseAt(world, 0, glm::vec3(0.0f, 0.95f, -0.5f));
            world.Step(1.0f / 60.0f);
            const std::span<const CollisionPush> pushes = world.Resolve();
            Check(pushes.size() == 1 && pushes[0].delta.z > 0.07f && pushes[0].delta.z < 0.13f,
                  fmt::format("the character takes the whole penetration (push z = {:.3f}, expected ~0.10)", pushes.empty() ? 0.0f : pushes[0].delta.z));
            std::vector<RawContactEvent> events = world.TakeContactEvents();
            bool touchingStatic = false;
            for (const RawContactEvent& e : events)
            {
                touchingStatic = touchingStatic || (e.touching && ((e.owner1 | e.owner2) & kStaticOwnerBit) != 0);
            }
            Check(touchingStatic, "the contact is recorded with the static owner");
            world.RemoveBody(0);
            world.Step(1.0f / 60.0f);
            events = world.TakeContactEvents();
            Check(events.empty(), "after removal Jolt's OnContactRemoved for the body is dropped (owner unknown)");
            world.Shutdown();
        }

        void TestTerrainMeshAndRay()
        {
            fmt::print("\n-- terrain MeshShape, raycast, slope/step wall filter, USD LODs --\n");
            CollisionWorld world;
            std::string error;
            CollisionThreadingPolicy single;
            single.mode = CollisionThreadingPolicy::Mode::Single;
            Check(world.Init(8, single, error), "world init");

            // Build a small terrain mesh:
            //   1) flat floor at y = 0, x in [-2, 2], z in [-2, 2] (normal +Y)
            //   2) low step riser at z = -0.5, y in [0, 0.20] (normal +Z)
            //   3) tall wall at z = -1.2, y in [0, 2.0] (normal +Z)
            StaticMeshDesc mesh;
            auto addQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
            {
                const uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
                mesh.vertices.push_back(a);
                mesh.vertices.push_back(b);
                mesh.vertices.push_back(c);
                mesh.vertices.push_back(d);
                mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
            };
            // Floor (CCW viewed from +Y -> normal +Y)
            addQuad({-2, 0, 2}, {2, 0, 2}, {2, 0, -2}, {-2, 0, -2});
            // Low step riser at z = -0.5, height 0.20 (CCW viewed from +Z -> normal +Z)
            addQuad({-2, 0, -0.5f}, {2, 0, -0.5f}, {2, 0.20f, -0.5f}, {-2, 0.20f, -0.5f});
            // Tall wall at z = -1.2, height 2.0 (CCW viewed from +Z -> normal +Z)
            addQuad({-2, 0, -1.2f}, {2, 0, -1.2f}, {2, 2.0f, -1.2f}, {-2, 2.0f, -1.2f});

            Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&mesh, 1), error), "build static MeshShape: " + error);
            Check(world.StaticMeshCount() == 1 && world.StaticTriangleCount() == 6,
                  fmt::format("mesh count={} tris={}", world.StaticMeshCount(), world.StaticTriangleCount()));

            // Top-down raycast hits floor front face; bottom-up raycast ignores back face.
            TerrainRayHit hit;
            Check(world.RayCastTerrain({0, 1.0f, 0.5f}, {0, -1.0f, 0.5f}, hit) && hit.hit && Near(hit.point.y, 0.0f, 1e-4f) &&
                          Near(hit.normal.y, 1.0f, 1e-4f) && hit.hasTriangle,
                  "top-down ray hits floor triangle with +Y normal");
            TerrainRayHit backHit;
            Check(!world.RayCastTerrain({0, -1.0f, 0.5f}, {0, 1.0f, 0.5f}, backHit),
                  "bottom-up ray ignores floor backface");

            // Capsule touching the low 0.20m step riser:
            //   - with maxStepHeight = 0.35m -> allowed to climb (no horizontal push)
            //   - with maxStepHeight = 0.10m -> blocked as wall (positive Z push)
            CollisionProfile p = CapsuleProfile(0.5f, 0.25f);
            Check(world.AddBody(0, p, glm::vec3(0.0f, 0.0f, -0.35f), error), "capsule near low riser");
            // Capsule centre at y = 0.30 (extends down to y = -0.45, overlapping floor and low riser at z = -0.5)
            auto poseCapsule = [&](const glm::vec3& bodyPos, const glm::vec3& shapeCenter)
            {
                CollisionShapePose pose;
                pose.position = shapeCenter;
                world.SetBodyPose(0, bodyPos, std::span<const CollisionShapePose>(&pose, 1));
            };

            world.SetTerrainParams({45.0f, 0.35f});
            poseCapsule({0.0f, 0.0f, -0.35f}, {0.0f, 0.30f, -0.35f});
            world.Step(1.0f / 60.0f);
            std::span<const CollisionPush> pushes = world.Resolve();
            Check(pushes.empty(), "low riser (0.20m) <= maxStepHeight (0.35m) produces no wall push");
            bool sawGround = false, sawWall = false;
            for (const TerrainTriangleHit& t : world.ContactTerrainTriangles())
            {
                sawGround = sawGround || t.isGround;
                sawWall = sawWall || !t.isGround;
            }
            Check(sawGround && sawWall, "contact triangles record both ground (blue) and riser wall (red)");

            world.SetTerrainParams({45.0f, 0.10f});
            poseCapsule({0.0f, 0.0f, -0.35f}, {0.0f, 0.30f, -0.35f});
            world.Step(1.0f / 60.0f);
            pushes = world.Resolve();
            Check(pushes.size() == 1 && pushes[0].delta.z > 0.05f,
                  fmt::format("low riser (0.20m) > maxStepHeight (0.10m) blocks with +Z push ({:.3f})",
                              pushes.empty() ? 0.0f : pushes[0].delta.z));

            // Tall wall (2.0m) always blocks even when maxStepHeight = 0.35m
            world.SetTerrainParams({45.0f, 0.35f});
            poseCapsule({0.0f, 0.0f, -1.05f}, {0.0f, 0.80f, -1.05f});
            world.Step(1.0f / 60.0f);
            pushes = world.Resolve();
            Check(pushes.size() == 1 && pushes[0].delta.z > 0.05f,
                  fmt::format("tall wall (2.0m) blocks with +Z push ({:.3f})",
                              pushes.empty() ? 0.0f : pushes[0].delta.z));

            world.Shutdown();

            // Verify exported Contact_Lab & Tideworks USD LOD VariantSet loading.
            const std::string labUsd = ASSETS_SRC_DIR "/SkeletalAnimIK/environments/contact_lab/Contact_Lab.static.usda";
            const std::vector<std::string> labLods = QueryUsdLodVariants(labUsd);
            Check(labLods.size() == 3 && labLods[0] == "LOD0" && labLods[1] == "LOD1" && labLods[2] == "LOD2",
                  "Contact_Lab exposes LOD0/LOD1/LOD2 variants");
            UsdCollisionMesh m0, m1, m2;
            Check(LoadUsdCollisionMesh(labUsd, "LOD0", m0) && LoadUsdCollisionMesh(labUsd, "LOD1", m1) &&
                          LoadUsdCollisionMesh(labUsd, "LOD2", m2),
                  "Contact_Lab loads collision meshes for all 3 LODs");
            Check(m0.indices.size() > m1.indices.size() && m1.indices.size() > m2.indices.size(),
                  fmt::format("Contact_Lab triangle counts decrease: LOD0={} > LOD1={} > LOD2={}",
                              m0.indices.size() / 3,
                              m1.indices.size() / 3,
                              m2.indices.size() / 3));

            const std::string tideUsd = ASSETS_SRC_DIR "/SkeletalAnimIK/environments/tideworks/Tideworks.static.usda";
            const std::vector<std::string> tideLods = QueryUsdLodVariants(tideUsd);
            Check(tideLods.size() == 3 && tideLods[0] == "LOD0" && tideLods[1] == "LOD1" && tideLods[2] == "LOD2",
                  "Tideworks exposes LOD0/LOD1/LOD2 variants");
            UsdCollisionMesh t0, t1, t2;
            const bool tideLoaded = LoadUsdCollisionMesh(tideUsd, "LOD0", t0) &&
                                    LoadUsdCollisionMesh(tideUsd, "LOD1", t1) &&
                                    LoadUsdCollisionMesh(tideUsd, "LOD2", t2);
            Check(tideLoaded && t0.indices.size() > t1.indices.size() && t1.indices.size() > t2.indices.size(),
                  fmt::format("Tideworks triangle counts decrease: LOD0={} > LOD1={} > LOD2={}",
                              t0.indices.size() / 3,
                              t1.indices.size() / 3,
                              t2.indices.size() / 3));
        }

        void TestRootCapsuleAndKindSwitch()
        {
            fmt::print("\n-- RootCapsule, SetBodyRootPosition & in-place SetBodyKind --\n");
            CollisionWorld world;
            CollisionThreadingPolicy single;
            single.mode = CollisionThreadingPolicy::Mode::Single;
            std::string error;
            Check(world.Init(16, single, error), "world init: " + error);

            CollisionProfile profile = CapsuleProfile(0.55f, 0.30f);
            profile.hasWholeBody = true;
            profile.wholeBodyHalfHeight = 0.55f;
            profile.wholeBodyRadius = 0.30f;

            // Body origin is at the character's feet (y = 0); RotatedTranslatedShape lifts the capsule by hh + r = 0.85.
            Check(world.AddBody(0, profile, CollisionBodyKind::RootCapsule, glm::vec3(0.0f), error),
                  "AddBody slot 0 as RootCapsule: " + error);
            Check(world.AddBody(1, profile, CollisionBodyKind::RootCapsule, glm::vec3(0.2f, 0.0f, 0.0f), error),
                  "AddBody slot 1 as RootCapsule: " + error);
            Check(world.BodyKind(0) == CollisionBodyKind::RootCapsule && world.ShapeCount(0) == 1,
                  "slot 0 reports RootCapsule with 1 shape");

            glm::vec3 mn(0.0f), mx(0.0f);
            const bool hasBounds = world.GetBodyBounds(0, mn, mx);
            Check(hasBounds && Near(mn.y, 0.0f, 0.06f) && Near(mx.y, 1.70f, 0.06f),
                  fmt::format("RootCapsule feet-origin bounds: min.y={:.3f}, max.y={:.3f} (expected 0.00 / 1.70)", mn.y, mx.y));

            // Overlap along X by 2*0.30 - 0.20 = 0.40 m -> each pushed 0.20 m using SetBodyRootPosition only.
            world.SetBodyRootPosition(0, glm::vec3(0.0f));
            world.SetBodyRootPosition(1, glm::vec3(0.2f, 0.0f, 0.0f));
            world.Step(1.0f / 60.0f);
            std::span<const CollisionPush> pushes = world.Resolve();
            Check(pushes.size() == 2, fmt::format("two overlapping RootCapsules -> 2 pushes ({})", pushes.size()));
            if (pushes.size() == 2)
            {
                const CollisionPush& a = pushes[0].slot == 0 ? pushes[0] : pushes[1];
                const CollisionPush& b = pushes[0].slot == 0 ? pushes[1] : pushes[0];
                Check(a.delta.x < 0.0f && b.delta.x > 0.0f && Near(glm::length(a.delta), 0.20f, 0.03f) &&
                          Near(glm::length(b.delta), 0.20f, 0.03f) && a.delta.y == 0.0f && b.delta.y == 0.0f,
                      fmt::format("RootCapsule pushes split half/half along X (a.x={:.3f}, b.x={:.3f})", a.delta.x, b.delta.x));
            }
            Check(world.ContactShapeMask(0) == 1u && world.ContactShapeMask(1) == 1u,
                  "RootCapsule sets shape contact bit 0");

            // In-place switch RootCapsule -> PerBone -> RootCapsule without removing/re-adding the body.
            Check(world.SetBodyKind(0, profile, CollisionBodyKind::PerBone, error),
                  "SetBodyKind RootCapsule -> PerBone: " + error);
            Check(world.HasBody(0) && world.BodyCount() == 2 && world.BodyKind(0) == CollisionBodyKind::PerBone,
                  "slot 0 switched to PerBone in place");

            // Mixed pair: PerBone (slot 0) vs RootCapsule (slot 1) still resolves cleanly.
            CollisionShapePose pose;
            pose.position = glm::vec3(0.0f, 0.85f, 0.0f);
            world.SetBodyPose(0, glm::vec3(0.0f), std::span<const CollisionShapePose>(&pose, 1));
            world.SetBodyRootPosition(1, glm::vec3(0.2f, 0.0f, 0.0f));
            world.Step(1.0f / 60.0f);
            pushes = world.Resolve();
            Check(pushes.size() == 2, fmt::format("mixed PerBone vs RootCapsule -> 2 pushes ({})", pushes.size()));

            // Switch back to RootCapsule and verify step-up height filtering against terrain MeshShape.
            Check(world.SetBodyKind(0, profile, CollisionBodyKind::RootCapsule, error),
                  "SetBodyKind PerBone -> RootCapsule: " + error);
            Check(world.BodyKind(0) == CollisionBodyKind::RootCapsule, "slot 0 back to RootCapsule");
            world.RemoveBody(1);

            StaticMeshDesc mesh;
            auto addQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
            {
                const uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
                mesh.vertices.push_back(a);
                mesh.vertices.push_back(b);
                mesh.vertices.push_back(c);
                mesh.vertices.push_back(d);
                mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
            };
            addQuad({-2, 0, 2}, {2, 0, 2}, {2, 0, -2}, {-2, 0, -2});
            addQuad({-2, 0, -0.5f}, {2, 0, -0.5f}, {2, 0.20f, -0.5f}, {-2, 0.20f, -0.5f});
            Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&mesh, 1), error), "static step mesh: " + error);

            // RootCapsule feet at y = 0.0, z = -0.35 (radius 0.30 overlaps riser at z = -0.50).
            world.SetTerrainParams({45.0f, 0.35f});
            world.SetBodyRootPosition(0, glm::vec3(0.0f, 0.0f, -0.35f));
            world.Step(1.0f / 60.0f);
            Check(world.Resolve().empty(), "RootCapsule low riser (0.20m) <= maxStepHeight (0.35m) produces no wall push");

            world.SetTerrainParams({45.0f, 0.10f});
            world.SetBodyRootPosition(0, glm::vec3(0.0f, 0.0f, -0.35f));
            world.Step(1.0f / 60.0f);
            pushes = world.Resolve();
            Check(pushes.size() == 1 && pushes[0].delta.z > 0.05f,
                  fmt::format("RootCapsule low riser (0.20m) > maxStepHeight (0.10m) blocks with +Z push ({:.3f})",
                              pushes.empty() ? 0.0f : pushes[0].delta.z));

            world.Shutdown();
        }
    } // namespace

    int RunCollisionSelfTests()
    {
        gChecks = 0;
        gFails = 0;
        fmt::print("\nCollision self test\n");
        TestProfileParsing();
        TestWorldPushes(CollisionThreadingPolicy::Mode::Single, "single-threaded");
        TestWorldPushes(CollisionThreadingPolicy::Mode::Pool, "thread pool");
        TestPackedGroupSymmetry();
        TestContactMerger();
        TestStaticLayer();
        TestTerrainMeshAndRay();
        TestRootCapsuleAndKindSwitch();
        fmt::print("\nCollision result: {}/{} passed\n", gChecks - gFails, gChecks);
        return gFails;
    }
} // namespace RAnimation
