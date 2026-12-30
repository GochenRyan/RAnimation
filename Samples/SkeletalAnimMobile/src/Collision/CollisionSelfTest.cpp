#include <Collision/CollisionSelfTest.h>

#include <cmath>
#include <string>
#include <vector>

#include <fmt/base.h>
#include <fmt/format.h>

#include <Collision/CollisionProfile.h>
#include <Collision/CollisionWorld.h>
#include <Controls/CharacterController.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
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

            // Verify exported Contact_Lab & Tideworks LOD VariantSet loading via VFS.
            const std::string labUsd = "environments/contact_lab/Contact_Lab.rmodel";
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

            const std::string tideUsd = "environments/tideworks/Tideworks.rmodel";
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

        void TestDualChannelRampAndCapsuleSweep()
        {
            fmt::print("\n-- dual-channel StairRamp (4C-1) + solid CapsuleSweepMove (5A) + SphereCastTerrain (3B) --\n");
            CollisionWorld world;
            std::string error;
            Check(world.Init(8, {CollisionThreadingPolicy::Mode::Single, 1, 32}, error), "world Init: " + error);

            // Build hollow 0.97 m tall box (like Contact_Lab Top_landing at Z=[-1.0, -2.0]) + floor at Y=0.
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
            // Floor Y = 0
            addQuad({-5, 0, 5}, {5, 0, 5}, {5, 0, -5}, {-5, 0, -5});
            // Hollow tall box front wall facing +Z at Z = -1.0, Y = [0..0.97], X = [-1..1]
            addQuad({-1, 0, -1}, {1, 0, -1}, {1, 0.97f, -1}, {-1, 0.97f, -1});
            // Top face of box Y = 0.97
            addQuad({-1, 0.97f, -1}, {1, 0.97f, -1}, {1, 0.97f, -2}, {-1, 0.97f, -2});

            // MoveOnly invisible StairRamp hovering at Y = 0.50 over X = [2.0..4.0], Z = [-1..1]
            StaticBoxDesc ramp;
            ramp.center = glm::vec3(3.0f, 0.47f, 0.0f);
            ramp.halfExtents = glm::vec3(1.0f, 0.03f, 1.0f);
            ramp.isRamp = true;

            Check(world.SetStaticScene(std::span<const StaticBoxDesc>(&ramp, 1),
                                       std::span<const StaticMeshDesc>(&mesh, 1),
                                       error),
                  "SetStaticScene with TerrainMesh + MoveOnly StairRamp: " + error);

            // 4C-1: Foot IK / camera ray (includeRamps=false) ignores StairRamp and hits floor Y=0;
            // movement ray (includeRamps=true) hits StairRamp top at Y=0.50!
            TerrainRayHit ikHit, moveHit, sphereHit;
            const bool okIk = world.RayCastTerrain({3.0f, 1.0f, 0.0f}, {3.0f, -0.5f, 0.0f}, ikHit, /*includeRamps=*/false);
            const bool okMove = world.RayCastTerrain({3.0f, 1.0f, 0.0f}, {3.0f, -0.5f, 0.0f}, moveHit, /*includeRamps=*/true);
            const bool okSphere = world.SphereCastTerrain({3.0f, 1.0f, 0.0f}, {3.0f, -0.5f, 0.0f}, 0.07f, sphereHit, /*includeRamps=*/false);
            Check(okIk && std::fabs(ikHit.point.y) < 0.02f, "4C-1: Foot IK ray (includeRamps=false) ignores invisible StairRamp");
            Check(okMove && std::fabs(moveHit.point.y - 0.50f) < 0.02f, "4C-1: movement ray (includeRamps=true) hits StairRamp top");
            Check(okSphere && std::fabs(sphereHit.point.y) < 0.02f, "3B: SphereCastTerrain ignores StairRamp and hits floor");

            // 5A: Solid capsule sweep walking straight into hollow 0.97 m box MUST stop outside Z >= -0.71 (r=0.30)
            CapsuleSweepResult swGround;
            world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, -0.55f), glm::vec3(0.0f, 0.0f, -0.40f),
                                   0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, swGround);
            Check(swGround.hitWall && swGround.endFootPos.z >= -0.72f && swGround.wallNormal.z > 0.8f,
                  fmt::format("5A: grounded CapsuleSweep blocks hollow 0.97m box outside wall (z={:.3f})", swGround.endFootPos.z));

            // 5A diagonal slide along wall: X advances cleanly while Z stays outside
            CapsuleSweepResult swSlide;
            world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, -0.68f), glm::vec3(0.25f, 0.0f, -0.25f),
                                   0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/false, swSlide);
            Check(swSlide.hitWall && swSlide.endFootPos.z >= -0.72f && swSlide.endFootPos.x > 0.15f,
                  fmt::format("5A: airborne CapsuleSweep slides along wall without tunneling (x={:.3f}, z={:.3f})",
                              swSlide.endFootPos.x, swSlide.endFootPos.z));

            // H2 regression: standing on a legal 40-deg walkable slope (> 24.6 deg initial penetration threshold)
            // must move smoothly sideways, downhill, and uphill without stalling; airborne hit must NOT lift up.
            {
                StaticMeshDesc slopeMesh;
                const float tan40 = std::tan(glm::radians(40.0f));
                // Plane y = (-z) * tan(40 deg) over X=[-4..4], Z=[-3..3] (uphill along -Z, normal=(0, cos40, sin40))
                auto addSlopeQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    const uint32_t base = static_cast<uint32_t>(slopeMesh.vertices.size());
                    slopeMesh.vertices.insert(slopeMesh.vertices.end(), {a, b, c, d});
                    slopeMesh.indices.insert(slopeMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                };
                addSlopeQ({-4, -3.0f * tan40, 3}, {4, -3.0f * tan40, 3}, {4, 3.0f * tan40, -3}, {-4, 3.0f * tan40, -3});
                Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&slopeMesh, 1), error),
                      "H2: set 40-deg slope static mesh: " + error);

                CapsuleSweepResult swSide, swDown, swUp, swAir;
                world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.20f, 0.0f, 0.0f),
                                       0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, swSide);
                world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, 0.20f),
                                       0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, swDown);
                world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, -0.20f),
                                       0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, swUp);
                world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, -0.20f),
                                       0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/false, swAir);
                Check(swSide.endFootPos.x > 0.18f && swDown.endFootPos.z > 0.18f && swUp.endFootPos.z < -0.18f,
                      fmt::format("H2: 40-deg walkable slope moves cleanly sideways/down/up (dx={:.3f}, dzDown={:.3f}, dzUp={:.3f})",
                                  swSide.endFootPos.x, swDown.endFootPos.z, swUp.endFootPos.z));
                Check(swAir.endFootPos.y <= 0.001f,
                      fmt::format("H2: airborne CapsuleSweep does not artificially lift on walkable slope (y={:.3f})",
                                  swAir.endFootPos.y));
            }

            // M4 regression: Step-Up under a low ceiling (1.80 m height over a 0.20 m step with 1.75 m capsule) must be blocked.
            {
                StaticMeshDesc ceilMesh;
                auto addQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    const uint32_t base = static_cast<uint32_t>(ceilMesh.vertices.size());
                    ceilMesh.vertices.insert(ceilMesh.vertices.end(), {a, b, c, d});
                    ceilMesh.indices.insert(ceilMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                };
                // Floor Y=0, 0.20 m step at Z=-0.60, low ceiling facing -Y at Y=1.80 above Z=[-2..2]
                addQ({-2, 0, 2}, {2, 0, 2}, {2, 0, -2}, {-2, 0, -2});
                addQ({-2, 0, -0.6f}, {2, 0, -0.6f}, {2, 0.20f, -0.6f}, {-2, 0.20f, -0.6f});
                addQ({-2, 0.20f, -0.6f}, {2, 0.20f, -0.6f}, {2, 0.20f, -2}, {-2, 0.20f, -2});
                addQ({-2, 1.80f, -2}, {2, 1.80f, -2}, {2, 1.80f, 2}, {-2, 1.80f, 2});
                Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&ceilMesh, 1), error),
                      "M4: set low-ceiling step mesh: " + error);

                CapsuleSweepResult swLowCeil;
                world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, -0.25f), glm::vec3(0.0f, 0.0f, -0.30f),
                                       0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, swLowCeil);
                Check(!swLowCeil.steppedUp && swLowCeil.hitWall,
                      fmt::format("M4: Step-Up blocked by low ceiling headroom (steppedUp={}, hitWall={}, z={:.3f})",
                                  swLowCeil.steppedUp, swLowCeil.hitWall, swLowCeil.endFootPos.z));
            }

            // Low-speed / 120 FPS Step-Up regression (mobile_replay Station01_Stairs top lip + un-ramped 0.18 m step):
            // Walking slowly (0.55 m/s at 120 Hz -> 4.6 mm/frame) up a 28.89-deg StairRamp into a 0.97 m top landing,
            // OR across a flat floor onto an un-ramped 0.18 m vertical step, must NEVER stall in place.
            {
                StaticMeshDesc stairMesh;
                auto addQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    const uint32_t base = static_cast<uint32_t>(stairMesh.vertices.size());
                    stairMesh.vertices.insert(stairMesh.vertices.end(), {a, b, c, d});
                    stairMesh.indices.insert(stairMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                };
                // Floor Y = 0, Station01-like 6 concrete stair steps tangent beneath COL_StairRamp_01 + top landing at Y = 0.97
                addQ({-2, 0, 8}, {2, 0, 8}, {2, 0, -2}, {-2, 0, -2});
                for (int si = 0; si < 5; ++si)
                {
                    const float zFront = 6.377f - static_cast<float>(si) * 0.29f;
                    const float zBack = zFront - 0.29f;
                    const float yBot = static_cast<float>(si) * 0.16f;
                    const float yTop = yBot + 0.16f;
                    addQ({-1, yBot, zFront}, {1, yBot, zFront}, {1, yTop, zFront}, {-1, yTop, zFront});
                    addQ({-1, yTop, zFront}, {1, yTop, zFront}, {1, yTop, zBack}, {-1, yTop, zBack});
                }
                addQ({-1, 0, 4.927f}, {1, 0, 4.927f}, {1, 0.97f, 4.927f}, {-1, 0.97f, 4.927f});
                addQ({-1, 0.97f, 4.927f}, {1, 0.97f, 4.927f}, {1, 0.97f, 2.0f}, {-1, 0.97f, 2.0f});
                // Un-ramped 0.18 m vertical step at X in [3..5], Z = -0.60
                addQ({3, 0, 2}, {5, 0, 2}, {5, 0, -2}, {3, 0, -2});
                addQ({3, 0, -0.60f}, {5, 0, -0.60f}, {5, 0.18f, -0.60f}, {3, 0.18f, -0.60f});
                addQ({3, 0.18f, -0.60f}, {5, 0.18f, -0.60f}, {5, 0.18f, -2.0f}, {3, 0.18f, -2.0f});

                // Exact Contact_Lab COL_StairRamp_01 angle (28.8866 deg) shifted to X = 0
                StaticBoxDesc ramp01;
                ramp01.center = glm::vec3(0.0f, 0.463235f, 5.79744f);
                ramp01.halfExtents = glm::vec3(0.8f, 0.03f, 0.99363f);
                ramp01.rotation = glm::angleAxis(glm::radians(28.886581f), glm::vec3(1.0f, 0.0f, 0.0f));
                ramp01.isRamp = true;

                Check(world.SetStaticScene(std::span<const StaticBoxDesc>(&ramp01, 1),
                                           std::span<const StaticMeshDesc>(&stairMesh, 1),
                                           error),
                      "Low-speed Step-Up regression: set stair/ramp mesh: " + error);

                // Simulate 120 FPS slow walk (0.55 m/s -> 4.58 mm/frame) from Station01 ramp top edge (z=5.012, y=0.931)
                glm::vec3 pos(0.0f, 0.931f, 5.012f);
                const float dt120 = 1.0f / 120.0f;
                const glm::vec3 stepDelta(0.0f, 0.0f, -0.55f * dt120);
                for (int f = 0; f < 180; ++f)
                {
                    CapsuleSweepResult sw;
                    world.CapsuleSweepMove(pos, stepDelta, 0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, sw);
                    TerrainRayHit gh;
                    if (world.QueryGroundSupport({sw.endFootPos.x, std::max(pos.y + 0.37f, sw.endFootPos.y + 0.10f), sw.endFootPos.z},
                                                 {sw.endFootPos.x, pos.y - 0.35f, sw.endFootPos.z},
                                                 45.0f,
                                                 gh,
                                                 /*includeRamps=*/true))
                    {
                        pos = glm::vec3(sw.endFootPos.x, sw.steppedUp ? std::max(gh.point.y, sw.endFootPos.y) : gh.point.y, sw.endFootPos.z);
                    }
                    else
                    {
                        pos = sw.endFootPos;
                    }
                }
                Check(pos.z < 4.35f && std::fabs(pos.y - 0.97f) < 0.02f,
                      fmt::format("Low-speed 120 FPS ramp-to-landing Step-Up succeeds (z={:.3f}, y={:.3f})", pos.z, pos.y));

                // Smoothness regression: walking slowly (0.55 m/s at 120 FPS) all the way UP and DOWN
                // the 6 concrete stair steps underneath COL_StairRamp_01 must maintain steady speed
                // (no Step-0 downhill push stuttering on every stair nose).
                {
                    glm::vec3 climbPos(0.0f, 0.0f, 6.80f);
                    float minUpRatio = 10.0f;
                    float maxUpRatio = 0.0f;
                    const float expectedDz = 0.55f * dt120;
                    for (int f = 0; f < 560; ++f)
                    {
                        const glm::vec3 prev = climbPos;
                        CapsuleSweepResult sw;
                        world.CapsuleSweepMove(climbPos, stepDelta, 0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, sw);
                        TerrainRayHit gh;
                        if (world.QueryGroundSupport({sw.endFootPos.x, std::max(climbPos.y + 0.37f, sw.endFootPos.y + 0.10f), sw.endFootPos.z},
                                                     {sw.endFootPos.x, climbPos.y - 0.35f, sw.endFootPos.z},
                                                     45.0f,
                                                     gh,
                                                     /*includeRamps=*/true))
                        {
                            climbPos = glm::vec3(sw.endFootPos.x, sw.steppedUp ? std::max(gh.point.y, sw.endFootPos.y) : gh.point.y, sw.endFootPos.z);
                        }
                        else
                        {
                            climbPos = sw.endFootPos;
                        }
                        const float ratio = std::fabs(climbPos.z - prev.z) / expectedDz;
                        minUpRatio = std::min(minUpRatio, ratio);
                        maxUpRatio = std::max(maxUpRatio, ratio);
                    }
                    Check(climbPos.z < 4.35f && std::fabs(climbPos.y - 0.97f) < 0.02f && minUpRatio > 0.95f && maxUpRatio < 1.05f,
                          fmt::format("120 FPS slow stair climb is stutter-free (z={:.3f}, y={:.3f}, v/des=[{:.3f},{:.3f}])",
                                      climbPos.z, climbPos.y, minUpRatio, maxUpRatio));

                    glm::vec3 descPos(0.0f, 0.97f, 4.70f);
                    const glm::vec3 downDelta(0.0f, 0.0f, 0.55f * dt120);
                    float minDownRatio = 10.0f;
                    float maxDownRatio = 0.0f;
                    for (int f = 0; f < 560; ++f)
                    {
                        const glm::vec3 prev = descPos;
                        CapsuleSweepResult sw;
                        world.CapsuleSweepMove(descPos, downDelta, 0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, sw);
                        TerrainRayHit gh;
                        if (world.QueryGroundSupport({sw.endFootPos.x, std::max(descPos.y + 0.37f, sw.endFootPos.y + 0.10f), sw.endFootPos.z},
                                                     {sw.endFootPos.x, descPos.y - 0.35f, sw.endFootPos.z},
                                                     45.0f,
                                                     gh,
                                                     /*includeRamps=*/true))
                        {
                            descPos = glm::vec3(sw.endFootPos.x, sw.steppedUp ? std::max(gh.point.y, sw.endFootPos.y) : gh.point.y, sw.endFootPos.z);
                        }
                        else
                        {
                            descPos = sw.endFootPos;
                        }
                        const float ratio = std::fabs(descPos.z - prev.z) / expectedDz;
                        minDownRatio = std::min(minDownRatio, ratio);
                        maxDownRatio = std::max(maxDownRatio, ratio);
                    }
                    Check(descPos.z > 7.10f && std::fabs(descPos.y) < 0.02f && minDownRatio > 0.95f && maxDownRatio < 1.05f,
                          fmt::format("120 FPS slow stair descent is surge-free (z={:.3f}, y={:.3f}, v/des=[{:.3f},{:.3f}])",
                                      descPos.z, descPos.y, minDownRatio, maxDownRatio));
                }

                // Simulate 120 FPS slow walk (0.55 m/s) across flat floor onto un-ramped 0.18 m step
                glm::vec3 flatPos(4.0f, 0.0f, -0.25f);
                for (int f = 0; f < 220; ++f)
                {
                    CapsuleSweepResult sw;
                    world.CapsuleSweepMove(flatPos, stepDelta, 0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, sw);
                    TerrainRayHit gh;
                    if (world.QueryGroundSupport({sw.endFootPos.x, std::max(flatPos.y + 0.37f, sw.endFootPos.y + 0.10f), sw.endFootPos.z},
                                                 {sw.endFootPos.x, flatPos.y - 0.35f, sw.endFootPos.z},
                                                 45.0f,
                                                 gh,
                                                 /*includeRamps=*/true))
                    {
                        flatPos = glm::vec3(sw.endFootPos.x, sw.steppedUp ? std::max(gh.point.y, sw.endFootPos.y) : gh.point.y, sw.endFootPos.z);
                    }
                    else
                    {
                        flatPos = sw.endFootPos;
                    }
                }
                Check(flatPos.z < -0.80f && std::fabs(flatPos.y - 0.18f) < 0.02f,
                      fmt::format("Low-speed 120 FPS flat-floor 0.18m vertical Step-Up succeeds (z={:.3f}, y={:.3f})",
                                  flatPos.z, flatPos.y));

                // Review P1 regressions:
                // (a) Walking DOWN off a 0.18 m step must NOT coyote-hover once center leaves the tread.
                {
                    glm::vec3 dropPos(4.0f, 0.18f, -0.64f);
                    const glm::vec3 downStepDelta(0.0f, 0.0f, 0.55f * dt120);
                    float yAfterEdge = 0.18f;
                    for (int f = 0; f < 30; ++f)
                    {
                        CapsuleSweepResult sw;
                        world.CapsuleSweepMove(dropPos, downStepDelta, 0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, sw);
                        TerrainRayHit gh;
                        if (world.QueryGroundSupport({sw.endFootPos.x, std::max(dropPos.y + 0.37f, sw.endFootPos.y + 0.10f), sw.endFootPos.z},
                                                     {sw.endFootPos.x, dropPos.y - 0.35f, sw.endFootPos.z},
                                                     45.0f,
                                                     gh,
                                                     /*includeRamps=*/true))
                        {
                            dropPos = glm::vec3(sw.endFootPos.x, sw.steppedUp ? std::max(gh.point.y, sw.endFootPos.y) : gh.point.y, sw.endFootPos.z);
                        }
                        if (dropPos.z > -0.58f)
                        {
                            yAfterEdge = dropPos.y;
                            break;
                        }
                    }
                    Check(dropPos.z > -0.58f && yAfterEdge < 0.02f,
                          fmt::format("P1 regression: walking down off 0.18m step drops cleanly without coyote hover (z={:.3f}, y={:.3f})",
                                      dropPos.z, yAfterEdge));
                }

                // (b) Sliding diagonally along a vertical side wall on flat ground must NOT elevator-climb,
                // and stepping into a 0.20 m step under a 1.80 m low ceiling while hugging that side wall must stay blocked.
                {
                    StaticMeshDesc wallCeilMesh;
                    auto addWC = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                    {
                        const uint32_t base = static_cast<uint32_t>(wallCeilMesh.vertices.size());
                        wallCeilMesh.vertices.insert(wallCeilMesh.vertices.end(), {a, b, c, d});
                        wallCeilMesh.indices.insert(wallCeilMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                    };
                    // Floor Y = 0
                    addWC({-2, 0, 2}, {2, 0, 2}, {2, 0, -2}, {-2, 0, -2});
                    // Vertical side wall at X = -0.30 (facing +X)
                    addWC({-0.30f, 0, -2}, {-0.30f, 0, 2}, {-0.30f, 2.2f, 2}, {-0.30f, 2.2f, -2});
                    // 0.20 m step at Z = -0.60
                    addWC({-0.30f, 0, -0.60f}, {2, 0, -0.60f}, {2, 0.20f, -0.60f}, {-0.30f, 0.20f, -0.60f});
                    addWC({-0.30f, 0.20f, -0.60f}, {2, 0.20f, -0.60f}, {2, 0.20f, -2}, {-0.30f, 0.20f, -2});
                    // Low ceiling at Y = 1.80 (facing -Y)
                    addWC({-0.30f, 1.80f, -2}, {2, 1.80f, -2}, {2, 1.80f, 2}, {-0.30f, 1.80f, 2});

                    Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&wallCeilMesh, 1), error),
                          "P1 regression: set side-wall + low-ceiling mesh: " + error);

                    glm::vec3 slidePos(0.0f, 0.0f, 1.20f);
                    float maxSlideY = 0.0f;
                    for (int f = 0; f < 60; ++f)
                    {
                        CapsuleSweepResult sw;
                        world.CapsuleSweepMove(slidePos, glm::vec3(-0.01f, 0.0f, -0.01f), 0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, sw);
                        TerrainRayHit gh;
                        if (world.QueryGroundSupport({sw.endFootPos.x, std::max(slidePos.y + 0.37f, sw.endFootPos.y + 0.10f), sw.endFootPos.z},
                                                     {sw.endFootPos.x, slidePos.y - 0.35f, sw.endFootPos.z},
                                                     45.0f,
                                                     gh,
                                                     /*includeRamps=*/true))
                        {
                            slidePos = glm::vec3(sw.endFootPos.x, sw.steppedUp ? std::max(gh.point.y, sw.endFootPos.y) : gh.point.y, sw.endFootPos.z);
                        }
                        maxSlideY = std::max(maxSlideY, slidePos.y);
                    }
                    Check(maxSlideY < 0.005f && slidePos.z < 0.70f,
                          fmt::format("P1 regression: flat-ground wall sliding does not elevator-climb (z={:.3f}, maxY={:.4f})",
                                      slidePos.z, maxSlideY));

                    CapsuleSweepResult swWallLowCeil;
                    world.CapsuleSweepMove(glm::vec3(0.0f, 0.0f, -0.25f), glm::vec3(-0.02f, 0.0f, -0.30f),
                                           0.30f, 1.75f, 0.35f, 45.0f, /*grounded=*/true, swWallLowCeil);
                    Check(!swWallLowCeil.steppedUp && swWallLowCeil.hitWall,
                          fmt::format("P1 regression: wall-hugging Step-Up stays blocked under low ceiling (steppedUp={}, hitWall={}, z={:.3f})",
                                      swWallLowCeil.steppedUp, swWallLowCeil.hitWall, swWallLowCeil.endFootPos.z));
                }
            }

            // Station 05 PerBone wall-contact regression: hand_r touching a static wall must NOT shove
            // the character's locomotion root away from the wall, while pelvis still blocks walls cleanly.
            {
                StaticMeshDesc wallMesh;
                auto addQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    const uint32_t base = static_cast<uint32_t>(wallMesh.vertices.size());
                    wallMesh.vertices.insert(wallMesh.vertices.end(), {a, b, c, d});
                    wallMesh.indices.insert(wallMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                };
                addQ({-2, 0, -1.2f}, {2, 0, -1.2f}, {2, 2.4f, -1.2f}, {-2, 2.4f, -1.2f});
                Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&wallMesh, 1), error),
                      "PerBone wall regression: set wall mesh: " + error);

                CollisionProfile limbProf;
                limbProf.path = "<limb-wall-test>";
                CollisionShapeDesc pelvisS;
                pelvisS.bone = "pelvis";
                pelvisS.nodeIndex = 0;
                pelvisS.type = CollisionShapeDesc::Type::Sphere;
                pelvisS.radius = 0.18f;
                CollisionShapeDesc handS;
                handS.bone = "hand_r";
                handS.nodeIndex = 1;
                handS.type = CollisionShapeDesc::Type::Box;
                handS.halfExtents = glm::vec3(0.06f, 0.12f, 0.08f);
                limbProf.shapes = {pelvisS, handS};

                Check(world.AddBody(0, limbProf, CollisionBodyKind::PerBone, glm::vec3(0.0f, 0.0f, -0.72f), error),
                      "PerBone wall regression: AddBody: " + error);
                // Pelvis stands comfortably 0.48 m off the wall; hand_r reaches onto the wall face (Z = -1.20)
                CollisionShapePose poses[2];
                poses[0].position = glm::vec3(0.0f, 0.95f, -0.72f);
                poses[1].position = glm::vec3(0.0f, 1.30f, -1.19f);
                world.SetBodyPose(0, glm::vec3(0.0f, 0.0f, -0.72f), poses);
                world.Step(1.0f / 60.0f);
                Check(world.Resolve().empty() && (world.ContactShapeMask(0) & 2u) != 0u,
                      "PerBone wall regression: hand_r touching wall records contact bit without root pushback");

                // Pelvis penetrating the wall still pushes the character root back cleanly
                poses[0].position = glm::vec3(0.0f, 0.95f, -1.10f);
                world.SetBodyPose(0, glm::vec3(0.0f, 0.0f, -1.10f), poses);
                world.Step(1.0f / 60.0f);
                const auto pWall = world.Resolve();
                Check(pWall.size() == 1 && pWall[0].delta.z > 0.05f,
                      fmt::format("PerBone wall regression: pelvis still blocks wall (+Z push={:.3f})",
                                  pWall.empty() ? 0.0f : pWall[0].delta.z));
                world.RemoveBody(0);
            }

            world.Shutdown();
        }

        void TestKccSteepSlopeLocomotion()
        {
            fmt::print("\n-- KCC grounded steep-slope locomotion (downhill / uphill slide / idle slide / Contact_Lab St03) --\n");
            CollisionWorld world;
            CollisionThreadingPolicy single;
            single.mode = CollisionThreadingPolicy::Mode::Single;
            std::string error;
            Check(world.Init(16, single, error), "KCC slope test: world init: " + error);

            auto makeTerrainQuery = [&](float maxSlopeDeg = 45.0f, float maxStep = 0.35f) -> TerrainQuery
            {
                TerrainQuery q;
                q.maxSlopeAngleDeg = maxSlopeDeg;
                q.maxStepHeight = maxStep;
                q.raycast = [&world, maxSlopeDeg](const glm::vec3& from, const glm::vec3& to) -> TerrainProbeResult
                {
                    TerrainRayHit hit;
                    TerrainProbeResult out;
                    if (world.QueryGroundSupport(from, to, maxSlopeDeg, hit, /*includeRamps=*/true))
                    {
                        out.hit = true;
                        out.point = hit.point;
                        out.normal = hit.normal;
                    }
                    return out;
                };
                q.capsuleSweep = [&world](const glm::vec3& startFootPos,
                                          const glm::vec3& desiredDeltaXZ,
                                          float radius,
                                          float totalHeight,
                                          float maxStepHeight,
                                          float maxSlopeAngleDeg,
                                          bool grounded) -> TerrainCapsuleSweepResult
                {
                    CapsuleSweepResult raw;
                    world.CapsuleSweepMove(
                            startFootPos, desiredDeltaXZ, radius, totalHeight, maxStepHeight, maxSlopeAngleDeg, grounded, raw);
                    TerrainCapsuleSweepResult out;
                    out.endFootPos = raw.endFootPos;
                    out.hitWall = raw.hitWall;
                    out.wallNormal = raw.wallNormal;
                    out.steppedUp = raw.steppedUp;
                    return out;
                };
                return q;
            };

            auto model = std::make_shared<Model>();
            model->SetModelFileNamePathForTest("UAL_Mannequin.asset.usda");
            auto inst = std::make_shared<ModelInstance>(model, glm::vec3(0.0f), glm::vec3(0.0f), 1.0f);
            ModelAndInstanceData dummyScene{};
            dummyScene.miModelInstances.push_back(inst);

            CharacterController ctrl;
            Check(ctrl.Init("", error), "KCC slope test: controller init: " + error);
            Check(ctrl.Attach(inst, error), "KCC slope test: controller attach: " + error);
            const TerrainQuery tq = makeTerrainQuery(45.0f, 0.35f);

            auto resetChar = [&](const glm::vec3& pos, float yawDeg)
            {
                inst->SetTranslation(pos);
                inst->SetRotation(glm::vec3(0.0f, yawDeg, 0.0f));
                ctrl.SyncMotionFromInstance(/*clearAirborne=*/true);
                CharacterInput zero{};
                ctrl.SetInput(zero);
                ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
            };

            // 1) Synthetic 60-deg steep cliff rising along -Z from Z = -1.0 (flat floor on Z >= -1.0).
            {
                StaticMeshDesc cliffMesh;
                auto addQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    const uint32_t base = static_cast<uint32_t>(cliffMesh.vertices.size());
                    cliffMesh.vertices.insert(cliffMesh.vertices.end(), {a, b, c, d});
                    cliffMesh.indices.insert(cliffMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                };
                const float tan60 = std::tan(glm::radians(60.0f));
                addQ({-6, 0, 4}, {6, 0, 4}, {6, 0, -1.0f}, {-6, 0, -1.0f});
                addQ({-6, 0, -1.0f}, {6, 0, -1.0f}, {6, 2.0f * tan60, -3.0f}, {-6, 2.0f * tan60, -3.0f});
                Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&cliffMesh, 1), error),
                      "KCC slope test: set 60-deg cliff mesh: " + error);

                // 1a) Straight uphill into 60-deg cliff must be blocked (no climbing).
                resetChar(glm::vec3(0.0f, 0.0f, -0.50f), 0.0f); // yaw=0 faces -Z
                CharacterInput inUp{};
                inUp.moveY = 1.0f;
                for (int f = 0; f < 45; ++f)
                {
                    ctrl.SetInput(inUp);
                    ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
                }
                const glm::vec3 upPos = inst->GetTranslation();
                Check(upPos.y <= 0.03f && upPos.z >= -1.05f,
                      fmt::format("KCC: 60-deg cliff blocks straight uphill climb (y={:.3f}, z={:.3f})", upPos.y, upPos.z));

                // 1b) Diagonal input into 60-deg cliff must slide laterally along +X without climbing or freezing.
                resetChar(glm::vec3(0.0f, 0.0f, -0.68f), 0.0f);
                CharacterInput inDiag{};
                inDiag.moveX = 1.0f;
                inDiag.moveY = 1.0f;
                for (int f = 0; f < 45; ++f)
                {
                    ctrl.SetInput(inDiag);
                    ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
                }
                const glm::vec3 diagPos = inst->GetTranslation();
                Check(diagPos.x > 0.35f && diagPos.y <= 0.03f,
                      fmt::format("KCC: 60-deg cliff slides laterally on diagonal input (x={:.3f}, y={:.3f}, z={:.3f})",
                                  diagPos.x, diagPos.y, diagPos.z));

                // 1c) Small-angle diagonal crab-climb into 60-deg cliff must NOT gain elevation (exploit guard).
                resetChar(glm::vec3(0.0f, 0.0f, -0.68f), 0.0f);
                CharacterInput inCrab{};
                inCrab.moveX = 1.0f;
                inCrab.moveY = 0.1f;
                for (int f = 0; f < 120; ++f)
                {
                    ctrl.SetInput(inCrab);
                    ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
                }
                const glm::vec3 crabPos = inst->GetTranslation();
                Check(crabPos.x > 0.50f && crabPos.y <= 0.03f,
                      fmt::format("KCC: 60-deg cliff blocks small-angle crab-climb exploit (x={:.3f}, y={:.3f}, z={:.3f})",
                                  crabPos.x, crabPos.y, crabPos.z));

                // 1d) Standing idle mid-way on unsupported 60-deg cliff must slide downhill toward flat floor.
                const float midZ = -1.60f;
                const float midY = (-1.0f - midZ) * tan60;
                inst->SetTranslation(glm::vec3(0.0f, midY, midZ));
                inst->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                ctrl.SyncMotionFromInstance(/*clearAirborne=*/true);
                CharacterInput inIdle{};
                for (int f = 0; f < 45; ++f)
                {
                    ctrl.SetInput(inIdle);
                    ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
                }
                const glm::vec3 idleSlidePos = inst->GetTranslation();
                Check(idleSlidePos.z > midZ + 0.35f && idleSlidePos.y < midY - 0.50f,
                      fmt::format("KCC: idle on unsupported 60-deg cliff slides downhill (z={:.3f}->{:.3f}, y={:.3f}->{:.3f})",
                                  midZ, idleSlidePos.z, midY, idleSlidePos.y));

                // 1e) Holding W straight uphill while already mid-way on 60-deg cliff must still slide downhill (no Spider-Man hover).
                inst->SetTranslation(glm::vec3(0.0f, midY, midZ));
                inst->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                ctrl.SyncMotionFromInstance(/*clearAirborne=*/true);
                for (int f = 0; f < 45; ++f)
                {
                    ctrl.SetInput(inUp);
                    ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
                }
                const glm::vec3 midUpPos = inst->GetTranslation();
                Check(midUpPos.z > midZ + 0.35f && midUpPos.y < midY - 0.50f,
                      fmt::format("KCC: holding W mid-way on 60-deg cliff still slides downhill (z={:.3f}->{:.3f}, y={:.3f}->{:.3f})",
                                  midZ, midUpPos.z, midY, midUpPos.y));
            }

            // 1f) Standing idle on a near-vertical 85-deg cliff face must detach into airborne instead of gluing to the wall.
            {
                StaticMeshDesc wallSlopeMesh;
                auto addQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    const uint32_t base = static_cast<uint32_t>(wallSlopeMesh.vertices.size());
                    wallSlopeMesh.vertices.insert(wallSlopeMesh.vertices.end(), {a, b, c, d});
                    wallSlopeMesh.indices.insert(wallSlopeMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                };
                const float tan85 = std::tan(glm::radians(85.0f));
                addQ({-4, 0, 4}, {4, 0, 4}, {4, 0, -1.0f}, {-4, 0, -1.0f});
                addQ({-4, 0, -1.0f}, {4, 0, -1.0f}, {4, 0.5f * tan85, -1.5f}, {-4, 0.5f * tan85, -1.5f});
                Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&wallSlopeMesh, 1), error),
                      "KCC slope test: set 85-deg cliff mesh: " + error);

                const float wallZ = -1.20f;
                const float wallY = (-1.0f - wallZ) * tan85;
                inst->SetTranslation(glm::vec3(0.0f, wallY, wallZ));
                inst->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                ctrl.SyncMotionFromInstance(/*clearAirborne=*/true);
                CharacterInput inIdle{};
                bool detachedAirborne = false;
                for (int f = 0; f < 10; ++f)
                {
                    ctrl.SetInput(inIdle);
                    ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
                    if (ctrl.Motion().airborne)
                    {
                        detachedAirborne = true;
                    }
                }
                Check(detachedAirborne && inst->GetTranslation().y < wallY - 0.05f,
                      fmt::format("KCC: idle on 85-deg near-vertical cliff detaches airborne (airborne={}, y={:.3f}->{:.3f})",
                                  detachedAirborne, wallY, inst->GetTranslation().y));
            }

            // 2) Exact Contact_Lab Station 03 regression (my_replay.replay.json coordinates on 49.13-deg Face #68).
            {
                const std::string labUsd = "environments/contact_lab/Contact_Lab.rmodel";
                UsdCollisionMesh labMesh;
                Check(LoadUsdCollisionMesh(labUsd, "LOD0", labMesh), "KCC St03 regression: load Contact_Lab LOD0 mesh");
                StaticMeshDesc labDesc;
                labDesc.vertices = std::move(labMesh.vertices);
                labDesc.indices = std::move(labMesh.indices);
                Check(world.SetStaticScene({}, std::span<const StaticMeshDesc>(&labDesc, 1), error),
                      "KCC St03 regression: set Contact_Lab static mesh: " + error);

                const glm::vec3 startPos(3.988966f, 0.236845f, 4.941862f);
                resetChar(startPos, -47.40f);
                CharacterInput inFwd{};
                inFwd.moveY = 1.0f;
                inFwd.hasTargetYaw = true;
                inFwd.targetYawDeg = -47.40f;
                bool everAirborne = false;
                for (int f = 0; f < 90; ++f)
                {
                    ctrl.SetInput(inFwd);
                    ctrl.Update(1.0f / 60.0f, dummyScene, &tq);
                    if (ctrl.Motion().airborne)
                    {
                        everAirborne = true;
                    }
                }
                const glm::vec3 endPos = inst->GetTranslation();
                const float travelXZ = glm::length(glm::vec2(endPos.x - startPos.x, endPos.z - startPos.z));
                Check(travelXZ > 1.2f && !everAirborne && endPos.y < 0.05f,
                      fmt::format("KCC St03 regression: walks cleanly downhill off 49.1-deg rock facet (travel={:.2f}m, end=({:.2f},{:.2f},{:.2f}), airborne={})",
                                  travelXZ, endPos.x, endPos.y, endPos.z, everAirborne));
            }

            ctrl.Detach();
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
        TestDualChannelRampAndCapsuleSweep();
        TestKccSteepSlopeLocomotion();
        fmt::print("\nCollision result: {}/{} passed\n", gChecks - gFails, gChecks);
        return gFails;
    }
} // namespace RAnimation
