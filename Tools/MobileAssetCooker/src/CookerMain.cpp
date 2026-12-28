#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include <fmt/base.h>
#include <fmt/color.h>
#include <fmt/format.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <nlohmann/json.hpp>

#include <pxr/pxr.h>
#include <pxr/base/gf/vec3d.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>
#include <pxr/base/vt/dictionary.h>
#include <pxr/base/vt/value.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/sdf/reference.h>
#include <pxr/usd/sdf/schema.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/relationship.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/boundable.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include <pxr/usd/usdGeom/xformable.h>

#include <AnimGraph/AnimGraphUsdIo.h>
#include <Behavior/BehaviorSystem.h>
#include <Behavior/BehaviorTreeAsset.h>
#include <Model/EntityId.h>
#include <Model/LevelStatics.h>
#include <Model/UsdModelLoader.h>
#include <Tools/Camera.h>
#include <MobileAssetFormat/MobileManifest.h>
#include <MobileAssetFormat/MobileModelFile.h>

#include "UsdConversion.h"
#include "UsdPluginRegistration.h"

PXR_NAMESPACE_USING_DIRECTIVE

using namespace RAnimation;
using Json = nlohmann::json;
namespace fs = std::filesystem;

namespace
{
    std::string ToForward(std::string s)
    {
        std::replace(s.begin(), s.end(), '\\', '/');
        return s;
    }

    bool StartsWith(const std::string& s, const char* prefix)
    {
        const size_t n = std::char_traits<char>::length(prefix);
        return s.size() >= n && s.compare(0, n, prefix) == 0;
    }

    bool EndsWith(const std::string& s, const char* suffix)
    {
        const size_t n = std::char_traits<char>::length(suffix);
        return s.size() >= n && s.compare(s.size() - n, n, suffix) == 0;
    }

    void ReplaceSuffix(std::string& s, const char* oldS, const char* newS)
    {
        const size_t n = std::char_traits<char>::length(oldS);
        if (s.size() >= n && s.compare(s.size() - n, n, oldS) == 0)
        {
            s.replace(s.size() - n, n, newS);
        }
    }

    std::string LogicalPathForAsset(const std::string& absOrRelPath)
    {
        std::string s = ToForward(fs::path(absOrRelPath).lexically_normal().generic_string());
        auto stripAfter = [&](const char* marker, const char* prefix) -> bool
        {
            const size_t pos = s.find(marker);
            if (pos == std::string::npos) return false;
            s = std::string(prefix) + s.substr(pos + std::char_traits<char>::length(marker));
            return true;
        };
        if (!stripAfter("Assets/SkeletalAnimIK/", ""))
        {
            if (!stripAfter("Assets/SkeletalAnimControls/", ""))
            {
                if (!stripAfter("Assets/SkeletalAnimCollision/", ""))
                {
                    if (!stripAfter("Assets/SkeletalAnimation/", ""))
                    {
                        stripAfter("Assets/SkeletalAnimMobile/", "");
                    }
                }
            }
        }
        ReplaceSuffix(s, ".asset.usda", ".rmodel");
        ReplaceSuffix(s, ".asset.usd", ".rmodel");
        ReplaceSuffix(s, ".asset.usdc", ".rmodel");
        ReplaceSuffix(s, ".static.usda", ".rmodel");
        ReplaceSuffix(s, ".static.usd", ".rmodel");
        ReplaceSuffix(s, ".static.usdc", ".rmodel");
        ReplaceSuffix(s, ".level.usda", ".level.json");
        ReplaceSuffix(s, ".animgraph.usda", ".animgraph.json");
        ReplaceSuffix(s, ".statemachine.usda", ".statemachine.json");
        ReplaceSuffix(s, ".behaviortree.usda", ".behaviortree.json");
        ReplaceSuffix(s, ".blackboard.usda", ".blackboard.json");
        if (EndsWith(s, ".usda"))
        {
            ReplaceSuffix(s, ".usda", ".rmodel");
        }
        while (!s.empty() && s.front() == '/') s.erase(s.begin());
        return s;
    }

    bool WriteJsonToFile(const fs::path& dst, const Json& j, std::string& outErr)
    {
        try
        {
            if (dst.has_parent_path()) fs::create_directories(dst.parent_path());
        }
        catch (const std::exception& e)
        {
            outErr = e.what();
            return false;
        }
        std::ofstream os(dst, std::ios::binary | std::ios::trunc);
        if (!os.is_open())
        {
            outErr = fmt::format("cannot open '{}' for writing", dst.generic_string());
            return false;
        }
        os << j.dump(2) << "\n";
        return os.good();
    }

    bool CopyFileEnsuringDir(const fs::path& src, const fs::path& dst)
    {
        std::error_code ec;
        if (!fs::exists(src, ec)) return false;
        if (dst.has_parent_path()) fs::create_directories(dst.parent_path(), ec);
        return fs::copy_file(src, dst, fs::copy_options::overwrite_existing, ec);
    }

    Json Vec3ToJson(const glm::vec3& v)
    {
        return Json::array({v.x, v.y, v.z});
    }

    // ---- USD helpers matching SkeletalAnimIK/src/Model/UsdSceneExporter.cpp ----
    std::string ReadStringAttr(const UsdPrim& prim, const char* name)
    {
        std::string out;
        if (const UsdAttribute a = prim.GetAttribute(TfToken(name)))
        {
            a.Get(&out);
        }
        return out;
    }

    bool ReadFloatAttr(const UsdPrim& prim, const char* name, float& out)
    {
        if (const UsdAttribute a = prim.GetAttribute(TfToken(name)))
        {
            float f = 0.0f;
            if (a.Get(&f)) { out = f; return true; }
            double d = 0.0;
            if (a.Get(&d)) { out = static_cast<float>(d); return true; }
        }
        return false;
    }

    bool ReadIntAttr(const UsdPrim& prim, const char* name, int& out)
    {
        if (const UsdAttribute a = prim.GetAttribute(TfToken(name)))
        {
            int v = 0;
            if (a.Get(&v)) { out = v; return true; }
        }
        return false;
    }

    bool NumberFrom(const VtValue& v, double& out)
    {
        if (v.IsHolding<float>()) out = v.Get<float>();
        else if (v.IsHolding<double>()) out = v.Get<double>();
        else if (v.IsHolding<int>()) out = v.Get<int>();
        else if (v.IsHolding<int64_t>()) out = static_cast<double>(v.Get<int64_t>());
        else if (v.IsHolding<unsigned int>()) out = v.Get<unsigned int>();
        else if (v.IsHolding<uint64_t>()) out = static_cast<double>(v.Get<uint64_t>());
        else if (v.IsHolding<bool>()) out = v.Get<bool>() ? 1.0 : 0.0;
        else return false;
        return true;
    }

    bool BoxFromPrim(const UsdPrim& prim, const glm::mat4& world, MobileFormat::StaticBoxBlob& out)
    {
        VtVec3fArray extent;
        if (const UsdGeomBoundable b(prim); !b || !b.GetExtentAttr().Get(&extent) || extent.size() < 2)
        {
            return false;
        }
        const glm::vec3 lo(extent[0][0], extent[0][1], extent[0][2]);
        const glm::vec3 hi(extent[1][0], extent[1][1], extent[1][2]);
        const glm::vec3 localCenter = 0.5f * (lo + hi);
        const glm::vec3 localHalf = 0.5f * (hi - lo);

        glm::vec3 c0(world[0]), c1(world[1]), c2(world[2]);
        const float sx = glm::length(c0);
        const float sy = glm::length(c1);
        const float sz = glm::length(c2);
        if (sx < 1e-6f || sy < 1e-6f || sz < 1e-6f) return false;

        glm::mat3 rot(c0 / sx, c1 / sy, c2 / sz);
        if (glm::determinant(rot) < 0.0f) rot[2] = -rot[2];

        out.center = glm::vec3(world * glm::vec4(localCenter, 1.0f));
        out.rotation = glm::normalize(glm::quat_cast(rot));
        out.halfExtents = glm::vec3(localHalf.x * sx, localHalf.y * sy, localHalf.z * sz);
        return true;
    }

    bool ExtractLevelStaticsFromUsd(const std::string& staticLayerPath,
                                    MobileFormat::LevelStaticsBlob& out)
    {
        detail::RegisterUsdPluginsOnce();
        UsdStageRefPtr stage = UsdStage::Open(staticLayerPath);
        if (!stage) return false;

        const glm::mat4 stageToCanonical = detail::usdconv::StageToCanonicalMatrix(stage);
        UsdGeomXformCache xformCache(UsdTimeCode::Default());

        struct RawRailVertex { std::string route, path; int index = -1; float radius = 0.032f; glm::vec3 pos{0.0f}; };
        struct RawLadderVertex {
            std::string route, path; int index = -1;
            float radius = 0.019f, rungSpacing = 0.30f, width = 0.52f, topOffset = 0.58f;
            glm::vec3 pos{0.0f}, frontNormal{0.0f, 0.0f, 1.0f};
        };
        std::vector<RawRailVertex> railVertices;
        std::vector<RawLadderVertex> ladderVertices;

        for (const UsdPrim& prim : stage->Traverse())
        {
            const std::string name = prim.GetName().GetString();
            const std::string path = prim.GetPath().GetString();
            const std::string collider = ReadStringAttr(prim, "ranim:collider");
            const std::string marker = ReadStringAttr(prim, "ranim:marker");
            const glm::mat4 world = stageToCanonical * detail::usdconv::GlmFromGf(xformCache.GetLocalToWorldTransform(prim));

            if (!collider.empty() && collider == "box")
            {
                MobileFormat::StaticColliderBlob c{};
                c.name = name;
                c.path = path;
                const std::string tag = ReadStringAttr(prim, "ranim:collisionTag");
                if (tag == "boundary" || (tag.empty() && StartsWith(name, "BND_")))
                    c.tag = static_cast<uint8_t>(StaticColliderTag::Boundary);
                else if (tag == "stair_ramp")
                    c.tag = static_cast<uint8_t>(StaticColliderTag::StairRamp);
                else
                    c.tag = static_cast<uint8_t>(StaticColliderTag::Obstacle);
                if (BoxFromPrim(prim, world, c.box))
                {
                    out.colliders.push_back(std::move(c));
                }
            }

            if (marker == "zone")
            {
                MobileFormat::StaticZoneBlob z{};
                z.name = StartsWith(name, "ZONE_") ? name.substr(5) : name;
                z.path = path;
                if (BoxFromPrim(prim, world, z.box))
                {
                    out.zones.push_back(std::move(z));
                }
            }
            else if (marker == "waypoint" || marker == "spawn")
            {
                MobileFormat::StaticMarkerBlob m{};
                m.name = name;
                m.path = path;
                m.kind = marker == "spawn" ? 1u : 0u;
                m.position = glm::vec3(world[3]);
                const glm::vec3 fwd = glm::mat3(world) * glm::vec3(0.0f, 0.0f, -1.0f);
                const glm::vec3 flat(fwd.x, 0.0f, fwd.z);
                m.forward = glm::length(flat) > 1e-6f ? glm::normalize(flat) : glm::vec3(0.0f, 0.0f, -1.0f);
                ReadFloatAttr(prim, "ranim:radius", m.radius);
                if (m.kind == 0u)
                {
                    m.route = ReadStringAttr(prim, "ranim:route");
                    int idx = -1;
                    const bool hasIdx = ReadIntAttr(prim, "ranim:index", idx);
                    const size_t lastU = name.find_last_of('_');
                    if (StartsWith(name, "WP_") && lastU != std::string::npos && lastU > 3)
                    {
                        if (m.route.empty()) m.route = name.substr(3, lastU - 3);
                        if (!hasIdx)
                        {
                            const std::string digits = name.substr(lastU + 1);
                            if (!digits.empty() && std::all_of(digits.begin(), digits.end(), ::isdigit))
                                idx = std::stoi(digits);
                        }
                    }
                    m.index = idx;
                }
                out.markers.push_back(std::move(m));
            }
            else if (marker == "handrail")
            {
                RawRailVertex rv{};
                rv.path = path;
                rv.pos = glm::vec3(world[3]);
                rv.route = ReadStringAttr(prim, "ranim:route");
                int idx = -1;
                const bool hasIdx = ReadIntAttr(prim, "ranim:index", idx);
                float rad = 0.032f;
                if (ReadFloatAttr(prim, "ranim:radius", rad) && rad > 1e-4f) rv.radius = rad;
                const size_t lastU = name.find_last_of('_');
                if (StartsWith(name, "RAIL_") && lastU != std::string::npos && lastU > 5)
                {
                    if (rv.route.empty()) rv.route = name.substr(5, lastU - 5);
                    if (!hasIdx)
                    {
                        const std::string digits = name.substr(lastU + 1);
                        if (!digits.empty() && std::all_of(digits.begin(), digits.end(), ::isdigit))
                            idx = std::stoi(digits);
                    }
                }
                rv.index = idx;
                if (!rv.route.empty() && rv.index >= 0) railVertices.push_back(std::move(rv));
            }
            else if (marker == "ladder")
            {
                RawLadderVertex lv{};
                lv.path = path;
                lv.pos = glm::vec3(world[3]);
                const glm::vec3 rawF = glm::mat3(world) * glm::vec3(0.0f, 0.0f, 1.0f);
                const glm::vec3 flatF(rawF.x, 0.0f, rawF.z);
                lv.frontNormal = glm::length(flatF) > 1e-6f ? glm::normalize(flatF) : glm::vec3(0.0f, 0.0f, 1.0f);
                lv.route = ReadStringAttr(prim, "ranim:route");
                int idx = -1;
                const bool hasIdx = ReadIntAttr(prim, "ranim:index", idx);
                float tmp = 0.0f;
                if (ReadFloatAttr(prim, "ranim:radius", tmp) && tmp > 1e-4f) lv.radius = tmp;
                if (ReadFloatAttr(prim, "ranim:rungSpacing", tmp) && tmp > 0.05f) lv.rungSpacing = tmp;
                if (ReadFloatAttr(prim, "ranim:width", tmp) && tmp > 0.15f) lv.width = tmp;
                if (ReadFloatAttr(prim, "ranim:topOffset", tmp) && tmp > 0.10f) lv.topOffset = tmp;
                const size_t lastU = name.find_last_of('_');
                if (StartsWith(name, "LADDER_") && lastU != std::string::npos && lastU > 7)
                {
                    if (lv.route.empty()) lv.route = name.substr(7, lastU - 7);
                    if (!hasIdx)
                    {
                        const std::string digits = name.substr(lastU + 1);
                        if (!digits.empty() && std::all_of(digits.begin(), digits.end(), ::isdigit))
                            idx = std::stoi(digits);
                    }
                }
                lv.index = idx;
                if (!lv.route.empty() && lv.index >= 0) ladderVertices.push_back(std::move(lv));
            }
            else if (const std::string ikSt = ReadStringAttr(prim, "ranim:ikStation"); !ikSt.empty())
            {
                MobileFormat::StaticIKStationBlob st{};
                st.name = name;
                st.path = path;
                st.stationType = ikSt;
                st.position = glm::vec3(world[3]);
                const glm::vec3 fwd = glm::mat3(world) * glm::vec3(0.0f, 0.0f, -1.0f);
                const glm::vec3 flat(fwd.x, 0.0f, fwd.z);
                st.forward = glm::length(flat) > 1e-6f ? glm::normalize(flat) : glm::vec3(0.0f, 0.0f, -1.0f);
                out.ikStations.push_back(std::move(st));
            }
        }

        // Assemble handrails
        std::vector<std::string> railNames;
        for (const auto& rv : railVertices)
            if (std::find(railNames.begin(), railNames.end(), rv.route) == railNames.end())
                railNames.push_back(rv.route);
        for (const auto& rName : railNames)
        {
            std::vector<const RawRailVertex*> verts;
            for (const auto& rv : railVertices) if (rv.route == rName) verts.push_back(&rv);
            std::stable_sort(verts.begin(), verts.end(), [](auto* a, auto* b) { return a->index < b->index; });
            if (verts.size() < 2) continue;
            MobileFormat::StaticHandrailBlob hr{};
            hr.name = rName;
            hr.tubeRadius = verts.front()->radius;
            for (const auto* v : verts) hr.points.push_back(v->pos);
            out.handrails.push_back(std::move(hr));
        }

        // Assemble ladders
        std::vector<std::string> ladderNames;
        for (const auto& lv : ladderVertices)
            if (std::find(ladderNames.begin(), ladderNames.end(), lv.route) == ladderNames.end())
                ladderNames.push_back(lv.route);
        for (const auto& lName : ladderNames)
        {
            std::vector<const RawLadderVertex*> verts;
            for (const auto& lv : ladderVertices) if (lv.route == lName) verts.push_back(&lv);
            std::stable_sort(verts.begin(), verts.end(), [](auto* a, auto* b) { return a->index < b->index; });
            if (verts.size() < 2) continue;
            const RawLadderVertex* bot = verts.front()->pos.y <= verts.back()->pos.y ? verts.front() : verts.back();
            const RawLadderVertex* top = verts.front()->pos.y <= verts.back()->pos.y ? verts.back() : verts.front();
            MobileFormat::StaticLadderBlob ld{};
            ld.name = lName;
            ld.bottomCenter = bot->pos;
            ld.topCenter = top->pos;
            ld.frontNormal = bot->frontNormal;
            ld.rungRadius = bot->radius;
            ld.rungSpacing = bot->rungSpacing;
            ld.width = bot->width;
            ld.topLandingDepth = bot->topOffset;
            out.ladders.push_back(std::move(ld));
        }

        return true;
    }

    // ---- Cook one USD model/static layer into .rmodel + copy textures/ik/trstex ----
    bool CookModelAsset(const fs::path& usdPath,
                        bool isStaticLayer,
                        const fs::path& bundleRoot,
                        MobileFormat::CompressionType compression,
                        size_t& totalRawBytes,
                        size_t& totalCookedBytes)
    {
        UsdLoadedModel loaded{};
        if (!LoadUsdModel(usdPath.generic_string(), loaded))
        {
            fmt::print(stderr, fg(fmt::color::red), "CookModelAsset: LoadUsdModel failed for '{}'\n", usdPath.generic_string());
            return false;
        }

        MobileFormat::MobileModelBlob blob{};
        blob.rootTransform = loaded.rootTransform;

        blob.nodes.reserve(loaded.nodes.size());
        for (const auto& n : loaded.nodes)
        {
            blob.nodes.push_back({n.name, n.parentIndex, n.localTransform});
        }
        blob.bones.reserve(loaded.bones.size());
        for (const auto& b : loaded.bones)
        {
            blob.bones.push_back({b.name, b.inverseBindMatrix});
        }
        blob.meshes.reserve(loaded.meshes.size());
        for (const auto& m : loaded.meshes)
        {
            MobileFormat::MeshBlob mb{};
            mb.usesPBRColors = m.usesPBRColors;
            mb.indices = m.indices;
            mb.vertices.reserve(m.vertices.size());
            for (const auto& v : m.vertices)
            {
                mb.vertices.push_back({v.position, v.color, v.normal, v.uv, v.boneNumber, v.boneWeight});
            }
            for (const auto& [tt, name] : m.textures)
            {
                mb.textures.push_back({static_cast<uint8_t>(tt), name});
            }
            blob.meshes.push_back(std::move(mb));
        }
        blob.animClips.reserve(loaded.animClips.size());
        for (const auto& clip : loaded.animClips)
        {
            MobileFormat::AnimClipBlob cb{};
            cb.name = clip.name;
            cb.duration = clip.duration;
            cb.ticksPerSecond = clip.ticksPerSecond;
            cb.loop = clip.loop;
            cb.hasRootMotion = clip.hasRootMotion;
            cb.overlayMask = clip.overlayMask;
            for (const auto& mk : clip.markers) cb.markers.push_back({mk.frame, mk.timeSec, mk.name});
            for (const auto& ch : clip.channels)
            {
                MobileFormat::AnimChannelBlob dch{};
                dch.nodeName = ch.nodeName;
                dch.preState = static_cast<uint8_t>(ch.preState);
                dch.postState = static_cast<uint8_t>(ch.postState);
                dch.translationTimings = ch.translationTimings;
                dch.translations = ch.translations;
                dch.rotationTimings = ch.rotationTimings;
                dch.rotations = ch.rotations;
                dch.scaleTimings = ch.scaleTimings;
                dch.scalings = ch.scalings;
                cb.channels.push_back(std::move(dch));
            }
            blob.animClips.push_back(std::move(cb));
        }

        // Copy referenced textures into bundle/textures/<filename>
        for (const auto& tex : loaded.textures)
        {
            const fs::path srcTex(tex.absolutePath);
            const std::string logicalTex = "textures/" + srcTex.filename().generic_string();
            CopyFileEnsuringDir(srcTex, bundleRoot / logicalTex);
            blob.textures.push_back({tex.name, logicalTex});
        }

        // Extract collision LODs (or default static mesh soup) for static assets/environments/props.
        if (loaded.bones.empty())
        {
            std::vector<std::string> lods = QueryUsdLodVariants(usdPath.generic_string());
            if (lods.empty())
            {
                UsdCollisionMesh cm{};
                if (LoadUsdCollisionMesh(usdPath.generic_string(), "", cm) && !cm.indices.empty())
                {
                    blob.collisionLods.push_back({"", std::move(cm.vertices), std::move(cm.indices)});
                }
            }
            else
            {
                for (const std::string& lod : lods)
                {
                    UsdCollisionMesh cm{};
                    if (LoadUsdCollisionMesh(usdPath.generic_string(), lod, cm) && !cm.indices.empty())
                    {
                        blob.collisionLods.push_back({lod, std::move(cm.vertices), std::move(cm.indices)});
                    }
                }
            }
        }

        if (isStaticLayer)
        {
            blob.hasLevelStatics = ExtractLevelStaticsFromUsd(usdPath.generic_string(), blob.levelStatics);
        }

        const std::string logicalModel = LogicalPathForAsset(usdPath.generic_string());
        const fs::path outModelPath = bundleRoot / logicalModel;
        std::string err;
        size_t rawSz = 0, finalSz = 0;
        if (!MobileFormat::WriteMobileModelFile(outModelPath.generic_string(), blob, compression, err, &rawSz, &finalSz))
        {
            fmt::print(stderr, fg(fmt::color::red), "WriteMobileModelFile failed '{}': {}\n", outModelPath.generic_string(), err);
            return false;
        }
        totalRawBytes += rawSz;
        totalCookedBytes += finalSz;
        const double ratio = rawSz > 0 ? (100.0 * static_cast<double>(finalSz) / static_cast<double>(rawSz)) : 100.0;
        fmt::print("  [rmodel] {} : {:.2f} MB -> {:.2f} MB ({:.1f}%, {} clips, {} lods)\n",
                   logicalModel,
                   rawSz / (1024.0 * 1024.0),
                   finalSz / (1024.0 * 1024.0),
                   ratio,
                   blob.animClips.size(),
                   blob.collisionLods.size());

        // Copy sibling .ik.json and baked/<Stem>.trstex if present.
        std::string stem = usdPath.filename().generic_string();
        for (const char* suf : {".asset.usda", ".static.usda", ".usda"})
        {
            if (EndsWith(stem, suf))
            {
                stem.erase(stem.size() - std::char_traits<char>::length(suf));
                break;
            }
        }
        const fs::path logicalDir = fs::path(logicalModel).parent_path();
        const fs::path ikSrc = usdPath.parent_path() / (stem + ".ik.json");
        if (fs::exists(ikSrc))
        {
            CopyFileEnsuringDir(ikSrc, bundleRoot / logicalDir / (stem + ".ik.json"));
        }
        const fs::path trsSrc = usdPath.parent_path() / "baked" / (stem + ".trstex");
        if (fs::exists(trsSrc))
        {
            CopyFileEnsuringDir(trsSrc, bundleRoot / logicalDir / "baked" / (stem + ".trstex"));
        }
        return true;
    }

    // ---- Cook .level.usda -> .level.json and collect referenced model/static/tree paths ----
    bool CookLevelUsd(const fs::path& levelUsdPath,
                      const fs::path& bundleRoot,
                      std::set<std::string>& outModelUsdPaths,
                      std::set<std::string>& outStaticLayerUsdPaths)
    {
        detail::RegisterUsdPluginsOnce();
        UsdStageRefPtr stage = UsdStage::Open(levelUsdPath.generic_string());
        if (!stage)
        {
            fmt::print(stderr, fg(fmt::color::red), "CookLevelUsd: cannot open '{}'\n", levelUsdPath.generic_string());
            return false;
        }

        const SdfLayerHandle rootLayer = stage->GetRootLayer();
        Json root = Json::object();
        root["version"] = 1;

        // Camera rig
        UsdPrim scenePrim = stage->GetDefaultPrim();
        if (!scenePrim) scenePrim = stage->GetPrimAtPath(SdfPath("/Scene"));
        CameraRig rig{};
        if (scenePrim)
        {
            auto readDict = [&](int idx) -> const VtDictionary*
            {
                const VtValue v = scenePrim.GetCustomDataByKey(TfToken(fmt::format("ranim:cam{}", idx)));
                return v.IsHolding<VtDictionary>() ? &v.Get<VtDictionary>() : nullptr;
            };
            const VtValue act = scenePrim.GetCustomDataByKey(TfToken("ranim:activeCamera"));
            if (act.IsHolding<int>()) rig.active = std::clamp(act.Get<int>(), 0, 3);

            auto getF = [](const VtDictionary& d, const char* k, float& dst) {
                if (auto it = d.find(k); it != d.end()) { double x = 0; if (NumberFrom(it->second, x)) dst = static_cast<float>(x); }
            };
            auto getI = [](const VtDictionary& d, const char* k, int& dst) {
                if (auto it = d.find(k); it != d.end()) { double x = 0; if (NumberFrom(it->second, x)) dst = static_cast<int>(x); }
            };
            auto getB = [](const VtDictionary& d, const char* k, bool& dst) {
                if (auto it = d.find(k); it != d.end()) { double x = 0; if (NumberFrom(it->second, x)) dst = (x != 0.0); }
            };
            auto getStr = [](const VtDictionary& d, const char* k, std::string& dst) {
                if (auto it = d.find(k); it != d.end() && it->second.IsHolding<std::string>()) dst = it->second.Get<std::string>();
            };
            auto getV3 = [](const VtDictionary& d, const char* k, glm::vec3& dst) {
                if (auto it = d.find(k); it != d.end()) {
                    if (it->second.IsHolding<GfVec3f>()) { auto v = it->second.Get<GfVec3f>(); dst = {v[0], v[1], v[2]}; }
                    else if (it->second.IsHolding<GfVec3d>()) { auto v = it->second.Get<GfVec3d>(); dst = {float(v[0]), float(v[1]), float(v[2])}; }
                }
            };
            auto readCommon = [&](const VtDictionary& d, CameraCommon& c) {
                int proj = static_cast<int>(c.projection); getI(d, "projection", proj); c.projection = static_cast<ProjectionType>(std::clamp(proj, 0, 1));
                getF(d, "fov", c.fovDeg); getF(d, "near", c.nearZ); getF(d, "far", c.farZ); getF(d, "orthoHalfHeight", c.orthoHalfHeight);
            };
            if (const auto* d = readDict(0)) {
                readCommon(*d, rig.free.common); getV3(*d, "position", rig.free.position);
                getF(*d, "yaw", rig.free.yawDeg); getF(*d, "pitch", rig.free.pitchDeg);
                getF(*d, "moveSpeed", rig.free.moveSpeed); getF(*d, "mouseSensitivity", rig.free.mouseSensitivity);
            }
            if (const auto* d = readDict(1)) {
                readCommon(*d, rig.firstPerson.common); getStr(*d, "headBoneName", rig.firstPerson.headBoneName);
                getV3(*d, "eyeOffset", rig.firstPerson.eyeOffset); getF(*d, "forwardPush", rig.firstPerson.forwardPush);
                getF(*d, "yaw", rig.firstPerson.yawDeg); getF(*d, "pitch", rig.firstPerson.pitchDeg);
                getF(*d, "roll", rig.firstPerson.rollDeg); getF(*d, "mouseSensitivity", rig.firstPerson.mouseSensitivity);
            }
            if (const auto* d = readDict(2)) {
                readCommon(*d, rig.thirdPerson.common); getStr(*d, "headBoneName", rig.thirdPerson.headBoneName);
                getF(*d, "pivotHeight", rig.thirdPerson.pivotHeight); getF(*d, "distance", rig.thirdPerson.distance);
                getF(*d, "pitch", rig.thirdPerson.pitchDeg); getF(*d, "yaw", rig.thirdPerson.yawDeg);
                getF(*d, "damping", rig.thirdPerson.damping); getF(*d, "zoomDamping", rig.thirdPerson.zoomDamping);
                getF(*d, "mouseSensitivity", rig.thirdPerson.mouseSensitivity); getF(*d, "scrollSpeed", rig.thirdPerson.scrollSpeed);
                int cm = static_cast<int>(rig.thirdPerson.controlMode); getI(*d, "controlMode", cm);
                rig.thirdPerson.controlMode = static_cast<ThirdPersonControlMode>(std::clamp(cm, 0, 1));
                getF(*d, "characterTurnRateDeg", rig.thirdPerson.characterTurnRateDeg);
                getB(*d, "springArmCollision", rig.thirdPerson.springArmCollision);
                getF(*d, "springArmMargin", rig.thirdPerson.springArmMargin);
            }
            if (const auto* d = readDict(3)) {
                readCommon(*d, rig.stationary.common); getV3(*d, "position", rig.stationary.position);
                getF(*d, "damping", rig.stationary.damping);
            }
        }

        auto serCommon = [](const CameraCommon& c) {
            return Json{{"projection", static_cast<int>(c.projection)}, {"fovDeg", c.fovDeg},
                        {"nearZ", c.nearZ}, {"farZ", c.farZ}, {"orthoHalfHeight", c.orthoHalfHeight}};
        };
        root["camera"] = Json{
                {"active", rig.active},
                {"free", {{"common", serCommon(rig.free.common)}, {"position", Vec3ToJson(rig.free.position)},
                          {"yawDeg", rig.free.yawDeg}, {"pitchDeg", rig.free.pitchDeg},
                          {"moveSpeed", rig.free.moveSpeed}, {"mouseSensitivity", rig.free.mouseSensitivity}}},
                {"firstPerson", {{"common", serCommon(rig.firstPerson.common)}, {"headBoneName", rig.firstPerson.headBoneName},
                                 {"eyeOffset", Vec3ToJson(rig.firstPerson.eyeOffset)}, {"forwardPush", rig.firstPerson.forwardPush},
                                 {"yawDeg", rig.firstPerson.yawDeg}, {"pitchDeg", rig.firstPerson.pitchDeg},
                                 {"rollDeg", rig.firstPerson.rollDeg}, {"mouseSensitivity", rig.firstPerson.mouseSensitivity}}},
                {"thirdPerson", {{"common", serCommon(rig.thirdPerson.common)}, {"headBoneName", rig.thirdPerson.headBoneName},
                                 {"pivotHeight", rig.thirdPerson.pivotHeight}, {"distance", rig.thirdPerson.distance},
                                 {"pitchDeg", rig.thirdPerson.pitchDeg}, {"yawDeg", rig.thirdPerson.yawDeg},
                                 {"damping", rig.thirdPerson.damping}, {"zoomDamping", rig.thirdPerson.zoomDamping},
                                 {"mouseSensitivity", rig.thirdPerson.mouseSensitivity}, {"scrollSpeed", rig.thirdPerson.scrollSpeed},
                                 {"controlMode", static_cast<int>(rig.thirdPerson.controlMode)},
                                 {"characterTurnRateDeg", rig.thirdPerson.characterTurnRateDeg},
                                 {"springArmCollision", rig.thirdPerson.springArmCollision},
                                 {"springArmMargin", rig.thirdPerson.springArmMargin}}},
                {"stationary", {{"common", serCommon(rig.stationary.common)}, {"position", Vec3ToJson(rig.stationary.position)},
                                {"damping", rig.stationary.damping}}},
        };

        // Static sublayers
        Json staticLayers = Json::array();
        for (const std::string& sub : rootLayer->GetSubLayerPaths())
        {
            const std::string absSub = ToForward(fs::path(rootLayer->ComputeAbsolutePath(sub)).lexically_normal().generic_string());
            outStaticLayerUsdPaths.insert(absSub);
            staticLayers.push_back(LogicalPathForAsset(absSub));
        }
        root["staticLayers"] = std::move(staticLayers);

        // Instances
        Json instances = Json::array();
        UsdPrimRange range = stage->Traverse();
        for (auto it = range.begin(); it != range.end(); ++it)
        {
            const UsdPrim& prim = *it;
            SdfReferenceListOp refOp;
            if (!prim.GetMetadata(SdfFieldKeys->References, &refOp)) continue;
            it.PruneChildren();
            SdfReferenceVector refs = refOp.GetPrependedItems();
            if (refs.empty()) refs = refOp.GetAppendedItems();
            if (refs.empty()) refs = refOp.GetAddedItems();
            if (refs.empty()) refs = refOp.GetExplicitItems();
            if (refs.empty() || refs.front().GetAssetPath().empty()) continue;

            const std::string absAsset = ToForward(
                    fs::path(rootLayer->ComputeAbsolutePath(refs.front().GetAssetPath())).lexically_normal().generic_string());
            outModelUsdPaths.insert(absAsset);

            glm::vec3 pos(0.0f), rot(0.0f);
            float scale = 1.0f;
            UsdGeomXformable xformable(prim);
            bool resets = false;
            for (const UsdGeomXformOp& op : xformable.GetOrderedXformOps(&resets))
            {
                if (op.GetOpType() == UsdGeomXformOp::TypeTranslate)
                {
                    GfVec3d v(0.0); op.Get(&v); pos = {float(v[0]), float(v[1]), float(v[2])};
                }
                else if (op.GetOpType() == UsdGeomXformOp::TypeRotateXYZ)
                {
                    GfVec3f v(0.0f); op.Get(&v); rot = {v[0], v[1], v[2]};
                }
                else if (op.GetOpType() == UsdGeomXformOp::TypeScale)
                {
                    GfVec3f v(1.0f); op.Get(&v); scale = v[0];
                }
            }

            uint64_t entityId = 0;
            {
                const VtValue ev = prim.GetCustomDataByKey(TfToken("ranim:entityId"));
                double x = 0;
                if (ev.IsHolding<uint64_t>()) entityId = ev.Get<uint64_t>();
                else if (NumberFrom(ev, x) && x > 0) entityId = static_cast<uint64_t>(x);
            }
            float animPhase = 0.0f;
            {
                double x = 0;
                if (NumberFrom(prim.GetCustomDataByKey(TfToken("ranim:animPhase")), x)) animPhase = static_cast<float>(x);
            }
            unsigned int animClipNr = 0;
            {
                double x = 0;
                if (NumberFrom(prim.GetCustomDataByKey(TfToken("ranim:animClipNr")), x) && x >= 0)
                    animClipNr = static_cast<unsigned int>(x);
            }

            Json ij = Json::object();
            ij["assetPath"] = LogicalPathForAsset(absAsset);
            ij["primPath"] = prim.GetPath().GetString();
            ij["entityId"] = entityId;
            ij["position"] = Vec3ToJson(pos);
            ij["rotation"] = Vec3ToJson(rot);
            ij["scale"] = scale;
            ij["animClipNr"] = animClipNr;
            ij["animPlayTimePos"] = 0.0f;
            ij["animSpeedFactor"] = 1.0f;
            ij["animPhase"] = animPhase;

            if (const VtValue av = prim.GetCustomDataByKey(TfToken("ranim:agent")); av.IsHolding<VtDictionary>())
            {
                const VtDictionary& d = av.Get<VtDictionary>();
                auto num = [&](const char* k, float fb) {
                    auto f = d.find(k); double x = 0; return (f != d.end() && NumberFrom(f->second, x)) ? float(x) : fb;
                };
                std::string tree;
                if (auto f = d.find("tree"); f != d.end() && f->second.IsHolding<std::string>())
                    tree = LogicalPathForAsset(f->second.Get<std::string>());
                bool possessed = false;
                if (auto f = d.find("possessed"); f != d.end()) { double x = 0; possessed = NumberFrom(f->second, x) && x != 0.0; }
                ij["agent"] = Json{
                        {"tree", tree},
                        {"tickHz", num("tickHz", 0.0f)},
                        {"proximityRadius", num("proximityRadius", 8.0f)},
                        {"fovHalfDeg", num("fovHalfDeg", 60.0f)},
                        {"sightRange", num("sightRange", 20.0f)},
                        {"possessed", possessed},
                };
            }

            if (const VtValue pv = prim.GetCustomDataByKey(TfToken("ranim:prop")); pv.IsHolding<VtDictionary>())
            {
                const VtDictionary& d = pv.Get<VtDictionary>();
                auto str = [&](const char* k) {
                    auto f = d.find(k); return (f != d.end() && f->second.IsHolding<std::string>()) ? f->second.Get<std::string>() : std::string();
                };
                auto v3 = [&](const char* k) {
                    glm::vec3 out(0.0f);
                    if (auto f = d.find(k); f != d.end()) {
                        if (f->second.IsHolding<GfVec3f>()) { auto v = f->second.Get<GfVec3f>(); out = {v[0], v[1], v[2]}; }
                        else if (f->second.IsHolding<GfVec3d>()) { auto v = f->second.Get<GfVec3d>(); out = {float(v[0]), float(v[1]), float(v[2])}; }
                    }
                    return Vec3ToJson(out);
                };
                auto flg = [&](const char* k, bool fb) {
                    auto f = d.find(k); double x = 0; return (f != d.end() && NumberFrom(f->second, x)) ? (x != 0.0) : fb;
                };
                uint64_t parentEnt = 0;
                if (auto f = d.find("parentEntity"); f != d.end()) {
                    double x = 0;
                    if (f->second.IsHolding<uint64_t>()) parentEnt = f->second.Get<uint64_t>();
                    else if (NumberFrom(f->second, x) && x > 0) parentEnt = static_cast<uint64_t>(x);
                }
                ij["prop"] = Json{
                        {"kind", str("kind")},
                        {"stationType", str("stationType")},
                        {"gripArchetype", str("gripArchetype")},
                        {"gripOffsetLocalR", v3("gripOffsetLocalR")},
                        {"gripOffsetLocalL", v3("gripOffsetLocalL")},
                        {"handGripOffsetLocalR", v3("handGripOffsetLocalR")},
                        {"handGripOffsetLocalL", v3("handGripOffsetLocalL")},
                        {"gripRotationEulerLocalR", v3("gripRotationEulerLocalR")},
                        {"gripRotationEulerLocalL", v3("gripRotationEulerLocalL")},
                        {"parentLocalOffset", v3("parentLocalOffset")},
                        {"parentEntity", parentEnt},
                        {"twoHanded", flg("twoHanded", false)},
                        {"attachable", flg("attachable", true)},
                };
            }
            instances.push_back(std::move(ij));
        }
        root["instances"] = std::move(instances);

        const std::string logicalLevel = LogicalPathForAsset(levelUsdPath.generic_string());
        std::string err;
        if (!WriteJsonToFile(bundleRoot / logicalLevel, root, err))
        {
            fmt::print(stderr, fg(fmt::color::red), "CookLevelUsd: {}\n", err);
            return false;
        }
        fmt::print("  [level] {} ({} instances, {} staticLayers)\n",
                   logicalLevel, root["instances"].size(), root["staticLayers"].size());
        return true;
    }

    // ---- Cook .animgraph.usda -> .animgraph.json ----
    bool CookAnimGraphUsd(const fs::path& src, const fs::path& bundleRoot)
    {
        GraphDesc desc{};
        GraphLayout layout{};
        std::string doc, err;
        if (!LoadAnimGraphUsd(src.generic_string(), desc, layout, doc, err))
        {
            fmt::print(stderr, fg(fmt::color::red), "CookAnimGraphUsd('{}'): {}\n", src.generic_string(), err);
            return false;
        }
        Json root = Json::object();
        root["version"] = kAnimGraphFormatVersion;
        root["doc"] = doc;
        root["outputNode"] = desc.OutputNode;
        Json nodes = Json::array();
        for (size_t i = 0; i < desc.Nodes.size(); ++i)
        {
            const NodeDesc& n = desc.Nodes[i];
            Json j = Json::object();
            j["type"] = n.Type;
            if (!n.Name.empty()) j["name"] = n.Name;
            j["clipIndex"] = n.ClipIndex;
            if (!n.ClipName.empty()) j["clipName"] = n.ClipName;
            j["param"] = n.Param;
            j["playRate"] = n.PlayRate;
            j["looping"] = n.bLooping;
            if (!n.CacheName.empty()) j["cacheName"] = n.CacheName;
            j["activeIndex"] = n.ActiveIndex;
            j["blendTimeSec"] = n.BlendTimeSec;
            if (!n.InputNames.empty()) j["inputNames"] = n.InputNames;
            if (!n.SlotName.empty()) j["slotName"] = n.SlotName;
            if (!n.MaskRoot.empty()) j["maskRoot"] = n.MaskRoot;
            j["blendDepth"] = n.BlendDepth;
            if (!n.AdditiveSpace.empty()) j["additiveSpace"] = n.AdditiveSpace;
            if (!n.ChainName.empty()) j["chainName"] = n.ChainName;
            if (!n.TargetName.empty()) j["targetName"] = n.TargetName;
            if (!n.SolverName.empty()) j["solverName"] = n.SolverName;
            j["ikAlpha"] = n.IKAlpha;
            if (!n.SamplePositions.empty()) j["samplePositions"] = n.SamplePositions;
            if (!n.SamplePositions2.empty()) j["samplePositions2"] = n.SamplePositions2;
            j["param2"] = n.Param2;
            j["wrapX"] = n.bWrapX;
            j["forceCpu"] = n.bForceCpu;
            Json inputs = Json::array();
            for (const auto& [pin, srcIdx] : n.Inputs) inputs.push_back(Json{{"pin", pin}, {"source", srcIdx}});
            j["inputs"] = std::move(inputs);
            if (i < layout.NodePos.size()) j["editorPos"] = Json::array({layout.NodePos[i].x, layout.NodePos[i].y});
            nodes.push_back(std::move(j));
        }
        root["nodes"] = std::move(nodes);
        const std::string logical = LogicalPathForAsset(src.generic_string());
        if (!WriteJsonToFile(bundleRoot / logical, root, err)) return false;
        fmt::print("  [animgraph] {} ({} nodes)\n", logical, desc.Nodes.size());
        return true;
    }

    // ---- Cook .statemachine.usda -> .statemachine.json (pure pxr AST translation, no registry callbacks needed) ----
    Json SerializeStatePrimRec(const UsdPrim& prim)
    {
        Json j = Json::object();
        j["name"] = prim.GetName().GetString();
        j["kind"] = ReadStringAttr(prim, "ranim:kind");
        j["stateType"] = ReadStringAttr(prim, "ranim:stateType");
        const std::string policy = ReadStringAttr(prim, "ranim:completionPolicy");
        if (!policy.empty()) j["completionPolicy"] = policy;

        if (const UsdRelationship rel = prim.GetRelationship(TfToken("ranim:initialChild")))
        {
            SdfPathVector targets;
            if (rel.GetTargets(&targets) && !targets.empty())
            {
                j["initialChild"] = targets.front().GetName();
            }
        }

        Json params = Json::array();
        const std::string paramPrefix = "ranim:param:";
        for (const UsdAttribute& attr : prim.GetAttributes())
        {
            const std::string full = attr.GetName().GetString();
            if (!StartsWith(full, paramPrefix.c_str())) continue;
            const std::string key = full.substr(paramPrefix.size());
            VtValue val;
            if (!attr.Get(&val)) continue;
            Json entry = Json::object();
            entry["key"] = key;
            if (val.IsHolding<bool>()) { entry["type"] = "bool"; entry["value"] = val.Get<bool>(); }
            else if (val.IsHolding<int>()) { entry["type"] = "int"; entry["value"] = val.Get<int>(); }
            else if (val.IsHolding<float>()) { entry["type"] = "float"; entry["value"] = val.Get<float>(); }
            else if (val.IsHolding<double>()) { entry["type"] = "float"; entry["value"] = static_cast<float>(val.Get<double>()); }
            else if (val.IsHolding<std::string>()) { entry["type"] = "string"; entry["value"] = val.Get<std::string>(); }
            else continue;
            params.push_back(std::move(entry));
        }
        j["params"] = std::move(params);

        std::vector<std::pair<int, UsdPrim>> orderedChildren;
        int fallbackOrder = 0;
        for (const UsdPrim& c : prim.GetChildren())
        {
            int ord = fallbackOrder++;
            ReadIntAttr(c, "ranim:order", ord);
            orderedChildren.emplace_back(ord, c);
        }
        std::stable_sort(orderedChildren.begin(), orderedChildren.end(),
                         [](const auto& a, const auto& b) { return a.first < b.first; });
        Json children = Json::array();
        for (const auto& [_, c] : orderedChildren)
        {
            children.push_back(SerializeStatePrimRec(c));
        }
        j["children"] = std::move(children);
        return j;
    }

    bool CookStateMachineUsd(const fs::path& src, const fs::path& bundleRoot)
    {
        detail::RegisterUsdPluginsOnce();
        UsdStageRefPtr stage = UsdStage::Open(src.generic_string());
        if (!stage) return false;
        const UsdPrim sm = stage->GetPrimAtPath(SdfPath("/StateMachine"));
        if (!sm) return false;

        Json root = Json::object();
        root["version"] = 1;
        root["name"] = ReadStringAttr(sm, "ranim:name");
        std::string doc;
        const VtDictionary layerData = stage->GetRootLayer()->GetCustomLayerData();
        if (auto it = layerData.find("ranim"); it != layerData.end() && it->second.IsHolding<VtDictionary>())
        {
            const VtDictionary& d = it->second.Get<VtDictionary>();
            if (auto dit = d.find("doc"); dit != d.end() && dit->second.IsHolding<std::string>())
                doc = dit->second.Get<std::string>();
        }
        root["doc"] = doc;

        Json events = Json::array();
        VtStringArray evArr;
        if (const UsdAttribute a = sm.GetAttribute(TfToken("ranim:events")); a && a.Get(&evArr))
        {
            for (const std::string& e : evArr) events.push_back(e);
        }
        root["events"] = std::move(events);

        SdfPath rootPath;
        if (const UsdRelationship rel = sm.GetRelationship(TfToken("ranim:root")))
        {
            SdfPathVector t;
            if (rel.GetTargets(&t) && !t.empty()) rootPath = t.front();
        }
        const UsdPrim rootStatePrim = stage->GetPrimAtPath(rootPath);
        if (!rootStatePrim) return false;
        root["rootName"] = rootStatePrim.GetName().GetString();
        root["root"] = SerializeStatePrimRec(rootStatePrim);

        Json transitions = Json::array();
        if (const UsdPrim tScope = stage->GetPrimAtPath(SdfPath("/StateMachine/Transitions")))
        {
            std::vector<std::pair<int, UsdPrim>> ordered;
            int idx = 0;
            for (const UsdPrim& tp : tScope.GetChildren())
            {
                int ord = idx++;
                const std::string nm = tp.GetName().GetString();
                if (StartsWith(nm, "T_"))
                {
                    try { ord = std::stoi(nm.substr(2)); } catch (...) {}
                }
                ordered.emplace_back(ord, tp);
            }
            std::stable_sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            for (const auto& [_, tp] : ordered)
            {
                auto targetName = [&](const char* relName) -> std::string {
                    if (const UsdRelationship rel = tp.GetRelationship(TfToken(relName))) {
                        SdfPathVector tv;
                        if (rel.GetTargets(&tv) && !tv.empty()) return tv.front().GetName();
                    }
                    return {};
                };
                int prio = 0;
                ReadIntAttr(tp, "ranim:priority", prio);
                transitions.push_back(Json{
                        {"name", ReadStringAttr(tp, "ranim:name")},
                        {"source", targetName("ranim:source")},
                        {"target", targetName("ranim:target")},
                        {"trigger", ReadStringAttr(tp, "ranim:trigger")},
                        {"guard", ReadStringAttr(tp, "ranim:guard")},
                        {"action", ReadStringAttr(tp, "ranim:action")},
                        {"priority", prio},
                });
            }
        }
        root["transitions"] = std::move(transitions);

        const std::string logical = LogicalPathForAsset(src.generic_string());
        std::string err;
        if (!WriteJsonToFile(bundleRoot / logical, root, err)) return false;
        fmt::print("  [statemachine] {} ({} transitions)\n", logical, root["transitions"].size());
        return true;
    }

    // ---- Cook behavior trees & global blackboard ----
    Json SerializeBbVal(const BbValue& val)
    {
        Json j = Json::object();
        if (const auto* b = std::get_if<bool>(&val)) { j["type"] = "Bool"; j["value"] = *b; }
        else if (const auto* i = std::get_if<int>(&val)) { j["type"] = "Int"; j["value"] = *i; }
        else if (const auto* f = std::get_if<float>(&val)) { j["type"] = "Float"; j["value"] = *f; }
        else if (const auto* v = std::get_if<glm::vec3>(&val)) { j["type"] = "Vec3"; j["value"] = Vec3ToJson(*v); }
        else if (const auto* s = std::get_if<std::string>(&val)) { j["type"] = "String"; j["value"] = *s; }
        else if (const auto* e = std::get_if<EntityId>(&val)) { j["type"] = "Entity"; j["value"] = static_cast<uint64_t>(*e); }
        return j;
    }

    Json SerializeKeyDecl(const BlackboardKeyDecl& k)
    {
        return Json{{"name", k.name}, {"type", BbTypeName(k.type)}, {"scope", BbScopeName(k.scope)},
                    {"defaultValue", SerializeBbVal(k.defaultValue)}, {"wakeOnChange", k.wakeOnChange},
                    {"ownerNode", k.ownerNode}};
    }

    bool CookBlackboardUsd(const fs::path& src, const fs::path& bundleRoot)
    {
        BlackboardSchema schema{};
        std::string err;
        if (!ReadBlackboardSchema(src.generic_string(), schema, err)) return false;
        Json root = Json::object();
        root["version"] = 1;
        Json keys = Json::array();
        for (const auto& k : schema.keys) keys.push_back(SerializeKeyDecl(k));
        root["keys"] = std::move(keys);
        const std::string logical = LogicalPathForAsset(src.generic_string());
        if (!WriteJsonToFile(bundleRoot / logical, root, err)) return false;
        fmt::print("  [blackboard] {} ({} keys)\n", logical, schema.keys.size());
        return true;
    }

    bool CookBehaviorTreeUsd(const fs::path& src, const fs::path& bundleRoot)
    {
        TreeDesc desc{};
        std::string err;
        if (!ReadTreeDesc(src.generic_string(), desc, err)) return false;
        Json root = Json::object();
        root["version"] = 1;
        root["name"] = desc.name;
        root["doc"] = desc.doc;
        root["tickHz"] = desc.tickHz;
        root["rootId"] = desc.rootId;
        root["nextId"] = desc.nextId;
        Json keys = Json::array();
        for (const auto& k : desc.keys) keys.push_back(SerializeKeyDecl(k));
        root["keys"] = std::move(keys);
        Json nodes = Json::array();
        for (const BtNodeDesc& n : desc.nodes)
        {
            Json params = Json::array();
            for (const ParamDesc& p : n.params)
            {
                Json pj = Json{{"name", p.name}, {"bound", p.bound}};
                if (p.bound) pj["key"] = p.key; else pj["literal"] = SerializeBbVal(p.literal);
                params.push_back(std::move(pj));
            }
            Json nkeys = Json::array();
            for (const auto& nk : n.nodeKeys) nkeys.push_back(SerializeKeyDecl(nk));
            nodes.push_back(Json{{"id", n.id}, {"type", n.type}, {"label", n.label}, {"children", n.children},
                                 {"editorPos", Json::array({n.editorPos.x, n.editorPos.y})},
                                 {"params", std::move(params)}, {"nodeKeys", std::move(nkeys)}});
        }
        root["nodes"] = std::move(nodes);
        const std::string logical = LogicalPathForAsset(src.generic_string());
        if (!WriteJsonToFile(bundleRoot / logical, root, err)) return false;
        fmt::print("  [behavior] {} ({} nodes)\n", logical, desc.nodes.size());
        return true;
    }
} // namespace

int main(int argc, char* argv[])
{
    fs::path repoRoot = fs::current_path();
    fs::path outDir = repoRoot / "_MobileBundle";
    MobileFormat::CompressionType compression = MobileFormat::CompressionType::LZ4;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if ((arg == "--repo" || arg == "-r") && i + 1 < argc) repoRoot = argv[++i];
        else if ((arg == "--out" || arg == "-o") && i + 1 < argc) outDir = argv[++i];
        else if (arg == "--no-compress") compression = MobileFormat::CompressionType::None;
    }

    const fs::path ikAssets = repoRoot / "Assets/SkeletalAnimIK";
    const fs::path colAssets = repoRoot / "Assets/SkeletalAnimCollision";
    const fs::path baseAssets = repoRoot / "Assets/SkeletalAnimation";
    const fs::path shaderDir = repoRoot / "_Shaders/SkeletalAnimMobile";

    fmt::print("MobileAssetCooker: repo='{}' -> out='{}' (compression={})\n",
               repoRoot.generic_string(),
               outDir.generic_string(),
               compression == MobileFormat::CompressionType::LZ4 ? "LZ4" : "None");

    std::error_code ec;
    fs::create_directories(outDir, ec);

    // 1. Cook target levels and collect all referenced models + static layers.
    const std::vector<std::string> levelFiles = {
            "level/contact_lab.level.usda",
            "level/tier_arena.level.usda",
            "level/tideworks.level.usda",
    };

    std::set<std::string> modelUsdPaths;
    std::set<std::string> staticLayerUsdPaths;
    MobileFormat::MobileManifest manifest{};
    manifest.version = 1;
    manifest.defaultLevel = "level/contact_lab.level.json";

    for (const std::string& relLevel : levelFiles)
    {
        const fs::path absLevel = ikAssets / relLevel;
        if (!fs::exists(absLevel))
        {
            fmt::print(stderr, fg(fmt::color::yellow), "Warning: level missing '{}'\n", absLevel.generic_string());
            continue;
        }
        if (!CookLevelUsd(absLevel, outDir, modelUsdPaths, staticLayerUsdPaths))
        {
            return 1;
        }
        manifest.levels.push_back(LogicalPathForAsset(absLevel.generic_string()));
    }

    // 2. Cook all referenced models and static layers into LZ4 .rmodel files.
    size_t totalRaw = 0, totalCooked = 0;
    for (const std::string& mPath : modelUsdPaths)
    {
        if (staticLayerUsdPaths.count(mPath) != 0) continue;
        if (!CookModelAsset(mPath, false, outDir, compression, totalRaw, totalCooked))
        {
            return 1;
        }
    }
    for (const std::string& sPath : staticLayerUsdPaths)
    {
        if (!CookModelAsset(sPath, true, outDir, compression, totalRaw, totalCooked))
        {
            return 1;
        }
    }

    // 3. Cook AnimGraphs, StateMachine, BehaviorTrees, and Global Blackboard.
    if (fs::exists(ikAssets / "animgraph"))
    {
        for (const auto& entry : fs::recursive_directory_iterator(ikAssets / "animgraph"))
        {
            if (entry.is_regular_file() && EndsWith(entry.path().filename().generic_string(), ".animgraph.usda"))
            {
                if (!CookAnimGraphUsd(entry.path(), outDir)) return 1;
            }
        }
    }
    if (fs::exists(ikAssets / "statemachine"))
    {
        for (const auto& entry : fs::recursive_directory_iterator(ikAssets / "statemachine"))
        {
            if (entry.is_regular_file() && EndsWith(entry.path().filename().generic_string(), ".statemachine.usda"))
            {
                if (!CookStateMachineUsd(entry.path(), outDir)) return 1;
            }
        }
    }
    if (fs::exists(ikAssets / "behavior"))
    {
        for (const auto& entry : fs::recursive_directory_iterator(ikAssets / "behavior"))
        {
            if (!entry.is_regular_file()) continue;
            const std::string fn = entry.path().filename().generic_string();
            if (EndsWith(fn, ".blackboard.usda"))
            {
                if (!CookBlackboardUsd(entry.path(), outDir)) return 1;
            }
            else if (EndsWith(fn, ".behaviortree.usda"))
            {
                if (!CookBehaviorTreeUsd(entry.path(), outDir)) return 1;
            }
        }
    }

    // 4. Copy profiles, collision profiles, fallback textures, and compiled SPIR-V shaders.
    if (fs::exists(ikAssets / "profile"))
    {
        for (const auto& e : fs::directory_iterator(ikAssets / "profile"))
        {
            if (e.is_regular_file() && EndsWith(e.path().filename().generic_string(), ".json"))
                CopyFileEnsuringDir(e.path(), outDir / "profile" / e.path().filename());
        }
    }
    if (fs::exists(colAssets / "collision"))
    {
        for (const auto& e : fs::directory_iterator(colAssets / "collision"))
        {
            if (e.is_regular_file() && EndsWith(e.path().filename().generic_string(), ".json"))
                CopyFileEnsuringDir(e.path(), outDir / "collision" / e.path().filename());
        }
    }
    CopyFileEnsuringDir(baseAssets / "textures/white.png", outDir / "textures/white.png");
    CopyFileEnsuringDir(baseAssets / "textures/missing_tex.png", outDir / "textures/missing_tex.png");

    size_t shaderCount = 0;
    if (fs::exists(shaderDir))
    {
        for (const auto& e : fs::directory_iterator(shaderDir))
        {
            if (e.is_regular_file() && EndsWith(e.path().filename().generic_string(), ".spirv"))
            {
                CopyFileEnsuringDir(e.path(), outDir / "shaders" / e.path().filename());
                ++shaderCount;
            }
        }
    }
    fmt::print("  [shaders] copied {} SPIR-V blobs\n", shaderCount);

    // 5. Build manifest.json over all cooked files (excluding _Cache / _UserData / manifest.json itself).
    uint64_t bundleTotalBytes = 0;
    for (const auto& e : fs::recursive_directory_iterator(outDir))
    {
        if (!e.is_regular_file()) continue;
        const std::string rel = ToForward(fs::relative(e.path(), outDir).generic_string());
        if (rel == "manifest.json" || StartsWith(rel, "_Cache/") || StartsWith(rel, "_UserData/"))
        {
            continue;
        }
        MobileFormat::ManifestEntry me{};
        me.logicalPath = rel;
        if (MobileFormat::ComputeFileHashAndSize(e.path().generic_string(), me.hashHex, me.size))
        {
            bundleTotalBytes += me.size;
            manifest.files[rel] = std::move(me);
        }
    }

    const std::string manifestText = MobileFormat::SerializeManifestJson(manifest);
    {
        std::ofstream os(outDir / "manifest.json", std::ios::binary | std::ios::trunc);
        os << manifestText;
    }

    fmt::print(fg(fmt::color::green),
               "MobileAssetCooker: DONE! {} files, total bundle {:.2f} MB (rmodel {:.2f} -> {:.2f} MB)\n",
               manifest.files.size(),
               bundleTotalBytes / (1024.0 * 1024.0),
               totalRaw / (1024.0 * 1024.0),
               totalCooked / (1024.0 * 1024.0));
    return 0;
}
