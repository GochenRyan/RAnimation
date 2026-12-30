#include <Model/UsdModelLoader.h>

#include <Model/LevelStatics.h>
#include <Platform/AssetVFS.h>
#include <MobileAssetFormat/MobileModelFile.h>

#include <fmt/base.h>
#include <fmt/color.h>

namespace RAnimation
{
    namespace
    {
        bool LoadBlobFromVfs(const std::string& assetPath,
                             MobileFormat::MobileModelBlob& outBlob,
                             std::string& outError)
        {
            std::vector<uint8_t> bytes;
            if (!AssetVFS::Get().ReadFileBytes(assetPath, bytes, outError))
            {
                return false;
            }
            return MobileFormat::DeserializeMobileModel(bytes.data(), bytes.size(), outBlob, outError);
        }

        LevelStatics ConvertLevelStatics(const MobileFormat::LevelStaticsBlob& src)
        {
            LevelStatics out{};
            out.colliders.reserve(src.colliders.size());
            for (const auto& c : src.colliders)
            {
                StaticCollider dst{};
                dst.name = c.name;
                dst.path = c.path;
                dst.tag = static_cast<StaticColliderTag>(c.tag);
                dst.box.center = c.box.center;
                dst.box.rotation = c.box.rotation;
                dst.box.halfExtents = c.box.halfExtents;
                out.colliders.push_back(std::move(dst));
            }
            out.zones.reserve(src.zones.size());
            for (const auto& z : src.zones)
            {
                StaticZone dst{};
                dst.name = z.name;
                dst.path = z.path;
                dst.box.center = z.box.center;
                dst.box.rotation = z.box.rotation;
                dst.box.halfExtents = z.box.halfExtents;
                out.zones.push_back(std::move(dst));
            }
            out.markers.reserve(src.markers.size());
            for (const auto& m : src.markers)
            {
                StaticMarker dst{};
                dst.name = m.name;
                dst.path = m.path;
                dst.kind = static_cast<StaticMarkerKind>(m.kind);
                dst.route = m.route;
                dst.index = m.index;
                dst.position = m.position;
                dst.forward = m.forward;
                dst.radius = m.radius;
                out.markers.push_back(std::move(dst));
            }
            out.ikStations.reserve(src.ikStations.size());
            for (const auto& st : src.ikStations)
            {
                StaticIKStation dst{};
                dst.name = st.name;
                dst.path = st.path;
                dst.stationType = st.stationType;
                dst.position = st.position;
                dst.forward = st.forward;
                out.ikStations.push_back(std::move(dst));
            }
            out.handrails.reserve(src.handrails.size());
            for (const auto& hr : src.handrails)
            {
                StaticHandrail dst{};
                dst.name = hr.name;
                dst.tubeRadius = hr.tubeRadius;
                dst.points = hr.points;
                out.handrails.push_back(std::move(dst));
            }
            out.ladders.reserve(src.ladders.size());
            for (const auto& ld : src.ladders)
            {
                StaticLadder dst{};
                dst.name = ld.name;
                dst.bottomCenter = ld.bottomCenter;
                dst.topCenter = ld.topCenter;
                dst.frontNormal = ld.frontNormal;
                dst.rungRadius = ld.rungRadius;
                dst.rungSpacing = ld.rungSpacing;
                dst.width = ld.width;
                dst.topLandingDepth = ld.topLandingDepth;
                out.ladders.push_back(std::move(dst));
            }
            out.warnings = src.warnings;
            return out;
        }
    } // namespace

    bool LoadUsdModel(const std::string& assetUsdPath, UsdLoadedModel& out)
    {
        MobileFormat::MobileModelBlob blob{};
        std::string err;
        if (!LoadBlobFromVfs(assetUsdPath, blob, err))
        {
            fmt::print(stderr, fg(fmt::color::red), "LoadUsdModel(mobile) failed for '{}': {}\n", assetUsdPath, err);
            return false;
        }

        out = UsdLoadedModel{};
        out.rootTransform = blob.rootTransform;

        out.nodes.reserve(blob.nodes.size());
        for (const auto& n : blob.nodes)
        {
            UsdNodeData dst{};
            dst.name = n.name;
            dst.parentIndex = n.parentIndex;
            dst.localTransform = n.localTransform;
            out.nodes.push_back(std::move(dst));
        }

        out.bones.reserve(blob.bones.size());
        for (const auto& b : blob.bones)
        {
            UsdBoneData dst{};
            dst.name = b.name;
            dst.inverseBindMatrix = b.inverseBindMatrix;
            out.bones.push_back(std::move(dst));
        }

        out.meshes.reserve(blob.meshes.size());
        for (auto& m : blob.meshes)
        {
            RMesh dst{};
            dst.usesPBRColors = m.usesPBRColors;
            dst.indices = std::move(m.indices);
            dst.vertices.reserve(m.vertices.size());
            for (const auto& v : m.vertices)
            {
                RVertex rv{};
                rv.position = v.position;
                rv.color = v.color;
                rv.normal = v.normal;
                rv.uv = v.uv;
                rv.boneNumber = v.boneNumber;
                rv.boneWeight = v.boneWeight;
                dst.vertices.push_back(rv);
            }
            for (auto& tb : m.textures)
            {
                dst.textures[static_cast<TextureType>(tb.type)] = std::move(tb.name);
            }
            out.meshes.push_back(std::move(dst));
        }

        out.animClips.reserve(blob.animClips.size());
        for (auto& clip : blob.animClips)
        {
            UsdAnimClipData dst{};
            dst.name = std::move(clip.name);
            dst.duration = clip.duration;
            dst.ticksPerSecond = clip.ticksPerSecond;
            dst.loop = clip.loop;
            dst.hasRootMotion = clip.hasRootMotion;
            dst.overlayMask = std::move(clip.overlayMask);
            dst.markers.reserve(clip.markers.size());
            for (auto& mk : clip.markers)
            {
                dst.markers.push_back({mk.frame, mk.timeSec, std::move(mk.name)});
            }
            dst.channels.reserve(clip.channels.size());
            for (auto& ch : clip.channels)
            {
                UsdAnimChannelData dch{};
                dch.nodeName = std::move(ch.nodeName);
                dch.preState = static_cast<AnimBehaviour>(ch.preState);
                dch.postState = static_cast<AnimBehaviour>(ch.postState);
                dch.translationTimings = std::move(ch.translationTimings);
                dch.translations = std::move(ch.translations);
                dch.rotationTimings = std::move(ch.rotationTimings);
                dch.rotations = std::move(ch.rotations);
                dch.scaleTimings = std::move(ch.scaleTimings);
                dch.scalings = std::move(ch.scalings);
                dst.channels.push_back(std::move(dch));
            }
            out.animClips.push_back(std::move(dst));
        }

        out.textures.reserve(blob.textures.size());
        for (auto& t : blob.textures)
        {
            out.textures.push_back({std::move(t.name), std::move(t.logicalPath)});
        }
        return true;
    }

    std::vector<std::string> QueryUsdLodVariants(const std::string& assetUsdPath)
    {
        MobileFormat::MobileModelBlob blob{};
        std::string err;
        if (!LoadBlobFromVfs(assetUsdPath, blob, err))
        {
            return {};
        }
        std::vector<std::string> names;
        for (const auto& lod : blob.collisionLods)
        {
            if (!lod.variantName.empty())
            {
                names.push_back(lod.variantName);
            }
        }
        return names;
    }

    bool LoadUsdCollisionMesh(const std::string& assetUsdPath, const std::string& lodVariant, UsdCollisionMesh& out)
    {
        MobileFormat::MobileModelBlob blob{};
        std::string err;
        if (!LoadBlobFromVfs(assetUsdPath, blob, err))
        {
            fmt::print(stderr, fg(fmt::color::red), "LoadUsdCollisionMesh(mobile) failed for '{}': {}\n", assetUsdPath, err);
            return false;
        }
        if (blob.collisionLods.empty())
        {
            return false;
        }

        const MobileFormat::CollisionLodBlob* chosen = nullptr;
        for (const auto& lod : blob.collisionLods)
        {
            if (lod.variantName == lodVariant)
            {
                chosen = &lod;
                break;
            }
        }
        if (chosen == nullptr)
        {
            chosen = &blob.collisionLods.front();
        }
        out.vertices = chosen->vertices;
        out.indices = chosen->indices;
        return !out.vertices.empty() && !out.indices.empty();
    }

    bool LoadLevelStatics(const std::string& staticLayerPath, LevelStatics& out, std::string& error)
    {
        MobileFormat::MobileModelBlob blob{};
        if (!LoadBlobFromVfs(staticLayerPath, blob, error))
        {
            return false;
        }
        if (!blob.hasLevelStatics)
        {
            out = LevelStatics{};
            return true;
        }
        out = ConvertLevelStatics(blob.levelStatics);
        return true;
    }
} // namespace RAnimation
