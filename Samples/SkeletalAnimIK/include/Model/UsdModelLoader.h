#pragma once
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <Model/AnimChannel.h> // AnimBehaviour
#include <Model/MeshData.h>    // RMesh / RVertex

// USD-free interface for the OpenUSD asset loader. ALL pxr/USD (and boost/TBB) headers stay inside
// UsdModelLoader.cpp so they never leak into the rest of the sample (compile-time isolation, pimpl-style).
// The loader returns plain CPU data; Model owns the GPU upload and the runtime Node/Bone/AnimClip objects.

namespace RAnimation
{
    // One joint of the skeleton, flattened. Emitted in parent-before-child order so Model can rebuild
    // the Node tree by walking the list once. parentIndex is -1 for the root.
    struct UsdNodeData
    {
        std::string name;
        int parentIndex = -1;
        glm::mat4 localTransform = glm::mat4(1.0f);
    };

    // A skeleton joint exposed as a Bone. boneId is the index of this entry in UsdLoadedModel::bones,
    // and matches the bone indices baked into RVertex::boneNumber.
    struct UsdBoneData
    {
        std::string name;
        glm::mat4 inverseBindMatrix = glm::mat4(1.0f);
    };

    // Per-joint keyframes for one clip, already sampled to clip ticks/frames (index-aligned timings/values).
    struct UsdAnimChannelData
    {
        std::string nodeName;
        std::vector<float> translationTimings;
        std::vector<glm::vec3> translations;
        std::vector<float> rotationTimings;
        std::vector<glm::quat> rotations;
        std::vector<float> scaleTimings;
        std::vector<glm::vec3> scalings;
        AnimBehaviour preState = AnimBehaviour::Default;
        AnimBehaviour postState = AnimBehaviour::Default;
    };

    struct UsdAnimClipMarkerData
    {
        int frame = 0;
        float timeSec = 0.0f;
        std::string name;
    };

    struct UsdAnimClipData
    {
        std::string name;
        float duration = 0.0f;       // in ticks/frames
        float ticksPerSecond = 0.0f; // frames per second
        bool loop = true;            // clips json "loop" (editor default only; runtime looping is a graph-node property)
        bool hasRootMotion = false;
        std::string overlayMask;
        std::vector<UsdAnimClipMarkerData> markers;
        std::vector<UsdAnimChannelData> channels;
    };

    // A texture file the material references. name is the key used in RMesh::textures; absolutePath is
    // what Model passes to the texture loader. Empty when the asset uses vertex/display colors only.
    struct UsdTextureRef
    {
        std::string name;
        std::string absolutePath;
    };

    struct UsdLoadedModel
    {
        std::vector<UsdNodeData> nodes;
        std::vector<UsdBoneData> bones;
        std::vector<RMesh> meshes;
        std::vector<UsdAnimClipData> animClips;
        std::vector<UsdTextureRef> textures;
        glm::mat4 rootTransform = glm::mat4(1.0f);
    };

    // World-space triangle soup (canonical Y-up, metres, CCW front winding) extracted from a static USD
    // stage (or a specific "lod" VariantSet selection) for physics / spatial partitioning.
    struct UsdCollisionMesh
    {
        std::vector<glm::vec3> vertices;
        std::vector<uint32_t> indices; // triplets (i0, i1, i2)
    };

    // Loads a UsdSkel asset (typically a *.asset.usda that composes skeleton/skinning/geometry/material
    // layers) plus its sibling animation clips into CPU data. A stage without a Skeleton loads as a static
    // model instead: one root node, no bones / clips, every visible mesh (not ranim:marker volumes) with its
    // full local-to-world baked into the vertices. Returns false on failure (message printed).
    bool LoadUsdModel(const std::string& assetUsdPath, UsdLoadedModel& out);

    // Enumerates the variant names of the "lod" VariantSet on the stage's defaultPrim (e.g. {"LOD0", "LOD1",
    // "LOD2"}). Returns empty when the stage has no "lod" VariantSet.
    std::vector<std::string> QueryUsdLodVariants(const std::string& assetUsdPath);

    // Loads all visible static meshes of `assetUsdPath` with the "lod" VariantSet set to `lodVariant` (when
    // non-empty and present) into a single world-space triangle soup. Skips invisible / guide / proxy /
    // ranim:marker prims.
    bool LoadUsdCollisionMesh(const std::string& assetUsdPath, const std::string& lodVariant, UsdCollisionMesh& out);
} // namespace RAnimation
