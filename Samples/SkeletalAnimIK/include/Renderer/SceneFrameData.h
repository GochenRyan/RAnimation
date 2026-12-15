#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <AnimGraph/EvalMode.h>

struct ModelAndInstanceData;

namespace RAnimation
{
    class Model;
    class ModelInstance;

    struct AnimatedDispatch
    {
        uint32_t nodeTransformOffset = 0;
        uint32_t boneMatrixOffset = 0;
        uint32_t modelRootOffset = 0;
        uint32_t numberOfNodes = 0;
        uint32_t numberOfBones = 0;
        uint32_t instanceCount = 0;
        uint32_t nodeParentOffset = 0; // per-model base in NodeParentIndexBuffer
        uint32_t boneTableOffset = 0;  // per-model base in BoneNodeIndexBuffer & BoneOffsetMatrixBuffer
    };

    // CPU-side description of one animated draw/eval subgroup packed by HybridEvalComputePass::Upload.
    // A single Model may be split into a per-instance subgroup (A/B) and a sparse C-tier Tracks subgroup.
    struct AnimatedGroup
    {
        AnimatedDispatch gpu;
        uint32_t workBase = 0;
        uint32_t workCount = 0;
        uint32_t drawInstanceCount = 0;
        uint32_t crowdInstanceBase = 0;
        uint32_t pickBase = 0; // base index in SceneFrameData::drawOrderInstances
        EvalMode mode = EvalMode::PerCharacter;
        bool isTracks = false;
        Model* model = nullptr;
        // Exact instance draw order for this subgroup (used by picking and RendererVerify).
        std::vector<std::shared_ptr<ModelInstance>> instances;
        // For C-tier sparse tracks: maps raw (clip * phases + bucket) -> dense track unit [0..gpu.instanceCount).
        std::unordered_map<uint32_t, uint32_t> sparseTrackMap;
    };

    // Per-frame state filled by Renderer::Draw and HybridEvalComputePass::Upload, consumed during Record().
    struct SceneFrameData
    {
        const std::vector<AnimatedDispatch>* animatedDispatches = nullptr;
        const std::vector<AnimatedGroup>* animatedGroups = nullptr;
        ModelAndInstanceData* modelInstData = nullptr;
        size_t allocatedBoneMatrixCount = 0;
        bool hasSceneGeometry = false;

        // -- Selection / picking (packed by HybridEvalComputePass in exact character draw order) --
        // Pick ID 0 is the "null object" (nothing / non-pickable static geometry).
        // drawOrderInstances[pickID - 1] resolves an ID back to its character instance.
        std::vector<std::shared_ptr<ModelInstance>> drawOrderInstances;
        uint32_t selectedPickID = 0;
    };
} // namespace RAnimation
