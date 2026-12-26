/* separate settings file to avoid cicrula dependecies */
#pragma once

#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>

#include <AnimGraph/EvalMode.h>
#include <AnimGraph/TierPolicy.h>
#include <Model/LevelStatics.h>
#include <Tools/DebugLines.h>
#include <Tools/GhostReplayTypes.h>

// forward declaration
namespace RAnimation
{
    class Model;
    class ModelInstance;
}

// Pure scene data. Owned by the SceneEditor; the Renderer reads it to draw, the UI reads/edits the
// selection. Structural mutation and undo/redo live in the SceneEditor, not here.
struct ModelAndInstanceData
{
    std::vector<std::shared_ptr<RAnimation::Model>> miModelList{};
    int miSelectedModel = 0;

    std::vector<std::shared_ptr<RAnimation::ModelInstance>> miModelInstances{};
    std::unordered_map<std::string, std::vector<std::shared_ptr<RAnimation::ModelInstance>>> miModelInstancesPerModel{};
    // Selected character index in miModelInstances (-1 = none). Decoupled from camera follow.
    int miSelectedInstance = -1;
    // Camera follow target index in miModelInstances (-1 = not following; Free camera).
    int miFollowInstance = -1;

    /* per-frame CPU animation statistics (AnimationSystem::Update) */
    struct AnimStats
    {
        int instancesTicked = 0;
        int instancesTracked = 0;
        int instancesFailed = 0;
        int updateVisits = 0;
        int evaluateVisits = 0;
        size_t slotTransforms = 0;
        size_t terms = 0;
        float cpuMs = 0.0f;
    } miAnimStats{};

    /* Tier scheduler & GPU animation evaluation settings (edited by the UI, read by TierScheduler, AnimationSystem and the renderer) */
    RAnimation::EvalMode miEvalMode = RAnimation::EvalMode::PerCharacter; // legacy mirror of global forced tier for CLI/bench
    RAnimation::TierSchedulerSettings miTierSettings{};
    RAnimation::TierSchedulerStats miTierStats{};
    bool miResetTierScheduler = false; // set on scene clear / import / checkpoint load so TierScheduler drops stale history
    int miTrackPhases = 8;            // tier C: phase buckets per clip (tracks = clips x phases)
    bool miTrsInterpolate = true;     // tier C: interpolate between texture rows (off = nearest row)
    float miTrackGlobalTimeSec = 0.0f; // advanced once per frame by AnimationSystem

    bool IsCharacterInstance(const RAnimation::ModelInstance* instance) const;

    /* debug lines for this frame (CollisionSystem::BuildDebugLines + level statics), drawn by GizmoDrawPass */
    RAnimation::DebugLineList miDebugLines{};
    /* X-Ray debug lines rendered without depth test (3D skeleton, hovered bone axes, Swing/Twist limits) */
    RAnimation::DebugLineList miXRayDebugLines{};
    /* Multi-frame character ghosting / A-B overlay poses rendered by GhostDrawPass */
    RAnimation::GhostRenderList miGhostRenderList{};

    /* Viewport mesh shading mode for inspecting mesh intersections (F6 hotkey / UI selector) */
    enum class WireframeMode : uint8_t
    {
        Solid = 0,
        Wireframe = 1,
        SolidPlusWireframe = 2,
    };
    WireframeMode miWireframeMode = WireframeMode::Solid;

    /* DCC-authored static sublayers of the imported level (colliders, zones, markers, display model). The
       scene exporter writes them back as subLayers and skips the instances showing their display models. */
    std::vector<RAnimation::StaticLayer> miStaticLayers{};
    bool miShowLevelStatics = true;

    bool IsStaticLayerModel(const RAnimation::Model* model) const
    {
        for (const RAnimation::StaticLayer& layer : miStaticLayers)
        {
            if (model != nullptr && layer.model.get() == model)
            {
                return true;
            }
        }
        return false;
    }

    /* delete models that were loaded during application runtime */
    std::unordered_set<std::shared_ptr<RAnimation::Model>> miPendingDeleteModels{};
};
