#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <glm/gtc/quaternion.hpp>

#include <Model/EntityId.h>
#include <Model/InstanceSettings.h>
#include <Model/Model.h>
#include <AnimGraph/EvalMode.h>
#include <AnimGraph/Pose.h>
#include <AnimGraph/TierPolicy.h>

namespace RAnimation
{
    struct AnimGraphAsset;
    class AnimGraphInstance;

    class ModelInstance final
    {
    public:
        ModelInstance(std::shared_ptr<Model> model,
                      glm::vec3 position = glm::vec3(0.0f),
                      glm::vec3 rotation = glm::vec3(0.0f),
                      float modelScale = 1.0f);
        std::shared_ptr<Model> GetModel();
        glm::vec3 GetWorldPosition();
        glm::mat4 GetWorldTransformMatrix();
        glm::mat4 GetLocalTransformMatrix();

        void SetTranslation(glm::vec3 position);
        void SetRotation(glm::vec3 rotation);
        void SetRotationQuat(const glm::quat& rotation);
        void SetScale(float scale);

        // Runtime-only transform override (e.g. dynamic props moved by IKInteractionSystem).
        // Updates the rendered world matrix without mutating authored InstanceSettings so USD export
        // and checkpoint saves always preserve the authored rest pose.
        void SetRuntimeTransform(const glm::vec3& position, const glm::quat& rotation);
        void ClearRuntimeTransform();
        bool HasRuntimeTransform() const { return mHasRuntimeTransform; }

        glm::vec3 GetTranslation();
        glm::vec3 GetRotation();
        glm::quat GetRotationQuat() const;
        glm::vec3 GetAuthoredTranslation() const { return mInstanceSettings.mWorldPosition; }
        glm::vec3 GetAuthoredRotation() const { return mInstanceSettings.mWorldRotation; }
        glm::quat GetAuthoredRotationQuat() const;
        float GetScale();

        std::vector<glm::mat4> GetBoneMatrices();

        void SetInstanceSettings(InstanceSettings settings);
        InstanceSettings GetInstanceSettings();

        // Stable identity; assigned by SceneEditor when the instance enters the scene (or kept from the
        // level file). Deliberately not part of InstanceSettings, which clone / undo copy around.
        EntityId GetEntityId() const { return mEntityId; }
        void SetEntityId(EntityId id) { mEntityId = id; }

        // Level-authored agent configuration (nullopt = plain crowd instance).
        const std::optional<AgentConfig>& GetAgentConfig() const { return mAgentConfig; }
        void SetAgentConfig(std::optional<AgentConfig> config) { mAgentConfig = std::move(config); }

        // Level-authored dynamic interactive prop metadata (nullopt = regular instance).
        const std::optional<PropConfig>& GetPropConfig() const { return mPropConfig; }
        void SetPropConfig(std::optional<PropConfig> config) { mPropConfig = std::move(config); }

        ~ModelInstance();

        void UpdateModelRootMatrix();
        void UpdateAnimation(float deltaTime);
        void UpdateAnimationState(float deltaTime);

        // ---- AnimGraph ----------------------------------------------------------------------------
        // Authored graph asset (null = implicit single-clip graph driven by mAnimClipNr / mAnimSpeedFactor).
        void SetGraphAsset(std::shared_ptr<AnimGraphAsset> asset);
        std::shared_ptr<AnimGraphAsset> GetGraphAsset() const;
        AnimGraphInstance* GetGraph() const;
        // (Re)builds the per-instance graph for mode when the asset / mode / implicit params changed.
        // Returns null when the graph is unusable (see GetGraphError()).
        AnimGraphInstance* EnsureGraph(EvalMode mode, float trackGlobalTimeSec);
        const std::string& GetGraphError() const { return mGraphError; }
        void SetEffectiveEvalMode(EvalMode mode);
        EvalMode GetEffectiveEvalMode() const { return mEffectiveMode; }
        bool IsCpuAuthoritative() const { return EvalModeIsCpuAuthoritative(mEffectiveMode); }

        // Per-instance runtime tier / collision / IK policy (deliberately outside InstanceSettings so
        // undo/redo, clone, and USD export do not copy transient scheduling state).
        void SetCollisionLevel(CollisionLevel level) { mCollisionLevel = level; }
        CollisionLevel GetCollisionLevel() const { return mCollisionLevel; }
        void SetIkLevel(IkLevel level) { mIkLevel = level; }
        IkLevel GetIkLevel() const { return mIkLevel; }
        void SetTierReason(TierReason reason) { mTierReason = reason; }
        TierReason GetTierReason() const { return mTierReason; }

        void SetTierOverride(TierOverride ov) { mTierOverride = ov; }
        TierOverride GetTierOverride() const { return mTierOverride; }
        void SetCollisionOverride(CollisionOverride ov) { mCollisionOverride = ov; }
        CollisionOverride GetCollisionOverride() const { return mCollisionOverride; }

        void SetSchedulerMetrics(float cameraDist, float screenRatio, bool inFrustum)
        {
            mLastCameraDistance = cameraDist;
            mLastScreenRatio = screenRatio;
            mLastInFrustum = inFrustum;
        }
        float GetLastCameraDistance() const { return mLastCameraDistance; }
        float GetLastScreenRatio() const { return mLastScreenRatio; }
        bool GetLastInFrustum() const { return mLastInFrustum; }

        // Tier C: what the renderer actually draws for this instance (track clip + time), plus transient
        // runtime B/A -> C handoff overrides (kept outside InstanceSettings so USD export is never polluted).
        void SetTrackPoseSource(int clipIndex, float timeSec);
        int GetTrackClip() const { return mTrackClip; }
        float GetTrackTimeSec() const { return mTrackTimeSec; }
        void SetRuntimeTrackHandoff(uint32_t clipNr, float phase)
        {
            mHasRuntimeTrackHandoff = true;
            mRuntimeTrackClipNr = clipNr;
            mRuntimeTrackPhase = phase;
        }
        void ClearRuntimeTrackHandoff() { mHasRuntimeTrackHandoff = false; }
        uint32_t GetEffectiveTrackClip() const
        {
            return mHasRuntimeTrackHandoff ? mRuntimeTrackClipNr : mInstanceSettings.mAnimClipNr;
        }
        float GetEffectiveTrackPhase() const
        {
            return mHasRuntimeTrackHandoff ? mRuntimeTrackPhase : mInstanceSettings.mAnimPhase;
        }

        // Authoritative CPU pose (populated once per frame by AnimationSystem for CPU-authoritative
        // instances, reused zero-copy by CollisionSystem, camera, and HybridEvalComputePass).
        // Calling EnsureCpuPose/GetCpuPose on a GPU-authoritative (B/C) instance increments the
        // guardrail counter unless allowNonCpuAuth is true (reserved for offline --verify readback).
        void MarkCpuPoseDirty() { mCpuPoseDirty = true; }
        std::vector<Transform>& MutableCpuPose() { return mCpuPose; }
        void MarkCpuPoseClean() { mCpuPoseDirty = false; }
        bool HasCleanCpuPose() const { return !mCpuPoseDirty && !mCpuPose.empty(); }
        const std::vector<Transform>& EnsureCpuPose(bool allowNonCpuAuth = false);
        Pose GetCpuPose(bool allowNonCpuAuth = false);

        static uint64_t GetIllegalCpuPoseCalls();
        static void ResetIllegalCpuPoseCalls();

    private:
        std::shared_ptr<Model> mModel = nullptr;

        InstanceSettings mInstanceSettings{};
        EntityId mEntityId = kInvalidEntityId;
        std::optional<AgentConfig> mAgentConfig;
        std::optional<PropConfig> mPropConfig;
        glm::quat mRotationQuat = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        bool mUseRotationQuat = false;
        glm::vec3 mRuntimePosition = glm::vec3(0.0f);
        glm::quat mRuntimeRotationQuat = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        bool mHasRuntimeTransform = false;

        glm::mat4 mLocalTranslationMatrix = glm::mat4(1.0f);
        glm::mat4 mLocalRotationMatrix = glm::mat4(1.0f);
        glm::mat4 mLocalScaleMatrix = glm::mat4(1.0f);

        glm::mat4 mLocalTransformMatrix = glm::mat4(1.0f);

        glm::mat4 mInstanceRootMatrix = glm::mat4(1.0f);
        glm::mat4 mModelRootMatrix = glm::mat4(1.0f);

        std::vector<glm::mat4> mBoneMatrices{};

        std::shared_ptr<AnimGraphAsset> mGraphAsset;
        std::shared_ptr<AnimGraphAsset> mImplicitAsset;
        std::unique_ptr<AnimGraphInstance> mGraph;
        std::string mGraphError;
        bool mGraphDirty = true;
        uint64_t mGraphRevision = 0;
        int mImplicitClip = -1;
        float mImplicitRate = 0.0f;
        EvalMode mEffectiveMode = EvalMode::PerCharacter;
        CollisionLevel mCollisionLevel = CollisionLevel::PerBone;
        IkLevel mIkLevel = IkLevel::None;
        TierReason mTierReason = TierReason::None;
        TierOverride mTierOverride = TierOverride::Auto;
        CollisionOverride mCollisionOverride = CollisionOverride::Auto;
        float mLastCameraDistance = 0.0f;
        float mLastScreenRatio = 0.0f;
        bool mLastInFrustum = true;

        std::vector<Transform> mCpuPose;
        bool mCpuPoseDirty = true;
        bool mTrackPoseActive = false;
        int mTrackClip = 0;
        float mTrackTimeSec = 0.0f;
        bool mHasRuntimeTrackHandoff = false;
        uint32_t mRuntimeTrackClipNr = 0;
        float mRuntimeTrackPhase = 0.0f;
    };
} // namespace RAnimation
