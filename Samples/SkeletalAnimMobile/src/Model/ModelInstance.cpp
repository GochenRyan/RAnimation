#include <fmt/base.h>
#include <fmt/color.h>
#include <glm/glm.hpp>

#include <Model/ModelInstance.h>
#include <Model/ModelAndInstanceData.h>
#include <AnimGraph/AnimGraphInstance.h> // complete type for the unique_ptr member

using namespace RAnimation;

ModelInstance::ModelInstance(std::shared_ptr<Model> model, glm::vec3 position, glm::vec3 rotation, float modelScale)
{
    if (!model)
    {
        fmt::print(stderr, "{} error: invalid model given\n", __FUNCTION__);
        return;
    }

    mModel = model;

    mInstanceSettings.mWorldPosition = position;
    mInstanceSettings.mWorldRotation = rotation;
    mInstanceSettings.mScale = modelScale;

    /* we need one 4x4 matrix for every bone */
    mBoneMatrices.resize(mModel->GetBoneList().size());
    std::fill(mBoneMatrices.begin(), mBoneMatrices.end(), glm::mat4(1.0f));

    /* save model root matrix */
    mModelRootMatrix = mModel->GetRootTranformationMatrix();

    UpdateModelRootMatrix();
}

std::shared_ptr<Model> ModelInstance::GetModel()
{
    return mModel;
}

glm::vec3 ModelInstance::GetWorldPosition()
{
    return mHasRuntimeTransform ? mRuntimePosition : mInstanceSettings.mWorldPosition;
}

glm::mat4 ModelInstance::GetWorldTransformMatrix()
{
    return mInstanceRootMatrix;
}

glm::mat4 ModelInstance::GetLocalTransformMatrix()
{
    return mLocalTransformMatrix;
}

void ModelInstance::SetTranslation(glm::vec3 position)
{
    mInstanceSettings.mWorldPosition = position;
    mHasRuntimeTransform = false;
    UpdateModelRootMatrix();
}

void ModelInstance::SetRotation(glm::vec3 rotation)
{
    mInstanceSettings.mWorldRotation = rotation;
    mUseRotationQuat = false;
    mHasRuntimeTransform = false;
    UpdateModelRootMatrix();
}

void ModelInstance::SetRotationQuat(const glm::quat& rotation)
{
    mRotationQuat = glm::normalize(rotation);
    mUseRotationQuat = true;
    mHasRuntimeTransform = false;
    mInstanceSettings.mWorldRotation = glm::degrees(glm::eulerAngles(mRotationQuat));
    UpdateModelRootMatrix();
}

void ModelInstance::SetRuntimeTransform(const glm::vec3& position, const glm::quat& rotation)
{
    mRuntimePosition = position;
    mRuntimeRotationQuat = glm::normalize(rotation);
    mHasRuntimeTransform = true;
    UpdateModelRootMatrix();
}

void ModelInstance::ClearRuntimeTransform()
{
    if (!mHasRuntimeTransform)
    {
        return;
    }
    mHasRuntimeTransform = false;
    UpdateModelRootMatrix();
}

glm::quat ModelInstance::GetRotationQuat() const
{
    if (mHasRuntimeTransform)
    {
        return mRuntimeRotationQuat;
    }
    if (mUseRotationQuat)
    {
        return mRotationQuat;
    }
    return glm::quat(glm::radians(mInstanceSettings.mWorldRotation));
}

glm::quat ModelInstance::GetAuthoredRotationQuat() const
{
    if (mUseRotationQuat)
    {
        return mRotationQuat;
    }
    return glm::quat(glm::radians(mInstanceSettings.mWorldRotation));
}

void ModelInstance::SetScale(float scale)
{
    mInstanceSettings.mScale = scale;
    UpdateModelRootMatrix();
}

glm::vec3 ModelInstance::GetTranslation()
{
    return mHasRuntimeTransform ? mRuntimePosition : mInstanceSettings.mWorldPosition;
}

glm::vec3 ModelInstance::GetRotation()
{
    return mHasRuntimeTransform ? glm::degrees(glm::eulerAngles(mRuntimeRotationQuat)) : mInstanceSettings.mWorldRotation;
}

float ModelInstance::GetScale()
{
    return mInstanceSettings.mScale;
}

std::vector<glm::mat4> ModelInstance::GetBoneMatrices()
{
    return mBoneMatrices;
}

void ModelInstance::SetInstanceSettings(InstanceSettings settings)
{
    // Local pose does not depend on root world transform (position / rotation / scale). Only dirty
    // mCpuPoseDirty when animation-driving parameters actually change, preventing collision root pushes
    // from forcing a redundant CPU pose re-evaluation.
    const bool animChanged = mInstanceSettings.mAnimClipNr != settings.mAnimClipNr ||
                             mInstanceSettings.mAnimPlayTimePos != settings.mAnimPlayTimePos ||
                             mInstanceSettings.mAnimSpeedFactor != settings.mAnimSpeedFactor ||
                             mInstanceSettings.mAnimPhase != settings.mAnimPhase;
    const bool clipOrPhaseChanged =
            mInstanceSettings.mAnimClipNr != settings.mAnimClipNr || mInstanceSettings.mAnimPhase != settings.mAnimPhase;
    mInstanceSettings = settings;
    mUseRotationQuat = false;
    mHasRuntimeTransform = false;
    if (animChanged)
    {
        mCpuPoseDirty = true;
    }
    if (clipOrPhaseChanged)
    {
        mHasRuntimeTrackHandoff = false;
    }
    UpdateModelRootMatrix();
}

bool ModelAndInstanceData::IsCharacterInstance(const RAnimation::ModelInstance* instance) const
{
    if (instance == nullptr)
    {
        return false;
    }
    std::shared_ptr<Model> model = const_cast<ModelInstance*>(instance)->GetModel();
    if (!model || IsStaticLayerModel(model.get()))
    {
        return false;
    }
    return model->HasAnimations() && !model->GetBoneList().empty();
}

InstanceSettings ModelInstance::GetInstanceSettings()
{
    return mInstanceSettings;
}

void ModelInstance::UpdateModelRootMatrix()
{
    if (!mModel)
    {
        fmt::print(stderr, "{} error: invalid model\n", __FUNCTION__);
        return;
    }

    mLocalScaleMatrix = glm::scale(glm::mat4(1.0f), glm::vec3(mInstanceSettings.mScale));

    const glm::quat q = mHasRuntimeTransform
                                ? mRuntimeRotationQuat
                                : (mUseRotationQuat ? mRotationQuat : glm::quat(glm::radians(mInstanceSettings.mWorldRotation)));
    mLocalRotationMatrix = glm::mat4_cast(q);

    const glm::vec3 pos = mHasRuntimeTransform ? mRuntimePosition : mInstanceSettings.mWorldPosition;
    mLocalTranslationMatrix = glm::translate(glm::mat4(1.0f), pos);
    mLocalTransformMatrix = mLocalTranslationMatrix * mLocalRotationMatrix * mLocalScaleMatrix;
    mInstanceRootMatrix = mLocalTransformMatrix * mModelRootMatrix;
}

void ModelInstance::UpdateAnimation(float deltaTime)
{
    UpdateAnimationState(deltaTime);

    /* apply only the per-instance transform here; the root node already stores the imported local transform */
    mModel->GetRootNode()->SetRootTransformMatrix(mLocalTransformMatrix);

    /* flat node map contains nodes in parent->child order, starting with root node, update matrices down the skeleton
     * tree */
    for (auto& node : mModel->GetNodeList())
    {
        node->UpdateTRSMatrix();
    }

    mBoneMatrices.assign(mModel->GetBoneList().size(), glm::mat4(1.0f));
    for (const auto& bone : mModel->GetBoneList())
    {
        const auto nodeIter = mModel->GetNodeMap().find(bone->GetBoneName());
        if (nodeIter == mModel->GetNodeMap().end())
        {
            fmt::print(stderr,
                       "{} warning: bone '{}' has no matching node in model '{}'\n",
                       __FUNCTION__,
                       bone->GetBoneName(),
                       mModel->GetModelFileName());
            continue;
        }

        mBoneMatrices.at(bone->GetBoneId()) = nodeIter->second->GetTRSMatrix() * bone->GetOffsetMatrix();
    }
}

void ModelInstance::UpdateAnimationState(float deltaTime)
{
    const auto& animClips = mModel->GetAnimClips();
    if (animClips.empty())
    {
        return;
    }

    if (mInstanceSettings.mAnimClipNr >= animClips.size())
    {
        fmt::print(stderr,
                   "{} warning: invalid animation clip index {} for model '{}', clamping to 0\n",
                   __FUNCTION__,
                   mInstanceSettings.mAnimClipNr,
                   mModel->GetModelFileName());
        mInstanceSettings.mAnimClipNr = 0;
        mInstanceSettings.mAnimPlayTimePos = 0.0f;
    }

    const float clipTicksPerSecond =
            animClips.at(mInstanceSettings.mAnimClipNr)->GetClipTicksPerSecond() > 0.0f
                    ? animClips.at(mInstanceSettings.mAnimClipNr)->GetClipTicksPerSecond()
                    : 25.0f;
    const float clipDuration = animClips.at(mInstanceSettings.mAnimClipNr)->GetClipDuration();

    mInstanceSettings.mAnimPlayTimePos += deltaTime * clipTicksPerSecond * mInstanceSettings.mAnimSpeedFactor;
    if (clipDuration > 0.0f)
    {
        mInstanceSettings.mAnimPlayTimePos = std::fmod(mInstanceSettings.mAnimPlayTimePos, clipDuration);
    }
    else
    {
        mInstanceSettings.mAnimPlayTimePos = 0.0f;
    }

    const std::vector<std::shared_ptr<AnimChannel>>& animChannels =
            animClips.at(mInstanceSettings.mAnimClipNr)->GetChannels();

    for (const auto& node : mModel->GetNodeList())
    {
        node->ResetToBindPose();
    }

    /* animate clip via channels */
    for (const auto& channel : animChannels)
    {
        std::string nodeNameToAnimate = channel->GetTargetNodeName();
        const auto nodeIter = mModel->GetNodeMap().find(nodeNameToAnimate);
        if (nodeIter == mModel->GetNodeMap().end())
        {
            fmt::print(stderr, "{} warning: animation channel targets missing node '{}'\n", __FUNCTION__, nodeNameToAnimate);
            continue;
        }

        std::shared_ptr<Node> node = nodeIter->second;

        if (channel->HasRotationKeys())
        {
            node->SetRotation(channel->GetRotation(mInstanceSettings.mAnimPlayTimePos));
        }

        if (channel->HasScalingKeys())
        {
            node->SetScaling(channel->GetScaling(mInstanceSettings.mAnimPlayTimePos));
        }

        if (channel->HasTranslationKeys())
        {
            node->SetTranslation(channel->GetTranslation(mInstanceSettings.mAnimPlayTimePos));
        }
    }
}
