#pragma once
#include <string>
#include <memory>

#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
#include <Platform/NativeWindowHandle.h>
#include <Renderer/RenderResourceBudget.h>
#include <Renderer/RenderResourceRegistry.h>
#include <Renderer/SceneFrameData.h>
#include <Tools/Timer.h>

struct SDL_Window;

namespace RAnimation
{
    // Settings
    // Keep runtime Vulkan binding offsets aligned with ShaderMake's SPIR-V defaults.
    constexpr nri::VKBindingOffsets VK_BINDING_OFFSETS = {100, 200, 300, 400};
    constexpr bool D3D11_ENABLE_COMMAND_BUFFER_EMULATION = false;
    constexpr bool D3D12_DISABLE_ENHANCED_BARRIERS = false;

    constexpr uint32_t TEXTURES_PER_MATERIAL = 1;

    class Renderer final
    {
    public:
        Renderer(NativeWindowHandle* window);
        Renderer(NativeWindowHandle* window, SDL_Window* sdlWindow);
        bool Init(unsigned int width, unsigned int height);
        void SetSize(unsigned int width, unsigned int height);

        // Refreshes the active camera's viewMatrix BEFORE TierScheduler::Update so frame 0 and camera
        // switch frames never read an identity or 1-frame-stale viewMatrix. Free camera steps here once;
        // follow cameras compute a non-mutating preview from root position, then refine post-animation.
        void PrepareCameraForScheduling(float deltaTime, const ModelAndInstanceData& modInstData);

        // Updates the active camera's view/projection from this frame's ImGui input and the follow
        // target (head joint / bounds). Call after AnimationSystem::Update and before Draw.
        void UpdateActiveCamera(float deltaTime, ModelAndInstanceData& modInstData);

        // Optional static-geometry raycast hook for ThirdPerson Spring Arm collision pull-in.
        void SetCameraOcclusionQuery(CameraOcclusionFn fn) { mCameraOcclusion = std::move(fn); }

        // Injects unified touch/gamepad camera input (merged with desktop RMB/keyboard in Prepare/Update camera).
        void SetExternalCameraInput(const CameraInput& extInput) { mExternalCameraInput = extInput; }
        // Sets framebuffer-to-logical UI coordinate scale so desktop RMB mouse deltas stay DPI/RenderScale-invariant.
        void SetUiCoordinateScale(float scaleX, float scaleY)
        {
            mUiScaleX = (scaleX > 0.05f) ? scaleX : 1.0f;
            mUiScaleY = (scaleY > 0.05f) ? scaleY : 1.0f;
        }
        // Requests a 1-pixel Pick-ID readback at physical framebuffer coordinates (touch short-tap).
        void RequestPickPixel(uint32_t pixelX, uint32_t pixelY);

        // Renders one frame of the given scene. The Renderer holds no scene/editor state of its own;
        // the caller (Application) owns the scene data and the UI build.
        bool Draw(float deltaTime, ModelAndInstanceData& modInstData);

        void HandleKeyEvents(int key, int scancode, int action, int mods);
        void HandleMouseButtonEvents(int button, int action, int mods);
        void HandleMousePositionEvents(double xPos, double yPos);

        // GPU services exposed to the editor layer (wired in as hooks) and the host application.
        // The Renderer knows nothing about commands, undo/redo, or modes.
        std::shared_ptr<RAnimation::Model> LoadModel(const std::string& modelFileName);
        void ReleaseModel(const std::shared_ptr<RAnimation::Model>& model);
        void FocusCameraOnPoint(const glm::vec3& focusPoint);

        void WaitIdle();
        RRenderData& GetRenderData() { return mRenderData; }

        // Engine-native GPU swapchain readback to PNG (zero OS screenshot / focus dependency).
        // When includeUi == false (default), captures right after PostProcess and before ImguiPass.
        void RequestFrameCapture(const std::string& pngPath, bool includeUi = false);
        // Waits for the GPU and writes all queued frame captures to disk.
        void FlushFrameCaptures();

        // Smoke-test parity check: reads one instance's skinning matrices back from the last frame and
        // compares them with the CPU evaluation of the same pose (see RendererVerify.cpp).
        struct BoneVerifyResult
        {
            bool ok = false;
            uint32_t comparedBones = 0;
            // vs the CPU pose sampled from the source keyframes: includes the .trstex resampling cost
            float maxPositionError = 0.0f;
            float maxElementError = 0.0f;
            // vs a CPU mirror of the exact GPU blend (texture rows + slots): isolates kernel correctness
            bool hasMirror = false;
            float mirrorPositionError = 0.0f;
            float mirrorElementError = 0.0f;
            std::string info;
        };
        bool VerifyBoneMatrices(ModelAndInstanceData& scene, int instanceIndex, BoneVerifyResult& out);

        void Cleanup();

    private:
        bool initDevice();
        bool initNRI();
        bool createStreamer();
        bool getQueue();
        bool createSyncObjects();
        bool createSwapchain();
        bool createQueuedFrames();
        bool registerPasses();
        bool allocateAndBindMemory();
        bool createSampler();
        bool createDescriptorPool();
        bool createPassPipelinesAndDescriptors();
        bool createSwapchainTextures();
        bool createDepthAttachmentResources();
        bool createPickingResources();
        bool recreateSwapchain();
        void destroySwapchainResources();

        // Picking: issue a 1px readback after the scene pass, then resolve completed readbacks.
        void resolvePendingReadback(ModelAndInstanceData& modInstData);
        void recordPickReadback(nri::CommandBuffer& commandBuffer);

        // Full-frame PNG capture readback ring (lazily allocated on first RequestFrameCapture).
        struct FrameCaptureSlot
        {
            nri::Buffer* readbackBuffer = nullptr;
            nri::Memory* readbackMemory = nullptr;
            uint32_t width = 0;
            uint32_t height = 0;
            uint32_t rowPitch = 0;
            nri::Format format = nri::Format::UNKNOWN;
            bool hasResult = false;
            std::string outputPath;
        };
        bool ensureFrameCaptureResources(uint32_t width, uint32_t height, uint32_t rowPitch);
        void destroyFrameCaptureResources();
        void recordFrameCapture(nri::CommandBuffer& commandBuffer, nri::Texture* colorTex, nri::Format colorFmt);
        void resolveFrameCaptureSlot(uint32_t slotIndex);

        void updateTriangleCount(const ModelAndInstanceData& modInstData);

        void latencySleep(uint32_t frameIndex);

        bool mFreeCameraUpdatedThisFrame = false;
        bool mThirdPersonInputAppliedThisFrame = false;
        float mUiScaleX = 1.0f;
        float mUiScaleY = 1.0f;
        CameraInput mExternalCameraInput{};
        CameraOcclusionFn mCameraOcclusion;

        bool mCapturePending = false;
        bool mCaptureIncludeUi = false;
        std::string mCapturePendingPath;
        std::vector<FrameCaptureSlot> mCaptureSlots;

        bool recordCommandBuffer();

    private:
        RRenderData mRenderData{};
        RenderResourceBudget mResourceBudget{};

        Timer mFrameTimer{};

        uint32_t mFrameIndex = 0;

        // Per-frame scene state. Filled by Renderer::Draw (modelInstData/hasSceneGeometry) and
        // by AnimationTransformComputePass::Upload (animatedDispatches/uploadedBoneOffsetMatrixCount).
        // Consumed by passes during Record() via CommandContext::sceneFrame.
        SceneFrameData mSceneFrame{};

        // Owned by the PassRegistry; cached so the Renderer can re-point its pick-ID SRV on resize.
        class OutlinePass* mOutlinePass = nullptr;

        bool mDepthAttachmentInitialized = false;
        bool mSwapchainRecreateRequested = false;

        // Tracks the current barrier state of the R32_UINT pick-ID texture across its per-frame
        // cycle (COLOR_ATTACHMENT -> COPY_SOURCE? -> SHADER_RESOURCE). Reset on swapchain recreate.
        nri::AccessBits mPickIdAccess = nri::AccessBits::NONE;
        nri::Layout mPickIdLayout = nri::Layout::UNDEFINED;
        nri::StageBits mPickIdStage = nri::StageBits::NONE;
    };
} // namespace RAnimation
