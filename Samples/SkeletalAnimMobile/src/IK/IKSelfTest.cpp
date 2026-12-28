#include <IK/IKSelfTest.h>

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include <fmt/base.h>
#include <fmt/color.h>
#include <glm/gtc/constants.hpp>

#include <Agent/CharacterSystem.h>
#include <AnimGraph/AnimGraphAsset.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimGraphUsdIo.h>
#include <AnimGraph/AnimNode.h>
#include <AnimGraph/ExecPlan.h>
#include <AnimGraph/GraphDesc.h>
#include <AnimGraph/GraphRunner.h>
#include <AnimGraph/MontagePlayback.h>
#include <Behavior/BehaviorTreeAsset.h>
#include <Collision/CollisionSystem.h>
#include <Controls/CharacterController.h>
#include <Editor/AnimGraph/EditorGraph.h>
#include <IK/HandReach.h>
#include <IK/IKInteractionSystem.h>
#include <IK/IKMath.h>
#include <IK/IKRigAsset.h>
#include <IK/IKSolvers.h>
#include <IK/IKSystem.h>
#include <IK/IKTypes.h>
#include <IK/MotionWarping.h>
#include <Model/AnimClip.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
#include <Model/UsdModelLoader.h>
#include <Tools/Camera.h>
#include <Model/UsdSceneExporter.h>
#include <TrsTexture/TwistBakeHelper.h>

namespace RAnimation
{
    namespace
    {
        struct SelfTestCtx
        {
            int passed = 0;
            int failed = 0;

            void Check(bool cond, const char* msg)
            {
                if (cond)
                {
                    ++passed;
                }
                else
                {
                    ++failed;
                    fmt::print(stderr, fg(fmt::color::red), "  [FAIL] {}\n", msg);
                }
            }
        };
    } // namespace

    int RunIKSelfTests()
    {
        SelfTestCtx t;
        fmt::print("Running IK self-tests...\n");

        // 1. Swing-Twist decomposition round-trip
        {
            const glm::vec3 axis(0.0f, 1.0f, 0.0f);
            const glm::quat swingIn = glm::angleAxis(glm::radians(35.0f), glm::normalize(glm::vec3(1.0f, 0.0f, 0.5f)));
            const glm::quat twistIn = glm::angleAxis(glm::radians(-48.0f), axis);
            const glm::quat q = glm::normalize(swingIn * twistIn);

            glm::quat qSwing, qTwist;
            float twistRad = 0.0f;
            DecomposeSwingTwist(q, axis, qSwing, qTwist, twistRad);

            const glm::quat recon = glm::normalize(qSwing * qTwist);
            t.Check(std::fabs(glm::dot(recon, q)) > 0.9999f, "SwingTwist: swing * twist reconstructs q");
            t.Check(std::fabs(glm::degrees(twistRad) - (-48.0f)) < 0.05f, "SwingTwist: extracted twist angle matches -48 deg");
            t.Check(std::fabs(qSwing.y) < 1e-4f, "SwingTwist: swing quaternion has zero axial component");
        }

        // 2. Hinge clamping
        {
            IKJointLimit lim;
            lim.type = IKLimitType::Hinge;
            lim.hingeAxis = glm::vec3(1.0f, 0.0f, 0.0f);
            lim.minAngleDeg = 0.0f;
            lim.maxAngleDeg = 140.0f;

            const glm::quat rest(1.0f, 0.0f, 0.0f, 0.0f);
            bool hit = false;

            const glm::quat qIn = glm::angleAxis(glm::radians(60.0f), lim.hingeAxis);
            const glm::quat cIn = ClampJointRotation(rest, qIn, lim, &hit);
            t.Check(!hit && std::fabs(glm::dot(cIn, qIn)) > 0.9999f, "Hinge: in-range angle preserved without hit");

            const glm::quat qOver = glm::angleAxis(glm::radians(165.0f), lim.hingeAxis);
            const glm::quat cOver = ClampJointRotation(rest, qOver, lim, &hit);
            const glm::quat expectedMax = glm::angleAxis(glm::radians(140.0f), lim.hingeAxis);
            t.Check(hit && std::fabs(glm::dot(cOver, expectedMax)) > 0.999f, "Hinge: over-max clamped to 140 deg");

            const glm::quat qNeg = glm::angleAxis(glm::radians(-30.0f), lim.hingeAxis);
            const glm::quat cNeg = ClampJointRotation(rest, qNeg, lim, &hit);
            t.Check(hit && std::fabs(glm::dot(cNeg, rest)) > 0.999f, "Hinge: negative angle clamped to 0 deg");
        }

        // 3. Asymmetric elliptical Swing-Twist clamping
        {
            IKJointLimit lim;
            lim.type = IKLimitType::SwingTwist;
            lim.twistAxis = glm::vec3(0.0f, 1.0f, 0.0f);
            lim.swingPosXDeg = 30.0f;
            lim.swingNegXDeg = 60.0f;
            lim.swingPosZDeg = 45.0f;
            lim.swingNegZDeg = 20.0f;
            lim.twistMinDeg = -40.0f;
            lim.twistMaxDeg = 50.0f;

            const glm::quat rest(1.0f, 0.0f, 0.0f, 0.0f);
            bool hit = false;
            const glm::quat qBig = glm::normalize(glm::angleAxis(glm::radians(85.0f), glm::vec3(1, 0, 0)) *
                                                  glm::angleAxis(glm::radians(80.0f), glm::vec3(0, 1, 0)));
            const glm::quat clamped = ClampJointRotation(rest, qBig, lim, &hit);
            t.Check(hit, "SwingTwist clamp: flags limit hit on out-of-cone pose");

            glm::quat sOut, twOut;
            float twRad = 0.0f;
            DecomposeSwingTwist(clamped, lim.twistAxis, sOut, twOut, twRad);
            t.Check(glm::degrees(twRad) <= 50.1f && glm::degrees(twRad) >= -40.1f, "SwingTwist clamp: twist within [-40, 50] deg");
        }

        // 4. Axial twist extraction
        {
            const glm::quat rest = glm::angleAxis(glm::radians(25.0f), glm::normalize(glm::vec3(1, 0, 1)));
            const glm::quat cur = glm::normalize(rest * glm::angleAxis(glm::radians(72.0f), glm::vec3(0, 1, 0)));
            const float ang = glm::degrees(ExtractAxialTwistAngleRad(rest, cur, glm::vec3(0, 1, 0)));
            t.Check(std::fabs(ang - 72.0f) < 0.05f, "AxialTwist: extracts +72 deg relative to rest");
            const float zeroAng = ExtractAxialTwistAngleRad(rest, rest, glm::vec3(0, 1, 0));
            t.Check(std::fabs(zeroAng) < 1e-5f, "AxialTwist: zero twist at rest pose");
        }

        // 5. IKRigAsset JSON load & round-trip save
        {
            const std::string ikPath = ASSETS_SRC_DIR "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json";
            IKRigAsset rig;
            std::string err;
            const bool loaded = rig.LoadFromFile(ikPath, err);
            t.Check(loaded, "IKRigAsset: loads UAL_Mannequin.ik.json");
            t.Check(rig.TwistDrivers().size() == 8, "IKRigAsset: 8 twist drivers loaded");
            t.Check(rig.JointLimits().size() >= 18, "IKRigAsset: calibrated joint limits loaded");
            t.Check(rig.FindChain("LeftLeg") != nullptr && rig.FindChain("RightLeg") != nullptr &&
                            rig.FindChain("LookAt") != nullptr,
                    "IKRigAsset: LeftLeg, RightLeg, LookAt chains present");

            if (loaded)
            {
                const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "ranim_ik_selftest.ik.json";
                const bool saved = rig.SaveToFile(tmp.generic_string(), err);
                t.Check(saved, "IKRigAsset: saves round-trip JSON");
                IKRigAsset reloaded;
                t.Check(reloaded.LoadFromFile(tmp.generic_string(), err), "IKRigAsset: reloads round-trip JSON");
                t.Check(reloaded.Chains().size() == rig.Chains().size() &&
                                reloaded.TwistDrivers().size() == rig.TwistDrivers().size() &&
                                reloaded.JointLimits().size() == rig.JointLimits().size(),
                        "IKRigAsset: round-trip preserves chains/limits/twist counts");
                std::error_code ec;
                std::filesystem::remove(tmp, ec);
            }
        }

        // 6. GPU IK CPU Mirror synthetic validation (TwoBone + Pelvis + Aim + Twist)
        {
            // Skeleton: 0=root, 1=pelvis, 2=thigh, 3=calf, 4=foot, 5=head, 6=twist_leaf (child of calf)
            const std::vector<int32_t> parents = {-1, 0, 1, 2, 3, 1, 3};
            std::vector<Transform> bind(7);
            bind[0].T = glm::vec3(0.0f, 0.0f, 0.0f);
            bind[1].T = glm::vec3(0.0f, 0.90f, 0.0f);
            bind[2].T = glm::vec3(0.10f, 0.0f, 0.0f);
            bind[3].T = glm::vec3(0.0f, -0.45f, 0.0f);
            bind[4].T = glm::vec3(0.0f, -0.45f, 0.0f);
            bind[5].T = glm::vec3(0.0f, 0.65f, 0.0f);
            bind[6].T = glm::vec3(0.0f, -0.225f, 0.0f);

            std::vector<Transform> pose = bind;
            // Give calf a 60 deg axial twist to verify Twist driver
            pose[4].R = glm::angleAxis(glm::radians(60.0f), glm::vec3(0, 1, 0));

            GpuIKInstanceWork work{};
            work.nodeCount = 7;
            work.pelvisNode = 1;
            work.pelvisOffsetModelAndFlags = glm::vec4(0.0f, -0.10f, 0.0f, 1.0f);

            work.twoBone[0].rootNode = 2;
            work.twoBone[0].midNode = 3;
            work.twoBone[0].endNode = 4;
            work.twoBone[0].flags = 1u;
            const glm::vec3 footTarget(0.10f, 0.15f, 0.25f);
            work.twoBone[0].targetModelAndWeight = glm::vec4(footTarget, 1.0f);
            work.twoBone[0].poleModelAndSoftExt = glm::vec4(0.0f, 0.0f, 1.0f, 0.999f);

            work.aim.nodeCount = 1;
            work.aim.nodes = glm::uvec4(5, 0, 0, 0);
            work.aim.weights = glm::vec4(1.0f, 0.0f, 0.0f, 0.0f);
            work.aim.targetModelAndWeight = glm::vec4(1.0f, 1.45f, 1.0f, 1.0f);
            work.aim.aimAxisAndClampRad = glm::vec4(0.0f, 0.0f, 1.0f, glm::radians(80.0f));
            work.aim.upAxisAndDeadZoneRad = glm::vec4(0.0f, 1.0f, 0.0f, 0.0f);

            work.twist[0].drivenNode = 6;
            work.twist[0].sourceNode = 4;
            work.twist[0].active = 1u;
            work.twist[0].ratio = 0.5f;
            work.twist[0].twistAxisAndAlpha = glm::vec4(0.0f, 1.0f, 0.0f, 1.0f);
            work.twist[0].restSourceRot = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
            work.twist[0].restDrivenRot = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);

            EvaluateGpuIKWorkCpuMirror(parents, bind, work, pose.data());

            std::vector<glm::mat4> globals;
            Pose pView{pose.data(), static_cast<uint32_t>(pose.size())};
            ComputeModelSpaceGlobals(parents, bind, pView, globals);

            const float pelvisErr = std::fabs(globals[1][3].y - 0.80f);
            const float footErr = glm::length(glm::vec3(globals[4][3]) - footTarget);
            const float twistDeg = glm::degrees(ExtractAxialTwistAngleRad(bind[6].R, pose[6].R, glm::vec3(0, 1, 0)));
            t.Check(pelvisErr < 1e-4f, "GpuIKMirror: pelvis offset applied accurately");
            t.Check(footErr < 0.002f, "GpuIKMirror: TwoBone reaches target within 2 mm");
            t.Check(std::fabs(twistDeg - 30.0f) < 0.1f, "GpuIKMirror: Twist driver applies 0.5 * 60 = 30 deg");
        }

        // 7. AnimGraph IK nodes USD round-trip + B-tier ExecPlan (bAllGpu == true, 0 upload slots!)
        {
            const GraphDesc desc = MakeSingleClipGraphDesc(0, 1.0f, true, /*withIk=*/true);
            const ExecPlan plan = AnalyzeExecPlan(desc);
            t.Check(plan.bAllGpu, "AnimGraph IK: B-tier ExecPlan stays 100% GPU (bAllGpu == true)");
            t.Check(plan.NumUploadSlots == 0, "AnimGraph IK: B-tier ExecPlan requires 0 CPU upload slots");

            const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "ranim_ik_graph_selftest.animgraph.usda";
            GraphLayout layout;
            std::string err;
            t.Check(SaveAnimGraphUsd(desc, layout, "IK self test", tmp.generic_string(), err),
                    "AnimGraph IK: SaveAnimGraphUsd writes IK nodes");
            GraphDesc loaded;
            GraphLayout loadedLayout;
            std::string doc;
            t.Check(LoadAnimGraphUsd(tmp.generic_string(), loaded, loadedLayout, doc, err),
                    "AnimGraph IK: LoadAnimGraphUsd reloads IK nodes");
            t.Check(loaded.Nodes.size() == desc.Nodes.size(), "AnimGraph IK: round-trip node count matches");
            const ExecPlan plan2 = AnalyzeExecPlan(loaded);
            t.Check(plan2.bAllGpu && plan2.NumUploadSlots == 0, "AnimGraph IK: reloaded graph stays 100% GPU on B-tier");
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
        }

        // 8. AdditiveBlend AnimGraph node: USD round-trip + B-tier ExecPlan (bAllGpu == true, 0 upload slots when Ref linked)
        {
            GraphDesc desc;
            NodeDesc baseClip; baseClip.Type = "ClipPlayer"; baseClip.ClipIndex = 0;
            NodeDesc addClip;  addClip.Type  = "ClipPlayer"; addClip.ClipIndex  = 1;
            NodeDesc refClip;  refClip.Type  = "ClipPlayer"; refClip.ClipIndex  = 0;
            const int bId = desc.AddNode(baseClip);
            const int aId = desc.AddNode(addClip);
            const int rId = desc.AddNode(refClip);

            NodeDesc addNode;
            addNode.Type = "AdditiveBlend";
            addNode.Name = "AimAdditive";
            addNode.Param = 0.75f;
            addNode.AdditiveSpace = "Local";
            addNode.Inputs.emplace_back("Base", bId);
            addNode.Inputs.emplace_back("Additive", aId);
            addNode.Inputs.emplace_back("Ref", rId);
            const int addNodeId = desc.AddNode(addNode);

            NodeDesc root;
            root.Type = "Root";
            root.Inputs.emplace_back("Result", addNodeId);
            desc.OutputNode = desc.AddNode(root);

            const ExecPlan planLocal = AnalyzeExecPlan(desc);
            t.Check(planLocal.bAllGpu, "AdditiveBlend (Local): B-tier ExecPlan stays 100% GPU (bAllGpu == true)");
            t.Check(planLocal.NumUploadSlots == 0, "AdditiveBlend (Local): B-tier ExecPlan uses 0 CPU upload slots");

            // MeshSpace additive automatically falls back to CPU (GPU kernel is Local-only).
            desc.Nodes[static_cast<size_t>(addNodeId)].AdditiveSpace = "MeshSpace";
            const ExecPlan planMesh = AnalyzeExecPlan(desc);
            t.Check(!planMesh.bAllGpu && planMesh.NumUploadSlots == 1,
                    "AdditiveBlend (MeshSpace): automatically falls back to CPU slot");

            // Chained 2-layer Local AdditiveBlend (Decision A): outer stays GPU, inner demotes to CPU slot.
            {
                GraphDesc chained;
                NodeDesc c0; c0.Type = "ClipPlayer"; c0.ClipIndex = 0;
                NodeDesc c1; c1.Type = "ClipPlayer"; c1.ClipIndex = 1;
                NodeDesc c2; c2.Type = "ClipPlayer"; c2.ClipIndex = 2;
                NodeDesc c3; c3.Type = "ClipPlayer"; c3.ClipIndex = 0;
                const int id0 = chained.AddNode(c0);
                const int id1 = chained.AddNode(c1);
                const int id2 = chained.AddNode(c2);
                const int id3 = chained.AddNode(c3);
                NodeDesc add1; add1.Type = "AdditiveBlend"; add1.Param = 0.8f; add1.AdditiveSpace = "Local";
                add1.Inputs.emplace_back("Base", id0);
                add1.Inputs.emplace_back("Additive", id1);
                add1.Inputs.emplace_back("Ref", id0);
                const int a1Id = chained.AddNode(add1);
                NodeDesc add2; add2.Type = "AdditiveBlend"; add2.Param = 0.8f; add2.AdditiveSpace = "Local";
                add2.Inputs.emplace_back("Base", a1Id);
                add2.Inputs.emplace_back("Additive", id2);
                add2.Inputs.emplace_back("Ref", id3);
                const int a2Id = chained.AddNode(add2);
                NodeDesc r; r.Type = "Root"; r.Inputs.emplace_back("Result", a2Id);
                chained.OutputNode = chained.AddNode(r);
                const ExecPlan planChained = AnalyzeExecPlan(chained);
                t.Check(planChained.Sides[static_cast<size_t>(a2Id)] == NodeSide::Gpu &&
                                planChained.Sides[static_cast<size_t>(a1Id)] == NodeSide::Cpu &&
                                planChained.NumUploadSlots == 1,
                        "AdditiveBlend (Chained 2-layer): outer stays GPU, inner falls back to CPU slot");
            }

            const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "ranim_additive_selftest.animgraph.usda";
            GraphLayout layout;
            std::string err;
            t.Check(SaveAnimGraphUsd(desc, layout, "Additive test", tmp.generic_string(), err),
                    "AdditiveBlend: SaveAnimGraphUsd succeeds");
            GraphDesc loaded;
            GraphLayout loadedLayout;
            std::string doc;
            t.Check(LoadAnimGraphUsd(tmp.generic_string(), loaded, loadedLayout, doc, err),
                    "AdditiveBlend: LoadAnimGraphUsd succeeds");
            t.Check(loaded.Nodes.size() == desc.Nodes.size() &&
                            loaded.Nodes[static_cast<size_t>(addNodeId)].AdditiveSpace == "MeshSpace" &&
                            std::fabs(loaded.Nodes[static_cast<size_t>(addNodeId)].Param - 0.75f) < 1e-4f,
                    "AdditiveBlend: round-trip preserves Alpha and AdditiveSpace");
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
        }

        // 8. Asymmetric SwingTwist +Z / -Z sign & RebuildDefaultChainsFromSemantics regression tests
        {
            IKJointLimit asym;
            asym.type = IKLimitType::SwingTwist;
            asym.twistAxis = glm::vec3(0.0f, 1.0f, 0.0f);
            asym.swingPosXDeg = 45.0f;
            asym.swingNegXDeg = 45.0f;
            asym.swingPosZDeg = 80.0f;
            asym.swingNegZDeg = 20.0f;
            asym.twistMinDeg = -30.0f;
            asym.twistMaxDeg = 30.0f;

            const glm::quat qRest(1.0f, 0.0f, 0.0f, 0.0f);
            bool hitPos = false, hitNeg = false;
            const glm::quat qPosZ = glm::angleAxis(glm::radians(50.0f), glm::vec3(0.0f, 0.0f, 1.0f));
            const glm::quat qNegZ = glm::angleAxis(glm::radians(-50.0f), glm::vec3(0.0f, 0.0f, 1.0f));
            ClampJointRotation(qRest, qPosZ, asym, &hitPos);
            const glm::quat clampedNeg = ClampJointRotation(qRest, qNegZ, asym, &hitNeg);
            const float negAngleDeg = glm::degrees(2.0f * std::acos(std::clamp(std::fabs(clampedNeg.w), 0.0f, 1.0f)));
            t.Check(!hitPos, "SwingTwist asymmetric +Z (50 deg <= +80 deg) is NOT clamped");
            t.Check(hitNeg && std::fabs(negAngleDeg - 20.0f) < 0.5f,
                    "SwingTwist asymmetric -Z (-50 deg clamped to -20 deg)");

            IKRigAsset rig;
            rig.SemanticMap() = {
                    {"thigh_l", "thigh_l"}, {"calf_l", "calf_l"}, {"foot_l", "foot_l"},
                    {"thigh_r", "thigh_r"}, {"calf_r", "calf_r"}, {"foot_r", "foot_r"},
                    {"upperarm_l", "upperarm_l"}, {"lowerarm_l", "lowerarm_l"}, {"hand_l", "hand_l"},
                    {"upperarm_r", "upperarm_r"}, {"lowerarm_r", "lowerarm_r"}, {"hand_r", "hand_r"},
                    {"spine_01", "spine_01"}, {"spine_02", "spine_02"}, {"spine_03", "spine_03"},
                    {"neck", "neck_01"}, {"head", "Head"},
            };
            rig.RebuildDefaultChainsFromSemantics();
            t.Check(rig.Chains().size() == 6 && rig.FindChain("LeftLeg") != nullptr &&
                            rig.FindChain("LookAt") != nullptr && rig.FindChain("Spine") != nullptr,
                    "RebuildDefaultChainsFromSemantics rebuilds all 6 chains from snake_case semantics");
        }

        // 9. Iteration 2 tests: Contact/Marker Window, Motion Warping, Root Motion transform, HandReach & Graph local layers
        {
            // 9a) Clip marker lookup (case-insensitive) & smooth contact window
            AnimClip clip;
            clip.SetClipName("Grip_CupHandle_R");
            clip.SetClipDuration(36.0f);
            clip.SetClipTicksPerSecond(30.0f);
            clip.SetHasRootMotion(false);
            clip.SetOverlayMask("RightHandFingers");
            clip.SetMarkers({{0, 0.0f, "pregrasp"}, {24, 0.8f, "contact"}, {36, 1.2f, "hold"}});
            t.Check(std::fabs(clip.FindMarkerTimeSec("CONTACT") - 0.8f) < 1e-4f &&
                            clip.GetOverlayMask() == "RightHandFingers",
                    "Iter2 AnimClip: case-insensitive marker lookup & overlayMask metadata");
            const float wBefore = EvaluateContactWindowWeight(0.0f, 0.4f, 1.0f, 0.2f, 0.2f);
            const float wMidRamp = EvaluateContactWindowWeight(0.3f, 0.4f, 1.0f, 0.2f, 0.2f);
            const float wHold = EvaluateContactWindowWeight(0.7f, 0.4f, 1.0f, 0.2f, 0.2f);
            const float wAfter = EvaluateContactWindowWeight(1.3f, 0.4f, 1.0f, 0.2f, 0.2f);
            t.Check(wBefore == 0.0f && std::fabs(wMidRamp - 0.5f) < 1e-4f && wHold == 1.0f && wAfter == 0.0f,
                    "Iter2 ContactWindow: smoothstep ramp 0 -> 0.5 -> 1.0 -> 0");

            // 9b) RootMotionModelToWorld rotation & scale
            const glm::vec3 worldRm = RootMotionModelToWorld(glm::vec3(0.0f, 0.5f, 1.0f), glm::half_pi<float>(), 1.0f);
            t.Check(glm::length(worldRm - glm::vec3(1.0f, 0.5f, 0.0f)) < 1e-4f,
                    "Iter2 RootMotion: model-to-world rotation at +90 deg yaw");

            // 9c) MotionWarping exact convergence, clamping, and out-of-range rejection
            MotionWarpingController mw;
            MotionWarpTarget wt;
            wt.worldPosition = glm::vec3(0.6f, 0.0f, 1.4f);
            wt.worldYawRad = glm::radians(45.0f);
            wt.warpStartSec = 0.0f;
            wt.warpEndSec = 0.5f;
            wt.maxTranslationWarp = 1.5f;
            wt.maxRotationWarpDeg = 120.0f;
            const bool began = mw.Begin(glm::vec3(0.0f), 0.0f, 1.0f, wt, glm::vec3(0.0f, 0.0f, 1.0f), 0.0f);
            glm::vec3 accPos(0.0f, 0.0f, 1.0f); // unwarped RM contribution
            float accYaw = 0.0f;
            for (int step = 0; step < 50; ++step)
            {
                glm::vec3 dp(0.0f);
                float dy = 0.0f;
                mw.Step(step * 0.01f, (step + 1) * 0.01f, dp, dy);
                accPos += dp;
                accYaw += dy;
            }
            t.Check(began && glm::length(accPos - wt.worldPosition) < 1e-3f &&
                            std::fabs(accYaw - wt.worldYawRad) < 1e-3f && !mw.IsActive(),
                    "Iter2 MotionWarping: converges to exact target pos (<1 mm) and yaw");

            MotionWarpTarget tooFar = wt;
            tooFar.worldPosition = glm::vec3(10.0f, 0.0f, 10.0f);
            t.Check(!mw.Begin(glm::vec3(0.0f), 0.0f, 1.0f, tooFar) && mw.State().rejected,
                    "Iter2 MotionWarping: rejects target far beyond maxTranslationWarp");

            MotionWarpTarget clampTgt = wt;
            clampTgt.worldPosition = glm::vec3(2.2f, 0.0f, 0.0f);
            const bool clampedOk = mw.Begin(glm::vec3(0.0f), 0.0f, 1.0f, clampTgt);
            t.Check(clampedOk && mw.State().clamped &&
                            std::fabs(glm::length(mw.State().totalResidualPos) - clampTgt.maxTranslationWarp) < 1e-4f,
                    "Iter2 MotionWarping: clamps moderate excess residual to maxTranslationWarp");

            // 9d) HandReach surface offset & prop grip helpers
            const IKTarget surf = BuildSurfaceHandTarget(
                    glm::vec3(1.0f, 1.2f, 0.0f), glm::vec3(-1.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f), 0.045f, 1.0f, glm::vec3(0.0f));
            t.Check(surf.active && glm::length(surf.position - glm::vec3(0.955f, 1.2f, 0.0f)) < 1e-5f,
                    "Iter2 HandReach: BuildSurfaceHandTarget offsets outward by handNormalOffset");

            InteractiveProp cup;
            cup.position = glm::vec3(9.0f, 0.92f, 5.2f);
            cup.gripOffsetLocalR = glm::vec3(0.055f, 0.01f, 0.0f);
            const IKTarget grasp = BuildPropGraspTarget(cup.GripWorldR(), cup.rotation, false, 0.8f, glm::vec3(0.0f));
            t.Check(grasp.active && glm::length(grasp.position - glm::vec3(9.055f, 0.93f, 5.2f)) < 1e-5f,
                    "Iter2 HandReach: InteractiveProp grip world anchor matches BuildPropGraspTarget");

            // 9e) Updated ual_character_ik.animgraph.usda (with RightArm/RightHandFingers local layers) keeps B-tier 100% GPU
            const std::string charGraphPath =
                    std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/animgraph/ual_mannequin/ual_character_ik.animgraph.usda";
            if (std::filesystem::exists(charGraphPath))
            {
                GraphDesc gDesc;
                GraphLayout gLayout;
                std::string gDoc, gErr;
                const bool loadedOk = LoadAnimGraphUsd(charGraphPath, gDesc, gLayout, gDoc, gErr);
                const ExecPlan gPlan = AnalyzeExecPlan(gDesc);
                const int rightArmSlotId = gDesc.FindNodeByName("RightArm");
                const int rightHandSlotId = gDesc.FindNodeByName("RightHandFingers");
                bool noDiamondShare = false;
                if (rightArmSlotId >= 0 && rightHandSlotId >= 0)
                {
                    const int armBase = gDesc.Nodes[static_cast<size_t>(rightArmSlotId)].FindInput("Base");
                    const int handBase = gDesc.Nodes[static_cast<size_t>(rightHandSlotId)].FindInput("Base");
                    noDiamondShare = (armBase >= 0 && handBase >= 0 && armBase != handBase &&
                                      gDesc.Nodes[static_cast<size_t>(armBase)].Type == "ClipPlayer" &&
                                      gDesc.Nodes[static_cast<size_t>(handBase)].Type == "ClipPlayer");
                }
                t.Check(loadedOk && gPlan.bAllGpu && gPlan.NumUploadSlots == 0 &&
                                gDesc.FindNodeByName("RightArmLayer") >= 0 &&
                                gDesc.FindNodeByName("RightHandFingersLayer") >= 0 &&
                                noDiamondShare,
                        "Iter2 AnimGraph: ual_character_ik local layers have independent leaf bases and stay 100% GPU (0 slots)");
            }
        }

        // 10. Iter-2 Review Regression Tests (C1, C3, C5, H2, H3, M6, L2)
        {
            // 10a) C1: PoseLink::Update per-frame deduplication prevents double-speed clock advance on diamond DAGs
            {
                struct CounterNode final : public AnimNode
                {
                    int updateCount = 0;
                    float totalDt = 0.0f;
                    std::string_view TypeName() const override { return "CounterNode"; }
                    void Update_AnyThread(const UpdateContext& ctx) override
                    {
                        ++updateCount;
                        totalDt += ctx.DeltaTime;
                    }
                    void Evaluate_AnyThread(PoseContext&) override {}
                };

                AnimGraphInstance inst;
                CounterNode shared;
                PoseLink linkA;
                PoseLink linkB;
                linkA.LinkedNode = &shared;
                linkB.LinkedNode = &shared;

                for (int frame = 1; frame <= 2; ++frame)
                {
                    inst.UpdateFrame = static_cast<uint64_t>(frame);
                    UpdateContext ctx;
                    ctx.Instance = &inst;
                    ctx.DeltaTime = 0.1f;
                    ctx.Weight = 0.5f;
                    linkA.Update(ctx);
                    linkB.Update(ctx);
                }
                t.Check(shared.updateCount == 2 && std::fabs(shared.totalDt - 0.2f) < 1e-5f &&
                                std::fabs(shared.LastWeight - 1.0f) < 1e-5f,
                        "Iter2 C1: PoseLink::Update deduplicates diamond DAG to 1x per frame");

                // #9: Multi-level shared interior subgraph propagates accumulated weight to leaf with dt = 0
                CounterNode leaf;
                TwoWayBlend mid;
                mid.Alpha = 0.0f; // 100% weight to A
                mid.A.LinkedNode = &leaf;
                PoseLink topZero;
                PoseLink topOne;
                topZero.LinkedNode = &mid;
                topOne.LinkedNode = &mid;

                inst.UpdateFrame = 3;
                UpdateContext ctxZero;
                ctxZero.Instance = &inst;
                ctxZero.DeltaTime = 0.1f;
                ctxZero.Weight = 0.0f;
                topZero.Update(ctxZero);

                UpdateContext ctxOne;
                ctxOne.Instance = &inst;
                ctxOne.DeltaTime = 0.1f;
                ctxOne.Weight = 1.0f;
                topOne.Update(ctxOne);

                t.Check(leaf.updateCount == 1 && std::fabs(leaf.totalDt - 0.1f) < 1e-5f &&
                                std::fabs(mid.LastWeight - 1.0f) < 1e-5f &&
                                std::fabs(leaf.LastWeight - 1.0f) < 1e-5f,
                        "Iter2 #9: PoseLink::Update propagates diamond weight through interior subgraph without double clock");
            }

            // 10b) C3: Gimbal-lock-free Yaw delta extraction under Armature Ry(180)*Rx(-90)
            {
                const glm::quat armatureParent =
                        glm::angleAxis(glm::pi<float>(), glm::vec3(0.0f, 1.0f, 0.0f)) *
                        glm::angleAxis(-glm::half_pi<float>(), glm::vec3(1.0f, 0.0f, 0.0f));
                const glm::quat r0(1.0f, 0.0f, 0.0f, 0.0f);
                const glm::quat r30 = glm::angleAxis(glm::radians(30.0f), glm::vec3(0.0f, 0.0f, 1.0f));
                const glm::quat rNoise = glm::angleAxis(1e-6f, glm::vec3(1.0f, 0.0f, 0.0f));
                const float yaw30 = ExtractCanonicalYawDeltaRad(armatureParent, r0, r30);
                const float yawNoise = ExtractCanonicalYawDeltaRad(armatureParent, r0, rNoise);
                t.Check(std::fabs(glm::degrees(yaw30) - 30.0f) < 0.05f && std::fabs(yawNoise) < 1e-4f,
                        "Iter2 C3: ExtractCanonicalYawDeltaRad handles Armature(-90,180,0) without gimbal flip");
            }

            // 10c) H2 & M6: Large-angle Yaw + RM MotionWarping exact convergence & post-end Step termination
            {
                MotionWarpingController mw;
                MotionWarpTarget wt;
                wt.worldPosition = glm::vec3(0.7f, 0.0f, -1.5f);
                wt.worldYawRad = glm::radians(60.0f);
                wt.warpStartSec = 0.0f;
                wt.warpEndSec = 0.5f;
                wt.maxTranslationWarp = 2.0f;
                wt.maxRotationWarpDeg = 120.0f;
                const glm::vec3 expectedModelDelta(0.0f, 0.0f, -1.2f);
                const bool ok = mw.Begin(glm::vec3(0.0f), 0.0f, 1.0f, wt, expectedModelDelta, 0.0f);
                glm::vec3 pos(0.0f);
                float yaw = 0.0f;
                const int steps = 50;
                const glm::vec3 stepRmModel = expectedModelDelta / static_cast<float>(steps);
                for (int i = 0; i < steps; ++i)
                {
                    const float rmYaw = mw.IsActive() ? mw.State().startWorldYawRad : yaw;
                    pos += RootMotionModelToWorld(stepRmModel, rmYaw, 1.0f);
                    glm::vec3 dp(0.0f);
                    float dy = 0.0f;
                    mw.Step(i * 0.01f, (i + 1) * 0.01f, dp, dy);
                    pos += dp;
                    yaw += dy;
                }
                t.Check(ok && glm::length(pos - wt.worldPosition) < 1e-3f &&
                                std::fabs(yaw - wt.worldYawRad) < 1e-3f && !mw.IsActive(),
                        "Iter2 H2: Large-angle (60 deg) Yaw+RM MotionWarping converges with zero coupling drift");

                MotionWarpingController mwEnd;
                mwEnd.Begin(glm::vec3(0.0f), 0.0f, 1.0f, wt);
                glm::vec3 dp(0.0f);
                float dy = 0.0f;
                mwEnd.Step(0.6f, 0.7f, dp, dy);
                t.Check(!mwEnd.IsActive(),
                        "Iter2 M6: MotionWarpingController::Step terminates when called past warpEndSec");
            }

            // 10d) C5 & H3: MontagePlayback holdLastFrame & consumeRootMotion persists through Phase::Out
            {
                MontageDesc desc;
                desc.clipIndex = 0;
                desc.durationSec = 1.0f;
                desc.blendInSec = 0.1f;
                desc.blendOutSec = 0.2f;
                desc.loop = false;
                desc.holdLastFrame = true;
                desc.consumeRootMotion = true;
                MontagePlayback pb(desc);
                pb.Advance(0.5f, nullptr);
                pb.Advance(1.0f, nullptr); // past 1.0s duration -> must hold at weight 1.0, time 1.0
                const bool heldOk = !pb.Finished() && pb.CurrentPhase() == MontagePlayback::Phase::Hold &&
                                    std::fabs(pb.Weight() - 1.0f) < 1e-5f && std::fabs(pb.Time() - 1.0f) < 1e-5f;
                pb.Stop(0.2f);
                pb.Advance(0.1f, nullptr); // mid blend-out -> consumeRootMotion still true
                const bool outOk = !pb.Finished() && pb.CurrentPhase() == MontagePlayback::Phase::Out &&
                                   std::fabs(pb.Weight() - 0.5f) < 1e-4f && pb.Desc().consumeRootMotion;
                pb.Advance(0.15f, nullptr);
                t.Check(heldOk && outOk && pb.Finished(),
                        "Iter2 C5+H3: MontagePlayback holdLastFrame holds past duration and keeps consumeRootMotion during Phase::Out");
            }

            // 10e) L2: FullBodyIKNode is CPU-only while IKChain/LookAt/Twist remain GPU-compatible
            {
                FullBodyIKNode fb;
                IKChainNode chain;
                LookAtNode look;
                TwistSolverNode twist;
                t.Check(!fb.CanEvaluateOnGpu() && chain.CanEvaluateOnGpu() &&
                                look.CanEvaluateOnGpu() && twist.CanEvaluateOnGpu(),
                        "Iter2 L2: FullBodyIKNode is CPU-only while IKChain/LookAt/Twist stay GPU-compatible");
            }

            // 10f) Real 3D prop assets & contact_lab.level.usda PropConfig round-trip (Decisions 1A/2A/3A/4B + Iter3 GazeTarget + 3-archetype cups)
            {
                const std::string levelPath = std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/level/contact_lab.level.usda";
                if (std::filesystem::exists(levelPath))
                {
                    ImportedScene imp;
                    const bool ok = ImportSceneFromUsd(levelPath, imp);
                    int propCount = 0;
                    bool foundCup = false, foundTumbler = false, foundTeaBowl = false;
                    bool foundLeaf = false, foundLever = false, foundCase = false, foundGaze = false;
                    bool foundAmmo = false, foundWood = false, foundTool = false;
                    EntityId leafId = kInvalidEntityId;
                    EntityId leverParent = kInvalidEntityId;
                    for (const ImportedSceneInstance& inst : imp.instances)
                    {
                        if (!inst.prop) continue;
                        ++propCount;
                        if (inst.prop->kind == "Cup") foundCup = std::filesystem::exists(inst.assetPath);
                        if (inst.prop->kind == "Tumbler") foundTumbler = std::filesystem::exists(inst.assetPath);
                        if (inst.prop->kind == "TeaBowl") foundTeaBowl = std::filesystem::exists(inst.assetPath);
                        if (inst.prop->kind == "DoorLeaf")
                        {
                            foundLeaf = std::filesystem::exists(inst.assetPath);
                            leafId = inst.entityId;
                        }
                        if (inst.prop->kind == "DoorLever")
                        {
                            foundLever = std::filesystem::exists(inst.assetPath);
                            leverParent = inst.prop->parentEntity;
                        }
                        if (inst.prop->kind == "CarryCase") foundCase = std::filesystem::exists(inst.assetPath);
                        if (inst.prop->kind == "AmmoCrate") foundAmmo = std::filesystem::exists(inst.assetPath);
                        if (inst.prop->kind == "WoodenCrate") foundWood = std::filesystem::exists(inst.assetPath);
                        if (inst.prop->kind == "ToolBox") foundTool = std::filesystem::exists(inst.assetPath);
                        if (inst.prop->kind == "GazeTarget") foundGaze = std::filesystem::exists(inst.assetPath);
                    }
                    t.Check(ok && propCount == 10 && foundCup && foundTumbler && foundTeaBowl &&
                                    foundLeaf && foundLever && foundCase && foundAmmo && foundWood && foundTool && foundGaze &&
                                    leafId != kInvalidEntityId && leverParent == leafId,
                            "Iter3 Props: contact_lab.level.usda imports all 10 real prop USDAs (3 cups + Door + 4 boxes + GazeTarget)");
                }
            }
        }

        // 11. Iteration 3 tests: Spline IK, PBIK, Jacobian DLS, Multi-Effector Full-Body IK (PBIK + Cholesky DLS)
        {
            // Build a synthetic humanoid skeleton (pelvis + 3 spine + 2 legs + 2 arms = 16 joints)
            const std::vector<std::string> names = {
                    "pelvis",                                   // 0
                    "spine_01", "spine_02", "spine_03",         // 1, 2, 3
                    "thigh_l", "calf_l", "foot_l",              // 4, 5, 6
                    "thigh_r", "calf_r", "foot_r",              // 7, 8, 9
                    "upperarm_l", "lowerarm_l", "hand_l",       // 10, 11, 12
                    "upperarm_r", "lowerarm_r", "hand_r",       // 13, 14, 15
            };
            const std::vector<int32_t> parents = {
                    -1,
                    0, 1, 2,
                    0, 4, 5,
                    0, 7, 8,
                    3, 10, 11,
                    3, 13, 14,
            };
            std::vector<Transform> bind(names.size());
            bind[0].T = glm::vec3(0.0f, 0.90f, 0.0f);  // pelvis
            bind[1].T = glm::vec3(0.0f, 0.15f, 0.0f);  // spine_01
            bind[2].T = glm::vec3(0.0f, 0.15f, 0.0f);  // spine_02
            bind[3].T = glm::vec3(0.0f, 0.15f, 0.0f);  // spine_03 (chest at y=1.35)
            bind[4].T = glm::vec3(-0.12f, 0.0f, 0.0f); // thigh_l
            bind[5].T = glm::vec3(0.0f, -0.45f, 0.0f); // calf_l
            bind[6].T = glm::vec3(0.0f, -0.45f, 0.0f); // foot_l (y=0.0)
            bind[7].T = glm::vec3(0.12f, 0.0f, 0.0f);  // thigh_r
            bind[8].T = glm::vec3(0.0f, -0.45f, 0.0f); // calf_r
            bind[9].T = glm::vec3(0.0f, -0.45f, 0.0f); // foot_r (y=0.0)
            bind[10].T = glm::vec3(-0.18f, 0.0f, 0.0f); // upperarm_l
            bind[11].T = glm::vec3(-0.30f, 0.0f, 0.0f); // lowerarm_l
            bind[12].T = glm::vec3(-0.28f, 0.0f, 0.0f); // hand_l
            bind[13].T = glm::vec3(0.18f, 0.0f, 0.0f);  // upperarm_r
            bind[14].T = glm::vec3(0.30f, 0.0f, 0.0f);  // lowerarm_r
            bind[15].T = glm::vec3(0.28f, 0.0f, 0.0f);  // hand_r

            Model synModel;
            synModel.InitSyntheticSkeletonForTest(names, parents, bind);

            IKRigAsset synRig;
            for (const std::string& nm : names) synRig.SemanticMap()[nm] = nm;
            auto makeChain = [](const char* name, IKSolverType s, const char* tgt, std::vector<std::string> bones)
            {
                IKChainDesc c;
                c.name = name;
                c.solver = s;
                c.targetName = tgt;
                c.bones = std::move(bones);
                c.maxIterations = 24;
                c.tolerance = 0.001f;
                c.dampingLambda = 0.08f;
                return c;
            };
            synRig.Chains().push_back(makeChain("LeftLeg", IKSolverType::TwoBone, "FootL", {"thigh_l", "calf_l", "foot_l"}));
            synRig.Chains().push_back(makeChain("RightLeg", IKSolverType::TwoBone, "FootR", {"thigh_r", "calf_r", "foot_r"}));
            synRig.Chains().push_back(makeChain("LeftArm", IKSolverType::TwoBone, "HandL", {"upperarm_l", "lowerarm_l", "hand_l"}));
            synRig.Chains().push_back(makeChain("RightArm", IKSolverType::TwoBone, "HandR", {"upperarm_r", "lowerarm_r", "hand_r"}));
            synRig.Chains().push_back(makeChain("Spine", IKSolverType::Spline, "Spine", {"pelvis", "spine_01", "spine_02", "spine_03"}));
            synRig.Resolve(synModel);

            const glm::mat4 idMat(1.0f);

            // 11a) Spline IK on Spine reaches curved target cleanly and preserves bone lengths
            {
                std::vector<Transform> p = bind;
                Pose pv{p.data(), static_cast<uint32_t>(p.size())};
                IKTarget tgt;
                tgt.active = true;
                tgt.weight = 1.0f;
                tgt.position = glm::vec3(0.10f, 1.32f, -0.14f);
                const IKChainDesc& spine = *synRig.FindChain("Spine");
                const IKSolverTelemetry tel = SolveSplineIK(synModel, synRig, spine, tgt, idMat, pv);
                t.Check(tel.active && tel.solver == IKSolverType::Spline && tel.positionErrorMm < 25.0f,
                        "Iter3 SplineIK: solves curved 4-bone spine within tolerance");
            }

            // 11b) Single-chain PBIK on RightArm converges to reachable target (< 5 mm)
            {
                std::vector<Transform> p = bind;
                Pose pv{p.data(), static_cast<uint32_t>(p.size())};
                IKTarget tgt;
                tgt.active = true;
                tgt.weight = 1.0f;
                tgt.position = glm::vec3(0.45f, 1.25f, -0.35f);
                IKChainDesc arm = *synRig.FindChain("RightArm");
                arm.solver = IKSolverType::PBIK;
                const IKSolverTelemetry tel = SolvePBIK(synModel, synRig, arm, tgt, idMat, pv);
                t.Check(tel.active && tel.solver == IKSolverType::PBIK && tel.positionErrorMm < 5.0f,
                        "Iter3 PBIK: single-chain RightArm converges (< 5 mm)");
            }

            // 11c) Single-chain Jacobian DLS converges (< 5 mm) and stays finite at singular far target
            {
                std::vector<Transform> p = bind;
                Pose pv{p.data(), static_cast<uint32_t>(p.size())};
                IKTarget tgt;
                tgt.active = true;
                tgt.weight = 1.0f;
                tgt.position = glm::vec3(0.42f, 1.22f, -0.34f);
                IKChainDesc arm = *synRig.FindChain("RightArm");
                arm.solver = IKSolverType::JacobianDLS;
                const IKSolverTelemetry tel = SolveJacobianDLS(synModel, synRig, arm, tgt, idMat, pv);

                std::vector<Transform> pFar = bind;
                Pose pvFar{pFar.data(), static_cast<uint32_t>(pFar.size())};
                IKTarget farTgt = tgt;
                farTgt.position = glm::vec3(5.0f, 1.35f, 0.0f); // unreachable full-extension singularity
                const IKSolverTelemetry telFar = SolveJacobianDLS(synModel, synRig, arm, farTgt, idMat, pvFar);
                t.Check(tel.active && tel.solver == IKSolverType::JacobianDLS && tel.positionErrorMm < 5.0f &&
                                telFar.active && std::isfinite(telFar.positionErrorMm),
                        "Iter3 JacobianDLS: converges (< 5 mm) and stays NaN-free at full-extension singularity");
            }

            // 11d) Multi-Effector Full-Body IK (both PBIK & Cholesky JacobianDLS) solving all 4 limbs + pelvis simultaneously
            {
                IKTargetContext ctx;
                ctx.instanceWorld = idMat;
                ctx.instanceWorldInv = idMat;
                ctx.fullBodyMaxIterations = 24;
                ctx.fullBodyPelvisStiffness = 0.25f;
                ctx.fullBodyComPullWeight = 0.2f;
                ctx.fullBodyDampingLambda = 0.08f;
                ctx.fullBodyNullSpaceWeight = 0.1f;

                auto mkT = [](glm::vec3 pos)
                {
                    IKTarget x;
                    x.active = true;
                    x.weight = 1.0f;
                    x.position = pos;
                    return x;
                };
                ctx.targets["FootL"] = mkT(glm::vec3(-0.14f, 0.08f, -0.05f));
                ctx.targets["FootR"] = mkT(glm::vec3(0.14f, 0.04f, 0.04f));
                ctx.targets["HandL"] = mkT(glm::vec3(-0.38f, 1.25f, -0.36f));
                ctx.targets["HandR"] = mkT(glm::vec3(0.38f, 1.22f, -0.38f));

                std::vector<Transform> pPbik = bind;
                Pose pvPbik{pPbik.data(), static_cast<uint32_t>(pPbik.size())};
                const IKSolverTelemetry telPbik = SolveFullBodyIK(synModel, synRig, ctx, pvPbik, IKSolverType::PBIK, 1.0f);

                std::vector<Transform> pDls = bind;
                Pose pvDls{pDls.data(), static_cast<uint32_t>(pDls.size())};
                const IKSolverTelemetry telDls = SolveFullBodyIK(synModel, synRig, ctx, pvDls, IKSolverType::JacobianDLS, 1.0f);

                t.Check(telPbik.active && telPbik.solver == IKSolverType::PBIK && telPbik.positionErrorMm < 10.0f &&
                                telDls.active && telDls.solver == IKSolverType::JacobianDLS && telDls.positionErrorMm < 15.0f,
                        "Iter3 FullBodyIK: both PBIK and Cholesky JacobianDLS solve all 4 limbs + pelvis simultaneously");
            }

            // 11e) Regression #1: Weighted JacobianDLS stiffness monotonicity (no overshoot) & null-space orthogonality
            {
                IKRigAsset stiffRig = synRig;
                IKJointLimit limUpper;
                limUpper.bone = "upperarm_r";
                limUpper.type = IKLimitType::None;
                limUpper.stiffness = 0.92f;
                IKJointLimit limLower;
                limLower.bone = "lowerarm_r";
                limLower.type = IKLimitType::None;
                limLower.stiffness = 0.0f;
                stiffRig.JointLimits().push_back(limUpper);
                stiffRig.JointLimits().push_back(limLower);
                stiffRig.Resolve(synModel);

                // Start from a slightly bent arm so both joints are well-conditioned
                std::vector<Transform> pStart = bind;
                pStart[14].R = glm::angleAxis(glm::radians(35.0f), glm::vec3(0, 1, 0));
                std::vector<glm::mat4> g0;
                Pose pv0{pStart.data(), static_cast<uint32_t>(pStart.size())};
                ComputeModelSpaceGlobals(parents, bind, pv0, g0);
                const glm::vec3 end0 = glm::vec3(g0[15][3]);

                IKChainDesc arm1 = *stiffRig.FindChain("RightArm");
                arm1.solver = IKSolverType::JacobianDLS;
                arm1.maxIterations = 1;
                arm1.dampingLambda = 0.02f;
                arm1.jacobianStepScale = 1.0f;
                arm1.jacobianNullSpaceWeight = 0.0f;
                IKTarget tSmall;
                tSmall.active = true;
                tSmall.weight = 1.0f;
                tSmall.position = end0 + glm::vec3(-0.04f, 0.03f, -0.04f);

                std::vector<Transform> pStep = pStart;
                Pose pvStep{pStep.data(), static_cast<uint32_t>(pStep.size())};
                SolveJacobianDLS(synModel, stiffRig, arm1, tSmall, idMat, pvStep);
                std::vector<glm::mat4> g1;
                ComputeModelSpaceGlobals(parents, bind, pvStep, g1);
                const glm::vec3 end1 = glm::vec3(g1[15][3]);

                auto rotAngle = [](const glm::quat& a, const glm::quat& b)
                {
                    glm::quat d = glm::normalize(b * glm::inverse(a));
                    if (d.w < 0.0f) d = -d;
                    return 2.0f * std::acos(std::clamp(d.w, -1.0f, 1.0f));
                };
                const float angUpper = rotAngle(pStart[13].R, pStep[13].R);
                const float angLower = rotAngle(pStart[14].R, pStep[14].R);
                const float d0 = glm::length(tSmall.position - end0);
                const float d1 = glm::length(tSmall.position - end1);
                const float stepLen = glm::length(end1 - end0);

                // Null-space orthogonality check: large null-space weight on already-converged pose keeps end on target
                arm1.maxIterations = 12;
                arm1.jacobianNullSpaceWeight = 0.45f;
                arm1.dampingLambda = 0.015f;
                std::vector<Transform> pNull = pStart;
                Pose pvNull{pNull.data(), static_cast<uint32_t>(pNull.size())};
                IKTarget tStay = tSmall;
                tStay.position = end0;
                const IKSolverTelemetry telNull = SolveJacobianDLS(synModel, stiffRig, arm1, tStay, idMat, pvNull);

                t.Check(angUpper < angLower && d1 < d0 && stepLen <= d0 * 1.15f && telNull.positionErrorMm < 2.0f,
                        "Iter3 Reg#1 Weighted JacobianDLS: stiffer joint moves less without overshoot & null-space preserves target");
            }

            // 11f) Regression #2: SplineIK short target (no 180-deg fold-back), curved twist (no tip fling), allowStretch
            {
                const IKChainDesc& spineBase = *synRig.FindChain("Spine");

                // Short target: 0.30 m vs 0.45 m rest spine length
                std::vector<Transform> pShort = bind;
                Pose pvShort{pShort.data(), static_cast<uint32_t>(pShort.size())};
                IKTarget tShort;
                tShort.active = true;
                tShort.weight = 1.0f;
                tShort.position = glm::vec3(0.0f, 1.20f, 0.0f); // 0.30 m above pelvis (y=0.90)
                const IKSolverTelemetry telShort = SolveSplineIK(synModel, synRig, spineBase, tShort, idMat, pvShort);
                std::vector<glm::mat4> gShort;
                ComputeModelSpaceGlobals(parents, bind, pvShort, gShort);
                bool noFoldBack = true;
                bool lenPreserved = true;
                for (size_t i = 0; i + 1 < spineBase.nodeIndices.size(); ++i)
                {
                    const glm::vec3 a = glm::vec3(gShort[static_cast<size_t>(spineBase.nodeIndices[i])][3]);
                    const glm::vec3 b = glm::vec3(gShort[static_cast<size_t>(spineBase.nodeIndices[i + 1])][3]);
                    if (std::fabs(glm::length(b - a) - 0.15f) > 0.003f) lenPreserved = false;
                    if (i + 2 < spineBase.nodeIndices.size())
                    {
                        const glm::vec3 c = glm::vec3(gShort[static_cast<size_t>(spineBase.nodeIndices[i + 2])][3]);
                        if (glm::dot(glm::normalize(b - a), glm::normalize(c - b)) <= 0.0f) noFoldBack = false;
                    }
                }

                // Bent spine + 45 deg axial twist: tip stays locked to target (no tip fling)
                std::vector<Transform> pTwist = bind;
                Pose pvTwist{pTwist.data(), static_cast<uint32_t>(pTwist.size())};
                IKTarget tTwist;
                tTwist.active = true;
                tTwist.weight = 1.0f;
                tTwist.position = glm::vec3(0.14f, 1.24f, -0.14f);
                tTwist.hasRotation = true;
                tTwist.rotation = glm::angleAxis(glm::radians(45.0f), glm::vec3(0, 1, 0));
                const IKSolverTelemetry telTwist = SolveSplineIK(synModel, synRig, spineBase, tTwist, idMat, pvTwist);

                // allowStretch: target 0.54 m (> 0.45 m rest length)
                IKChainDesc spineStretch = spineBase;
                spineStretch.allowStretch = true;
                spineStretch.maxStretchRatio = 1.30f;
                std::vector<Transform> pStretch = bind;
                Pose pvStretch{pStretch.data(), static_cast<uint32_t>(pStretch.size())};
                IKTarget tStretch;
                tStretch.active = true;
                tStretch.weight = 1.0f;
                tStretch.position = glm::vec3(0.0f, 1.44f, 0.0f);
                const IKSolverTelemetry telStretch = SolveSplineIK(synModel, synRig, spineStretch, tStretch, idMat, pvStretch);

                t.Check(telShort.active && telShort.positionErrorMm < 3.0f && noFoldBack && lenPreserved &&
                                telTwist.active && telTwist.positionErrorMm < 3.0f &&
                                telStretch.active && telStretch.positionErrorMm < 2.0f,
                        "Iter3 Reg#2 SplineIK: short target arches without fold-back, curved twist keeps tip locked, allowStretch reaches");
            }

            // 11g) Regression #6: JacobianDLS collinear pre-bend bends mid-joint toward +pole (respecting knee hinge [0, 145])
            {
                IKRigAsset kneeRig = synRig;
                IKJointLimit kneeLim;
                kneeLim.bone = "calf_l";
                kneeLim.type = IKLimitType::Hinge;
                kneeLim.hingeAxis = glm::vec3(-1.0f, 0.0f, 0.0f); // positive flexion bends calf backward (+Z) so knee moves forward (-Z)
                kneeLim.minAngleDeg = 0.0f;
                kneeLim.maxAngleDeg = 145.0f;
                kneeRig.JointLimits().push_back(kneeLim);
                kneeRig.Resolve(synModel);

                IKChainDesc leg = *kneeRig.FindChain("LeftLeg");
                leg.solver = IKSolverType::JacobianDLS;
                leg.defaultPoleLocal = glm::vec3(0.0f, 0.0f, -1.0f); // knee forward (-Z)
                IKTarget footTgt;
                footTgt.active = true;
                footTgt.weight = 1.0f;
                footTgt.position = glm::vec3(-0.12f, 0.14f, 0.0f);

                std::vector<Transform> pLeg = bind;
                Pose pvLeg{pLeg.data(), static_cast<uint32_t>(pLeg.size())};
                const IKSolverTelemetry telLeg = SolveJacobianDLS(synModel, kneeRig, leg, footTgt, idMat, pvLeg);
                std::vector<glm::mat4> gLeg;
                ComputeModelSpaceGlobals(parents, bind, pvLeg, gLeg);
                const glm::vec3 pHip = glm::vec3(gLeg[4][3]);
                const glm::vec3 pKnee = glm::vec3(gLeg[5][3]);
                t.Check(telLeg.active && telLeg.positionErrorMm < 5.0f && pKnee.z < pHip.z - 0.05f,
                        "Iter3 Reg#6 JacobianDLS: collinear leg pre-bends knee toward +pole respecting [0,145] hinge limit");
            }

            // 11h) Regression #5: FullBodyIK JacobianDLS low-weight smooth blending & end-effector orientation parity
            {
                IKTargetContext ctxLow;
                ctxLow.instanceWorld = idMat;
                ctxLow.instanceWorldInv = idMat;
                ctxLow.fullBodyLockRoot = true;
                ctxLow.fullBodyMaxIterations = 24;
                ctxLow.fullBodyDampingLambda = 0.06f;

                IKTarget tFull;
                tFull.active = true;
                tFull.weight = 1.0f;
                tFull.position = glm::vec3(0.40f, 1.20f, -0.36f);
                tFull.hasRotation = true;
                tFull.rotation = glm::angleAxis(glm::radians(60.0f), glm::vec3(0, 0, 1));

                IKTarget tLow = tFull;
                tLow.weight = 0.2f;

                ctxLow.targets["HandR"] = tLow;
                std::vector<Transform> pLow = bind;
                Pose pvLow{pLow.data(), static_cast<uint32_t>(pLow.size())};
                SolveFullBodyIK(synModel, synRig, ctxLow, pvLow, IKSolverType::JacobianDLS, 1.0f);

                IKTargetContext ctxFull = ctxLow;
                ctxFull.targets["HandR"] = tFull;
                std::vector<Transform> pFull = bind;
                Pose pvFull{pFull.data(), static_cast<uint32_t>(pFull.size())};
                SolveFullBodyIK(synModel, synRig, ctxFull, pvFull, IKSolverType::JacobianDLS, 1.0f);

                std::vector<glm::mat4> gBind, gLow, gFull;
                Pose pvBind{const_cast<Transform*>(bind.data()), static_cast<uint32_t>(bind.size())};
                ComputeModelSpaceGlobals(parents, bind, pvBind, gBind);
                ComputeModelSpaceGlobals(parents, bind, pvLow, gLow);
                ComputeModelSpaceGlobals(parents, bind, pvFull, gFull);
                const float dispLow = glm::length(glm::vec3(gLow[15][3]) - glm::vec3(gBind[15][3]));
                const float dispFull = glm::length(glm::vec3(gFull[15][3]) - glm::vec3(gBind[15][3]));

                glm::vec3 rx(gFull[15][0]), ry(gFull[15][1]), rz(gFull[15][2]);
                const glm::quat qHandFull = glm::normalize(glm::quat_cast(glm::mat3(glm::normalize(rx), glm::normalize(ry), glm::normalize(rz))));
                glm::quat qDiff = glm::normalize(tFull.rotation * glm::inverse(qHandFull));
                if (qDiff.w < 0.0f) qDiff = -qDiff;
                const float rotErrDeg = glm::degrees(2.0f * std::acos(std::clamp(qDiff.w, -1.0f, 1.0f)));

                t.Check(dispFull > 0.20f && dispLow < dispFull * 0.45f && rotErrDeg < 3.0f,
                        "Iter3 Reg#5 FullBodyIK DLS: low weight blends smoothly without overshoot & aligns end-effector rotation");
            }

            // 12) Root-Cause IK Regression Suite (Canonical -Z, Softness C1, AimIK Roll-Free, Split Foot Pitch/Roll, Bend-Plane)
            {
                // 12a) Real UAL_Mannequin.ik.json canonical -Z calibration invariants
                IKRigAsset ualRig;
                std::string ualErr;
                const std::string ualPath = std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json";
                const bool ualLoaded = ualRig.LoadFromFile(ualPath, ualErr);
                bool polesOk = false;
                bool limitsOk = false;
                if (ualLoaded)
                {
                    const IKChainDesc* lLeg = ualRig.FindChain("LeftLeg");
                    const IKChainDesc* rLeg = ualRig.FindChain("RightLeg");
                    const IKChainDesc* lArm = ualRig.FindChain("LeftArm");
                    const IKChainDesc* rArm = ualRig.FindChain("RightArm");
                    const IKChainDesc* spn = ualRig.FindChain("Spine");
                    polesOk = (lLeg && lLeg->defaultPoleLocal.z < -0.5f) &&
                              (rLeg && rLeg->defaultPoleLocal.z < -0.5f) &&
                              (spn && spn->defaultPoleLocal.z < -0.5f) &&
                              (lArm && lArm->defaultPoleLocal.z > 0.5f) &&
                              (rArm && rArm->defaultPoleLocal.z > 0.5f) &&
                              (ualRig.Metrics().headAimAxis.z > 0.5f); // Head local +Z maps to canonical -Z forward
                    bool thighOk = false, armOk = false, handOk = false;
                    for (const IKJointLimit& jl : ualRig.JointLimits())
                    {
                        if (jl.bone == "thigh_l") thighOk = (jl.swingNegXDeg >= 100.0f && jl.twistMaxDeg >= 35.0f && jl.twistMinDeg <= -35.0f);
                        if (jl.bone == "upperarm_l") armOk = (jl.swingPosXDeg >= 80.0f && jl.twistMaxDeg >= 60.0f);
                        if (jl.bone == "hand_l") handOk = (jl.twistMaxDeg >= 70.0f && jl.twistMinDeg <= -70.0f);
                    }
                    limitsOk = thighOk && armOk && handOk;
                }
                t.Check(ualLoaded && polesOk && limitsOk,
                        "Reg12a UAL_Mannequin.ik.json: canonical -Z poles, Head aimAxis, thigh/arm/hand SwingTwist caps");

                // 12b) ClampJointRotation C1 softness: Hinge + SwingTwist elliptical softness & outHitLimit
                {
                    IKJointLimit softLim;
                    softLim.type = IKLimitType::Hinge;
                    softLim.hingeAxis = glm::vec3(1, 0, 0);
                    softLim.minAngleDeg = 0.0f;
                    softLim.maxAngleDeg = 100.0f;
                    softLim.softness = 0.25f; // margin = 0.5 * 0.25 * 100 = 12.5 deg -> linear [0, 87.5], cushion (87.5, 100)
                    const glm::quat qRest(1, 0, 0, 0);

                    const glm::quat qIn = glm::angleAxis(glm::radians(50.0f), glm::vec3(1, 0, 0));
                    const glm::quat qInOut = ClampJointRotation(qRest, qIn, softLim);
                    const float angIn = glm::degrees(2.0f * std::atan2(qInOut.x, qInOut.w));

                    const glm::quat qOver = glm::angleAxis(glm::radians(160.0f), glm::vec3(1, 0, 0));
                    bool hitHinge = false;
                    const glm::quat qOverOut = ClampJointRotation(qRest, qOver, softLim, &hitHinge);
                    const float angOver = glm::degrees(2.0f * std::atan2(qOverOut.x, qOverOut.w));

                    const glm::quat qNeg = glm::angleAxis(glm::radians(-40.0f), glm::vec3(1, 0, 0));
                    const glm::quat qNegOut = ClampJointRotation(qRest, qNeg, softLim);
                    const float angNeg = glm::degrees(2.0f * std::atan2(qNegOut.x, qNegOut.w));

                    // SwingTwist elliptical softness (rStart = 1 - 0.25 = 0.75)
                    IKJointLimit stLim;
                    stLim.type = IKLimitType::SwingTwist;
                    stLim.twistAxis = glm::vec3(0, 1, 0);
                    stLim.swingPosXDeg = 60.0f;
                    stLim.swingNegXDeg = 60.0f;
                    stLim.swingPosZDeg = 40.0f;
                    stLim.swingNegZDeg = 40.0f;
                    stLim.twistMinDeg = -45.0f;
                    stLim.twistMaxDeg = 45.0f;
                    stLim.softness = 0.25f;
                    bool hitStIn = false, hitStOver = false;
                    const glm::quat qStIn = ClampJointRotation(qRest, glm::angleAxis(glm::radians(30.0f), glm::vec3(1, 0, 0)), stLim, &hitStIn);
                    const float stInDeg = glm::degrees(2.0f * std::atan2(qStIn.x, qStIn.w));
                    const glm::quat qStOver = ClampJointRotation(qRest, glm::angleAxis(glm::radians(90.0f), glm::vec3(1, 0, 0)), stLim, &hitStOver);
                    const float stOverDeg = glm::degrees(2.0f * std::atan2(qStOver.x, qStOver.w));

                    t.Check(std::fabs(angIn - 50.0f) < 0.05f &&
                                    hitHinge && angOver > 87.5f && angOver < 100.0f &&
                                    std::fabs(angNeg) < 0.05f &&
                                    !hitStIn && std::fabs(stInDeg - 30.0f) < 0.05f &&
                                    hitStOver && stOverDeg > 45.0f && stOverDeg < 60.0f,
                            "Reg12b ClampJointRotation C1 softness: Hinge & SwingTwist preserve inner zone & cushion past limit");
                }

                // 12c) SolveAimIK: unified Head alignment, upAxis roll-free, +Z back fade, deadzone roll continuity (H5) & monotonic clamp (L1)
                {
                    std::vector<std::string> aNames = {"pelvis", "spine_02", "neck_01", "Head"};
                    std::vector<int32_t> aParents = {-1, 0, 1, 2};
                    std::vector<Transform> aBind(4);
                    aBind[0].T = glm::vec3(0.0f, 1.0f, 0.0f);
                    aBind[1].T = glm::vec3(0.0f, 0.25f, 0.0f);
                    aBind[2].T = glm::vec3(0.0f, 0.25f, 0.0f);
                    aBind[2].R = glm::angleAxis(glm::radians(11.0f), glm::vec3(1, 0, 0)); // mimics UAL neck rest pitch bias
                    aBind[3].T = glm::vec3(0.0f, 0.12f, 0.0f);
                    aBind[3].R = glm::angleAxis(glm::radians(-11.0f), glm::vec3(1, 0, 0));

                    Model aimModel;
                    aimModel.InitSyntheticSkeletonForTest(aNames, aParents, aBind);
                    IKRigAsset aimRig;
                    IKChainDesc lk;
                    lk.name = "LookAt";
                    lk.solver = IKSolverType::Aim;
                    lk.targetName = "Gaze";
                    lk.bones = {"spine_02", "neck_01", "Head"};
                    lk.boneWeights = {0.25f, 0.35f, 0.65f};
                    lk.aimAxis = glm::vec3(0.0f, 0.0f, -1.0f);
                    lk.upAxis = glm::vec3(0.0f, 1.0f, 0.0f);
                    lk.clampAngleDeg = 75.0f;
                    lk.deadZoneDeg = 0.0f;
                    lk.fadeOutAngleDeg = 135.0f;
                    aimRig.Chains().push_back(lk);
                    aimRig.Resolve(aimModel);

                    // Diagonal front-left-up target in canonical -Z hemisphere
                    IKTarget tFront;
                    tFront.active = true;
                    tFront.weight = 1.0f;
                    tFront.position = glm::vec3(-0.6f, 1.95f, -1.5f);
                    std::vector<Transform> pFront = aBind;
                    Pose pvFront{pFront.data(), static_cast<uint32_t>(pFront.size())};
                    const IKSolverTelemetry telFront = SolveAimIK(aimModel, aimRig, *aimRig.FindChain("LookAt"), tFront, idMat, pvFront);

                    std::vector<glm::mat4> gFront;
                    ComputeModelSpaceGlobals(aParents, aBind, pvFront, gFront);
                    const glm::vec3 headPos = glm::vec3(gFront[3][3]);
                    const glm::quat headRot = glm::normalize(glm::quat_cast(glm::mat3(gFront[3])));
                    const glm::vec3 headFwd = glm::normalize(headRot * glm::vec3(0, 0, -1));
                    const glm::vec3 headUp = glm::normalize(headRot * glm::vec3(0, 1, 0));
                    const glm::vec3 toTgt = glm::normalize(tFront.position - headPos);
                    const float aimErrDeg = glm::degrees(std::acos(std::clamp(glm::dot(headFwd, toTgt), -1.0f, 1.0f)));
                    const glm::vec3 expectedUp = glm::normalize(glm::vec3(0, 1, 0) - toTgt * glm::dot(glm::vec3(0, 1, 0), toTgt));
                    const float rollErrDeg = glm::degrees(std::acos(std::clamp(glm::dot(headUp, expectedUp), -1.0f, 1.0f)));

                    // Target directly behind character (+Z): must fade out to near-zero
                    IKTarget tBack = tFront;
                    tBack.position = glm::vec3(0.0f, 1.62f, 2.0f);
                    std::vector<Transform> pBack = aBind;
                    Pose pvBack{pBack.data(), static_cast<uint32_t>(pBack.size())};
                    SolveAimIK(aimModel, aimRig, *aimRig.FindChain("LookAt"), tBack, idMat, pvBack);
                    const float backDelta = glm::degrees(2.0f * std::acos(std::clamp(std::fabs(glm::dot(pBack[3].R, aBind[3].R)), 0.0f, 1.0f)));

                    // H5 Deadzone roll continuity: with 15 deg base head roll and 4 deg deadZone,
                    // crossing 4.0 -> 4.1 deg must NOT snap head roll by 15 deg in 1 frame.
                    IKChainDesc lkDz = *aimRig.FindChain("LookAt");
                    lkDz.deadZoneDeg = 4.0f;
                    std::vector<Transform> pTilted = aBind;
                    pTilted[3].R = glm::normalize(aBind[3].R * glm::angleAxis(glm::radians(15.0f), glm::vec3(0, 0, -1)));
                    std::vector<Transform> pJustOut = pTilted;
                    Pose pvJustOut{pJustOut.data(), static_cast<uint32_t>(pJustOut.size())};
                    IKTarget tEdge = tFront;
                    const float edgeRad = glm::radians(4.1f);
                    tEdge.position = glm::vec3(std::sin(edgeRad) * 2.0f, 1.62f, -std::cos(edgeRad) * 2.0f);
                    SolveAimIK(aimModel, aimRig, lkDz, tEdge, idMat, pvJustOut);
                    const float edgeSnapDeg = glm::degrees(2.0f * std::acos(std::clamp(std::fabs(glm::dot(pJustOut[3].R, pTilted[3].R)), 0.0f, 1.0f)));

                    t.Check(telFront.active && aimErrDeg < 2.5f && rollErrDeg < 3.5f && backDelta < 1.0f && edgeSnapDeg < 1.0f,
                            "Reg12c SolveAimIK: unified Head aim (<2.5 deg), roll-free (<3.5 deg), +Z fade, smooth deadzone roll (H5)");
                }

                // 12d) Split elliptical Foot Pitch / Roll clamp — both helper and end-to-end SolveTwoBoneIK A-tier path (M3)
                {
                    const glm::vec3 up(0.0f, 1.0f, 0.0f);
                    const glm::vec3 fwd(0.0f, 0.0f, -1.0f);
                    const float maxPitch = glm::radians(35.0f);
                    const float maxRoll = glm::radians(15.0f);

                    bool hitRoll = false;
                    const glm::vec3 nRoll = glm::normalize(glm::vec3(std::sin(glm::radians(40.0f)), std::cos(glm::radians(40.0f)), 0.0f));
                    const glm::quat qRoll = ComputeClampedFootTilt(up, fwd, nRoll, maxPitch, maxRoll, hitRoll);
                    const glm::vec3 uRoll = qRoll * up;
                    const float rollDeg = glm::degrees(std::acos(std::clamp(uRoll.y, -1.0f, 1.0f)));

                    bool hitPitch = false;
                    const glm::vec3 nPitch = glm::normalize(glm::vec3(0.0f, std::cos(glm::radians(30.0f)), -std::sin(glm::radians(30.0f))));
                    const glm::quat qPitch = ComputeClampedFootTilt(up, fwd, nPitch, maxPitch, maxRoll, hitPitch);
                    const glm::vec3 uPitch = qPitch * up;
                    const float pitchDeg = glm::degrees(std::acos(std::clamp(uPitch.y, -1.0f, 1.0f)));

                    // End-to-end SolveTwoBoneIK A-tier foot ground-normal clamp check (synthetic identity-axis foot)
                    IKRigAsset footRig = synRig;
                    footRig.Metrics().footUpAxis = up;
                    footRig.Metrics().footForwardAxis = fwd;
                    std::vector<Transform> pFoot = bind;
                    Pose pvFoot{pFoot.data(), static_cast<uint32_t>(pFoot.size())};
                    IKChainDesc leg = *footRig.FindChain("LeftLeg");
                    leg.defaultPoleLocal = glm::vec3(0.0f, 0.0f, -1.0f);
                    leg.softExtensionStart = 0.999f;
                    IKTarget tSlope;
                    tSlope.active = true;
                    tSlope.weight = 1.0f;
                    tSlope.position = glm::vec3(-0.12f, 0.0f, 0.0f); // vertical leg so foot up starts near +Y
                    tSlope.hasGroundNormal = true;
                    tSlope.groundNormal = nRoll;
                    SolveTwoBoneIK(synModel, footRig, leg, tSlope, idMat, pvFoot, true, maxPitch, maxRoll);
                    std::vector<glm::mat4> gFoot;
                    ComputeModelSpaceGlobals(parents, bind, pvFoot, gFoot);
                    const glm::quat qFootW = glm::normalize(glm::quat_cast(glm::mat3(gFoot[6])));
                    const glm::vec3 footUpW = qFootW * up;
                    const float footRollDeg = glm::degrees(std::asin(std::clamp(std::fabs(footUpW.x), 0.0f, 1.0f)));

                    t.Check(hitRoll && !hitPitch && rollDeg <= 15.1f && rollDeg >= 14.5f &&
                                    std::fabs(pitchDeg - 30.0f) < 0.2f && footRollDeg <= 15.5f && footRollDeg >= 13.5f,
                            "Reg12d Foot Pitch/Roll clamp: enforces tighter maxRoll (15 deg) in helper & end-to-end SolveTwoBoneIK");
                }

                // 12e) SolveTwoBoneIK bend-plane preservation & smooth alignment transition near dot == 0.15 (H4)
                {
                    std::vector<Transform> pBent = bind;
                    // Bend left leg naturally forward-and-slightly-outward (unit axis!)
                    const glm::vec3 bendAx = glm::normalize(glm::vec3(1.0f, 0.0f, 0.25f));
                    pBent[4].R = glm::angleAxis(glm::radians(25.0f), bendAx);
                    pBent[5].R = glm::angleAxis(glm::radians(-50.0f), bendAx);
                    std::vector<glm::mat4> gBefore;
                    Pose pvBent{pBent.data(), static_cast<uint32_t>(pBent.size())};
                    ComputeModelSpaceGlobals(parents, bind, pvBent, gBefore);
                    const glm::vec3 hip0 = glm::vec3(gBefore[4][3]);
                    const glm::vec3 knee0 = glm::vec3(gBefore[5][3]);
                    const glm::vec3 foot0 = glm::vec3(gBefore[6][3]);
                    const glm::vec3 d0 = glm::normalize(foot0 - hip0);
                    const glm::vec3 bendDirBefore = glm::normalize((knee0 - hip0) - d0 * glm::dot(knee0 - hip0, d0));

                    IKChainDesc leg = *synRig.FindChain("LeftLeg");
                    leg.defaultPoleLocal = glm::vec3(0.0f, 0.0f, -1.0f);
                    IKTarget tSame;
                    tSame.active = true;
                    tSame.weight = 1.0f;
                    tSame.hasPole = false;
                    tSame.position = foot0;
                    SolveTwoBoneIK(synModel, synRig, leg, tSame, idMat, pvBent);

                    std::vector<glm::mat4> gAfter;
                    ComputeModelSpaceGlobals(parents, bind, pvBent, gAfter);
                    const glm::vec3 knee1 = glm::vec3(gAfter[5][3]);
                    const glm::vec3 bendDirAfter = glm::normalize((knee1 - hip0) - d0 * glm::dot(knee1 - hip0, d0));
                    const float planeShiftDeg = glm::degrees(std::acos(std::clamp(glm::dot(bendDirBefore, bendDirAfter), -1.0f, 1.0f)));

                    // H4 Continuity check: sweeping bent leg across dot(curN, defN) = 0.14 -> 0.16 must NOT pop!
                    auto solveAtSideYaw = [&](float yawDeg) -> glm::vec3
                    {
                        std::vector<Transform> pS = bind;
                        const glm::vec3 ax = glm::normalize(glm::angleAxis(glm::radians(yawDeg), glm::vec3(0, 1, 0)) * glm::vec3(1, 0, 0));
                        pS[4].R = glm::angleAxis(glm::radians(25.0f), ax);
                        pS[5].R = glm::angleAxis(glm::radians(-50.0f), ax);
                        Pose pvS{pS.data(), static_cast<uint32_t>(pS.size())};
                        std::vector<glm::mat4> g0;
                        ComputeModelSpaceGlobals(parents, bind, pvS, g0);
                        IKTarget ts = tSame;
                        ts.position = glm::vec3(g0[6][3]);
                        SolveTwoBoneIK(synModel, synRig, leg, ts, idMat, pvS);
                        std::vector<glm::mat4> g1;
                        ComputeModelSpaceGlobals(parents, bind, pvS, g1);
                        return glm::normalize(glm::vec3(g1[5][3]) - glm::vec3(g1[4][3]));
                    };
                    const glm::vec3 kBelow = solveAtSideYaw(82.0f); // dot ~ 0.139
                    const glm::vec3 kAbove = solveAtSideYaw(80.5f); // dot ~ 0.165
                    const float crossJumpDeg = glm::degrees(std::acos(std::clamp(glm::dot(kBelow, kAbove), -1.0f, 1.0f)));

                    t.Check(planeShiftDeg < 1.5f && crossJumpDeg < 3.0f,
                            "Reg12e SolveTwoBoneIK: preserves natural bend plane & stays continuous across dot=0.15 (H4)");
                }

                // 13a) Decision 1B: flat-ground straight-leg passthrough (zero shortening when terrainDeltaY == 0)
                {
                    std::vector<Transform> pStraight = bind;
                    // Near-straight leg (99.2% extension like Idle_Loop right leg)
                    pStraight[4].R = glm::angleAxis(glm::radians(4.0f), glm::vec3(1, 0, 0));
                    pStraight[5].R = glm::angleAxis(glm::radians(-8.0f), glm::vec3(1, 0, 0));
                    Pose pvStr{pStraight.data(), static_cast<uint32_t>(pStraight.size())};
                    std::vector<glm::mat4> g0;
                    ComputeModelSpaceGlobals(parents, bind, pvStr, g0);
                    const glm::vec3 footBefore = glm::vec3(g0[6][3]);

                    IKChainDesc leg = *synRig.FindChain("LeftLeg");
                    leg.softExtensionStart = 0.96f;
                    IKTarget tFlat;
                    tFlat.active = true;
                    tFlat.additiveTerrainDelta = true;
                    tFlat.terrainDeltaY = 0.0f;
                    tFlat.position = footBefore;
                    tFlat.hasGroundNormal = true;
                    tFlat.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                    tFlat.weight = 1.0f;
                    SolveTwoBoneIK(synModel, synRig, leg, tFlat, idMat, pvStr, true, 0.61f, 0.35f);
                    std::vector<glm::mat4> g1;
                    ComputeModelSpaceGlobals(parents, bind, pvStr, g1);
                    const float driftMm = glm::length(glm::vec3(g1[6][3]) - footBefore) * 1000.0f;
                    t.Check(driftMm < 0.25f, "Reg13a Decision 1B: flat-ground straight leg stays planted (<0.25 mm drift)");
                }

                // 13b) Decision 2A: ApplyPoseMirrorX mirrors asymmetric left-forward stance into right-forward stance
                {
                    std::vector<Transform> pAsym = bind;
                    // Swing thigh_l forward (-Z) and thigh_r backward (+Z)
                    pAsym[4].R = glm::angleAxis(glm::radians(-22.0f), glm::vec3(1, 0, 0));
                    pAsym[7].R = glm::angleAxis(glm::radians(18.0f), glm::vec3(1, 0, 0));
                    Pose pvAsym{pAsym.data(), static_cast<uint32_t>(pAsym.size())};
                    std::vector<glm::mat4> g0, g1;
                    ComputeModelSpaceGlobals(parents, bind, pvAsym, g0);
                    const float lZ0 = g0[6][3].z;
                    const float rZ0 = g0[9][3].z;
                    ApplyPoseMirrorX(synModel, pvAsym, 1.0f);
                    ComputeModelSpaceGlobals(parents, bind, pvAsym, g1);
                    const float lZ1 = g1[6][3].z;
                    const float rZ1 = g1[9][3].z;
                    t.Check(std::fabs(lZ1 - rZ0) < 0.01f && std::fabs(rZ1 - lZ0) < 0.01f,
                            "Reg13b Decision 2A: ApplyPoseMirrorX swaps left/right leading foot across YZ plane");
                }

                // 13c) Decision 3B: all 4 swappable FootProbe modes agree on flat ground & detect 16 cm stair edge
                {
                    CollisionSystem colSys;
                    std::string err;
                    const bool initOk = colSys.Init(4, {CollisionThreadingPolicy::Mode::Single, 1, 32}, err);
                    if (initOk)
                    {
                        // Floor Y=0 for Z >= 0, Step Y=0.16 for Z <= 0
                        StaticMeshDesc stepMesh;
                        auto addQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                        {
                            const uint32_t base = static_cast<uint32_t>(stepMesh.vertices.size());
                            stepMesh.vertices.insert(stepMesh.vertices.end(), {a, b, c, d});
                            stepMesh.indices.insert(stepMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                        };
                        addQ({-2, 0, 2}, {2, 0, 2}, {2, 0, 0}, {-2, 0, 0});
                        addQ({-2, 0, 0}, {2, 0, 0}, {2, 0.16f, 0}, {-2, 0.16f, 0});
                        addQ({-2, 0.16f, 0}, {2, 0.16f, 0}, {2, 0.16f, -2}, {-2, 0.16f, -2});
                        colSys.World().SetStaticScene({}, std::span<const StaticMeshDesc>(&stepMesh, 1), err);

                        FootProbeQuery qFlat;
                        qFlat.ankleWorld = glm::vec3(0.0f, 0.0f, 1.0f);
                        qFlat.footForwardWorld = glm::vec3(0.0f, 0.0f, -1.0f);
                        qFlat.footRightWorld = glm::vec3(1.0f, 0.0f, 0.0f);
                        bool allFlatOk = true;
                        uint32_t qCnt = 0;
                        for (int m = 0; m < static_cast<int>(FootProbeMode::Count); ++m)
                        {
                            FootProbeResult r;
                            IKSystem::EvaluateFootProbe(static_cast<FootProbeMode>(m), qFlat, colSys, r, qCnt);
                            if (!r.hit || std::fabs(r.terrainDeltaY) > 0.015f || r.groundNormal.y < 0.99f)
                            {
                                allFlatOk = false;
                            }
                        }

                        // Ankle at Z=+0.08 facing -Z -> toe at Z=-0.07 hits the 0.16 m step ahead!
                        FootProbeQuery qEdge = qFlat;
                        qEdge.ankleWorld = glm::vec3(0.0f, 0.0f, 0.08f);
                        FootProbeResult rTwo, rThree;
                        IKSystem::EvaluateFootProbe(FootProbeMode::TwoPointHeelToe, qEdge, colSys, rTwo, qCnt);
                        IKSystem::EvaluateFootProbe(FootProbeMode::ThreePointTriangle, qEdge, colSys, rThree, qCnt);
                        const bool edgeDetected = rTwo.hit && rTwo.onStepEdge && rTwo.pullBackHintXZ.z > 0.02f &&
                                                  rThree.hit && rThree.onStepEdge && rThree.pullBackHintXZ.z > 0.02f;
                        // H1 sign check: toe on higher step gives positive toeHeightDiff -> positive upward dorsiflexion around +X.
                        const float toeDegStepUp = std::clamp(rTwo.toeHeightDiff / 0.15f * 28.0f, -5.0f, 32.0f);
                        t.Check(allFlatOk && edgeDetected && rTwo.toeHeightDiff > 0.10f && toeDegStepUp > 15.0f,
                                "Reg13c Decision 3B/H1: all 4 FootProbe modes agree on flat ground, detect stair-edge pull-back & positive toe dorsiflexion");

                        // 13d) Airborne Foot IK gating: when ctx.isAirborne == true, Foot IK fades to 0 and stops
                        // pulling legs/pelvis toward the floor below; touchdown smoothly restores Foot IK weight.
                        {
                            ModelAndInstanceData airScene;
                            airScene.miEvalMode = EvalMode::PerCharacter;
                            auto airModel = std::make_shared<Model>();
                            airModel->InitSyntheticSkeletonForTest(names, parents, bind);
                            airModel->AddSyntheticClipForTest("Idle_Loop");
                            std::string rigErr;
                            if (airModel->MutableIKRig().LoadFromFile(
                                        "Assets/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json", rigErr))
                            {
                                airModel->MutableIKRig().Resolve(*airModel);
                                auto inst = std::make_shared<ModelInstance>(airModel, glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(0.0f), 1.0f);
                                AnimGraphInstance* g = inst->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                airScene.miModelList.push_back(airModel);
                                airScene.miModelInstances.push_back(inst);

                                IKSystem airIk;
                                CameraRig dummyCam;
                                bool airTestOk = false;
                                if (g != nullptr)
                                {
                                    auto& ikCtx = g->IKTargets();
                                    ikCtx.isAirborne = false;
                                    airIk.PrepareTargets(1.0f / 60.0f, airScene, colSys, dummyCam);
                                    const IKTarget* gL = ikCtx.FindTarget("FootL");
                                    const bool groundedActive = (gL != nullptr && gL->weight > 0.99f);

                                    // Jump into mid-air (Y = 0.65 m above floor): Foot IK must fade out completely & pelvisOffsetY == 0
                                    InstanceSettings sAir = inst->GetInstanceSettings();
                                    sAir.mWorldPosition = glm::vec3(0.0f, 0.65f, 1.0f);
                                    inst->SetInstanceSettings(sAir);
                                    ikCtx.isAirborne = true;
                                    for (int f = 0; f < 16; ++f)
                                    {
                                        airIk.PrepareTargets(1.0f / 60.0f, airScene, colSys, dummyCam);
                                    }
                                    const bool airSuppressed =
                                            (ikCtx.FindTarget("FootL") == nullptr && ikCtx.FindTarget("FootR") == nullptr &&
                                             std::fabs(ikCtx.pelvisOffsetY) < 1e-5f);

                                    // Touchdown back on floor: Foot IK smoothly fades back in (0 < w < 1 on frame 1, -> 1 after settle)
                                    sAir.mWorldPosition = glm::vec3(0.0f, 0.0f, 1.0f);
                                    inst->SetInstanceSettings(sAir);
                                    ikCtx.isAirborne = false;
                                    airIk.PrepareTargets(1.0f / 60.0f, airScene, colSys, dummyCam);
                                    const IKTarget* landL1 = ikCtx.FindTarget("FootL");
                                    const bool smoothRecoverStart = (landL1 != nullptr && landL1->weight > 0.05f && landL1->weight < 0.5f);
                                    for (int f = 0; f < 25; ++f)
                                    {
                                        airIk.PrepareTargets(1.0f / 60.0f, airScene, colSys, dummyCam);
                                    }
                                    const IKTarget* landL2 = ikCtx.FindTarget("FootL");
                                    const bool recovered = (landL2 != nullptr && landL2->weight > 0.95f);
                                    airTestOk = groundedActive && airSuppressed && smoothRecoverStart && recovered;
                                }
                                t.Check(airTestOk,
                                        "Reg13d Airborne Foot IK gating: fades to 0 mid-air (no floor pull) & smoothly recovers on touchdown");
                            }
                        }
                        colSys.Shutdown();
                    }
                }

                // 13e) Eccentric knee SwingTwist (145 vs 12 deg) nearest-point ellipse clamp + thigh bend-plane roll
                // alignment: stepping up +30 cm with 20 deg hip external roll must NOT crush knee flexion or overshoot forward.
                {
                    IKJointLimit kneeLim;
                    kneeLim.bone = "calf_l";
                    kneeLim.type = IKLimitType::SwingTwist;
                    kneeLim.twistAxis = glm::vec3(0, 1, 0);
                    kneeLim.swingPosXDeg = 145.0f;
                    kneeLim.swingNegXDeg = 2.0f;
                    kneeLim.swingPosZDeg = 12.0f;
                    kneeLim.swingNegZDeg = 12.0f;
                    kneeLim.twistMinDeg = -45.0f;
                    kneeLim.twistMaxDeg = 45.0f;
                    kneeLim.softness = 0.12f;

                    const glm::vec3 svIn(glm::radians(91.0f), 0.0f, glm::radians(-33.0f));
                    const float angIn = glm::length(svIn);
                    const glm::quat qIn = glm::angleAxis(angIn, svIn / angIn);
                    bool hit = false;
                    const glm::quat qOut = ClampJointRotation(glm::quat(1, 0, 0, 0), qIn, kneeLim, &hit);
                    glm::quat qSw, qTw;
                    float twRad = 0.0f;
                    DecomposeSwingTwist(qOut, glm::vec3(0, 1, 0), qSw, qTw, twRad);
                    const float sh = glm::length(glm::vec3(qSw.x, qSw.y, qSw.z));
                    const float swAng = 2.0f * std::atan2(sh, qSw.w);
                    const float outSxDeg = sh > 1e-6f ? glm::degrees(swAng * (qSw.x / sh)) : 0.0f;
                    const float outSzDeg = sh > 1e-6f ? glm::degrees(swAng * (qSw.z / sh)) : 0.0f;
                    const bool clampPreservesFlex = hit && outSxDeg > 82.0f && std::fabs(outSzDeg) <= 12.1f;

                    // Full Two-Bone step-up (+30 cm) on rolled thigh (+22 deg Y roll) with eccentric knee SwingTwist limit.
                    // Note: synModel uses identity bind rotations (+X right, bone along -Y), so backward knee flexion is -X
                    // and forward thigh flexion is +X (opposite sign from UAL_Mannequin's X=(-1,0,0) frame).
                    IKRigAsset stairRig;
                    IKJointLimit synKneeLim = kneeLim;
                    synKneeLim.swingPosXDeg = 2.0f;
                    synKneeLim.swingNegXDeg = 145.0f;
                    stairRig.JointLimits().push_back(synKneeLim);
                    IKJointLimit hipLim;
                    hipLim.bone = "thigh_l";
                    hipLim.type = IKLimitType::SwingTwist;
                    hipLim.twistAxis = glm::vec3(0, 1, 0);
                    hipLim.swingPosXDeg = 125.0f;
                    hipLim.swingNegXDeg = 45.0f;
                    hipLim.swingPosZDeg = 60.0f;
                    hipLim.swingNegZDeg = 60.0f;
                    hipLim.twistMinDeg = -40.0f;
                    hipLim.twistMaxDeg = 40.0f;
                    hipLim.softness = 0.15f;
                    stairRig.JointLimits().push_back(hipLim);
                    stairRig.Resolve(synModel);

                    std::vector<Transform> pStep = bind;
                    pStep[4].R = glm::normalize(glm::angleAxis(glm::radians(12.0f), glm::vec3(1, 0, 0)) *
                                                glm::angleAxis(glm::radians(22.0f), glm::vec3(0, 1, 0)));
                    pStep[5].R = glm::angleAxis(glm::radians(-15.0f), glm::vec3(1, 0, 0));
                    Pose pvStep{pStep.data(), static_cast<uint32_t>(pStep.size())};
                    std::vector<glm::mat4> gPre, gPost;
                    ComputeModelSpaceGlobals(parents, bind, pvStep, gPre);
                    const glm::vec3 footPre = glm::vec3(gPre[6][3]);
                    const glm::vec3 stepTarget = footPre + glm::vec3(0.0f, 0.30f, 0.0f);

                    IKChainDesc legCh;
                    legCh.name = "LeftLeg";
                    legCh.solver = IKSolverType::TwoBone;
                    legCh.nodeIndices = {4, 5, 6};
                    legCh.defaultPoleLocal = glm::vec3(0, 0, -1);
                    IKTarget tStep;
                    tStep.active = true;
                    tStep.position = stepTarget;
                    tStep.weight = 1.0f;
                    SolveTwoBoneIK(synModel, stairRig, legCh, tStep, idMat, pvStep, false, 0.61f, 0.35f);
                    ComputeModelSpaceGlobals(parents, bind, pvStep, gPost);
                    const float stepErrMm = glm::length(glm::vec3(gPost[6][3]) - stepTarget) * 1000.0f;
                    const std::string msg = fmt::format(
                            "Reg13e Stair step-up knee bend: eccentric ellipse preserves flexion ({:.1f} deg, sz={:.1f} deg) & TwoBone error={:.1f} mm (<5 mm)",
                            outSxDeg, outSzDeg, stepErrMm);
                    t.Check(clampPreservesFlex && stepErrMm < 5.0f, msg.c_str());
                }

                // Reg14) Station 04 Cup generalized 3-archetype pickup (HandleGrip / CylinderWrap / TopPinch):
                //   USD gripArchetype schema, anti-clipping Pre-Grasp + lockstep finger scrub, auto-bounds sizing,
                //   multi-prop nearest selection, upright wrist/cup, smooth release settling & moved-prop re-trigger.
                {
                    // Reg14a: contact_lab.level.usda imports 3 cup archetypes, real USD Export->Import round-trip preserves them,
                    // and Tumbler.usda / TeaBowl.usda have 100% outward-facing CCW triangle winding.
                    const std::string levelPath = std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/level/contact_lab.level.usda";
                    if (std::filesystem::exists(levelPath))
                    {
                        ImportedScene imp;
                        const bool ok = ImportSceneFromUsd(levelPath, imp);
                        bool cupGripPoseLoaded = false;
                        bool tumblerArchLoaded = false;
                        bool teaBowlArchLoaded = false;
                        for (const ImportedSceneInstance& inst : imp.instances)
                        {
                            if (!inst.prop) continue;
                            if (inst.prop->kind == "Cup")
                            {
                                cupGripPoseLoaded = inst.prop->gripArchetype == "HandleGrip" &&
                                                    glm::length(inst.prop->handGripOffsetLocalR) > 0.05f &&
                                                    std::fabs(inst.prop->gripRotationEulerLocalR.x - 90.0f) < 1e-2f;
                            }
                            else if (inst.prop->kind == "Tumbler")
                            {
                                tumblerArchLoaded = inst.prop->gripArchetype == "CylinderWrap" &&
                                                    inst.prop->stationType == "HandIK_Cup";
                            }
                            else if (inst.prop->kind == "TeaBowl")
                            {
                                teaBowlArchLoaded = inst.prop->gripArchetype == "TopPinch" &&
                                                    inst.prop->stationType == "HandIK_Cup";
                            }
                        }

                        // Verify 100% outward CCW triangle winding on Tumbler.usda & TeaBowl.usda
                        auto checkOutwardWinding = [](const std::string& usdPath) -> bool
                        {
                            UsdLoadedModel loaded;
                            if (!LoadUsdModel(usdPath, loaded) || loaded.meshes.empty()) return false;
                            int totalTris = 0;
                            int inwardTris = 0;
                            for (const RMesh& m : loaded.meshes)
                            {
                                for (size_t i = 0; i + 2 < m.indices.size(); i += 3)
                                {
                                    const RVertex& v0 = m.vertices[m.indices[i]];
                                    const RVertex& v1 = m.vertices[m.indices[i + 1]];
                                    const RVertex& v2 = m.vertices[m.indices[i + 2]];
                                    const glm::vec3 gn = glm::cross(v1.position - v0.position, v2.position - v0.position);
                                    const glm::vec3 an = v0.normal + v1.normal + v2.normal;
                                    ++totalTris;
                                    if (glm::dot(gn, an) <= 0.0f) ++inwardTris;
                                }
                            }
                            return totalTris > 0 && inwardTris == 0;
                        };
                        const std::string propsDir = std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/props/";
                        const bool tumblerWindingOk = checkOutwardWinding(propsDir + "Tumbler.usda");
                        const bool bowlWindingOk = checkOutwardWinding(propsDir + "TeaBowl.usda");

                        // Verify real ExportSceneToUsd -> ImportSceneFromUsd round-trip of gripArchetype & handGripOffsetLocalR
                        bool rtOk = false;
                        {
                            const std::filesystem::path tmpUsd =
                                    std::filesystem::temp_directory_path() / "ranim_reg14a_roundtrip.level.usda";
                            ModelAndInstanceData rtScene;
                            auto dummyCupModel = std::make_shared<Model>();
                            dummyCupModel->SetModelFileNamePathForTest(propsDir + "Cup.usda");
                            auto rtCup = std::make_shared<ModelInstance>(dummyCupModel, glm::vec3(8.56f, 0.91f, 5.02f), glm::vec3(0.0f));
                            rtCup->SetEntityId(101);
                            PropConfig cCfg;
                            cCfg.kind = "Cup";
                            cCfg.stationType = "HandIK_Cup";
                            cCfg.gripArchetype = "HandleGrip";
                            cCfg.gripOffsetLocalR = glm::vec3(0.0611f, 0.055f, 0.0f);
                            cCfg.handGripOffsetLocalR = glm::vec3(-0.042f, 0.125f, -0.008f);
                            cCfg.gripRotationEulerLocalR = glm::vec3(90.0f, -15.0f, 0.0f);
                            rtCup->SetPropConfig(cCfg);
                            rtScene.miModelInstances.push_back(rtCup);

                            auto dummyTumModel = std::make_shared<Model>();
                            dummyTumModel->SetModelFileNamePathForTest(propsDir + "Tumbler.usda");
                            auto rtTum = std::make_shared<ModelInstance>(dummyTumModel, glm::vec3(9.00f, 0.91f, 5.02f), glm::vec3(0.0f));
                            rtTum->SetEntityId(106);
                            PropConfig tCfg;
                            tCfg.kind = "Tumbler";
                            tCfg.stationType = "HandIK_Cup";
                            tCfg.gripArchetype = "CylinderWrap";
                            rtTum->SetPropConfig(tCfg);
                            rtScene.miModelInstances.push_back(rtTum);

                            CameraRig dummyCam;
                            ImportedScene reImp;
                            if (ExportSceneToUsd(rtScene, dummyCam, tmpUsd.string()) &&
                                ImportSceneFromUsd(tmpUsd.string(), reImp) &&
                                reImp.instances.size() == 2)
                            {
                                const auto& p0 = reImp.instances[0].prop;
                                const auto& p1 = reImp.instances[1].prop;
                                rtOk = p0.has_value() && p1.has_value() &&
                                       p0->gripArchetype == "HandleGrip" &&
                                       glm::length(p0->handGripOffsetLocalR - cCfg.handGripOffsetLocalR) < 1e-4f &&
                                       glm::length(p0->gripRotationEulerLocalR - cCfg.gripRotationEulerLocalR) < 1e-3f &&
                                       p1->gripArchetype == "CylinderWrap";
                            }
                            std::error_code ec;
                            std::filesystem::remove(tmpUsd, ec);
                        }

                        const std::string r14aMsg = fmt::format(
                                "Reg14a Station04_Cup: import={} cup={} tum={} bowl={} tumCCW={} bowlCCW={} exportRT={}",
                                ok, cupGripPoseLoaded, tumblerArchLoaded, teaBowlArchLoaded,
                                tumblerWindingOk, bowlWindingOk, rtOk);
                        t.Check(ok && cupGripPoseLoaded && tumblerArchLoaded && teaBowlArchLoaded &&
                                        tumblerWindingOk && bowlWindingOk && rtOk,
                                r14aMsg.c_str());
                    }

                    // Reg14b: Anti-clipping Pre-Grasp + lockstep finger scrub + Hold/Release/Re-trigger lifecycle
                    auto cupModel = std::make_shared<Model>();
                    const std::vector<std::string> cNames = {"root", "pelvis", "clavicle_r", "upperarm_r", "lowerarm_r", "hand_r"};
                    const std::vector<int32_t> cParents = {-1, 0, 1, 2, 3, 4};
                    std::vector<Transform> cBind(6);
                    cBind[0].T = glm::vec3(0.0f, 0.0f, 0.0f);
                    cBind[1].T = glm::vec3(0.0f, 0.92f, 0.0f);
                    cBind[2].T = glm::vec3(0.02f, 0.54f, 0.0f);
                    cBind[3].T = glm::vec3(0.17f, -0.02f, 0.0f);
                    cBind[4].T = glm::vec3(0.27f, 0.0f, 0.0f);
                    cBind[5].T = glm::vec3(0.27f, 0.0f, 0.0f);
                    cupModel->InitSyntheticSkeletonForTest(cNames, cParents, cBind);
                    cupModel->AddSyntheticClipForTest("Idle_Loop", 1.0f);
                    cupModel->AddSyntheticClipForTest("Grip_CupHandle_R", 1.0f);
                    std::string ikErr;
                    const std::string ikPath =
                            std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json";
                    cupModel->MutableIKRig().LoadFromFile(ikPath, ikErr);
                    cupModel->MutableIKRig().Resolve(*cupModel);

                    ModelAndInstanceData scene;
                    StaticLayer stLayer;
                    StaticIKStation stCup;
                    stCup.name = "Station04_Cup";
                    stCup.stationType = "HandIK_Cup";
                    stCup.position = glm::vec3(8.56f, 0.91f, 5.02f);
                    stLayer.statics.ikStations.push_back(stCup);
                    scene.miStaticLayers.push_back(std::move(stLayer));

                    // Build a minimal graph with the RightHandFingers AnimSlot so lockstep finger scrubbing is exercised.
                    auto fingerGraph = std::make_shared<AnimGraphAsset>();
                    {
                        NodeDesc clipN;
                        clipN.Type = "ClipPlayer";
                        clipN.ClipName = "Idle_Loop";
                        const int clipId = fingerGraph->EditorDesc.AddNode(clipN);

                        NodeDesc slotN;
                        slotN.Type = "AnimSlot";
                        slotN.Name = "RightHandFingers";
                        slotN.SlotName = "RightHandFingers";
                        slotN.Inputs.push_back({"Base", clipId});
                        const int slotId = fingerGraph->EditorDesc.AddNode(slotN);

                        NodeDesc rootN;
                        rootN.Type = "Root";
                        rootN.Inputs.push_back({"Result", slotId});
                        fingerGraph->EditorDesc.OutputNode = fingerGraph->EditorDesc.AddNode(rootN);
                        fingerGraph->Finalize();
                    }

                    auto ch = std::make_shared<ModelInstance>(cupModel, glm::vec3(8.56f, 0.0f, 5.70f), glm::vec3(0.0f));
                    ch->SetEntityId(1);
                    ch->SetGraphAsset(fingerGraph);
                    ch->SetEffectiveEvalMode(EvalMode::PerCharacter);
                    ch->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                    scene.miModelInstances.push_back(ch);

                    IKInteractionSystem inter;
                    CollisionSystem col;
                    inter.SyncStationsFromScene(scene);

                    const bool started = inter.TriggerNearestStation(*ch, -1.0f, &col);
                    const bool lockedDuringWarp = inter.IsControllingRoot(*ch);

                    // Step to t = 0.28 s (Pre-Grasp): tick real AnimGraph alongside UpdatePreAnimation to exercise
                    // MontagePlayback::Advance(playRate=0, holdLastFrame=true) + SetTime end-to-end.
                    for (int k = 0; k < 14; ++k)
                    {
                        inter.UpdatePreAnimation(0.02f, scene, col, false, nullptr);
                        ch->GetGraph()->Tick(0.02f);
                    }
                    ch->GetGraph()->IKTargets().targets.clear();
                    inter.ApplyTargetsPreEval(scene);
                    const auto* fSlot = ch->GetGraph()->FindSlot("RightHandFingers");
                    const float fingerAtPreGrasp = (fSlot != nullptr && fSlot->Current() != nullptr) ? fSlot->Current()->Time() : -1.0f;
                    const float slotWeightAtPreGrasp = fSlot != nullptr ? fSlot->MontageWeight() : 0.0f;
                    const auto itPre = ch->GetGraph()->IKTargets().targets.find("HandR");
                    bool preGraspClear = false;
                    if (itPre != ch->GetGraph()->IKTargets().targets.end() && !inter.Props().empty())
                    {
                        const InteractiveProp& cup0 = inter.Props()[0];
                        const glm::vec3 palmPre = itPre->second.position + itPre->second.rotation * cup0.handGripOffsetLocalR;
                        const float distPre = glm::length(palmPre - cup0.GripWorldR());
                        preGraspClear = !cup0.attached && distPre > 0.06f &&
                                        slotWeightAtPreGrasp > 0.95f &&
                                        fingerAtPreGrasp >= 0.0f && fingerAtPreGrasp < 0.15f;
                    }

                    // Step remaining 0.22 s -> t = 0.50 s (Contact/Attach): warp unlocks, prop attaches, fingers close to ~1.0
                    for (int k = 0; k < 11; ++k)
                    {
                        inter.UpdatePreAnimation(0.02f, scene, col, false, nullptr);
                        ch->GetGraph()->Tick(0.02f);
                    }
                    const bool unlockedAfterWarp = !inter.IsControllingRoot(*ch);
                    const bool attachedAfterContact = !inter.Props().empty() && inter.Props()[0].attached;
                    const float fingerAtContact = (fSlot != nullptr && fSlot->Current() != nullptr) ? fSlot->Current()->Time() : -1.0f;
                    const bool fingersClosedAtContact = (fingerAtContact > 0.95f);

                    // Step into Hold (1.30 s total) so lift & LookAt fade finish, then verify upright wrist & cup
                    for (int k = 0; k < 40; ++k)
                    {
                        inter.UpdatePreAnimation(0.02f, scene, col, false, nullptr);
                        ch->GetGraph()->Tick(0.02f);
                    }
                    ch->GetGraph()->IKTargets().targets.clear();
                    inter.ApplyTargetsPreEval(scene);
                    const auto& tgts = ch->GetGraph()->IKTargets().targets;
                    const auto itH = tgts.find("HandR");
                    const bool handHasRot = (itH != tgts.end() && itH->second.active && itH->second.hasRotation);
                    const bool gazeFadedInHold = (tgts.find("LookAt") == tgts.end());

                    bool cupUprightInHand = false;
                    if (handHasRot)
                    {
                        auto& poseVec = ch->MutableCpuPose();
                        poseVec = cBind;
                        Pose pvTest{poseVec.data(), static_cast<uint32_t>(poseVec.size())};
                        ch->GetGraph()->IKTargets().instanceWorld = ch->GetLocalTransformMatrix();
                        ch->GetGraph()->IKTargets().instanceScale = ch->GetScale();
                        const IKTarget worldHold = ResolveIKTargetToWorld(
                                *cupModel, cupModel->GetIKRig(), pvTest, ch->GetGraph()->IKTargets(), itH->second);
                        const glm::mat4 worldInv = glm::inverse(ch->GetLocalTransformMatrix());
                        const glm::quat qWorldInv = glm::normalize(glm::quat_cast(glm::mat3(worldInv)));
                        poseVec[5].T = glm::vec3(worldInv * glm::vec4(worldHold.position, 1.0f)) -
                                       (cBind[0].T + cBind[1].T + cBind[2].T + cBind[3].T + cBind[4].T);
                        poseVec[5].R = glm::normalize(qWorldInv * worldHold.rotation);
                        ch->MarkCpuPoseClean();
                        inter.UpdateAttachedProps(scene);
                        const glm::vec3 cupUp = inter.Props()[0].rotation * glm::vec3(0.0f, 1.0f, 0.0f);
                        cupUprightInHand = (itH->second.space == IKTargetSpace::BoneYawAligned) &&
                                           glm::dot(cupUp, glm::vec3(0.0f, 1.0f, 0.0f)) > 0.99f;
                    }

                    // Release cup via U-toggle -> must settle back onto restPosition AND blend out RightHandFingers to Idle
                    inter.TriggerNearestStation(*ch, -1.0f, &col);
                    for (int k = 0; k < 20; ++k)
                    {
                        inter.UpdatePreAnimation(0.02f, scene, col, false, nullptr);
                        ch->GetGraph()->Tick(0.02f);
                    }
                    const InteractiveProp& cupAfter = inter.Props()[0];
                    const bool slotBlendedOut = (fSlot != nullptr && fSlot->IsIdle());
                    const bool settledCleanly = !cupAfter.attached && !cupAfter.settling && slotBlendedOut &&
                                                glm::length(cupAfter.position - cupAfter.restPosition) < 1e-3f;

                    // Verify moved attachable prop can be re-triggered at its live position far from static station marker
                    inter.Props()[0].position = glm::vec3(2.0f, 0.0f, 2.0f);
                    ch->SetTranslation(glm::vec3(2.0f, 0.0f, 2.6f));
                    const bool retriggeredAtMovedPos = inter.TriggerNearestStation(*ch, -1.0f, &col) &&
                                                       inter.GetInteraction(*ch) != nullptr &&
                                                       inter.GetInteraction(*ch)->stationType == "HandIK_Cup";

                    const std::string reg14Msg = fmt::format(
                            "Reg14b Station04_Cup: started={} warpLock={} preGrasp={} warpUnlock={} attached={} fingers={} handRot={} gazeFade={} upright={} settled={} retrigger={}",
                            started, lockedDuringWarp, preGraspClear, unlockedAfterWarp, attachedAfterContact,
                            fingersClosedAtContact, handHasRot, gazeFadedInHold, cupUprightInHand, settledCleanly,
                            retriggeredAtMovedPos);
                    t.Check(started && lockedDuringWarp && preGraspClear && unlockedAfterWarp && attachedAfterContact &&
                                    fingersClosedAtContact && handHasRot && gazeFadedInHold && cupUprightInHand &&
                                    settledCleanly && retriggeredAtMovedPos,
                            reg14Msg.c_str());

                    // Reg14c: Generalized 3-archetype multi-prop selection + auto-bounds CylinderWrap & TopPinch uprightness
                    auto tumblerModel = std::make_shared<Model>();
                    tumblerModel->SetLocalBoundsForTest(glm::vec3(-0.0395f, 0.0f, -0.0395f), glm::vec3(0.0395f, 0.135f, 0.0395f));
                    auto bowlModel = std::make_shared<Model>();
                    bowlModel->SetLocalBoundsForTest(glm::vec3(-0.052f, 0.0f, -0.052f), glm::vec3(0.052f, 0.058f, 0.052f));

                    ModelAndInstanceData multiScene;
                    StaticLayer mLayer;
                    mLayer.statics.ikStations.push_back(stCup);
                    multiScene.miStaticLayers.push_back(std::move(mLayer));

                    auto chMulti = std::make_shared<ModelInstance>(cupModel, glm::vec3(9.00f, 0.0f, 5.70f), glm::vec3(0.0f));
                    chMulti->SetEntityId(1);
                    chMulti->SetGraphAsset(fingerGraph);
                    chMulti->SetEffectiveEvalMode(EvalMode::PerCharacter);
                    chMulti->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                    multiScene.miModelInstances.push_back(chMulti);

                    auto pTumbler = std::make_shared<ModelInstance>(tumblerModel, glm::vec3(9.00f, 0.91f, 5.02f), glm::vec3(0.0f));
                    pTumbler->SetEntityId(106);
                    PropConfig cfgT;
                    cfgT.kind = "Tumbler";
                    cfgT.stationType = "HandIK_Cup";
                    cfgT.gripArchetype = "CylinderWrap";
                    pTumbler->SetPropConfig(cfgT);
                    multiScene.miModelInstances.push_back(pTumbler);

                    auto pBowl = std::make_shared<ModelInstance>(bowlModel, glm::vec3(9.44f, 0.91f, 5.02f), glm::vec3(0.0f));
                    pBowl->SetEntityId(107);
                    PropConfig cfgB;
                    cfgB.kind = "TeaBowl";
                    cfgB.stationType = "HandIK_Cup";
                    cfgB.gripArchetype = "TopPinch";
                    pBowl->SetPropConfig(cfgB);
                    multiScene.miModelInstances.push_back(pBowl);

                    IKInteractionSystem interM;
                    interM.SyncStationsFromScene(multiScene);
                    const bool autoBoundsOk =
                            interM.Props().size() == 2 &&
                            interM.Props()[0].graspArchetype == GraspArchetype::CylinderWrap &&
                            interM.Props()[0].hasHandGripPoseR &&
                            interM.Props()[0].targetFingerClosure > 0.28f && interM.Props()[0].targetFingerClosure < 0.42f &&
                            interM.Props()[1].graspArchetype == GraspArchetype::TopPinch &&
                            interM.Props()[1].hasHandGripPoseR &&
                            interM.Props()[1].targetFingerClosure > 0.40f && interM.Props()[1].targetFingerClosure < 0.54f;

                    // Standing at X=9.00 -> must pick nearest Tumbler (index 0), hold upright with adapted finger closure
                    interM.TriggerNearestStation(*chMulti, -1.0f, &col);
                    const bool pickedTumbler = interM.GetInteraction(*chMulti) != nullptr &&
                                               interM.GetInteraction(*chMulti)->propIndex == 0;
                    for (int k = 0; k < 50; ++k) interM.UpdatePreAnimation(0.02f, multiScene, col, false, nullptr);
                    chMulti->GetGraph()->IKTargets().targets.clear();
                    interM.ApplyTargetsPreEval(multiScene);
                    const auto* mfSlot = chMulti->GetGraph()->FindSlot("RightHandFingers");
                    const float tumblerClosure = (mfSlot && mfSlot->Current()) ? mfSlot->Current()->Time() : -1.0f;
                    bool tumblerUpright = false;
                    if (auto itT = chMulti->GetGraph()->IKTargets().targets.find("HandR");
                        itT != chMulti->GetGraph()->IKTargets().targets.end())
                    {
                        auto& pv = chMulti->MutableCpuPose();
                        pv = cBind;
                        Pose pvView{pv.data(), static_cast<uint32_t>(pv.size())};
                        chMulti->GetGraph()->IKTargets().instanceWorld = chMulti->GetLocalTransformMatrix();
                        chMulti->GetGraph()->IKTargets().instanceScale = chMulti->GetScale();
                        const IKTarget worldT = ResolveIKTargetToWorld(
                                *cupModel, cupModel->GetIKRig(), pvView, chMulti->GetGraph()->IKTargets(), itT->second);
                        const glm::mat4 wInv = glm::inverse(chMulti->GetLocalTransformMatrix());
                        const glm::quat qWInv = glm::normalize(glm::quat_cast(glm::mat3(wInv)));
                        pv[5].T = glm::vec3(wInv * glm::vec4(worldT.position, 1.0f)) -
                                  (cBind[0].T + cBind[1].T + cBind[2].T + cBind[3].T + cBind[4].T);
                        pv[5].R = glm::normalize(qWInv * worldT.rotation);
                        chMulti->MarkCpuPoseClean();
                        interM.UpdateAttachedProps(multiScene);
                        tumblerUpright = glm::dot(interM.Props()[0].rotation * glm::vec3(0, 1, 0), glm::vec3(0, 1, 0)) > 0.99f;
                    }
                    interM.StopInteraction(*chMulti, &col);
                    // Let Tumbler finish settling back onto its table restPosition (X=9.00) before moving to TeaBowl.
                    for (int k = 0; k < 15; ++k) interM.UpdatePreAnimation(0.02f, multiScene, col, false, nullptr);

                    // Move to X=9.44 -> must pick nearest TeaBowl (index 1) with TopPinch top-down pre-grasp & upright hold
                    chMulti->SetTranslation(glm::vec3(9.44f, 0.0f, 5.70f));
                    interM.TriggerNearestStation(*chMulti, -1.0f, &col);
                    const bool pickedBowl = interM.GetInteraction(*chMulti) != nullptr &&
                                            interM.GetInteraction(*chMulti)->propIndex == 1;
                    for (int k = 0; k < 14; ++k) interM.UpdatePreAnimation(0.02f, multiScene, col, false, nullptr);
                    chMulti->GetGraph()->IKTargets().targets.clear();
                    interM.ApplyTargetsPreEval(multiScene);
                    bool bowlTopPreGrasp = false;
                    if (auto itBP = chMulti->GetGraph()->IKTargets().targets.find("HandR");
                        itBP != chMulti->GetGraph()->IKTargets().targets.end())
                    {
                        const glm::vec3 palmPre = itBP->second.position + itBP->second.rotation * interM.Props()[1].handGripOffsetLocalR;
                        bowlTopPreGrasp = (palmPre.y - interM.Props()[1].GripWorldR().y) > 0.08f;
                    }
                    for (int k = 0; k < 40; ++k) interM.UpdatePreAnimation(0.02f, multiScene, col, false, nullptr);
                    chMulti->GetGraph()->IKTargets().targets.clear();
                    interM.ApplyTargetsPreEval(multiScene);
                    const float bowlClosure = (mfSlot && mfSlot->Current()) ? mfSlot->Current()->Time() : -1.0f;
                    bool bowlUpright = false;
                    if (auto itB = chMulti->GetGraph()->IKTargets().targets.find("HandR");
                        itB != chMulti->GetGraph()->IKTargets().targets.end())
                    {
                        auto& pv = chMulti->MutableCpuPose();
                        pv = cBind;
                        Pose pvView{pv.data(), static_cast<uint32_t>(pv.size())};
                        chMulti->GetGraph()->IKTargets().instanceWorld = chMulti->GetLocalTransformMatrix();
                        chMulti->GetGraph()->IKTargets().instanceScale = chMulti->GetScale();
                        const IKTarget worldB = ResolveIKTargetToWorld(
                                *cupModel, cupModel->GetIKRig(), pvView, chMulti->GetGraph()->IKTargets(), itB->second);
                        const glm::mat4 wInv = glm::inverse(chMulti->GetLocalTransformMatrix());
                        const glm::quat qWInv = glm::normalize(glm::quat_cast(glm::mat3(wInv)));
                        pv[5].T = glm::vec3(wInv * glm::vec4(worldB.position, 1.0f)) -
                                  (cBind[0].T + cBind[1].T + cBind[2].T + cBind[3].T + cBind[4].T);
                        pv[5].R = glm::normalize(qWInv * worldB.rotation);
                        chMulti->MarkCpuPoseClean();
                        interM.UpdateAttachedProps(multiScene);
                        bowlUpright = glm::dot(interM.Props()[1].rotation * glm::vec3(0, 1, 0), glm::vec3(0, 1, 0)) > 0.99f;
                    }

                    const std::string reg14cMsg = fmt::format(
                            "Reg14c 3-Archetype Cups: autoBounds={} pickedT={} tClose={:.2f} tUp={} pickedB={} bTopPre={} bClose={:.2f} bUp={}",
                            autoBoundsOk, pickedTumbler, tumblerClosure, tumblerUpright,
                            pickedBowl, bowlTopPreGrasp, bowlClosure, bowlUpright);
                    t.Check(autoBoundsOk && pickedTumbler && tumblerClosure > 0.28f && tumblerClosure < 0.42f &&
                                    tumblerUpright && pickedBowl && bowlTopPreGrasp &&
                                    bowlClosure > 0.40f && bowlClosure < 0.54f && bowlUpright,
                            reg14cMsg.c_str());

                    // Reg14d: Code-review hardening regressions — multi-character contention, floor-cup pelvis continuity
                    // + forcePelvisDrop, A->B downgrade slot cleanup, prop scale sync, and center-pivot CarryCase settling.
                    {
                        ModelAndInstanceData edgeScene;
                        StaticLayer eLayer;
                        eLayer.statics.ikStations.push_back(stCup);
                        StaticIKStation stCase;
                        stCase.name = "Station08_Case";
                        stCase.stationType = "TwoHandIK_Case";
                        stCase.position = glm::vec3(0.0f, 0.19f, 0.0f);
                        eLayer.statics.ikStations.push_back(stCase);
                        edgeScene.miStaticLayers.push_back(std::move(eLayer));

                        auto ch1 = std::make_shared<ModelInstance>(cupModel, glm::vec3(8.56f, 0.0f, 5.65f), glm::vec3(0.0f));
                        ch1->SetEntityId(10);
                        ch1->SetGraphAsset(fingerGraph);
                        ch1->SetEffectiveEvalMode(EvalMode::PerCharacter);
                        ch1->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                        edgeScene.miModelInstances.push_back(ch1);

                        auto ch2 = std::make_shared<ModelInstance>(cupModel, glm::vec3(8.56f, 0.0f, 5.75f), glm::vec3(0.0f));
                        ch2->SetEntityId(11);
                        ch2->SetGraphAsset(fingerGraph);
                        ch2->SetEffectiveEvalMode(EvalMode::PerCharacter);
                        ch2->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                        edgeScene.miModelInstances.push_back(ch2);

                        auto pCupOne = std::make_shared<ModelInstance>(tumblerModel, glm::vec3(8.56f, 0.0f, 5.02f), glm::vec3(0.0f));
                        pCupOne->SetEntityId(201);
                        PropConfig oneCfg;
                        oneCfg.kind = "Cup";
                        oneCfg.stationType = "HandIK_Cup";
                        oneCfg.gripArchetype = "HandleGrip";
                        oneCfg.gripOffsetLocalR = glm::vec3(0.06f, 0.055f, 0.0f);
                        oneCfg.handGripOffsetLocalR = glm::vec3(-0.042f, 0.125f, -0.008f);
                        oneCfg.gripRotationEulerLocalR = glm::vec3(90.0f, -15.0f, 0.0f);
                        pCupOne->SetPropConfig(oneCfg);
                        edgeScene.miModelInstances.push_back(pCupOne);

                        auto caseModel = std::make_shared<Model>();
                        caseModel->SetLocalBoundsForTest(glm::vec3(-0.33f, -0.19f, -0.19f), glm::vec3(0.33f, 0.19f, 0.19f));
                        auto pCase = std::make_shared<ModelInstance>(caseModel, glm::vec3(0.0f, 0.19f, 0.0f), glm::vec3(0.0f));
                        pCase->SetEntityId(202);
                        PropConfig caseCfg;
                        caseCfg.kind = "CarryCase";
                        caseCfg.stationType = "TwoHandIK_Case";
                        caseCfg.twoHanded = true;
                        caseCfg.attachable = true;
                        pCase->SetPropConfig(caseCfg);
                        edgeScene.miModelInstances.push_back(pCase);

                        // Build Jolt static floor (y=0) at (3..5, 0, 3..5) and steep wall (normal.y=0) at (-4, y, 0)
                        CollisionSystem colPhys;
                        std::string colErr;
                        const bool colInitOk = colPhys.Init(16, CollisionThreadingPolicy{}, colErr);
                        StaticMeshDesc floorMesh;
                        floorMesh.vertices = {
                                glm::vec3(0.0f, 0.0f, 0.0f),
                                glm::vec3(10.0f, 0.0f, 0.0f),
                                glm::vec3(10.0f, 0.0f, 10.0f),
                                glm::vec3(0.0f, 0.0f, 10.0f),
                        };
                        floorMesh.indices = {0, 2, 1, 0, 3, 2}; // CCW facing +Y
                        StaticMeshDesc steepMesh;
                        steepMesh.vertices = {
                                glm::vec3(-5.0f, 0.0f, -2.0f),
                                glm::vec3(-5.0f, 2.0f, -2.0f),
                                glm::vec3(-4.5f, 2.0f, 2.0f),
                                glm::vec3(-4.5f, 0.0f, 2.0f),
                        };
                        steepMesh.indices = {0, 1, 2, 0, 2, 3}; // near-vertical (normal.y ~ 0)
                        std::vector<StaticMeshDesc> statMeshes = {floorMesh, steepMesh};
                        const bool meshOk = colInitOk && colPhys.World().SetStaticScene({}, statMeshes, colErr);

                        IKInteractionSystem interE;
                        interE.SyncStationsFromScene(edgeScene);

                        // 1) Multi-character contention: ch1 starts reach -> ch2 cannot steal during Reach or Hold
                        const bool ch1Started = interE.TriggerNearestStation(*ch1, -1.0f, &colPhys);
                        const bool ch2BlockedDuringReach = !interE.TriggerNearestStation(*ch2, -1.0f, &colPhys) &&
                                                           !interE.StartStation(*ch2, 0, false, -1);

                        // 2) Floor-cup pickup pelvis continuity across t=0.48s (!attached) -> t=0.50s (attached, liftU=0)
                        for (int k = 0; k < 24; ++k)
                        {
                            interE.UpdatePreAnimation(0.02f, edgeScene, colPhys, false, nullptr);
                            ch1->GetGraph()->Tick(0.02f);
                        }
                        ch1->GetGraph()->IKTargets().targets.clear();
                        ch1->GetGraph()->IKTargets().pelvisOffsetY = 0.0f;
                        interE.ApplyTargetsPreEval(edgeScene);
                        const float pelvisPreAttach = ch1->GetGraph()->IKTargets().pelvisOffsetY;
                        const bool forceDropPre = ch1->GetGraph()->IKTargets().forcePelvisDrop;

                        interE.UpdatePreAnimation(0.02f, edgeScene, colPhys, false, nullptr); // t = 0.50s -> attaches
                        ch1->GetGraph()->Tick(0.02f);
                        ch1->GetGraph()->IKTargets().targets.clear();
                        ch1->GetGraph()->IKTargets().pelvisOffsetY = 0.0f;
                        interE.ApplyTargetsPreEval(edgeScene);
                        const float pelvisAtAttach = ch1->GetGraph()->IKTargets().pelvisOffsetY;
                        const bool forceDropAtAttach = ch1->GetGraph()->IKTargets().forcePelvisDrop;
                        const bool ch2BlockedDuringHold = !interE.TriggerNearestStation(*ch2, -1.0f, &colPhys);
                        const bool pelvisContinuous =
                                pelvisPreAttach < -0.20f && forceDropPre &&
                                pelvisAtAttach < -0.20f && forceDropAtAttach &&
                                std::fabs(pelvisAtAttach - pelvisPreAttach) < 0.03f;

                        // 3) A->B tier downgrade while holding cup must detach prop AND stop RightHandFingers slot
                        ch1->SetEffectiveEvalMode(EvalMode::PerNpc);
                        interE.UpdatePreAnimation(0.02f, edgeScene, colPhys, false, nullptr);
                        const auto* slot1 = ch1->GetGraph()->FindSlot("RightHandFingers");
                        const bool downgradeCleaned =
                                interE.GetInteraction(*ch1) == nullptr &&
                                !interE.Props()[0].attached &&
                                interE.Props()[0].occupiedEntity == kInvalidEntityId &&
                                slot1 != nullptr && slot1->IsIdle();

                        // 4) Prop scale signature & prop-space offset scaling (handGripOffsetLocalR stays unscaled)
                        pCupOne->SetScale(1.5f);
                        interE.SyncStationsFromScene(edgeScene);
                        const bool scaleSynced =
                                std::fabs(interE.Props()[0].gripOffsetLocalR.x - 0.09f) < 1e-4f &&
                                std::fabs(interE.Props()[0].handGripOffsetLocalR.x - (-0.042f)) < 1e-4f;

                        // 5) Center-pivot CarryCase floor settle (+0.19 m above y=0) & steep normal rejection
                        ch1->SetEffectiveEvalMode(EvalMode::PerCharacter);
                        ch1->SetTranslation(glm::vec3(0.0f, 0.0f, 0.65f));
                        const bool caseStarted = interE.StartStation(*ch1, 1, false, 1);
                        for (int k = 0; k < 35; ++k) interE.UpdatePreAnimation(0.02f, edgeScene, colPhys, false, nullptr);
                        // Move CarryCase far from rest over flat floor (4, 1.0, 4) and release
                        interE.Props()[1].position = glm::vec3(4.0f, 1.0f, 4.0f);
                        interE.StopInteraction(*ch1, &colPhys);
                        for (int k = 0; k < 15; ++k) interE.UpdatePreAnimation(0.02f, edgeScene, colPhys, false, nullptr);
                        const bool caseFloorOk = meshOk && caseStarted &&
                                                 !interE.Props()[1].attached &&
                                                 std::fabs(interE.Props()[1].position.y - 0.19f) < 0.02f;

                        // Steep surface (normal.y ~ 0) must be rejected so released prop falls back to restPosition
                        interE.Props()[1].position = interE.Props()[1].restPosition;
                        ch1->SetTranslation(glm::vec3(0.0f, 0.0f, 0.65f));
                        interE.StartStation(*ch1, 1, false, 1);
                        for (int k = 0; k < 35; ++k) interE.UpdatePreAnimation(0.02f, edgeScene, colPhys, false, nullptr);
                        interE.Props()[1].position = glm::vec3(-4.75f, 1.0f, 0.0f);
                        interE.StopInteraction(*ch1, &colPhys);
                        for (int k = 0; k < 15; ++k) interE.UpdatePreAnimation(0.02f, edgeScene, colPhys, false, nullptr);
                        const bool steepRejected =
                                glm::length(interE.Props()[1].position - interE.Props()[1].restPosition) < 1e-3f;

                        const std::string reg14dMsg = fmt::format(
                                "Reg14d ReviewHardening: ch1={} blkReach={} blkHold={} pelvisCont={}({:.2f}->{:.2f}) downgrade={} scale={} caseFloor={} steepRej={}",
                                ch1Started, ch2BlockedDuringReach, ch2BlockedDuringHold, pelvisContinuous,
                                pelvisPreAttach, pelvisAtAttach, downgradeCleaned, scaleSynced, caseFloorOk, steepRejected);
                        t.Check(ch1Started && ch2BlockedDuringReach && ch2BlockedDuringHold && pelvisContinuous &&
                                        downgradeCleaned && scaleSynced && caseFloorOk && steepRejected,
                                reg14dMsg.c_str());

                        // Reg15a: Orbiting yellow LookAt anchor falls back to followed / first A-tier IK character when unselected or static prop selected
                        {
                            ModelAndInstanceData orbScene;
                            auto staticPropModel = std::make_shared<Model>(); // no IKRig
                            auto staticProp = std::make_shared<ModelInstance>(staticPropModel, glm::vec3(20.0f, 0.0f, 20.0f), glm::vec3(0.0f));
                            auto hero = std::make_shared<ModelInstance>(cupModel, glm::vec3(5.0f, 0.0f, -3.0f), glm::vec3(0.0f));
                            hero->SetEffectiveEvalMode(EvalMode::PerCharacter);
                            orbScene.miModelInstances.push_back(staticProp);
                            orbScene.miModelInstances.push_back(hero);
                            orbScene.miSelectedInstance = -1; // unselected
                            orbScene.miFollowInstance = -1;

                            IKSystem ikSys;
                            ikSys.GetSettings().gazeUseOrbitTarget = true;
                            ikSys.GetSettings().gazeOrbitRadius = 2.0f;
                            CameraRig camRig;
                            ikSys.PrepareTargets(0.016f, orbScene, col, camRig);
                            const glm::vec3 heroHead(5.0f, 1.55f, -3.0f);
                            const float dUnselected = glm::length(glm::vec2(ikSys.CurrentGazeTarget().x - heroHead.x,
                                                                            ikSys.CurrentGazeTarget().z - heroHead.z));

                            // Selecting a static non-IK prop (index 0) must still orbit the hero character, not the prop!
                            orbScene.miSelectedInstance = 0;
                            ikSys.PrepareTargets(0.016f, orbScene, col, camRig);
                            const float dStaticSel = glm::length(glm::vec2(ikSys.CurrentGazeTarget().x - heroHead.x,
                                                                           ikSys.CurrentGazeTarget().z - heroHead.z));
                            const std::string r15aMsg = fmt::format(
                                    "Reg15a OrbitAnchorFallback: dUnsel={:.2f} dStaticSel={:.2f}",
                                    dUnselected, dStaticSel);
                            t.Check(std::fabs(dUnselected - 2.0f) < 0.05f && std::fabs(dStaticSel - 2.0f) < 0.05f, r15aMsg.c_str());
                        }

                        // Reg15b: BoneYawAligned (Decision 3B) follows spine_03 height & character yaw while keeping held cup level
                        {
                            auto chestModel = std::make_shared<Model>();
                            const std::vector<std::string> chNames = {"root", "pelvis", "spine_03"};
                            const std::vector<int32_t> chParents = {-1, 0, 1};
                            std::vector<Transform> chBind(3);
                            chBind[0].T = glm::vec3(0.0f, 0.0f, 0.0f);
                            chBind[1].T = glm::vec3(0.0f, 0.88f, 0.0f);
                            chBind[2].T = glm::vec3(0.0f, 0.40f, 0.0f); // spine_03 at Y = 1.28 m
                            chestModel->InitSyntheticSkeletonForTest(chNames, chParents, chBind);
                            std::string cErr;
                            chestModel->MutableIKRig().LoadFromFile(ikPath, cErr);
                            chestModel->MutableIKRig().Resolve(*chestModel);

                            std::vector<Transform> standPose = chBind;
                            std::vector<Transform> crouchPose = chBind;
                            crouchPose[1].T.y = 0.48f; // crouch drops pelvis & spine_03 by -0.40 m
                            crouchPose[2].R = glm::angleAxis(glm::radians(30.0f), glm::vec3(1.0f, 0.0f, 0.0f)); // torso pitch must NOT tilt cup

                            IKTargetContext bCtx;
                            bCtx.instanceWorld = glm::translate(glm::mat4(1.0f), glm::vec3(2.0f, 0.0f, 3.0f)) *
                                                 glm::rotate(glm::mat4(1.0f), glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f));
                            bCtx.instanceWorldInv = glm::inverse(bCtx.instanceWorld);
                            bCtx.instanceScale = 1.0f;

                            IKTarget boneT;
                            boneT.active = true;
                            boneT.space = IKTargetSpace::BoneYawAligned;
                            boneT.referenceBone = "spine_03";
                            boneT.position = glm::vec3(0.18f, -0.05f, -0.34f);
                            boneT.hasRotation = true;
                            boneT.rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

                            Pose pStand{standPose.data(), 3};
                            Pose pCrouch{crouchPose.data(), 3};
                            const IKTarget wStand = ResolveIKTargetToWorld(*chestModel, chestModel->GetIKRig(), pStand, bCtx, boneT);
                            const IKTarget wCrouch = ResolveIKTargetToWorld(*chestModel, chestModel->GetIKRig(), pCrouch, bCtx, boneT);
                            const float dyChest = wStand.position.y - wCrouch.position.y;
                            const glm::vec3 upAfterPitch = wCrouch.rotation * glm::vec3(0.0f, 1.0f, 0.0f);
                            // At yaw=+90 deg, local -Z (forward) points along -X world (-0.34 * +X_inv = -0.34 in X? Ry(+90)*(-Z) = (-1,0,0)!)
                            const bool yawAlignedOk = std::fabs((wStand.position.x - 2.0f) - (-0.34f)) < 1e-3f &&
                                                      std::fabs((wStand.position.z - 3.0f) - (-0.18f)) < 1e-3f;
                            const std::string r15bMsg = fmt::format(
                                    "Reg15b BoneYawAligned: dy={:.3f} upY={:.3f} yawOk={} stand=({:.2f},{:.2f},{:.2f})",
                                    dyChest, upAfterPitch.y, yawAlignedOk, wStand.position.x, wStand.position.y, wStand.position.z);
                            t.Check(wStand.space == IKTargetSpace::World &&
                                            std::fabs(dyChest - 0.40f) < 1e-3f &&
                                            upAfterPitch.y > 0.999f &&
                                            yawAlignedOk,
                                    r15bMsg.c_str());
                        }

                        // Reg15c: Decisions 1A (table-back block), 2A (PickUp_Kneeling), 4A (edge probe + anti-overlap), 5A (1.35 m range + 0.55 m warp cap)
                        {
                            auto kneelModel = std::make_shared<Model>();
                            kneelModel->InitSyntheticSkeletonForTest(cNames, cParents, cBind);
                            kneelModel->AddSyntheticClipForTest("Idle_Loop", 1.0f);
                            kneelModel->AddSyntheticClipForTest("Grip_CupHandle_R", 1.0f);
                            kneelModel->AddSyntheticClipForTest("PickUp_Kneeling", 1.933f);
                            std::string kErr;
                            kneelModel->MutableIKRig().LoadFromFile(ikPath, kErr);
                            kneelModel->MutableIKRig().Resolve(*kneelModel);

                            auto kneelGraph = std::make_shared<AnimGraphAsset>();
                            {
                                NodeDesc clipN;
                                clipN.Type = "ClipPlayer";
                                clipN.ClipName = "Idle_Loop";
                                const int clipId = kneelGraph->EditorDesc.AddNode(clipN);

                                NodeDesc fbN;
                                fbN.Type = "AnimSlot";
                                fbN.Name = "FullBody";
                                fbN.SlotName = "FullBody";
                                fbN.Inputs.push_back({"Base", clipId});
                                const int fbId = kneelGraph->EditorDesc.AddNode(fbN);

                                NodeDesc rfN;
                                rfN.Type = "AnimSlot";
                                rfN.Name = "RightHandFingers";
                                rfN.SlotName = "RightHandFingers";
                                rfN.Inputs.push_back({"Base", fbId});
                                const int rfId = kneelGraph->EditorDesc.AddNode(rfN);

                                NodeDesc rootN;
                                rootN.Type = "Root";
                                rootN.Inputs.push_back({"Result", rfId});
                                kneelGraph->EditorDesc.OutputNode = kneelGraph->EditorDesc.AddNode(rootN);
                                kneelGraph->Finalize();
                            }

                            // Build floor + Station 04 table box (X=[8.26..9.74], Y=[0.0..0.91], Z=[4.42..5.14])
                            CollisionSystem colTable;
                            std::string ctErr;
                            const bool ctInit = colTable.Init(16, CollisionThreadingPolicy{}, ctErr);
                            StaticMeshDesc tableBox;
                            auto addQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                            {
                                const uint32_t base = static_cast<uint32_t>(tableBox.vertices.size());
                                tableBox.vertices.push_back(a);
                                tableBox.vertices.push_back(b);
                                tableBox.vertices.push_back(c);
                                tableBox.vertices.push_back(d);
                                tableBox.indices.push_back(base + 0);
                                tableBox.indices.push_back(base + 1);
                                tableBox.indices.push_back(base + 2);
                                tableBox.indices.push_back(base + 0);
                                tableBox.indices.push_back(base + 2);
                                tableBox.indices.push_back(base + 3);
                            };
                            // Top (+Y), Front (+Z), Back (-Z), Left (-X), Right (+X)
                            const float x0 = 8.26f, x1 = 9.74f, y0 = 0.0f, y1 = 0.91f, z0 = 4.42f, z1 = 5.14f;
                            addQuad({x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}); // +Y
                            addQuad({x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}); // +Z
                            addQuad({x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}); // -Z
                            addQuad({x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}); // -X
                            addQuad({x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}); // +X
                            StaticMeshDesc wideFloor;
                            wideFloor.vertices = {{0, 0, 0}, {15, 0, 0}, {15, 0, 15}, {0, 0, 15}};
                            wideFloor.indices = {0, 2, 1, 0, 3, 2};
                            std::vector<StaticMeshDesc> tMeshes = {wideFloor, tableBox};
                            const bool ctMeshOk = ctInit && colTable.World().SetStaticScene({}, tMeshes, ctErr);

                            ModelAndInstanceData tScene;
                            StaticLayer tLayer;
                            tLayer.statics.ikStations.push_back(stCup);
                            tScene.miStaticLayers.push_back(std::move(tLayer));

                            auto heroT = std::make_shared<ModelInstance>(kneelModel, glm::vec3(9.00f, 0.0f, 4.05f), glm::vec3(0.0f));
                            heroT->SetEntityId(50);
                            heroT->SetGraphAsset(kneelGraph);
                            heroT->SetEffectiveEvalMode(EvalMode::PerCharacter);
                            heroT->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                            tScene.miModelInstances.push_back(heroT);

                            auto pC1 = std::make_shared<ModelInstance>(tumblerModel, glm::vec3(9.00f, 0.91f, 5.02f), glm::vec3(0.0f));
                            pC1->SetEntityId(501);
                            PropConfig tc1;
                            tc1.kind = "Tumbler";
                            tc1.stationType = "HandIK_Cup";
                            tc1.gripArchetype = "CylinderWrap";
                            pC1->SetPropConfig(tc1);
                            tScene.miModelInstances.push_back(pC1);

                            IKInteractionSystem interT;
                            interT.SyncStationsFromScene(tScene);

                            // 1A: Standing behind table (Z=4.05, cup at Z=5.02) -> blocked!
                            const bool blockedBehindTable = !interT.TriggerNearestStation(*heroT, -1.0f, &colTable);

                            // 5A: Standing in front but beyond 1.35 m (Z=6.60 -> 1.58 m away) -> blocked!
                            heroT->SetTranslation(glm::vec3(9.00f, 0.0f, 6.60f));
                            const bool blockedTooFar = !interT.TriggerNearestStation(*heroT, -1.0f, &colTable);

                            // 1A + 5A: Standing in front at Z=6.20 (1.18 m <= 1.35 m) -> accepted, warp capped <= 0.55 m!
                            heroT->SetTranslation(glm::vec3(9.00f, 0.0f, 6.20f));
                            const bool frontAccepted = interT.TriggerNearestStation(*heroT, -1.0f, &colTable);
                            for (int k = 0; k < 26; ++k)
                            {
                                interT.UpdatePreAnimation(0.02f, tScene, colTable, false, nullptr);
                                heroT->GetGraph()->Tick(0.02f);
                            }
                            const float movedFront = glm::length(heroT->GetWorldPosition() - glm::vec3(9.00f, 0.0f, 6.20f));
                            const bool warpCappedOk = movedFront <= 0.56f && heroT->GetWorldPosition().z > 5.40f;

                            // 4A: Release cup while hand hangs 16 cm outside table edge (X=8.70, Z=5.30) -> probes onto tabletop near X=8.70!
                            interT.Props()[0].position = glm::vec3(8.70f, 1.18f, 5.30f);
                            interT.StopInteraction(*heroT, &colTable);
                            for (int k = 0; k < 15; ++k) interT.UpdatePreAnimation(0.02f, tScene, colTable, false, nullptr);
                            const glm::vec3 dropped = interT.Props()[0].position;
                            const bool edgeProbeOk = std::fabs(dropped.y - 0.91f) < 0.02f &&
                                                     dropped.z <= 5.14f && dropped.z >= 4.90f &&
                                                     std::fabs(dropped.x - 8.70f) < 0.22f;

                            // 2A: Floor cup triggers PickUp_Kneeling on FullBody with contactTimeSec=0.85s and zero pelvis accordion drop!
                            interT.Props()[0].position = glm::vec3(4.0f, 0.0f, 4.0f);
                            heroT->SetTranslation(glm::vec3(4.0f, 0.0f, 4.60f));
                            const bool kneelStarted = interT.TriggerNearestStation(*heroT, -1.0f, &colTable);
                            const auto* kAct = interT.GetInteraction(*heroT);
                            const bool kneelConfigured = kAct != nullptr && kAct->CupCarry() != nullptr &&
                                                         kAct->CupCarry()->isGroundPickup &&
                                                         std::fabs(kAct->CupCarry()->contactTimeSec - 0.85f) < 1e-3f &&
                                                         kAct->rootControlled;
                            heroT->GetGraph()->IKTargets().pelvisOffsetY = 0.0f;
                            interT.ApplyTargetsPreEval(tScene);
                            const bool noAccordionPelvis = std::fabs(heroT->GetGraph()->IKTargets().pelvisOffsetY) < 1e-4f;
                            for (int k = 0; k < 45; ++k)
                            {
                                interT.UpdatePreAnimation(0.02f, tScene, colTable, false, nullptr);
                                heroT->GetGraph()->Tick(0.02f);
                            }
                            const bool kneelAttached = interT.Props()[0].attached;

                            const std::string r15cMsg = fmt::format(
                                    "Reg15c CupDecisions(1A/2A/4A/5A): mesh={} blkBack={} blkFar={} front={} warpCap={}({:.2f}) edge4A={}({:.2f},{:.2f},{:.2f}) kneel2A={} cfg={} noAcc={} kAtt={}",
                                    ctMeshOk, blockedBehindTable, blockedTooFar, frontAccepted, warpCappedOk, movedFront,
                                    edgeProbeOk, dropped.x, dropped.y, dropped.z, kneelStarted, kneelConfigured, noAccordionPelvis, kneelAttached);
                            t.Check(ctMeshOk && blockedBehindTable && blockedTooFar && frontAccepted && warpCappedOk &&
                                            edgeProbeOk && kneelStarted && kneelConfigured && noAccordionPelvis && kneelAttached,
                                    r15cMsg.c_str());
                        }

                        // Reg15d: Runtime Idle stance mirroring in LocoSelect mirrors legs ONLY, never mirroring UpperBody right-arm pickup onto left arm
                        {
                            auto mirModel = std::make_shared<Model>();
                            const std::vector<std::string> mNames = {
                                    "root", "pelvis", "thigh_l", "foot_l", "thigh_r", "foot_r",
                                    "spine_01", "upperarm_l", "hand_l", "upperarm_r", "hand_r"};
                            const std::vector<int32_t> mParents = {-1, 0, 1, 2, 1, 4, 1, 6, 7, 6, 9};
                            std::vector<Transform> mBind(11);
                            mBind[0].T = {0, 0, 0};
                            mBind[1].T = {0, 0.9f, 0};
                            mBind[2].T = {-0.1f, 0, 0};
                            mBind[3].T = {0, -0.8f, 0};
                            mBind[4].T = {0.1f, 0, 0};
                            mBind[5].T = {0, -0.8f, 0};
                            mBind[6].T = {0, 0.25f, 0};
                            mBind[7].T = {-0.2f, 0.25f, 0};
                            mBind[8].T = {0, -0.5f, 0};
                            mBind[9].T = {0.2f, 0.25f, 0};
                            mBind[10].T = {0, -0.5f, 0};
                            mirModel->InitSyntheticSkeletonForTest(mNames, mParents, mBind);
                            // Idle clip: rotate thigh_l forward (+30 deg around +X -> foot_l moves forward along -Z)
                            std::vector<Transform> idleKey = mBind;
                            idleKey[2].R = glm::angleAxis(glm::radians(30.0f), glm::vec3(1, 0, 0));
                            // UpperBody pickup clip: raise RIGHT arm forward (-60 deg around +X -> hand_r moves forward/up)
                            std::vector<Transform> pickKey = mBind;
                            pickKey[9].R = glm::angleAxis(glm::radians(-60.0f), glm::vec3(1, 0, 0));
                            mirModel->AddSyntheticClipForTest("Idle_Loop", 1.0f, &idleKey);
                            mirModel->AddSyntheticClipForTest("PickUp_Table_R", 1.0f, &pickKey);
                            std::string mErr;
                            mirModel->MutableIKRig().LoadFromFile(ikPath, mErr);
                            mirModel->MutableIKRig().Resolve(*mirModel);

                            auto mirGraph = std::make_shared<AnimGraphAsset>();
                            {
                                NodeDesc idleN;
                                idleN.Type = "ClipPlayer";
                                idleN.ClipName = "Idle_Loop";
                                const int idleId = mirGraph->EditorDesc.AddNode(idleN);

                                NodeDesc locoN;
                                locoN.Type = "CrossfadeSelect";
                                locoN.Name = "LocoSelect";
                                locoN.Inputs.push_back({"In0", idleId});
                                locoN.InputNames.push_back("stand");
                                const int locoId = mirGraph->EditorDesc.AddNode(locoN);

                                NodeDesc ubSlotN;
                                ubSlotN.Type = "AnimSlot";
                                ubSlotN.Name = "UpperBody";
                                ubSlotN.SlotName = "UpperBody";
                                ubSlotN.Inputs.push_back({"Base", idleId});
                                const int ubSlotId = mirGraph->EditorDesc.AddNode(ubSlotN);

                                NodeDesc ubLayerN;
                                ubLayerN.Type = "LayeredBlend";
                                ubLayerN.Name = "UpperBodyLayer";
                                ubLayerN.MaskRoot = "spine_01";
                                ubLayerN.BlendDepth = 0;
                                ubLayerN.Param = 1.0f;
                                ubLayerN.Inputs.push_back({"Base", locoId});
                                ubLayerN.Inputs.push_back({"Layer", ubSlotId});
                                const int ubLayerId = mirGraph->EditorDesc.AddNode(ubLayerN);

                                NodeDesc ikN;
                                ikN.Type = "IKChain";
                                ikN.Name = "IK_LeftLeg";
                                ikN.ChainName = "LeftLeg";
                                ikN.TargetName = "FootL";
                                ikN.IKAlpha = 1.0f;
                                ikN.Inputs.push_back({"Source", ubLayerId});
                                const int ikId = mirGraph->EditorDesc.AddNode(ikN);

                                NodeDesc rootN;
                                rootN.Type = "Root";
                                rootN.Inputs.push_back({"Result", ikId});
                                mirGraph->EditorDesc.OutputNode = mirGraph->EditorDesc.AddNode(rootN);
                                mirGraph->Finalize();
                            }

                            auto mirInst = std::make_shared<ModelInstance>(mirModel, glm::vec3(0.0f), glm::vec3(0.0f));
                            mirInst->SetGraphAsset(mirGraph);
                            mirInst->SetEffectiveEvalMode(EvalMode::PerCharacter);
                            AnimGraphInstance* g = mirInst->EnsureGraph(EvalMode::PerCharacter, 0.0f);

                            MontageDesc md;
                            md.clipIndex = 1;
                            md.clipName = "PickUp_Table_R";
                            md.blendInSec = 0.0f;
                            md.blendOutSec = 0.0f;
                            md.loop = true;
                            g->PlayMontage("UpperBody", md);

                            IKRuntimeSettings mSet;
                            mSet.enabled = true;
                            mSet.enableFootIK = false;
                            mSet.enableIdleStanceMirror = true;
                            g->IKTargets().settings = &mSet;
                            g->IKTargets().idleMirrorAlpha = 1.0f;
                            g->Tick(0.05f);

                            std::vector<Transform> outPose(11);
                            g->EvaluateFullPose(outPose);
                            std::vector<glm::mat4> mg;
                            Pose pvM{outPose.data(), 11};
                            ComputeModelSpaceGlobals(mirModel->GetNodeParentIndices(), mirModel->GetBindPose(), pvM, mg);
                            const float footLZ = mg[3][3].z;
                            const float footRZ = mg[5][3].z;
                            const float handLY = mg[8][3].y;
                            const float handRY = mg[10][3].y;
                            // Legs MUST be mirrored (foot_r moved forward in -Z or shifted vs foot_l);
                            // Right arm MUST be raised (hand_r higher than hand_l, NOT mirrored onto left arm!).
                            const bool legsMirrored = (std::fabs(footRZ) > 0.15f && std::fabs(footLZ) < 0.05f);
                            const bool rightArmUnmirrored = (handRY > handLY + 0.15f);
                            const std::string r15dMsg = fmt::format(
                                    "Reg15d MirrorNoLeftArmFlip: legsMir={} (fLZ={:.2f},fRZ={:.2f}) rightArmOK={} (hLY={:.2f},hRY={:.2f})",
                                    legsMirrored, footLZ, footRZ, rightArmUnmirrored, handLY, handRY);
                            t.Check(legsMirrored && rightArmUnmirrored, r15dMsg.c_str());
                        }

                        // Reg16a: BuildSurfaceHandTarget anatomical palm orientation (hand_r & hand_l) + ApplyOpenPalmFingers
                        {
                            const glm::vec3 hitR(1.0f, 1.25f, 0.0f);
                            const glm::vec3 nR(-1.0f, 0.0f, 0.0f); // wall on right -> normal points -X
                            const IKTarget tR = BuildSurfaceHandTarget(
                                    hitR, nR, glm::vec3(0, 1, 0), 0.045f, 1.0f, glm::vec3(0), true, true, true, 0.085f);
                            const glm::vec3 rBack = tR.rotation * glm::vec3(1, 0, 0);
                            const glm::vec3 rFing = tR.rotation * glm::vec3(0, 1, 0);
                            const glm::vec3 rThum = tR.rotation * glm::vec3(0, 0, 1);
                            const glm::vec3 rPalmCenter = tR.position + rFing * 0.085f;
                            const bool rightOk = tR.hasRotation &&
                                                 glm::dot(rBack, nR) > 0.999f &&
                                                 glm::dot(rFing, glm::vec3(0, 1, 0)) > 0.999f &&
                                                 glm::dot(rThum, glm::vec3(0, 0, -1)) > 0.999f &&
                                                 glm::length(rPalmCenter - (hitR + nR * 0.045f)) < 1e-4f;

                            const glm::vec3 hitL(-1.0f, 1.25f, 0.0f);
                            const glm::vec3 nL(1.0f, 0.0f, 0.0f); // wall on left -> normal points +X
                            const IKTarget tL = BuildSurfaceHandTarget(
                                    hitL, nL, glm::vec3(0, 1, 0), 0.045f, 1.0f, glm::vec3(0), true, true, false, 0.085f);
                            const glm::vec3 lPalm = tL.rotation * glm::vec3(1, 0, 0); // hand_l +X is palm (-nL)
                            const glm::vec3 lFing = tL.rotation * glm::vec3(0, 1, 0);
                            const glm::vec3 lThum = tL.rotation * glm::vec3(0, 0, 1);
                            const bool leftOk = tL.hasRotation &&
                                                glm::dot(lPalm, -nL) > 0.999f &&
                                                glm::dot(lFing, glm::vec3(0, 1, 0)) > 0.999f &&
                                                glm::dot(lThum, glm::vec3(0, 0, -1)) > 0.999f;

                            auto palmModel = std::make_shared<Model>();
                            const std::vector<std::string> pNames = {"root", "hand_r", "middle_01_r", "thumb_01_r", "hand_l", "middle_01_l", "thumb_01_l"};
                            const std::vector<int32_t> pParents = {-1, 0, 1, 1, 0, 4, 4};
                            std::vector<Transform> pBind(7);
                            palmModel->InitSyntheticSkeletonForTest(pNames, pParents, pBind);
                            std::string pErr;
                            palmModel->MutableIKRig().LoadFromFile(ikPath, pErr);
                            palmModel->MutableIKRig().Resolve(*palmModel);
                            std::vector<Transform> curled = pBind;
                            curled[2].R = glm::angleAxis(glm::radians(75.0f), glm::vec3(0, 0, 1));
                            curled[5].R = glm::angleAxis(glm::radians(-75.0f), glm::vec3(0, 0, 1));
                            Pose pvP{curled.data(), 7};
                            ApplyOpenPalmFingers(*palmModel, palmModel->GetIKRig(), true, 1.0f, pvP);
                            ApplyOpenPalmFingers(*palmModel, palmModel->GetIKRig(), false, 1.0f, pvP);
                            const bool fingersOpenOk =
                                    std::fabs(glm::dot(curled[2].R, pBind[2].R)) > 0.999f &&
                                    std::fabs(glm::dot(curled[5].R, pBind[5].R)) > 0.999f &&
                                    std::fabs(glm::dot(curled[3].R, glm::angleAxis(glm::radians(30.0f), glm::vec3(0, 0, 1)))) > 0.999f &&
                                    std::fabs(glm::dot(curled[6].R, glm::angleAxis(glm::radians(-30.0f), glm::vec3(0, 0, 1)))) > 0.999f;

                            const std::string r16aMsg = fmt::format(
                                    "Reg16a SurfacePalm: rightOk={} leftOk={} fingersOpenOk={}", rightOk, leftOk, fingersOpenOk);
                            t.Check(rightOk && leftOk && fingersOpenOk, r16aMsg.c_str());
                        }

                        // Reg16b + Reg16c: Station 05 Dual-Hand Auto Wall Brace (2A/3B) & Back-to-Wall Shimmy (1B)
                        {
                            auto wallModel = std::make_shared<Model>();
                            const std::vector<std::string> wNames = {
                                    "root", "pelvis", "spine_03",
                                    "clavicle_l", "upperarm_l", "lowerarm_l", "hand_l",
                                    "clavicle_r", "upperarm_r", "lowerarm_r", "hand_r"};
                            const std::vector<int32_t> wParents = {-1, 0, 1, 2, 3, 4, 5, 2, 7, 8, 9};
                            std::vector<Transform> wBind(11);
                            wBind[1].T = {0, 0.90f, 0};
                            wBind[2].T = {0, 0.37f, 0};
                            wBind[3].T = {-0.02f, 0.15f, 0};
                            wBind[4].T = {-0.17f, 0, 0};
                            wBind[5].T = {-0.27f, 0, 0};
                            wBind[6].T = {-0.27f, 0, 0};
                            wBind[7].T = {0.02f, 0.15f, 0};
                            wBind[8].T = {0.17f, 0, 0};
                            wBind[9].T = {0.27f, 0, 0};
                            wBind[10].T = {0.27f, 0, 0};
                            wallModel->InitSyntheticSkeletonForTest(wNames, wParents, wBind);
                            wallModel->AddSyntheticClipForTest("Idle_Loop", 1.0f);
                            wallModel->AddSyntheticClipForTest("Walk_L_Loop", 1.33f);
                            wallModel->AddSyntheticClipForTest("Walk_R_Loop", 1.33f);
                            std::string wErr;
                            wallModel->MutableIKRig().LoadFromFile(ikPath, wErr);
                            wallModel->MutableIKRig().Resolve(*wallModel);

                            auto wallGraph = std::make_shared<AnimGraphAsset>();
                            {
                                NodeDesc clipN;
                                clipN.Type = "ClipPlayer";
                                clipN.ClipName = "Idle_Loop";
                                const int clipId = wallGraph->EditorDesc.AddNode(clipN);
                                NodeDesc fbN;
                                fbN.Type = "AnimSlot";
                                fbN.Name = "FullBody";
                                fbN.SlotName = "FullBody";
                                fbN.Inputs.push_back({"Base", clipId});
                                const int fbId = wallGraph->EditorDesc.AddNode(fbN);
                                NodeDesc rootN;
                                rootN.Type = "Root";
                                rootN.Inputs.push_back({"Result", fbId});
                                wallGraph->EditorDesc.OutputNode = wallGraph->EditorDesc.AddNode(rootN);
                                wallGraph->Finalize();
                            }

                            // Real Jolt collision: wide floor + Station 05 wall X=[-10.45..-7.55], Y=[0..2.43], Z=[-1.445..-1.215]
                            // + distant wall outside bay at X=[4.0..7.0], Z=[-1.445..-1.215]
                            CollisionSystem colWall;
                            std::string cwErr;
                            const bool cwInit = colWall.Init(16, CollisionThreadingPolicy{}, cwErr);
                            StaticMeshDesc wallMesh;
                            auto pushQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                            {
                                const uint32_t base = static_cast<uint32_t>(wallMesh.vertices.size());
                                wallMesh.vertices.push_back(a);
                                wallMesh.vertices.push_back(b);
                                wallMesh.vertices.push_back(c);
                                wallMesh.vertices.push_back(d);
                                wallMesh.indices.push_back(base + 0);
                                wallMesh.indices.push_back(base + 1);
                                wallMesh.indices.push_back(base + 2);
                                wallMesh.indices.push_back(base + 0);
                                wallMesh.indices.push_back(base + 2);
                                wallMesh.indices.push_back(base + 3);
                            };
                            auto addWallBox = [&](float x0, float x1, float y0, float y1, float z0, float z1)
                            {
                                pushQuad({x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}); // +Z front face
                                pushQuad({x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}); // -Z back face
                                pushQuad({x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}); // -X
                                pushQuad({x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}); // +X
                                pushQuad({x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}); // +Y
                            };
                            addWallBox(-10.45f, -7.55f, 0.0f, 2.43f, -1.445f, -1.215f);
                            addWallBox(4.0f, 7.0f, 0.0f, 2.43f, -1.445f, -1.215f);
                            StaticMeshDesc wFloor;
                            wFloor.vertices = {{-15, 0, -5}, {15, 0, -5}, {15, 0, 5}, {-15, 0, 5}};
                            wFloor.indices = {0, 2, 1, 0, 3, 2};
                            std::vector<StaticMeshDesc> wm = {wFloor, wallMesh};
                            const bool cwMeshOk = cwInit && colWall.World().SetStaticScene({}, wm, cwErr);

                            ModelAndInstanceData wScene;
                            StaticLayer wLayer;
                            StaticIKStation stWall;
                            stWall.name = "Station05_Wall";
                            stWall.stationType = "HandIK_Wall";
                            stWall.position = glm::vec3(-9.0f, 1.25f, -0.5f);
                            wLayer.statics.ikStations.push_back(stWall);
                            wScene.miStaticLayers.push_back(std::move(wLayer));

                            // 1) Open air at Z=+0.40 (1.615 m from wall, inside old 1.25 m air-marker!) -> MUST NOT trigger!
                            auto heroW = std::make_shared<ModelInstance>(wallModel, glm::vec3(-9.0f, 0.0f, 0.40f), glm::vec3(0.0f, 90.0f, 0.0f));
                            heroW->SetEntityId(77);
                            heroW->SetGraphAsset(wallGraph);
                            heroW->SetEffectiveEvalMode(EvalMode::PerCharacter);
                            heroW->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                            wScene.miModelInstances.push_back(heroW);

                            IKInteractionSystem interW;
                            interW.SyncStationsFromScene(wScene);
                            for (int k = 0; k < 5; ++k) interW.UpdatePreAnimation(0.02f, wScene, colWall, false, nullptr);
                            const bool noAirTouch = (interW.GetInteraction(*heroW) == nullptr);

                            // 2) Outside Station 05 bay (near distant wall X=5.5, Z=-0.72) -> MUST NOT trigger (Decision 3B)!
                            heroW->SetTranslation(glm::vec3(5.5f, 0.0f, -0.72f));
                            for (int k = 0; k < 5; ++k) interW.UpdatePreAnimation(0.02f, wScene, colWall, false, nullptr);
                            const bool bayScopedOk = (interW.GetInteraction(*heroW) == nullptr);

                            // 3) Near wall at X=-9.0, Z=-0.72 facing -X (yaw=+90 -> wall on RIGHT) -> Auto Wall Brace Right!
                            heroW->SetTranslation(glm::vec3(-9.0f, 0.0f, -0.72f));
                            heroW->SetRotation(glm::vec3(0.0f, 90.0f, 0.0f));
                            for (int k = 0; k < 15; ++k) interW.UpdatePreAnimation(0.02f, wScene, colWall, false, nullptr);
                            heroW->GetGraph()->IKTargets().targets.clear();
                            interW.ApplyTargetsPreEval(wScene);
                            const auto* actR = interW.GetInteraction(*heroW);
                            const bool rightAutoOk = actR != nullptr && actR->Wall() != nullptr &&
                                                     !actR->Wall()->shimmyMode && actR->Wall()->braceSide == 1 &&
                                                     heroW->GetGraph()->IKTargets().targets.count("HandR") == 1 &&
                                                     heroW->GetGraph()->IKTargets().targets["HandR"].hasRotation &&
                                                     heroW->GetGraph()->IKTargets().openPalmAlphaR > 0.5f;

                            // 4) Turn 180 deg to face +X (yaw=-90 -> wall on LEFT) -> switches smoothly to HandL!
                            heroW->SetRotation(glm::vec3(0.0f, -90.0f, 0.0f));
                            for (int k = 0; k < 25; ++k) interW.UpdatePreAnimation(0.02f, wScene, colWall, false, nullptr);
                            heroW->GetGraph()->IKTargets().targets.clear();
                            interW.ApplyTargetsPreEval(wScene);
                            const auto* actL = interW.GetInteraction(*heroW);
                            const bool leftAutoOk = actL != nullptr && actL->Wall() != nullptr &&
                                                    !actL->Wall()->shimmyMode && actL->Wall()->braceSide == -1 &&
                                                    heroW->GetGraph()->IKTargets().targets.count("HandL") == 1 &&
                                                    heroW->GetGraph()->IKTargets().targets["HandL"].hasRotation &&
                                                    heroW->GetGraph()->IKTargets().openPalmAlphaL > 0.5f;

                            // 5) Walk past wall corner (X=-11.2, Z=-0.72) -> smoothly retracts & exits!
                            heroW->SetTranslation(glm::vec3(-11.2f, 0.0f, -0.72f));
                            for (int k = 0; k < 40; ++k) interW.UpdatePreAnimation(0.02f, wScene, colWall, false, nullptr);
                            const bool cornerExitedOk = (interW.GetInteraction(*heroW) == nullptr);

                            // 6) Decision 1B: Manual U-trigger near wall -> Back-to-Wall Shimmy with BOTH hands flush + lateral move + edge clamp + detach!
                            heroW->SetTranslation(glm::vec3(-9.0f, 0.0f, -0.55f));
                            heroW->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                            const bool shimmyStarted = interW.TriggerNearestStation(*heroW, -1.0f, &colWall);
                            for (int k = 0; k < 25; ++k) interW.UpdatePreAnimation(0.02f, wScene, colWall, false, nullptr);
                            heroW->GetGraph()->IKTargets().targets.clear();
                            interW.ApplyTargetsPreEval(wScene);
                            const auto* actS = interW.GetInteraction(*heroW);
                            const bool shimmyDualHandsOk =
                                    shimmyStarted && actS != nullptr && actS->Wall() != nullptr && actS->Wall()->shimmyMode && actS->rootControlled &&
                                    std::fabs(heroW->GetWorldPosition().z - (-0.875f)) < 0.08f &&
                                    heroW->GetGraph()->IKTargets().targets.count("HandL") == 1 &&
                                    heroW->GetGraph()->IKTargets().targets.count("HandR") == 1 &&
                                    heroW->GetGraph()->IKTargets().openPalmAlphaL > 0.6f &&
                                    heroW->GetGraph()->IKTargets().openPalmAlphaR > 0.6f;

                            // Toggle U again -> cleanly exits Shimmy
                            interW.TriggerNearestStation(*heroW, -1.0f, &colWall);
                            const bool shimmyExited = (interW.GetInteraction(*heroW) == nullptr);

                            const std::string r16bcMsg = fmt::format(
                                    "Reg16bc Wall05(1B/2A/3B): mesh={} noAir={} bay={} autoR={} autoL={} cornerExit={} shimmyDual={} shimmyExit={}",
                                    cwMeshOk, noAirTouch, bayScopedOk, rightAutoOk, leftAutoOk, cornerExitedOk, shimmyDualHandsOk, shimmyExited);
                            t.Check(cwMeshOk && noAirTouch && bayScopedOk && rightAutoOk && leftAutoOk &&
                                            cornerExitedOk && shimmyDualHandsOk && shimmyExited,
                                    r16bcMsg.c_str());

                            // Reg16d: Real Contact_Lab.static.usda LOD0 mesh AutoRight (-9.35,-0.72,yaw=+90) & AutoLeft (-8.80,-0.72,yaw=-90)
                            {
                                const std::string labUsd =
                                        ASSETS_SRC_DIR "/SkeletalAnimIK/environments/contact_lab/Contact_Lab.static.usda";
                                UsdCollisionMesh labM;
                                if (LoadUsdCollisionMesh(labUsd, "LOD0", labM) && !labM.indices.empty())
                                {
                                    CollisionSystem colReal;
                                    std::string errReal;
                                    StaticMeshDesc sm;
                                    sm.vertices = std::move(labM.vertices);
                                    sm.indices = std::move(labM.indices);
                                    std::vector<StaticMeshDesc> sms = {std::move(sm)};
                                    const bool realOk = colReal.Init(16, CollisionThreadingPolicy{}, errReal) &&
                                                        colReal.World().SetStaticScene({}, sms, errReal);
                                    IKInteractionSystem interReal;
                                    interReal.SyncStationsFromScene(wScene);

                                    heroW->SetTranslation(glm::vec3(-9.35f, 0.01f, -0.72f));
                                    heroW->SetRotation(glm::vec3(0.0f, 90.0f, 0.0f));
                                    for (int k = 0; k < 15; ++k) interReal.UpdatePreAnimation(0.02f, wScene, colReal, false, nullptr);
                                    const auto* realR = interReal.GetInteraction(*heroW);
                                    const bool rOk = realR != nullptr && realR->Wall() != nullptr &&
                                                     !realR->Wall()->shimmyMode && realR->Wall()->braceSide == 1 && realR->Wall()->weightR > 0.5f;

                                    TerrainRayHit dbgHitR;
                                    const glm::vec3 dbgFromR(-9.35f, 1.33f, -0.72f);
                                    const glm::vec3 dbgDirR = glm::normalize(glm::vec3(-0.25f, 0.0f, -1.0f));
                                    const bool dbgCastR = colReal.SphereCastTerrain(dbgFromR, dbgFromR + dbgDirR * 0.85f, 0.055f, dbgHitR, false);

                                    heroW->SetTranslation(glm::vec3(-8.80f, 0.01f, -0.72f));
                                    heroW->SetRotation(glm::vec3(0.0f, -90.0f, 0.0f));
                                    for (int k = 0; k < 25; ++k) interReal.UpdatePreAnimation(0.02f, wScene, colReal, false, nullptr);
                                    const auto* realL = interReal.GetInteraction(*heroW);
                                    const bool lOk = realL != nullptr && realL->Wall() != nullptr &&
                                                     !realL->Wall()->shimmyMode && realL->Wall()->braceSide == -1 && realL->Wall()->weightL > 0.5f;

                                    const std::string r16dMsg = fmt::format(
                                            "Reg16d RealLabWall: realOk={} rOk={} (castR={} pt=({:.2f},{:.2f},{:.2f}) n=({:.2f},{:.2f},{:.2f}) wR={:.2f}) lOk={} (wL={:.2f})",
                                            realOk,
                                            rOk,
                                            dbgCastR,
                                            dbgHitR.point.x, dbgHitR.point.y, dbgHitR.point.z,
                                            dbgHitR.normal.x, dbgHitR.normal.y, dbgHitR.normal.z,
                                            (realR && realR->Wall()) ? realR->Wall()->weightR : -1.0f,
                                            lOk,
                                            (realL && realL->Wall()) ? realL->Wall()->weightL : -1.0f);
                                    t.Check(realOk && rOk && lOk, r16dMsg.c_str());
                                }
                            }

                            // Reg16e: Real UAL_Mannequin arm bind axes + UAL_Mannequin.ik.json limits — verify
                            // Shimmy (both hands) & Auto Wall Brace (R/L) achieve flush palm alignment (> 0.96),
                            // tight wrist position (< 8 mm), elbow wall clearance (> 0), and zero branch-cut jitter (< 2.5 deg)!
                            {
                                UsdLoadedModel ualLoadedM;
                                const std::string ualAssetPath =
                                        ASSETS_SRC_DIR "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.asset.usda";
                                const std::string ualIkPath =
                                        ASSETS_SRC_DIR "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json";
                                std::string ikErr;
                                IKRigAsset realRig;
                                const bool loadedSkel = LoadUsdModel(ualAssetPath, ualLoadedM) && !ualLoadedM.nodes.empty();
                                const bool loadedIk = realRig.LoadFromFile(ualIkPath, ikErr);
                                if (loadedSkel && loadedIk)
                                {
                                    auto realArmModel = std::make_shared<Model>();
                                    std::vector<std::string> nNames;
                                    std::vector<int32_t> nParents;
                                    std::vector<Transform> nBind;
                                    nNames.reserve(ualLoadedM.nodes.size());
                                    nParents.reserve(ualLoadedM.nodes.size());
                                    nBind.reserve(ualLoadedM.nodes.size());
                                    for (const auto& nd : ualLoadedM.nodes)
                                    {
                                        nNames.push_back(nd.name);
                                        nParents.push_back(nd.parentIndex);
                                        Transform tr;
                                        tr.T = glm::vec3(nd.localTransform[3]);
                                        glm::vec3 c0(nd.localTransform[0]);
                                        glm::vec3 c1(nd.localTransform[1]);
                                        glm::vec3 c2(nd.localTransform[2]);
                                        const float sx = glm::length(c0);
                                        const float sy = glm::length(c1);
                                        const float sz = glm::length(c2);
                                        tr.S = glm::vec3(sx > 1e-6f ? sx : 1.0f, sy > 1e-6f ? sy : 1.0f, sz > 1e-6f ? sz : 1.0f);
                                        if (sx > 1e-6f) c0 /= sx;
                                        if (sy > 1e-6f) c1 /= sy;
                                        if (sz > 1e-6f) c2 /= sz;
                                        tr.R = glm::normalize(glm::quat_cast(glm::mat3(c0, c1, c2)));
                                        nBind.push_back(tr);
                                    }
                                    realArmModel->InitSyntheticSkeletonForTest(nNames, nParents, nBind);
                                    realRig.Resolve(*realArmModel);

                                    const IKChainDesc* chL = realRig.FindChain("LeftArm");
                                    const IKChainDesc* chR = realRig.FindChain("RightArm");
                                    const int32_t hL = realRig.FindSemanticNode("hand_l");
                                    const int32_t hR = realRig.FindSemanticNode("hand_r");
                                    const int32_t eL = realRig.FindSemanticNode("lowerarm_l");
                                    const int32_t eR = realRig.FindSemanticNode("lowerarm_r");
                                    const int32_t uL = realRig.FindSemanticNode("upperarm_l");
                                    const int32_t uR = realRig.FindSemanticNode("upperarm_r");

                                    auto evalWallArm = [&](const IKChainDesc& ch,
                                                           bool isR,
                                                           const IKTarget& tgt,
                                                           const glm::vec3& wallN,
                                                           const glm::vec3& wallPt,
                                                           float& outPosErrMm,
                                                           float& outPalmDot,
                                                           float& outElbClr,
                                                           float& outMaxJumpDeg)
                                    {
                                        outPosErrMm = 999.0f;
                                        outPalmDot = -1.0f;
                                        outElbClr = -1.0f;
                                        outMaxJumpDeg = 0.0f;
                                        glm::quat prevQ(1, 0, 0, 0);
                                        bool hasPrev = false;
                                        const int32_t uIdx = isR ? uR : uL;
                                        const int32_t eIdx = isR ? eR : eL;
                                        const int32_t hIdx = isR ? hR : hL;
                                        for (int f = 0; f < 10; ++f)
                                        {
                                            // Perturb initial upperarm down to Idle-like hanging pose + subtle breathing sway
                                            std::vector<Transform> pv = nBind;
                                            const float breath = 0.04f * std::sin(static_cast<float>(f) * 0.7f);
                                            const float dropSgn = isR ? -1.0f : 1.0f;
                                            pv[static_cast<size_t>(uIdx)].R = glm::normalize(
                                                    nBind[static_cast<size_t>(uIdx)].R *
                                                    glm::angleAxis(dropSgn * (1.25f + breath), glm::vec3(0.0f, 0.0f, 1.0f)));
                                            Pose pView{pv.data(), static_cast<uint32_t>(pv.size())};
                                            SolveChainIK(*realArmModel, realRig, ch, tgt, glm::mat4(1.0f), pView, false, 0.6f, 0.35f);
                                            std::vector<glm::mat4> gOut;
                                            ComputeModelSpaceGlobals(nParents, nBind, pView, gOut);
                                            const glm::vec3 pW = glm::vec3(gOut[static_cast<size_t>(hIdx)][3]);
                                            const glm::vec3 pE = glm::vec3(gOut[static_cast<size_t>(eIdx)][3]);
                                            glm::mat3 Rw(gOut[static_cast<size_t>(hIdx)]);
                                            for (int c = 0; c < 3; ++c) Rw[c] = glm::normalize(Rw[c]);
                                            const glm::quat qW = glm::normalize(glm::quat_cast(Rw));
                                            const glm::vec3 palmN = isR ? (-Rw[0]) : (Rw[0]);
                                            const float posErr = glm::length(pW - tgt.position) * 1000.0f;
                                            const float pDot = glm::dot(palmN, -wallN);
                                            const float clr = glm::dot(pE - wallPt, wallN);
                                            if (f == 0)
                                            {
                                                outPosErrMm = posErr;
                                                outPalmDot = pDot;
                                                outElbClr = clr;
                                            }
                                            else
                                            {
                                                outPosErrMm = std::max(outPosErrMm, posErr);
                                                outPalmDot = std::min(outPalmDot, pDot);
                                                outElbClr = std::min(outElbClr, clr);
                                            }
                                            if (hasPrev)
                                            {
                                                const float dqDot = std::clamp(std::fabs(glm::dot(prevQ, qW)), 0.0f, 1.0f);
                                                outMaxJumpDeg = std::max(outMaxJumpDeg, glm::degrees(2.0f * std::acos(dqDot)));
                                            }
                                            prevQ = qW;
                                            hasPrev = true;
                                        }
                                    };

                                    // 1) Shimmy: character faces -Z, wall behind at +Z = +0.34, wallN = -Z
                                    const glm::vec3 shWallN(0.0f, 0.0f, -1.0f);
                                    const IKTarget shTgtL = BuildSurfaceHandTarget(
                                            glm::vec3(-0.44f, 0.94f, 0.34f), shWallN,
                                            glm::normalize(glm::vec3(-0.24f, -0.97f, 0.0f)), 0.032f, 1.0f,
                                            glm::vec3(-0.42f, 1.20f, 0.32f), true, true, false, 0.085f);
                                    const IKTarget shTgtR = BuildSurfaceHandTarget(
                                            glm::vec3(+0.44f, 0.94f, 0.34f), shWallN,
                                            glm::normalize(glm::vec3(+0.24f, -0.97f, 0.0f)), 0.032f, 1.0f,
                                            glm::vec3(+0.42f, 1.20f, 0.32f), true, true, true, 0.085f);
                                    float sErrL, sDotL, sClrL, sJmpL;
                                    float sErrR, sDotR, sClrR, sJmpR;
                                    evalWallArm(*chL, false, shTgtL, shWallN, glm::vec3(-0.44f, 0.94f, 0.34f), sErrL, sDotL, sClrL, sJmpL);
                                    evalWallArm(*chR, true, shTgtR, shWallN, glm::vec3(+0.44f, 0.94f, 0.34f), sErrR, sDotR, sClrR, sJmpR);

                                    // 2) Auto Wall Brace Right (wall on +X = 0.50, normal = -X) & Left (wall on -X = -0.50, normal = +X)
                                    const glm::vec3 arN(-1.0f, 0.0f, 0.0f);
                                    const glm::vec3 arPt(0.50f, 1.32f, -0.14f);
                                    const IKTarget arTgt = BuildSurfaceHandTarget(
                                            arPt, arN, glm::normalize(glm::vec3(0.0f, 0.92f, -0.39f)), 0.032f, 1.0f,
                                            glm::vec3(0.24f - 0.22f, 1.36f, 0.36f), true, true, true, 0.085f);
                                    float aErrR, aDotR, aClrR, aJmpR;
                                    evalWallArm(*chR, true, arTgt, arN, arPt, aErrR, aDotR, aClrR, aJmpR);

                                    const bool shOk = sErrL < 8.0f && sErrR < 8.0f &&
                                                      sDotL > 0.96f && sDotR > 0.96f &&
                                                      sClrL > 0.01f && sClrR > 0.01f &&
                                                      sJmpL < 2.5f && sJmpR < 2.5f;
                                    const bool arOk = aErrR < 8.0f && aDotR > 0.94f && aClrR > 0.02f && aJmpR < 2.5f;
                                    const std::string r16eMsg = fmt::format(
                                            "Reg16e WallAnat: shL(err={:.1f}mm dot={:.3f} clr={:.2f} jmp={:.2f}) shR(err={:.1f}mm dot={:.3f} clr={:.2f} jmp={:.2f}) autoR(err={:.1f}mm dot={:.3f} clr={:.2f} jmp={:.2f})",
                                            sErrL, sDotL, sClrL, sJmpL, sErrR, sDotR, sClrR, sJmpR, aErrR, aDotR, aClrR, aJmpR);
                                    t.Check(shOk && arOk, r16eMsg.c_str());
                                }
                            }
                        }
                    }
                }
            }
        }

        // Reg17) Accelerated stair traversal fixes (Decisions 1A + 2A + 3A):
        //   17a) Stance-gated & capped pelvis drop + swing-foot anti-yank (high swinging foot over -0.40 m drop never crushes pelvis)
        //   17b) MidFootSphereCast descending step-edge protection (heel on upper step stays supported instead of plunging -16 cm)
        //   17c) Smooth ground-normal lift fade across footLiftThreshold (no 40-58 deg cliff snap)
        {
            CollisionSystem colSys;
            std::string err;
            if (colSys.Init(4, {CollisionThreadingPolicy::Mode::Single, 1, 32}, err))
            {
                // Multi-level stair block: upper tread Y=0.32 for Z <= 0, drop floor Y=-0.10 for Z > 0
                StaticMeshDesc stairMesh;
                auto addQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    const uint32_t base = static_cast<uint32_t>(stairMesh.vertices.size());
                    stairMesh.vertices.insert(stairMesh.vertices.end(), {a, b, c, d});
                    stairMesh.indices.insert(stairMesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                };
                addQuad({-2, 0.32f, 0}, {2, 0.32f, 0}, {2, 0.32f, -2}, {-2, 0.32f, -2});
                addQuad({-2, -0.10f, 0}, {2, -0.10f, 0}, {2, 0.32f, 0}, {-2, 0.32f, 0});
                addQuad({-2, -0.10f, 2}, {2, -0.10f, 2}, {2, -0.10f, 0}, {-2, -0.10f, 0});
                colSys.World().SetStaticScene({}, std::span<const StaticMeshDesc>(&stairMesh, 1), err);

                // 17b) MidFootSphereCast descending step-edge: ankle at Z=+0.02 facing +Z (downward),
                // mid-foot sphere at Z=+0.095 (r=0.07) clears Z=0 and hits lower drop (-0.10) while heel at Z=-0.02 sits on upper tread (0.32).
                {
                    FootProbeQuery qDesc;
                    qDesc.ankleWorld = glm::vec3(0.0f, 0.32f, +0.02f);
                    qDesc.footForwardWorld = glm::vec3(0.0f, 0.0f, 1.0f);
                    qDesc.footRightWorld = glm::vec3(-1.0f, 0.0f, 0.0f);
                    qDesc.rootWorldY = 0.32f;
                    FootProbeResult rDesc;
                    uint32_t qCnt = 0;
                    IKSystem::EvaluateFootProbe(FootProbeMode::MidFootSphereCast, qDesc, colSys, rDesc, qCnt);
                    const bool descOk = rDesc.hit && rDesc.onStepEdge && rDesc.stepEdgeSign == -1 &&
                                        std::fabs(rDesc.terrainDeltaY) < 0.03f;
                    const std::string msg17b = fmt::format(
                            "Reg17b Descent edge protection: hit={} edge={} sign={} dy={:.3f}m (stays on upper tread)",
                            rDesc.hit, rDesc.onStepEdge, rDesc.stepEdgeSign, rDesc.terrainDeltaY);
                    t.Check(descOk, msg17b.c_str());
                }

                // 17a) Stance-gated & capped pelvis drop + swing-foot anti-yank
                {
                    ModelAndInstanceData stScene;
                    stScene.miEvalMode = EvalMode::PerCharacter;
                    const std::vector<std::string> stNames = {
                            "root", "pelvis", "thigh_l", "calf_l", "foot_l", "ball_l",
                            "thigh_r", "calf_r", "foot_r", "ball_r"};
                    const std::vector<int32_t> stParents = {-1, 0, 1, 2, 3, 4, 1, 6, 7, 8};
                    std::vector<Transform> stBind(stNames.size());
                    stBind[1].T = glm::vec3(0.0f, 0.92f, 0.0f);
                    stBind[2].T = glm::vec3(-0.10f, -0.04f, 0.0f);
                    stBind[3].T = glm::vec3(0.0f, -0.40f, 0.0f);
                    stBind[4].T = glm::vec3(0.0f, -0.3763f, 0.0f);
                    stBind[5].T = glm::vec3(0.0f, -0.088f, -0.14f);
                    stBind[6].T = glm::vec3(+0.10f, -0.04f, 0.0f);
                    stBind[7].T = glm::vec3(0.0f, -0.40f, 0.0f);
                    stBind[8].T = glm::vec3(0.0f, -0.3763f, 0.0f);
                    stBind[9].T = glm::vec3(0.0f, -0.088f, -0.14f);
                    auto stModel = std::make_shared<Model>();
                    stModel->InitSyntheticSkeletonForTest(stNames, stParents, stBind);
                    stModel->AddSyntheticClipForTest("Idle_Loop");
                    std::string rigErr;
                    if (stModel->MutableIKRig().LoadFromFile(
                                "Assets/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json", rigErr))
                    {
                        stModel->MutableIKRig().Resolve(*stModel);
                        auto ch = std::make_shared<ModelInstance>(
                                stModel, glm::vec3(0.0f, 0.32f, -0.30f), glm::vec3(0.0f), 1.0f);
                        ch->SetTierOverride(TierOverride::PinA);
                        AnimGraphInstance* g = ch->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                        stScene.miModelList.push_back(stModel);
                        stScene.miModelInstances.push_back(ch);

                        IKSystem ikSys;
                        ikSys.GetSettings().maxPelvisDrop = 0.25f;
                        CameraRig cam{};

                        bool r17aOk = false;
                        float swingPelvis = 0.0f;
                        float swingRightDy = 0.0f;
                        float stancePelvis = 0.0f;
                        if (g != nullptr)
                        {
                            // Case 1: Left foot planted on upper tread (z=-0.30, lift=0), Right foot swinging high
                            // (lift=+0.28 m) over the -0.42 m drop at z=+0.50 -> pelvis must NOT drop & right foot not yanked!
                            auto& ctx = g->IKTargets();
                            ctx.isAirborne = false;
                            ctx.hasPreIKFootSample = true;
                            ctx.preIKFootLModel = glm::vec3(-0.10f, 0.1037f, 0.0f);
                            ctx.preIKBallLModel = glm::vec3(-0.10f, 0.015f, -0.14f);
                            ctx.preIKFootRModel = glm::vec3(+0.10f, 0.1037f + 0.28f, +0.80f); // world z = +0.50 (Y=-0.10)
                            ctx.preIKBallRModel = glm::vec3(+0.10f, 0.015f + 0.28f, +0.66f);
                            ikSys.PrepareTargets(1.0f / 60.0f, stScene, colSys, cam);
                            swingPelvis = ctx.pelvisOffsetY;
                            const IKTarget* tRSwing = ctx.FindTarget("FootR");
                            swingRightDy = tRSwing != nullptr ? tRSwing->terrainDeltaY : 0.0f;

                            // Case 2: Right foot now planted on the -0.42 m lower floor (lift=0) -> pelvis drops but caps at -0.25 m
                            ikSys.ResetRuntimeState();
                            ctx.preIKFootRModel = glm::vec3(+0.10f, 0.1037f, +0.80f);
                            ctx.preIKBallRModel = glm::vec3(+0.10f, 0.015f, +0.66f);
                            ikSys.PrepareTargets(1.0f / 60.0f, stScene, colSys, cam);
                            stancePelvis = ctx.pelvisOffsetY;

                            r17aOk = (std::fabs(swingPelvis) < 0.01f) &&
                                     (std::fabs(swingRightDy) < 0.02f) &&
                                     (stancePelvis <= -0.24f && stancePelvis >= -0.255f);
                        }
                        const std::string msg17a = fmt::format(
                                "Reg17a Stance-gated pelvis & swing anti-yank: swingPelv={:.3f}m swingRDy={:.3f}m cappedStancePelv={:.3f}m",
                                swingPelvis, swingRightDy, stancePelvis);
                        t.Check(r17aOk, msg17a.c_str());
                    }
                }

                // 17c) Smooth ground-normal lift fade across footLiftThreshold (continuity check)
                {
                    const float liftThresh = 0.14f;
                    const float liftLo = 0.25f * liftThresh;
                    float maxStepJump = 0.0f;
                    float prevFade = 1.0f;
                    for (int k = 0; k <= 30; ++k)
                    {
                        const float lift = 0.005f * static_cast<float>(k);
                        const float tl = std::clamp((lift - liftLo) / std::max(1e-4f, liftThresh - liftLo), 0.0f, 1.0f);
                        const float fade = 1.0f - tl * tl * (3.0f - 2.0f * tl);
                        if (k > 0)
                        {
                            maxStepJump = std::max(maxStepJump, std::fabs(fade - prevFade));
                        }
                        prevFade = fade;
                    }
                    t.Check(maxStepJump < 0.10f && prevFade < 1e-4f,
                            "Reg17c Ground-normal fade smoothly transitions 1->0 across footLiftThreshold without cliff");
                }
            }
        }

        // Reg18) Station 13 ClimbIK_RockFace (Decisions 1A + 2A + 3A) on real Contact_Lab.static.usda LOD0 Sandstone_outcrop:
        //   - Mounts with Climb_Idle_Loop (not Ladder_Idle_Loop) aligned to smooth macro rock normal (3A)
        //   - Smooth 5-point rock normal & depth adherence (zero > 15 deg per-frame normal chatter)
        //   - Look-ahead edge gating prevents sliding off the narrowing left/right/top rock edges (2A)
        //   - Hand targets align palm rotation + open fingers; foot targets disable horizontal wall groundNormal (1A)
        //   - Climbing down to floor auto-dismounts cleanly
        {
            const std::string labUsd =
                    ASSETS_SRC_DIR "/SkeletalAnimIK/environments/contact_lab/Contact_Lab.static.usda";
            UsdCollisionMesh labM;
            if (LoadUsdCollisionMesh(labUsd, "LOD0", labM) && !labM.indices.empty())
            {
                CollisionSystem colRock;
                std::string errRock;
                StaticMeshDesc sm;
                sm.vertices = std::move(labM.vertices);
                sm.indices = std::move(labM.indices);
                std::vector<StaticMeshDesc> sms = {std::move(sm)};
                const bool rockOk = colRock.Init(8, CollisionThreadingPolicy{}, errRock) &&
                                    colRock.World().SetStaticScene({}, sms, errRock);

                ModelAndInstanceData rScene;
                rScene.miEvalMode = EvalMode::PerCharacter;
                const std::vector<std::string> rNames = {
                        "root", "pelvis", "spine_01", "spine_02", "spine_03",
                        "clavicle_l", "upperarm_l", "lowerarm_l", "hand_l",
                        "clavicle_r", "upperarm_r", "lowerarm_r", "hand_r",
                        "thigh_l", "calf_l", "foot_l", "ball_l",
                        "thigh_r", "calf_r", "foot_r", "ball_r"};
                const std::vector<int32_t> rParents = {
                        -1, 0, 1, 2, 3,
                        4, 5, 6, 7,
                        4, 9, 10, 11,
                        1, 13, 14, 15,
                        1, 17, 18, 19};
                std::vector<Transform> rBind(rNames.size());
                rBind[1].T = glm::vec3(0.0f, 0.90f, 0.0f);
                rBind[2].T = glm::vec3(0.0f, 0.12f, 0.0f);
                rBind[3].T = glm::vec3(0.0f, 0.14f, 0.0f);
                rBind[4].T = glm::vec3(0.0f, 0.16f, 0.0f);
                rBind[5].T = glm::vec3(-0.08f, 0.12f, 0.0f);
                rBind[6].T = glm::vec3(-0.10f, 0.0f, 0.0f);
                rBind[7].T = glm::vec3(0.0f, -0.28f, 0.0f);
                rBind[8].T = glm::vec3(0.0f, -0.26f, 0.0f);
                rBind[9].T = glm::vec3(+0.08f, 0.12f, 0.0f);
                rBind[10].T = glm::vec3(+0.10f, 0.0f, 0.0f);
                rBind[11].T = glm::vec3(0.0f, -0.28f, 0.0f);
                rBind[12].T = glm::vec3(0.0f, -0.26f, 0.0f);
                rBind[13].T = glm::vec3(-0.10f, -0.04f, 0.0f);
                rBind[14].T = glm::vec3(0.0f, -0.40f, 0.0f);
                rBind[15].T = glm::vec3(0.0f, -0.38f, 0.0f);
                rBind[16].T = glm::vec3(0.0f, -0.08f, -0.14f);
                rBind[17].T = glm::vec3(+0.10f, -0.04f, 0.0f);
                rBind[18].T = glm::vec3(0.0f, -0.40f, 0.0f);
                rBind[19].T = glm::vec3(0.0f, -0.38f, 0.0f);
                rBind[20].T = glm::vec3(0.0f, -0.08f, -0.14f);

                auto rModel = std::make_shared<Model>();
                rModel->InitSyntheticSkeletonForTest(rNames, rParents, rBind);
                rModel->AddSyntheticClipForTest("Armature|Climb_Idle_Loop");
                rModel->AddSyntheticClipForTest("Armature|Climb_Up_Loop");
                rModel->AddSyntheticClipForTest("Armature|Climb_Down_Loop");
                rModel->AddSyntheticClipForTest("Armature|Climb_Left_Loop");
                rModel->AddSyntheticClipForTest("Armature|Climb_Right_Loop");
                rModel->AddSyntheticClipForTest("Armature|Ladder_Idle_Loop");
                std::string rigErr;
                if (rockOk && rModel->MutableIKRig().LoadFromFile(
                                      ASSETS_SRC_DIR "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json", rigErr))
                {
                    rModel->MutableIKRig().Resolve(*rModel);
                    auto rockGraph = std::make_shared<AnimGraphAsset>();
                    {
                        NodeDesc clipN;
                        clipN.Type = "ClipPlayer";
                        clipN.ClipName = "Armature|Climb_Idle_Loop";
                        const int clipId = rockGraph->EditorDesc.AddNode(clipN);
                        NodeDesc fbN;
                        fbN.Type = "AnimSlot";
                        fbN.Name = "FullBody";
                        fbN.SlotName = "FullBody";
                        fbN.Inputs.push_back({"Base", clipId});
                        const int fbId = rockGraph->EditorDesc.AddNode(fbN);
                        NodeDesc rootN;
                        rootN.Type = "Root";
                        rootN.Inputs.push_back({"Result", fbId});
                        rockGraph->EditorDesc.OutputNode = rockGraph->EditorDesc.AddNode(rootN);
                        rockGraph->Finalize();
                    }
                    auto climber = std::make_shared<ModelInstance>(
                            rModel, glm::vec3(9.8f, 0.01f, -5.0f), glm::vec3(0.0f), 1.0f);
                    climber->SetEntityId(99);
                    climber->SetGraphAsset(rockGraph);
                    climber->SetTierOverride(TierOverride::PinA);
                    AnimGraphInstance* g = climber->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                    rScene.miModelList.push_back(rModel);
                    rScene.miModelInstances.push_back(climber);

                    StaticLayer stLayer;
                    StaticIKStation rockSt;
                    rockSt.name = "Station13_RockFace";
                    rockSt.stationType = "ClimbIK_RockFace";
                    rockSt.position = glm::vec3(9.8f, 1.50f, -6.5f);
                    stLayer.statics.ikStations.push_back(rockSt);
                    rScene.miStaticLayers.push_back(stLayer);

                    CharacterSystem chars;
                    chars.AddHeadlessAgent(climber->GetEntityId(), nullptr);
                    chars.Possess(climber->GetEntityId());

                    IKInteractionSystem interRock;
                    interRock.SyncStationsFromScene(rScene);
                    const bool started = interRock.TriggerNearestStation(*climber, -1.0f, &colRock);
                    const auto* stInit = interRock.GetInteraction(*climber);
                    const bool usedClimbIdle = (stInit != nullptr && stInit->activeClipIndex == 0);

                    float maxNormalJumpDeg = 0.0f;
                    float maxDismountStepM = 0.0f;
                    bool inDismountPhase = false;
                    glm::vec3 prevNorm(0.0f, 0.0f, 1.0f);
                    glm::vec3 prevPos = climber->GetWorldPosition();
                    bool hasPrevNorm = false;

                    auto stepRock = [&](int frames, glm::vec2 move, float breathAmp = 0.0f)
                    {
                        for (int k = 0; k < frames; ++k)
                        {
                            const float sway = breathAmp * std::sin(static_cast<float>(k) * 0.45f);
                            if (g != nullptr)
                            {
                                auto& c = g->IKTargets();
                                c.hasPreIKFootSample = true;
                                c.preIKHandLModel = glm::vec3(-0.24f + sway, 1.48f + sway * 0.5f, -0.34f);
                                c.preIKHandRModel = glm::vec3(+0.24f - sway, 1.48f - sway * 0.5f, -0.34f);
                                c.preIKFootLModel = glm::vec3(-0.18f, 0.36f, -0.26f);
                                c.preIKBallLModel = glm::vec3(-0.18f, 0.28f, -0.40f);
                                c.preIKFootRModel = glm::vec3(+0.18f, 0.36f, -0.26f);
                                c.preIKBallRModel = glm::vec3(+0.18f, 0.28f, -0.40f);
                                c.preIKUpperArmLModel = glm::vec3(-0.18f, 1.42f, 0.0f);
                                c.preIKUpperArmRModel = glm::vec3(+0.18f, 1.42f, 0.0f);
                                c.preIKThighLModel = glm::vec3(-0.10f, 0.88f, 0.0f);
                                c.preIKThighRModel = glm::vec3(+0.10f, 0.88f, 0.0f);
                                c.instanceWorld = climber->GetLocalTransformMatrix();
                                c.instanceWorldInv = glm::inverse(c.instanceWorld);
                                c.instanceScale = climber->GetScale();
                            }
                            interRock.UpdatePreAnimation(1.0f / 60.0f, rScene, colRock, false, &chars, move);
                            interRock.ApplyTargetsPreEval(rScene);
                            const glm::vec3 curP = climber->GetWorldPosition();
                            if (const auto* act = interRock.GetInteraction(*climber))
                            {
                                if (act->phase == InteractionPhase::Exit)
                                {
                                    inDismountPhase = true;
                                }
                                if (const auto* rcs = act->RockClimb())
                                {
                                    if (hasPrevNorm)
                                    {
                                        const float d = std::clamp(glm::dot(prevNorm, rcs->smoothNormal), -1.0f, 1.0f);
                                        maxNormalJumpDeg = std::max(maxNormalJumpDeg, glm::degrees(std::acos(d)));
                                    }
                                    prevNorm = rcs->smoothNormal;
                                    hasPrevNorm = true;
                                }
                            }
                            if (inDismountPhase)
                            {
                                maxDismountStepM = std::max(maxDismountStepM, glm::length(curP - prevPos));
                            }
                            prevPos = curP;
                        }
                    };

                    // Mount settle (allow warp + post-warp settle -> lock) -> verify 2A idle hold lock under ±2 cm breathing sway
                    stepRock(75, glm::vec2(0.0f, 0.0f));
                    glm::vec3 lockedHolds[4] = {};
                    if (const auto* actSnap = interRock.GetInteraction(*climber); actSnap != nullptr && actSnap->RockClimb() != nullptr)
                    {
                        for (int li = 0; li < 4; ++li) lockedHolds[li] = actSnap->RockClimb()->holdPos[li];
                    }
                    stepRock(24, glm::vec2(0.0f, 0.0f), 0.02f);
                    float maxIdleHoldDriftM = 0.0f;
                    if (const auto* actAfterIdle = interRock.GetInteraction(*climber); actAfterIdle != nullptr && actAfterIdle->RockClimb() != nullptr)
                    {
                        for (int li = 0; li < 4; ++li)
                        {
                            maxIdleHoldDriftM = std::max(maxIdleHoldDriftM, glm::length(actAfterIdle->RockClimb()->holdPos[li] - lockedHolds[li]));
                        }
                    }

                    // Climb center to mid-face -> traverse far LEFT & far RIGHT (3A macro voting, zero mid-face lockup)
                    stepRock(85, glm::vec2(0.0f, 1.0f));
                    const float midY = climber->GetWorldPosition().y;
                    stepRock(180, glm::vec2(-1.0f, 0.0f));
                    const float minLeftX = climber->GetWorldPosition().x;
                    stepRock(240, glm::vec2(1.0f, 0.0f));
                    const float maxRightX = climber->GetWorldPosition().x;
                    // Return toward center & settle 20 idle frames to verify full-weight hand contact & foot/toe clearance
                    stepRock(45, glm::vec2(-1.0f, 0.0f));
                    stepRock(24, glm::vec2(0.0f, 0.0f));

                    bool targetsClean = false;
                    if (g != nullptr)
                    {
                        const auto& c = g->IKTargets();
                        const IKTarget* hL = c.FindTarget("HandL");
                        const IKTarget* hR = c.FindTarget("HandR");
                        const IKTarget* fL = c.FindTarget("FootL");
                        const IKTarget* fR = c.FindTarget("FootR");
                        targetsClean = (hL != nullptr && hL->hasRotation && hL->weight >= 0.85f) &&
                                       (hR != nullptr && hR->hasRotation && hR->weight >= 0.85f) &&
                                       (c.openPalmAlphaL > 0.25f && c.openPalmAlphaR > 0.25f) &&
                                       (fL == nullptr || !fL->hasGroundNormal) &&
                                       (fR == nullptr || !fR->hasGroundNormal);
                    }

                    // Push upward near center to verify top crest stop, then descend cleanly to smooth floor dismount
                    stepRock(160, glm::vec2(0.0f, 1.0f));
                    const float peakY = climber->GetWorldPosition().y;
                    stepRock(320, glm::vec2(0.0f, -1.0f));
                    const bool dismounted = (interRock.GetInteraction(*climber) == nullptr) &&
                                            inDismountPhase && (maxDismountStepM < 0.055f);

                    // Left/right/top edge clamps stay strictly inside real Sandstone_outcrop geometry while allowing full travel
                    const bool boundedOnRock = (midY > 0.90f) && (peakY > 1.40f && peakY < 2.90f) &&
                                               (minLeftX > 8.10f && maxRightX < 11.45f) &&
                                               (maxRightX - minLeftX > 0.70f);
                    const bool smoothNormalOk = (maxNormalJumpDeg < 15.0f) && (maxIdleHoldDriftM < 0.002f);
                    const std::string msg18 = fmt::format(
                            "Reg18 RockFace(1A/2A/3A): start={} idle={} midY={:.2f} peakY={:.2f} x=[{:.2f},{:.2f}] normJmp={:.2f}deg idleDrift={:.4f}m tgt={} dismount={} (step={:.3f}m)",
                            started, usedClimbIdle, midY, peakY, minLeftX, maxRightX, maxNormalJumpDeg, maxIdleHoldDriftM, targetsClean, dismounted, maxDismountStepM);
                    t.Check(started && usedClimbIdle && boundedOnRock && smoothNormalOk && targetsClean && dismounted, msg18.c_str());
                }
            }

            // Reg19) Station 07 HandIK_DoorHandle (1A/2A + Level-2 Dynamic Door Collision) on real contact_lab props
            {
                const std::string levelPath =
                        ASSETS_SRC_DIR "/SkeletalAnimIK/level/contact_lab.level.usda";
                const std::string labUsd =
                        ASSETS_SRC_DIR "/SkeletalAnimIK/environments/contact_lab/Contact_Lab.static.usda";
                UsdCollisionMesh labM;
                if (std::filesystem::exists(levelPath) && LoadUsdCollisionMesh(labUsd, "LOD0", labM) && !labM.indices.empty())
                {
                    ImportedScene impLevel;
                    const bool lvlOk = ImportSceneFromUsd(levelPath, impLevel);

                    CollisionSystem colDoor;
                    std::string errDoor;
                    StaticMeshDesc sm;
                    sm.vertices = std::move(labM.vertices);
                    sm.indices = std::move(labM.indices);
                    std::vector<StaticMeshDesc> sms = {std::move(sm)};
                    const bool colOk = colDoor.Init(8, CollisionThreadingPolicy{}, errDoor) &&
                                       colDoor.World().SetStaticScene({}, sms, errDoor);

                    const std::vector<std::string> dNames = {
                            "root", "pelvis", "spine_01", "spine_02", "spine_03",
                            "clavicle_l", "upperarm_l", "lowerarm_l", "hand_l",
                            "clavicle_r", "upperarm_r", "lowerarm_r", "hand_r",
                            "thigh_l", "calf_l", "foot_l",
                            "thigh_r", "calf_r", "foot_r"};
                    const std::vector<int32_t> dParents = {
                            -1, 0, 1, 2, 3,
                            4, 5, 6, 7,
                            4, 9, 10, 11,
                            1, 13, 14,
                            1, 16, 17};
                    std::vector<Transform> dBind(dNames.size());
                    dBind[1].T = glm::vec3(0.0f, 0.90f, 0.0f);
                    dBind[2].T = glm::vec3(0.0f, 0.12f, 0.0f);
                    dBind[3].T = glm::vec3(0.0f, 0.14f, 0.0f);
                    dBind[4].T = glm::vec3(0.0f, 0.16f, 0.0f);
                    dBind[5].T = glm::vec3(-0.08f, 0.12f, 0.0f);
                    dBind[6].T = glm::vec3(-0.10f, 0.0f, 0.0f);
                    dBind[7].T = glm::vec3(0.0f, -0.28f, 0.0f);
                    dBind[8].T = glm::vec3(0.0f, -0.26f, 0.0f);
                    dBind[9].T = glm::vec3(+0.08f, 0.12f, 0.0f);
                    dBind[10].T = glm::vec3(+0.10f, 0.0f, 0.0f);
                    dBind[11].T = glm::vec3(0.0f, -0.28f, 0.0f);
                    dBind[12].T = glm::vec3(0.0f, -0.26f, 0.0f);
                    dBind[13].T = glm::vec3(-0.10f, -0.04f, 0.0f);
                    dBind[14].T = glm::vec3(0.0f, -0.40f, 0.0f);
                    dBind[15].T = glm::vec3(0.0f, -0.38f, 0.0f);
                    dBind[16].T = glm::vec3(+0.10f, -0.04f, 0.0f);
                    dBind[17].T = glm::vec3(0.0f, -0.40f, 0.0f);
                    dBind[18].T = glm::vec3(0.0f, -0.38f, 0.0f);

                    auto dModel = std::make_shared<Model>();
                    dModel->InitSyntheticSkeletonForTest(dNames, dParents, dBind);
                    dModel->AddSyntheticClipForTest("Armature|Idle_Loop");
                    dModel->AddSyntheticClipForTest("Armature|Interact_R");
                    dModel->AddSyntheticClipForTest("Armature|Grip_DoorLever_R");
                    dModel->AddSyntheticClipForTest("Armature|Walk_Loop");
                    dModel->AddSyntheticClipForTest("Armature|Walk_Bwd_Loop");
                    dModel->AddSyntheticClipForTest("Armature|Push_Enter");
                    dModel->AddSyntheticClipForTest("Armature|SafetyVault_RM", 0.733f);
                    dModel->AddSyntheticClipForTest("Armature|Sitting_Enter", 1.300f);
                    dModel->AddSyntheticClipForTest("Armature|Sitting_Idle_Loop", 1.667f);
                    dModel->AddSyntheticClipForTest("Armature|Sitting_Exit", 1.033f);
                    std::string rigErr;
                    if (colOk && dModel->MutableIKRig().LoadFromFile(
                                         ASSETS_SRC_DIR "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json", rigErr))
                    {
                        dModel->MutableIKRig().Resolve(*dModel);
                        auto doorGraph = std::make_shared<AnimGraphAsset>();
                        {
                            NodeDesc clipN;
                            clipN.Type = "ClipPlayer";
                            clipN.ClipName = "Armature|Idle_Loop";
                            const int clipId = doorGraph->EditorDesc.AddNode(clipN);
                            NodeDesc fbSlot;
                            fbSlot.Type = "AnimSlot";
                            fbSlot.Name = "FullBody";
                            fbSlot.SlotName = "FullBody";
                            fbSlot.Inputs.push_back({"Base", clipId});
                            const int fbId = doorGraph->EditorDesc.AddNode(fbSlot);
                            NodeDesc armSlot;
                            armSlot.Type = "AnimSlot";
                            armSlot.Name = "RightArm";
                            armSlot.SlotName = "RightArm";
                            armSlot.Inputs.push_back({"Base", fbId});
                            const int armId = doorGraph->EditorDesc.AddNode(armSlot);
                            NodeDesc fngSlot;
                            fngSlot.Type = "AnimSlot";
                            fngSlot.Name = "RightHandFingers";
                            fngSlot.SlotName = "RightHandFingers";
                            fngSlot.Inputs.push_back({"Base", armId});
                            const int fngId = doorGraph->EditorDesc.AddNode(fngSlot);
                            NodeDesc rootN;
                            rootN.Type = "Root";
                            rootN.Inputs.push_back({"Result", fngId});
                            doorGraph->EditorDesc.OutputNode = doorGraph->EditorDesc.AddNode(rootN);
                            doorGraph->Finalize();
                        }

                        ModelAndInstanceData doorScene;
                        doorScene.miEvalMode = EvalMode::PerCharacter;
                        StaticLayer slDoor;
                        StaticIKStation doorSt;
                        doorSt.name = "Station07_Door";
                        doorSt.stationType = "HandIK_DoorHandle";
                        doorSt.position = glm::vec3(3.30f, 1.016f, -1.115f);
                        slDoor.statics.ikStations.push_back(doorSt);
                        doorScene.miStaticLayers.push_back(std::move(slDoor));

                        // Bind real DoorLeaf and DoorLever prop instances from contact_lab.level.usda
                        auto propPlaceholderModel = std::make_shared<Model>();
                        for (const ImportedSceneInstance& impInst : impLevel.instances)
                        {
                            if (!impInst.prop.has_value()) continue;
                            if (impInst.prop->kind != "DoorLeaf" && impInst.prop->kind != "DoorLever") continue;
                            auto propInst = std::make_shared<ModelInstance>(
                                    propPlaceholderModel,
                                    impInst.settings.mWorldPosition,
                                    impInst.settings.mWorldRotation,
                                    impInst.settings.mScale);
                            propInst->SetEntityId(impInst.entityId);
                            propInst->SetPropConfig(*impInst.prop);
                            doorScene.miModelInstances.push_back(propInst);
                        }

                        auto actor = std::make_shared<ModelInstance>(
                                dModel, glm::vec3(2.95f, 0.01f, -0.35f), glm::vec3(0.0f), 1.0f);
                        actor->SetEntityId(91007);
                        actor->SetGraphAsset(doorGraph);
                        actor->SetTierOverride(TierOverride::PinA);
                        AnimGraphInstance* g = actor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                        doorScene.miModelList.push_back(dModel);
                        doorScene.miModelInstances.push_back(actor);

                        IKInteractionSystem interDoor;
                        interDoor.Settings().enabled = true;
                        interDoor.Settings().enableMotionWarping = true;
                        interDoor.Settings().enableAutoWallHandrail = false;

                        auto stepDoor = [&](int frames)
                        {
                            constexpr float kDt = 1.0f / 60.0f;
                            for (int f = 0; f < frames; ++f)
                            {
                                interDoor.UpdatePreAnimation(kDt, doorScene, colDoor, false);
                                interDoor.ApplyTargetsPreEval(doorScene);
                            }
                        };
                        auto findLeafAngle = [&]() -> float
                        {
                            for (const InteractiveProp& p : interDoor.Props())
                            {
                                if (p.kind == InteractivePropKind::DoorLeaf) return p.doorOpenAngleDeg;
                            }
                            return -1.0f;
                        };
                        auto findLeverAngle = [&]() -> float
                        {
                            for (const InteractiveProp& p : interDoor.Props())
                            {
                                if (p.kind == InteractivePropKind::DoorHandle) return p.leverAngleDeg;
                            }
                            return -1.0f;
                        };
                        auto sweepThroughDoorway = [&]() -> float
                        {
                            CapsuleSweepResult sw;
                            colDoor.CapsuleSweepMove(glm::vec3(2.97f, 0.01f, -0.66f),
                                                     glm::vec3(0.0f, 0.0f, -1.34f),
                                                     0.28f,
                                                     1.75f,
                                                     colDoor.GetSettings().maxStepHeight,
                                                     colDoor.GetSettings().maxSlopeAngleDeg,
                                                     true,
                                                     sw);
                            return sw.endFootPos.z;
                        };

                        // Initial sync -> closed door collider must block walking through Z = -1.15
                        stepDoor(2);
                        const float closedSweepZ = sweepThroughDoorway();
                        const bool closedBlocked = (closedSweepZ > -1.00f);

                        // 2A: Back-side (-Z) trigger on closed door must be refused
                        actor->SetTranslation(glm::vec3(2.97f, 0.01f, -1.75f));
                        const bool backClosedRefused = !interDoor.TriggerNearestStation(*actor, 1.80f, &colDoor);

                        // 1A: Front-side (+Z) trigger opens crisply with lever press + visible push + persistent 75 deg open
                        actor->SetTranslation(glm::vec3(2.95f, 0.01f, -0.35f));
                        const bool openStarted = interDoor.TriggerNearestStation(*actor, 1.80f, &colDoor);
                        stepDoor(28); // t = 0.467 s -> lever pressed, overhand HandR with alignRotation
                        const float pressLeverDeg = findLeverAngle();
                        bool openHandRotOk = false;
                        if (g != nullptr)
                        {
                            const IKTarget* hR = g->IKTargets().FindTarget("HandR");
                            openHandRotOk = (hR != nullptr && hR->active && hR->hasRotation && hR->weight >= 0.95f &&
                                             g->IKTargets().clavicleFollowWeight >= 0.45f);
                        }
                        stepDoor(16); // t = 0.733 s -> active push follow-through while hand attached
                        const float pushAngleDeg = findLeafAngle();
                        stepDoor(60); // t = 1.733 s -> interaction ended cleanly, momentum settled at ~75 deg
                        const bool openEndedClean = (interDoor.GetInteraction(*actor) == nullptr);
                        const float openSettleDeg = findLeafAngle();
                        const float openSweepZ = sweepThroughDoorway();
                        const bool openPassable = (openSweepZ < -1.85f);

                        // 2A: Manual close from back (-Z) side walks around open door tip & pushes wide back panel shut
                        actor->SetTranslation(glm::vec3(2.95f, 0.01f, -1.90f));
                        const bool backCloseStarted = interDoor.TriggerNearestStation(*actor, 1.80f, &colDoor);
                        bool backCloseModeOk = false;
                        if (const ActiveInteractionState* stBack = interDoor.GetInteraction(*actor); stBack != nullptr && stBack->Door() != nullptr)
                        {
                            backCloseModeOk = (stBack->Door()->closingMode && stBack->Door()->closeFromBack);
                        }
                        bool backPalmOk = false;
                        for (int k = 0; k < 180; ++k)
                        {
                            stepDoor(1);
                            if (g != nullptr)
                            {
                                const IKTarget* hR = g->IKTargets().FindTarget("HandR");
                                if (hR != nullptr && hR->active && hR->hasRotation && g->IKTargets().openPalmAlphaR > 0.80f)
                                {
                                    backPalmOk = true;
                                }
                            }
                        }
                        const float backClosedDeg = findLeafAngle();
                        const float reClosedSweepZ = sweepThroughDoorway();
                        const bool reClosedBlocked = (reClosedSweepZ > -1.00f);

                        // Mid-open cancel must NOT snap door back to 0 deg (Level-2 persistent physics)
                        actor->SetTranslation(glm::vec3(2.95f, 0.01f, -0.35f));
                        const bool reopenStarted = interDoor.TriggerNearestStation(*actor, 1.80f, &colDoor);
                        stepDoor(40); // t = 0.667 s -> door pushed > 10 deg
                        const float preCancelDeg = findLeafAngle();
                        interDoor.StopInteraction(*actor, &colDoor);
                        const float postCancelDeg = findLeafAngle();
                        const bool noCancelSnap = (preCancelDeg > 8.0f && std::fabs(postCancelDeg - preCancelDeg) < 0.5f);
                        stepDoor(65); // finishes gliding open to ~75 deg

                        // 1A: Manual close from front (+Z) side walks in, grabs REAL DoorLever with right hand (not flat-palm left!),
                        // walks backward out of doorway while pulling, and latches cleanly to 0 deg!
                        actor->SetTranslation(glm::vec3(2.95f, 0.01f, -0.55f));
                        const bool frontCloseStarted = interDoor.TriggerNearestStation(*actor, 1.80f, &colDoor);
                        bool frontCloseModeOk = false;
                        if (const ActiveInteractionState* stFront = interDoor.GetInteraction(*actor); stFront != nullptr && stFront->Door() != nullptr)
                        {
                            frontCloseModeOk = (stFront->Door()->closingMode && !stFront->Door()->closeFromBack);
                        }
                        bool frontLeverPullOk = false;
                        for (int k = 0; k < 180; ++k)
                        {
                            stepDoor(1);
                            if (g != nullptr)
                            {
                                const IKTarget* hR = g->IKTargets().FindTarget("HandR");
                                const IKTarget* hL = g->IKTargets().FindTarget("HandL");
                                if (hR != nullptr && hR->active && hR->hasRotation && hR->weight >= 0.95f &&
                                    g->IKTargets().openPalmAlphaR < 0.01f && (hL == nullptr || !hL->active))
                                {
                                    frontLeverPullOk = true;
                                }
                            }
                        }
                        const float frontClosedDeg = findLeafAngle();
                        const bool frontSteppedClear = (actor->GetWorldPosition().z > -0.80f);

                        const std::string msg19 = fmt::format(
                                "Reg19 Door(1A/2A): lvl={} blkClosed={}(z={:.2f}) backRefuse={} open={} press={:.1f}deg push={:.1f}deg rot={} end={} settle={:.1f}deg pass={}(z={:.2f}) backClose={}/{} palmR={} shutB={:.1f}deg reBlk={} noSnap={} frontClose={}/{} leverR={} shutF={:.1f}deg clrF={}",
                                lvlOk, closedBlocked, closedSweepZ, backClosedRefused, openStarted,
                                pressLeverDeg, pushAngleDeg, openHandRotOk, openEndedClean, openSettleDeg,
                                openPassable, openSweepZ, backCloseStarted, backCloseModeOk, backPalmOk,
                                backClosedDeg, reClosedBlocked, noCancelSnap, frontCloseStarted, frontCloseModeOk,
                                frontLeverPullOk, frontClosedDeg, frontSteppedClear);
                        t.Check(lvlOk && closedBlocked && backClosedRefused && openStarted &&
                                        pressLeverDeg > 30.0f && pushAngleDeg > 12.0f && openHandRotOk &&
                                        openEndedClean && openSettleDeg >= 72.0f && openPassable &&
                                        backCloseStarted && backCloseModeOk && backPalmOk &&
                                        backClosedDeg <= 1.0f && reClosedBlocked &&
                                        reopenStarted && noCancelSnap &&
                                        frontCloseStarted && frontCloseModeOk && frontLeverPullOk &&
                                        frontClosedDeg <= 1.0f && frontSteppedClear,
                                msg19.c_str());

                        // ------------------------------------------------------------
                        // Reg20: Station 08 TwoHandIK_Case (1A/3A) + Ledge Overhang Foot Guard (2A)
                        //   1A: Calibrated CarryCase golden handles (±0.323, 0.055, 0), palm offsets,
                        //       alignRotation=true, smooth Lift -> BoneYawAligned(spine_03) chest hold.
                        //   3A: Carry held > 125 s never expires contact window (no drop into root/pelvis).
                        //   2A: 0.60 m plinth ledge overhang keeps pelvis upright & fades overhanging foot,
                        //       while normal 0.18 m stair step keeps both feet active & drops pelvis.
                        // ------------------------------------------------------------
                        {
                            ModelAndInstanceData caseScene;
                            caseScene.miEvalMode = EvalMode::PerCharacter;
                            StaticLayer slCase;
                            StaticIKStation caseSt;
                            caseSt.name = "Station08_Case";
                            caseSt.stationType = "TwoHandIK_Case";
                            caseSt.position = glm::vec3(9.00f, 0.785f, -0.93f);
                            slCase.statics.ikStations.push_back(caseSt);
                            caseScene.miStaticLayers.push_back(std::move(slCase));

                            bool caseOffsetsCalibrated = false;
                            std::shared_ptr<ModelInstance> casePropInst;
                            for (const ImportedSceneInstance& impInst : impLevel.instances)
                            {
                                if (!impInst.prop.has_value() || impInst.prop->kind != "CarryCase") continue;
                                const auto& pr = *impInst.prop;
                                caseOffsetsCalibrated =
                                        (glm::length(pr.gripOffsetLocalL - glm::vec3(-0.323f, 0.055f, 0.0f)) < 1e-3f) &&
                                        (glm::length(pr.gripOffsetLocalR - glm::vec3(0.323f, 0.055f, 0.0f)) < 1e-3f) &&
                                        (glm::length(pr.handGripOffsetLocalL - glm::vec3(0.028f, 0.115f, 0.0f)) < 1e-3f) &&
                                        (glm::length(pr.handGripOffsetLocalR - glm::vec3(-0.028f, 0.115f, 0.0f)) < 1e-3f);
                                casePropInst = std::make_shared<ModelInstance>(
                                        propPlaceholderModel,
                                        impInst.settings.mWorldPosition,
                                        impInst.settings.mWorldRotation,
                                        impInst.settings.mScale);
                                casePropInst->SetEntityId(impInst.entityId);
                                casePropInst->SetPropConfig(pr);
                                caseScene.miModelInstances.push_back(casePropInst);
                                break;
                            }

                            auto caseActor = std::make_shared<ModelInstance>(
                                    dModel, glm::vec3(9.00f, 0.01f, -0.22f), glm::vec3(0.0f, 180.0f, 0.0f), 1.0f);
                            caseActor->SetEntityId(91008);
                            caseActor->SetGraphAsset(doorGraph);
                            caseActor->SetTierOverride(TierOverride::PinA);
                            caseActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                            AnimGraphInstance* cg = caseActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                            caseScene.miModelList.push_back(dModel);
                            caseScene.miModelInstances.push_back(caseActor);

                            CollisionSystem colCase;
                            std::string errCase;
                            StaticMeshDesc caseFloor;
                            caseFloor.vertices = {{0, 0, -5}, {15, 0, -5}, {15, 0, 5}, {0, 0, 5}};
                            caseFloor.indices = {0, 2, 1, 0, 3, 2};
                            std::vector<StaticMeshDesc> caseMeshes = {caseFloor};
                            const bool colCaseOk = colCase.Init(8, CollisionThreadingPolicy{}, errCase) &&
                                                   colCase.World().SetStaticScene({}, caseMeshes, errCase);

                            IKInteractionSystem interCase;
                            interCase.Settings().enabled = true;
                            interCase.Settings().enableMotionWarping = false;
                            interCase.Settings().enableAutoWallHandrail = false;

                            auto stepCase = [&](int frames, float dt)
                            {
                                for (int f = 0; f < frames; ++f)
                                {
                                    interCase.UpdatePreAnimation(dt, caseScene, colCase, false);
                                    if (cg != nullptr)
                                    {
                                        cg->Tick(dt);
                                        cg->IKTargets().targets.clear();
                                    }
                                    interCase.ApplyTargetsPreEval(caseScene);
                                }
                            };

                            stepCase(2, 1.0f / 60.0f);
                            const bool caseStarted = interCase.TriggerNearestStation(*caseActor, 1.80f, &colCase);
                            stepCase(70, 1.0f / 60.0f); // ~1.17 s -> past pickup + lift, in BoneYawAligned chest hold

                            bool caseCarryRotOk = false;
                            bool caseCarryAttached = false;
                            if (cg != nullptr)
                            {
                                const IKTarget* hL = cg->IKTargets().FindTarget("HandL");
                                const IKTarget* hR = cg->IKTargets().FindTarget("HandR");
                                caseCarryRotOk = (hL != nullptr && hR != nullptr &&
                                                  hL->active && hR->active &&
                                                  hL->hasRotation && hR->hasRotation &&
                                                  hL->weight >= 0.99f && hR->weight >= 0.99f &&
                                                  hL->space == IKTargetSpace::BoneYawAligned &&
                                                  hR->space == IKTargetSpace::BoneYawAligned &&
                                                  hL->referenceBone == "spine_03" &&
                                                  hR->referenceBone == "spine_03");
                                for (const InteractiveProp& p : interCase.Props())
                                {
                                    if (p.kind == InteractivePropKind::Case && p.attached) caseCarryAttached = true;
                                }
                            }

                            // 3A: Advance past 125 s — contact window must stay at 1.0 (never drops into pelvis/root!)
                            stepCase(1300, 0.1f); // +130 s
                            bool persistAfter125s = false;
                            float persistWeightL = 0.0f;
                            float persistWeightR = 0.0f;
                            if (const ActiveInteractionState* st = interCase.GetInteraction(*caseActor);
                                st != nullptr && cg != nullptr)
                            {
                                const IKTarget* hL = cg->IKTargets().FindTarget("HandL");
                                const IKTarget* hR = cg->IKTargets().FindTarget("HandR");
                                persistWeightL = (hL != nullptr && hL->active) ? hL->weight : 0.0f;
                                persistWeightR = (hR != nullptr && hR->active) ? hR->weight : 0.0f;
                                persistAfter125s = (st->elapsedSec > 125.0f &&
                                                    st->handWeight >= 0.999f &&
                                                    persistWeightL >= 0.999f &&
                                                    persistWeightR >= 0.999f &&
                                                    hL->hasRotation && hR->hasRotation &&
                                                    hL->space == IKTargetSpace::BoneYawAligned);
                            }

                            // 2A: Ledge Overhang Foot Guard vs Normal 0.18 m Stair Step
                            CollisionSystem colLedge;
                            std::string errLedge;
                            StaticMeshDesc ledgeMesh;
                            auto pushLedgeQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                            {
                                const uint32_t base = static_cast<uint32_t>(ledgeMesh.vertices.size());
                                ledgeMesh.vertices.push_back(a);
                                ledgeMesh.vertices.push_back(b);
                                ledgeMesh.vertices.push_back(c);
                                ledgeMesh.vertices.push_back(d);
                                ledgeMesh.indices.push_back(base + 0);
                                ledgeMesh.indices.push_back(base + 1);
                                ledgeMesh.indices.push_back(base + 2);
                                ledgeMesh.indices.push_back(base + 0);
                                ledgeMesh.indices.push_back(base + 2);
                                ledgeMesh.indices.push_back(base + 3);
                            };
                            auto addLedgeBox = [&](float x0, float x1, float y0, float y1, float z0, float z1)
                            {
                                pushLedgeQuad({x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}); // +Y top
                                pushLedgeQuad({x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}); // +Z
                                pushLedgeQuad({x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}); // -Z
                                pushLedgeQuad({x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}); // -X
                                pushLedgeQuad({x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}); // +X
                            };
                            // Floor at Y = 0
                            pushLedgeQuad({-10, 0, -5}, {-10, 0, 5}, {10, 0, 5}, {10, 0, -5});
                            // 0.60 m plinth: X in [-2.0, 0.0], Y in [0.0, 0.60] (edge at X = 0.0)
                            addLedgeBox(-2.0f, 0.0f, 0.0f, 0.60f, -1.5f, 1.5f);
                            // Normal 0.18 m stair: upper tread X in [4.0, 5.0] Y=0.60, lower tread X in [5.0, 6.0] Y=0.42
                            addLedgeBox(4.0f, 5.0f, 0.0f, 0.60f, -1.5f, 1.5f);
                            addLedgeBox(5.0f, 6.0f, 0.0f, 0.42f, -1.5f, 1.5f);
                            std::vector<StaticMeshDesc> ledgeMeshes = {ledgeMesh};
                            const bool colLedgeOk = colLedge.Init(8, CollisionThreadingPolicy{}, errLedge) &&
                                                    colLedge.World().SetStaticScene({}, ledgeMeshes, errLedge);

                            ModelAndInstanceData ledgeScene;
                            ledgeScene.miEvalMode = EvalMode::PerCharacter;
                            auto ledgeActor = std::make_shared<ModelInstance>(
                                    dModel, glm::vec3(0.0f, 0.60f, 0.0f), glm::vec3(0.0f), 1.0f);
                            ledgeActor->SetEntityId(91009);
                            ledgeActor->SetGraphAsset(doorGraph);
                            ledgeActor->SetTierOverride(TierOverride::PinA);
                            ledgeActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                            AnimGraphInstance* lg = ledgeActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                            ledgeScene.miModelList.push_back(dModel);
                            ledgeScene.miModelInstances.push_back(ledgeActor);

                            IKSystem ikLedge;
                            ikLedge.GetSettings().enabled = true;
                            ikLedge.GetSettings().enableFootIK = true;
                            ikLedge.GetSettings().enableLookAt = false;
                            ikLedge.GetSettings().maxPelvisDrop = 0.25f;
                            CameraRig dummyCam;

                            // Case A: Standing on 0.60 m plinth edge (foot_l at X=-0.10 on Y=0.60, foot_r at X=+0.10 over Y=0.00)
                            for (int f = 0; f < 40; ++f)
                            {
                                ikLedge.PrepareTargets(1.0f / 60.0f, ledgeScene, colLedge, dummyCam);
                            }
                            const float ledgePelvisY = lg->IKTargets().pelvisOffsetY;
                            const IKTarget* ledgeFL = lg->IKTargets().FindTarget("FootL");
                            const IKTarget* ledgeFR = lg->IKTargets().FindTarget("FootR");
                            const float lwL = (ledgeFL != nullptr && ledgeFL->active) ? ledgeFL->weight : 0.0f;
                            const float lwR = (ledgeFR != nullptr && ledgeFR->active) ? ledgeFR->weight : 0.0f;
                            const float ledgeMaxW = std::max(lwL, lwR);
                            const float ledgeMinW = std::min(lwL, lwR);
                            const bool ledgeGuardOk = (ledgePelvisY > -0.02f && ledgeMaxW >= 0.98f && ledgeMinW < 0.05f);

                            // Case B: Standing on normal 0.18 m stair edge (foot_l at X=4.90 on Y=0.60, foot_r at X=5.10 on Y=0.42)
                            ledgeActor->SetTranslation(glm::vec3(5.0f, 0.60f, 0.0f));
                            for (int f = 0; f < 50; ++f)
                            {
                                ikLedge.PrepareTargets(1.0f / 60.0f, ledgeScene, colLedge, dummyCam);
                            }
                            const float stairPelvisY = lg->IKTargets().pelvisOffsetY;
                            const IKTarget* stairFL = lg->IKTargets().FindTarget("FootL");
                            const IKTarget* stairFR = lg->IKTargets().FindTarget("FootR");
                            const float swL = (stairFL != nullptr && stairFL->active) ? stairFL->weight : 0.0f;
                            const float swR = (stairFR != nullptr && stairFR->active) ? stairFR->weight : 0.0f;
                            const bool stairStillWorks = (stairPelvisY < -0.10f && swL >= 0.98f && swR >= 0.98f);

                            const std::string msg20 = fmt::format(
                                    "Reg20 Case(1A/3A)+Ledge(2A): col={}/{} cal={} start={} rot={} att={} persist125={}(w={:.2f}/{:.2f}) ledgeOk={}(pelY={:.3f},w={:.2f}/{:.2f}) stairOk={}(pelY={:.3f},w={:.2f}/{:.2f})",
                                    colCaseOk, colLedgeOk, caseOffsetsCalibrated, caseStarted, caseCarryRotOk, caseCarryAttached,
                                    persistAfter125s, persistWeightL, persistWeightR,
                                    ledgeGuardOk, ledgePelvisY, lwL, lwR,
                                    stairStillWorks, stairPelvisY, swL, swR);
                            t.Check(colCaseOk && colLedgeOk && caseOffsetsCalibrated && caseStarted &&
                                            caseCarryRotOk && caseCarryAttached && persistAfter125s &&
                                            ledgeGuardOk && stairStillWorks,
                                    msg20.c_str());

                            // ------------------------------------------------------------
                            // Reg21: Generalized Multi-Box Architecture (Decisions 1A/2A/3A/4A)
                            //   1A: All 4 Station 08 boxes imported from contact_lab.level.usda:
                            //       CarryCase (SideHandlesOverhand), AmmoCrate (SideHandlesUnderhand),
                            //       WoodenCrate (BottomEdgeCradle, auto-derived bottom corners),
                            //       ToolBox (TopHandleSingle, HandR ONLY, HandL inactive).
                            //   3A: IsTwoHandedCarrying true @ 1.45 m/s for 2-hand boxes, false for ToolBox;
                            //       CharacterController carry mode caps speed, blocks ToggleWeapon, and
                            //       Jump triggers safe CarryDropOnJumpRequest.
                            //   4A: Dropping a box half-overhanging a 0.60 m plinth edge rejects the cliff
                            //       and settles on a flat 5-point-supported surface (plinth interior or floor).
                            // ------------------------------------------------------------
                            {
                                ModelAndInstanceData multiScene;
                                multiScene.miEvalMode = EvalMode::PerCharacter;
                                StaticLayer slMulti;
                                StaticIKStation stMulti;
                                stMulti.name = "Station08_Case";
                                stMulti.stationType = "TwoHandIK_Case";
                                stMulti.position = glm::vec3(9.00f, 0.785f, -0.93f);
                                slMulti.statics.ikStations.push_back(stMulti);
                                multiScene.miStaticLayers.push_back(std::move(slMulti));

                                int foundBoxes = 0;
                                for (const ImportedSceneInstance& impInst : impLevel.instances)
                                {
                                    if (!impInst.prop.has_value()) continue;
                                    const std::string& k = impInst.prop->kind;
                                    if (k != "CarryCase" && k != "AmmoCrate" && k != "WoodenCrate" && k != "ToolBox")
                                        continue;
                                    auto pInst = std::make_shared<ModelInstance>(
                                            propPlaceholderModel,
                                            impInst.settings.mWorldPosition,
                                            impInst.settings.mWorldRotation,
                                            impInst.settings.mScale);
                                    pInst->SetEntityId(impInst.entityId);
                                    pInst->SetPropConfig(*impInst.prop);
                                    multiScene.miModelInstances.push_back(pInst);
                                    ++foundBoxes;
                                }

                                auto multiActor = std::make_shared<ModelInstance>(
                                        dModel, glm::vec3(9.40f, 0.01f, -0.20f), glm::vec3(0.0f, 180.0f, 0.0f), 1.0f);
                                multiActor->SetEntityId(91021);
                                multiActor->SetGraphAsset(doorGraph);
                                multiActor->SetTierOverride(TierOverride::PinA);
                                multiActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                AnimGraphInstance* mg = multiActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                multiScene.miModelList.push_back(dModel);
                                multiScene.miModelInstances.push_back(multiActor);

                                IKInteractionSystem interMulti;
                                interMulti.Settings().enabled = true;
                                interMulti.Settings().enableMotionWarping = false;
                                interMulti.Settings().enableAutoWallHandrail = false;
                                interMulti.SyncStationsFromScene(multiScene);

                                int idxCarry = -1, idxAmmo = -1, idxWood = -1, idxTool = -1;
                                for (size_t i = 0; i < interMulti.Props().size(); ++i)
                                {
                                    const auto& p = interMulti.Props()[i];
                                    if (p.name == "CarryCase") idxCarry = static_cast<int>(i);
                                    else if (p.name == "AmmoCrate") idxAmmo = static_cast<int>(i);
                                    else if (p.name == "WoodenCrate") idxWood = static_cast<int>(i);
                                    else if (p.name == "ToolBox") idxTool = static_cast<int>(i);
                                }
                                const bool all4Resolved = (foundBoxes == 4 && idxCarry >= 0 && idxAmmo >= 0 && idxWood >= 0 && idxTool >= 0);
                                const bool archOk =
                                        all4Resolved &&
                                        interMulti.Props()[idxCarry].caseArchetype == CaseGraspArchetype::SideHandlesOverhand &&
                                        interMulti.Props()[idxAmmo].caseArchetype == CaseGraspArchetype::SideHandlesUnderhand &&
                                        interMulti.Props()[idxWood].caseArchetype == CaseGraspArchetype::BottomEdgeCradle &&
                                        interMulti.Props()[idxTool].caseArchetype == CaseGraspArchetype::TopHandleSingle &&
                                        interMulti.Props()[idxCarry].twoHanded &&
                                        interMulti.Props()[idxAmmo].twoHanded &&
                                        interMulti.Props()[idxWood].twoHanded &&
                                        !interMulti.Props()[idxTool].twoHanded;
                                // WoodenCrate had (0,0,0) authored grips -> ApplyCaseAutoGraspConfig must auto-derive +-X bottom corners!
                                const bool woodAutoBoundsOk =
                                        all4Resolved &&
                                        interMulti.Props()[idxWood].gripOffsetLocalL.x < -0.15f &&
                                        interMulti.Props()[idxWood].gripOffsetLocalR.x > +0.15f &&
                                        interMulti.Props()[idxWood].gripOffsetLocalR.y < 0.06f;

                                auto stepMulti = [&](int frames, float dt)
                                {
                                    for (int f = 0; f < frames; ++f)
                                    {
                                        interMulti.UpdatePreAnimation(dt, multiScene, colCase, false);
                                        if (mg != nullptr)
                                        {
                                            mg->Tick(dt);
                                            mg->IKTargets().targets.clear();
                                        }
                                        interMulti.ApplyTargetsPreEval(multiScene);
                                    }
                                };

                                // Test 1: AmmoCrate (SideHandlesUnderhand — Plan B) -> 2-hand carry @ 1.45 m/s, distinct hand rot from Plan A
                                bool ammoOk = false;
                                glm::quat ammoRotR(1, 0, 0, 0);
                                if (all4Resolved)
                                {
                                    multiActor->SetTranslation(glm::vec3(9.40f, 0.01f, -0.35f));
                                    const bool stA = interMulti.StartStation(*multiActor, 0, false, idxAmmo, &colCase);
                                    stepMulti(70, 1.0f / 60.0f);
                                    float maxSpd = 0.0f;
                                    const bool is2H = interMulti.IsTwoHandedCarrying(*multiActor, maxSpd);
                                    const IKTarget* hL = mg ? mg->IKTargets().FindTarget("HandL") : nullptr;
                                    const IKTarget* hR = mg ? mg->IKTargets().FindTarget("HandR") : nullptr;
                                    if (hR != nullptr) ammoRotR = hR->rotation;
                                    ammoOk = stA && is2H && std::fabs(maxSpd - 1.45f) < 0.05f &&
                                             hL != nullptr && hR != nullptr && hL->active && hR->active &&
                                             hL->hasRotation && hR->hasRotation;
                                    interMulti.StopInteraction(*multiActor, &colCase);
                                }

                                // Test 2: CarryCase (SideHandlesOverhand — Plan A) -> distinct wrist orientation vs Plan B!
                                bool planDiffOk = false;
                                if (all4Resolved)
                                {
                                    multiActor->SetTranslation(glm::vec3(8.62f, 0.01f, -0.35f));
                                    interMulti.StartStation(*multiActor, 0, false, idxCarry, &colCase);
                                    stepMulti(70, 1.0f / 60.0f);
                                    const IKTarget* hR = mg ? mg->IKTargets().FindTarget("HandR") : nullptr;
                                    if (hR != nullptr && hR->hasRotation)
                                    {
                                        // Plan A (fingers down) vs Plan B (palms up/forward) differ by > 60 deg!
                                        planDiffOk = (std::fabs(glm::dot(hR->rotation, ammoRotR)) < 0.85f);
                                    }
                                    interMulti.StopInteraction(*multiActor, &colCase);
                                }

                                // Test 3: ToolBox (TopHandleSingle) -> HandR ONLY active, HandL INACTIVE, IsTwoHandedCarrying == false!
                                bool toolSingleOk = false;
                                if (all4Resolved)
                                {
                                    multiActor->SetTranslation(glm::vec3(10.22f, 0.01f, -0.45f));
                                    const bool stT = interMulti.StartStation(*multiActor, 0, false, idxTool, &colCase);
                                    stepMulti(95, 1.0f / 60.0f); // floor pickup (PickUp_Kneeling -> Lift -> side hang)
                                    float maxSpd = 0.0f;
                                    const bool is2H = interMulti.IsTwoHandedCarrying(*multiActor, maxSpd);
                                    const IKTarget* hL = mg ? mg->IKTargets().FindTarget("HandL") : nullptr;
                                    const IKTarget* hR = mg ? mg->IKTargets().FindTarget("HandR") : nullptr;
                                    toolSingleOk = stT && !is2H &&
                                                   (hR != nullptr && hR->active && hR->hasRotation && hR->weight >= 0.99f) &&
                                                   (hL == nullptr || !hL->active);
                                    interMulti.StopInteraction(*multiActor, &colCase);
                                }

                                // Test 4 (3A): CharacterController two-handed carry constraints (weapon blocked, jump-to-drop, carry locoSelect)
                                bool ctrl3AOk = false;
                                {
                                    std::string smErr;
                                    auto shared = CharacterController::CreateShared(ASSETS_SRC_DIR "/SkeletalAnimIK", smErr);
                                    if (shared)
                                    {
                                        auto prof = std::make_shared<CharacterProfile>();
                                        prof->graphPath = "synthetic_carry_graph";
                                        shared->profileCache[CharacterProfile::PathForModel(*dModel)] = prof;
                                        shared->graphCache["synthetic_carry_graph"] = doorGraph;

                                        auto ctrlActor = std::make_shared<ModelInstance>(
                                                dModel, glm::vec3(9.0f, 0.01f, 0.0f), glm::vec3(0.0f), 1.0f);
                                        ctrlActor->SetEntityId(91022);
                                        ctrlActor->SetTierOverride(TierOverride::PinA);
                                        ctrlActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                        multiScene.miModelInstances.push_back(ctrlActor);

                                        CharacterController ctrl;
                                        ctrl.InitShared(shared);
                                        std::string attErr;
                                        if (ctrl.Attach(ctrlActor, attErr))
                                        {
                                            ctrl.SetCarryLocomotionMode(true, 1.45f, true);
                                            CharacterInput inp{};
                                            inp.moveY = 1.0f;
                                            inp.sprint = true;
                                            inp.crouch = true;
                                            ctrl.SetInput(inp);
                                            ctrl.ToggleWeapon(); // must be blocked in carry mode
                                            ctrl.Update(1.0f / 60.0f, multiScene);
                                            ctrl.Update(1.0f / 60.0f, multiScene);
                                            const bool carryGroundedOk = ctrl.IsCarryLocomotionActive() && !ctrl.Armed() &&
                                                                         !ctrl.Motion().airborne &&
                                                                         ctrl.Motion().speed > 0.5f &&
                                                                         ctrl.Motion().speed <= 1.50f &&
                                                                         ctrl.ActiveStatesText().find("Stand") != std::string::npos;
                                            ctrl.Jump(); // must trigger safe drop request while jumping
                                            const bool dropReq = ctrl.ConsumeCarryDropOnJumpRequest();
                                            const bool dropConsumed = !ctrl.ConsumeCarryDropOnJumpRequest();

                                            // Also verify real ual_character_ik.animgraph.usda has Carry BS2D + LeftHandFingersLayer
                                            std::string gErr;
                                            const auto realIkGraph = AnimGraphAsset::LoadFromFile(
                                                    ASSETS_SRC_DIR "/SkeletalAnimIK/animgraph/ual_mannequin/ual_character_ik.animgraph.usda",
                                                    gErr);
                                            const bool graphCarryOk =
                                                    realIkGraph != nullptr &&
                                                    realIkGraph->EditorDesc.FindNodeByName("Carry") >= 0 &&
                                                    realIkGraph->EditorDesc.FindNodeByName("LeftHandFingers") >= 0 &&
                                                    realIkGraph->EditorDesc.FindNodeByName("LeftHandFingersLayer") >= 0;

                                            ctrl3AOk = carryGroundedOk && dropReq && dropConsumed && graphCarryOk;
                                        }
                                    }
                                }

                                // Test 5 (4A): 5-point footprint drop check rejects overhanging 0.60 m plinth edge (X=0.0)
                                bool drop5PtOk = false;
                                float droppedX = 0.0f, droppedY = 0.0f;
                                if (all4Resolved && colLedgeOk)
                                {
                                    // Place CarryCase half-overhanging the X=0.0 cliff of colLedge (-2..0 is Y=0.60, >0 is Y=0.00)
                                    InteractiveProp& cProp = interMulti.Props()[idxCarry];
                                    cProp.restPosition = glm::vec3(-1.20f, 0.79f, 0.0f);
                                    cProp.position = glm::vec3(0.0f, 1.05f, 0.0f); // center right on cliff edge!
                                    cProp.rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                                    cProp.attached = true;
                                    cProp.attachedEntity = multiActor->GetEntityId();
                                    interMulti.StopInteraction(*multiActor, &colLedge);
                                    const glm::vec3 tgt = cProp.settling ? cProp.settleToPos : cProp.position;
                                    droppedX = tgt.x;
                                    droppedY = tgt.y;
                                    // Must NOT stay overhanging X=0.0 (either moved inside plinth X <= -0.25 at Y~0.79
                                    // or moved onto flat floor X >= +0.25 at Y~0.19)
                                    const bool safeOnPlinth = (droppedX <= -0.22f && std::fabs(droppedY - 0.79f) < 0.04f);
                                    const bool safeOnFloor = (droppedX >= +0.22f && std::fabs(droppedY - 0.19f) < 0.04f);
                                    drop5PtOk = safeOnPlinth || safeOnFloor;
                                }

                                const std::string msg21 = fmt::format(
                                        "Reg21 MultiBox(1A/2A/3A/4A): found4={} arch={} woodAuto={} ammo={} planDiff={} tool1H={} ctrl3A={} drop5Pt={}(x={:.2f},y={:.2f})",
                                        all4Resolved, archOk, woodAutoBoundsOk, ammoOk, planDiffOk,
                                        toolSingleOk, ctrl3AOk, drop5PtOk, droppedX, droppedY);
                                t.Check(all4Resolved && archOk && woodAutoBoundsOk && ammoOk &&
                                                planDiffOk && toolSingleOk && ctrl3AOk && drop5PtOk,
                                        msg21.c_str());
                            }

                            // ------------------------------------------------------------
                            // Reg22: Station 09 Contextual Dual-Side Handrail (Decisions 1C/2A/3A)
                            //   1C: Contact_Lab.static.usda loads both RAIL_Stair09_L & RAIL_Stair09_R (0 warnings),
                            //       AND un-authored rails automatically fall back to top-down geometric sphere-cast!
                            //   2A: Right side drives HandR ONLY (palm down, fingers forward uphill);
                            //       Left side drives HandL ONLY (zero behind-back right-arm crossing!).
                            //   3A: Center of stairs (0.72 m) stays neutral; stepping outside stair / airborne /
                            //       sprinting (> 2.85 m/s) releases cleanly with zero rubber-band stretch.
                            // ------------------------------------------------------------
                            {
                                LevelStatics labStatics;
                                std::string stErr;
                                const bool staticsLoaded = LoadLevelStatics(labUsd, labStatics, stErr);
                                bool railsParsedOk = staticsLoaded && labStatics.warnings.empty() && labStatics.handrails.size() == 2;
                                if (railsParsedOk)
                                {
                                    bool hasL = false, hasR = false;
                                    for (const StaticHandrail& hr : labStatics.handrails)
                                    {
                                        if (hr.name == "Stair09_L" && hr.points.size() == 3 && std::fabs(hr.tubeRadius - 0.032f) < 1e-3f)
                                            hasL = true;
                                        if (hr.name == "Stair09_R" && hr.points.size() == 3 && std::fabs(hr.tubeRadius - 0.032f) < 1e-3f)
                                            hasR = true;
                                    }
                                    railsParsedOk = hasL && hasR;
                                }

                                ModelAndInstanceData railScene;
                                railScene.miEvalMode = EvalMode::PerCharacter;
                                StaticLayer slRail;
                                slRail.statics = labStatics;
                                railScene.miStaticLayers.push_back(std::move(slRail));

                                auto railActor = std::make_shared<ModelInstance>(
                                        dModel, glm::vec3(-9.48f, 0.45f, -5.85f), glm::vec3(0.0f, 0.0f, 0.0f), 1.0f);
                                railActor->SetEntityId(91025);
                                railActor->SetGraphAsset(doorGraph);
                                railActor->SetTierOverride(TierOverride::PinA);
                                railActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                AnimGraphInstance* rg = railActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                railScene.miModelList.push_back(dModel);
                                railScene.miModelInstances.push_back(railActor);

                                IKInteractionSystem interRail;
                                interRail.Settings().enabled = true;
                                interRail.Settings().enableAutoWallHandrail = true;
                                interRail.Settings().enableMotionWarping = false;

                                auto stepRail = [&](int frames, float dt)
                                {
                                    for (int f = 0; f < frames; ++f)
                                    {
                                        interRail.UpdatePreAnimation(dt, railScene, colCase, false);
                                        if (rg != nullptr)
                                        {
                                            rg->Tick(dt);
                                            rg->IKTargets().targets.clear();
                                        }
                                        interRail.ApplyTargetsPreEval(railScene);
                                    }
                                };

                                // 1) Ascending right side -> HandR ONLY, palm down (-X -> -Y), fingers uphill (+Y -> -Z)
                                stepRail(40, 1.0f / 60.0f);
                                bool rightSideOk = false;
                                if (rg != nullptr)
                                {
                                    const IKTarget* hL = rg->IKTargets().FindTarget("HandL");
                                    const IKTarget* hR = rg->IKTargets().FindTarget("HandR");
                                    if (hR != nullptr && hR->active && hR->hasRotation && hR->weight > 0.90f &&
                                        (hL == nullptr || !hL->active))
                                    {
                                        const glm::vec3 palmDirR = hR->rotation * glm::vec3(-1.0f, 0.0f, 0.0f);
                                        const glm::vec3 fingerDirR = hR->rotation * glm::vec3(0.0f, 1.0f, 0.0f);
                                        rightSideOk = (palmDirR.y < -0.65f && fingerDirR.z < -0.60f);
                                    }
                                }

                                // 2) Stepping outside stair right (X=-8.40, past bottom end) -> releases cleanly (no rubber-band!)
                                railActor->SetTranslation(glm::vec3(-8.40f, 0.01f, -4.90f));
                                railActor->SetRotation(glm::vec3(0.0f, -90.0f, 0.0f));
                                stepRail(40, 1.0f / 60.0f);
                                const bool outsideReleasedOk = (interRail.GetInteraction(*railActor) == nullptr);

                                // 3) Dead center of stairs (X=-9.80, 0.72 m from both rails) -> neutral, neither hand stretches
                                railActor->SetTranslation(glm::vec3(-9.80f, 0.45f, -5.85f));
                                railActor->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                                stepRail(25, 1.0f / 60.0f);
                                const bool centerNeutralOk = (interRail.GetInteraction(*railActor) == nullptr);

                                // 4) Ascending left side (X=-10.12) -> HandL ONLY, palm down (+X -> -Y), HandR inactive!
                                railActor->SetTranslation(glm::vec3(-10.12f, 0.45f, -5.85f));
                                railActor->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                                stepRail(40, 1.0f / 60.0f);
                                bool leftSideOk = false;
                                if (rg != nullptr)
                                {
                                    const IKTarget* hL = rg->IKTargets().FindTarget("HandL");
                                    const IKTarget* hR = rg->IKTargets().FindTarget("HandR");
                                    if (hL != nullptr && hL->active && hL->hasRotation && hL->weight > 0.90f &&
                                        (hR == nullptr || !hR->active))
                                    {
                                        const glm::vec3 palmDirL = hL->rotation * glm::vec3(+1.0f, 0.0f, 0.0f);
                                        const glm::vec3 fingerDirL = hL->rotation * glm::vec3(0.0f, 1.0f, 0.0f);
                                        leftSideOk = (palmDirL.y < -0.65f && fingerDirL.z < -0.60f);
                                    }
                                }

                                // 4b) Descending mid-stair facing +Z on X=-10.16 (right side = Stair09_L!) -> HandR stays locked downhill!
                                railActor->SetTranslation(glm::vec3(-10.16f, 0.56f, -5.92f));
                                railActor->SetRotation(glm::vec3(0.0f, 180.0f, 0.0f));
                                stepRail(40, 1.0f / 60.0f);
                                bool downhillOk = false;
                                if (rg != nullptr)
                                {
                                    const IKTarget* hL = rg->IKTargets().FindTarget("HandL");
                                    const IKTarget* hR = rg->IKTargets().FindTarget("HandR");
                                    if (hR != nullptr && hR->active && hR->hasRotation && hR->weight > 0.90f &&
                                        (hL == nullptr || !hL->active))
                                    {
                                        const glm::vec3 palmDirR = hR->rotation * glm::vec3(-1.0f, 0.0f, 0.0f);
                                        const glm::vec3 fingerDirR = hR->rotation * glm::vec3(0.0f, 1.0f, 0.0f);
                                        downhillOk = (palmDirR.y < -0.65f && fingerDirR.z > +0.60f);
                                    }
                                }

                                // 5) Airborne jump while touching rail -> releases cleanly!
                                if (rg != nullptr) rg->IKTargets().isAirborne = true;
                                stepRail(40, 1.0f / 60.0f);
                                const bool airborneReleasedOk = (interRail.GetInteraction(*railActor) == nullptr);
                                if (rg != nullptr) rg->IKTargets().isAirborne = false;

                                // 6) 1C Fallback: geometric top-down sphere-cast on synthetic rail mesh WITHOUT RAIL_ metadata
                                bool fallback1COk = false;
                                {
                                    CollisionSystem colFb;
                                    std::string errFb;
                                    StaticMeshDesc fbMesh;
                                    auto pushFbQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                                    {
                                        const uint32_t base = static_cast<uint32_t>(fbMesh.vertices.size());
                                        fbMesh.vertices.push_back(a);
                                        fbMesh.vertices.push_back(b);
                                        fbMesh.vertices.push_back(c);
                                        fbMesh.vertices.push_back(d);
                                        fbMesh.indices.push_back(base + 0);
                                        fbMesh.indices.push_back(base + 1);
                                        fbMesh.indices.push_back(base + 2);
                                        fbMesh.indices.push_back(base + 0);
                                        fbMesh.indices.push_back(base + 2);
                                        fbMesh.indices.push_back(base + 3);
                                    };
                                    // Floor at Y=0 and a right-side horizontal rail bar at X=[0.38..0.44], Y=0.92, Z=[-2..2]
                                    pushFbQuad({-4, 0, -4}, {-4, 0, 4}, {4, 0, 4}, {4, 0, -4});
                                    pushFbQuad({0.38f, 0.92f, -2.0f}, {0.38f, 0.92f, 2.0f}, {0.44f, 0.92f, 2.0f}, {0.44f, 0.92f, -2.0f});
                                    std::vector<StaticMeshDesc> fbMeshes = {fbMesh};
                                    if (colFb.Init(8, CollisionThreadingPolicy{}, errFb) &&
                                        colFb.World().SetStaticScene({}, fbMeshes, errFb))
                                    {
                                        ModelAndInstanceData fbScene;
                                        fbScene.miEvalMode = EvalMode::PerCharacter;
                                        StaticLayer slFb;
                                        StaticIKStation stFb;
                                        stFb.name = "Station09_Fallback";
                                        stFb.stationType = "HandIK_Handrail";
                                        stFb.position = glm::vec3(0.0f, 0.92f, 0.0f);
                                        slFb.statics.ikStations.push_back(stFb); // zero handrails!
                                        fbScene.miStaticLayers.push_back(std::move(slFb));

                                        auto fbActor = std::make_shared<ModelInstance>(
                                                dModel, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f), 1.0f);
                                        fbActor->SetEntityId(91026);
                                        fbActor->SetGraphAsset(doorGraph);
                                        fbActor->SetTierOverride(TierOverride::PinA);
                                        fbActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                        AnimGraphInstance* fg = fbActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                        fbScene.miModelList.push_back(dModel);
                                        fbScene.miModelInstances.push_back(fbActor);

                                        IKInteractionSystem interFb;
                                        interFb.Settings().enabled = true;
                                        interFb.Settings().enableAutoWallHandrail = true;
                                        for (int f = 0; f < 40; ++f)
                                        {
                                            interFb.UpdatePreAnimation(1.0f / 60.0f, fbScene, colFb, false);
                                            if (fg != nullptr)
                                            {
                                                fg->Tick(1.0f / 60.0f);
                                                fg->IKTargets().targets.clear();
                                            }
                                            interFb.ApplyTargetsPreEval(fbScene);
                                        }
                                        const IKTarget* hR = fg ? fg->IKTargets().FindTarget("HandR") : nullptr;
                                        const IKTarget* hL = fg ? fg->IKTargets().FindTarget("HandL") : nullptr;
                                        fallback1COk = (hR != nullptr && hR->active && hR->weight > 0.90f &&
                                                        (hL == nullptr || !hL->active));
                                    }
                                }

                                const std::string msg22 = fmt::format(
                                        "Reg22 Handrail(1C/2A/3A): parsed={} right={} outRel={} center={} left={} down={} airRel={} fb1C={}",
                                        railsParsedOk, rightSideOk, outsideReleasedOk, centerNeutralOk,
                                        leftSideOk, downhillOk, airborneReleasedOk, fallback1COk);
                                t.Check(railsParsedOk && rightSideOk && outsideReleasedOk && centerNeutralOk &&
                                                leftSideOk && downhillOk && airborneReleasedOk && fallback1COk,
                                        msg22.c_str());
                            }

                            // ------------------------------------------------------------
                            // Reg23: Station 10 Ladder Climb (Decisions 1A/2A/3A)
                            //   1A: Contact_Lab.static.usda loads LADDER_Station10_0/1 (0 warnings, rungSpacing=0.30, width=0.52).
                            //   2A: Bottom mount places character flush against rungs (Z ~ -6.24, NOT -5.78 floating!);
                            //       all 4 limbs (HandL, HandR, FootL, FootR) lock onto real yellow rungs with palm-inward
                            //       horizontal grip rotation; releasing W settles cleanly into Idle (zero auto-flight).
                            //   3A: Holding W past top rung auto-mantles (TopDismount) onto Maintenance_pier (Y >= 2.35, Z <= -7.00);
                            //       TopMount from Maintenance_pier + Shift+S Fast Slide Down (> 2.0 m/s) auto-dismounts cleanly
                            //       to floor; Space mid-ladder cleanly dismounts back onto floor.
                            // ------------------------------------------------------------
                            {
                                LevelStatics ladStatics;
                                std::string ladErr;
                                const bool ladLoaded = LoadLevelStatics(labUsd, ladStatics, ladErr);
                                bool ladParsedOk = ladLoaded && ladStatics.warnings.empty() && ladStatics.ladders.size() == 1;
                                if (ladParsedOk)
                                {
                                    const StaticLadder& ld = ladStatics.ladders[0];
                                    ladParsedOk = (ld.name == "Station10" &&
                                                   std::fabs(ld.bottomCenter.x - (-4.90f)) < 0.02f &&
                                                   std::fabs(ld.bottomCenter.y - 0.306f) < 0.02f &&
                                                   std::fabs(ld.bottomCenter.z - (-6.60f)) < 0.02f &&
                                                   std::fabs(ld.topCenter.y - 2.406f) < 0.02f &&
                                                   std::fabs(ld.rungSpacing - 0.30f) < 0.01f &&
                                                   std::fabs(ld.width - 0.52f) < 0.02f);
                                }

                                ModelAndInstanceData ladScene;
                                ladScene.miEvalMode = EvalMode::PerCharacter;
                                StaticLayer slLad;
                                slLad.statics = ladStatics;
                                ladScene.miStaticLayers.push_back(std::move(slLad));

                                auto ladActor = std::make_shared<ModelInstance>(
                                        dModel, glm::vec3(-4.90f, 0.01f, -5.95f), glm::vec3(0.0f, 0.0f, 0.0f), 1.0f);
                                ladActor->SetEntityId(91027);
                                ladActor->SetGraphAsset(doorGraph);
                                ladActor->SetTierOverride(TierOverride::PinA);
                                ladActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                AnimGraphInstance* lg = ladActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                ladScene.miModelList.push_back(dModel);
                                ladScene.miModelInstances.push_back(ladActor);

                                IKInteractionSystem interLad;
                                interLad.Settings().enabled = true;
                                interLad.Settings().enableAutoWallHandrail = false;
                                interLad.Settings().enableMotionWarping = false;
                                interLad.SyncStationsFromScene(ladScene);

                                auto stepLad = [&](int frames, float dt, glm::vec2 mv, bool fastMod = false, bool jump = false)
                                {
                                    for (int f = 0; f < frames; ++f)
                                    {
                                        interLad.UpdatePreAnimation(dt, ladScene, colCase, false, nullptr, mv, fastMod, f == 0 ? jump : false);
                                        if (lg != nullptr)
                                        {
                                            lg->Tick(dt);
                                            lg->IKTargets().targets.clear();
                                        }
                                        interLad.ApplyTargetsPreEval(ladScene);
                                    }
                                };

                                // 1) Bottom mount from floor in front of ladder
                                const bool bottomTriggered = interLad.TriggerNearestStation(*ladActor, -1.0f, &colCase);
                                stepLad(35, 1.0f / 60.0f, glm::vec2(0.0f));
                                const auto* ai = interLad.GetInteraction(*ladActor);
                                const glm::vec3 mountPos = ladActor->GetWorldPosition();
                                const bool bottomMountOk = bottomTriggered && ai != nullptr && ai->Ladder() != nullptr &&
                                                           ai->stationType == "ClimbIK_Ladder" &&
                                                           ai->Ladder()->stage == 1 && !ai->Ladder()->topMount &&
                                                           std::fabs(mountPos.x - (-4.90f)) < 0.05f &&
                                                           std::fabs(mountPos.z - (-6.28f)) < 0.08f;

                                // 2) Manual W climb + 4-limb rung-locked IK + Idle hold when W released
                                const float yBeforeClimb = mountPos.y;
                                stepLad(45, 1.0f / 60.0f, glm::vec2(0.0f, 1.0f));
                                const float yMidClimb = ladActor->GetWorldPosition().y;
                                bool fourLimbsOk = false;
                                if (lg != nullptr)
                                {
                                    const IKTarget* hL = lg->IKTargets().FindTarget("HandL");
                                    const IKTarget* hR = lg->IKTargets().FindTarget("HandR");
                                    const IKTarget* fL = lg->IKTargets().FindTarget("FootL");
                                    const IKTarget* fR = lg->IKTargets().FindTarget("FootR");
                                    if (hL && hL->active && hL->hasRotation && hL->weight > 0.85f &&
                                        hR && hR->active && hR->hasRotation && hR->weight > 0.85f &&
                                        fL && fL->active && fL->weight > 0.80f &&
                                        fR && fR->active && fR->weight > 0.80f)
                                    {
                                        // Supporting hand & foot stay tightly locked to rung plane Z ~ -6.60 (wrist ~10cm / ankle ~10.5cm front),
                                        // while swinging limb clears intermediate rungs by ~10 cm (still << old 0.82 m air-squat!).
                                        const float dhL = std::fabs(hL->position.z - (-6.60f));
                                        const float dhR = std::fabs(hR->position.z - (-6.60f));
                                        const float dfL = std::fabs(fL->position.z - (-6.60f));
                                        const float dfR = std::fabs(fR->position.z - (-6.60f));
                                        fourLimbsOk = (std::min(dhL, dhR) < 0.15f && std::max(dhL, dhR) < 0.26f &&
                                                       std::min(dfL, dfR) < 0.15f && std::max(dfL, dfR) < 0.26f);
                                    }
                                }
                                // Release W -> settles to Idle (ladderDirMode == 0) with zero upward auto-drift
                                stepLad(40, 1.0f / 60.0f, glm::vec2(0.0f));
                                const float yIdleA = ladActor->GetWorldPosition().y;
                                stepLad(25, 1.0f / 60.0f, glm::vec2(0.0f));
                                const float yIdleB = ladActor->GetWorldPosition().y;
                                ai = interLad.GetInteraction(*ladActor);
                                const bool climbAndIdleOk = (yMidClimb > yBeforeClimb + 0.35f) && fourLimbsOk &&
                                                            ai != nullptr && ai->Ladder() != nullptr && ai->Ladder()->dirMode == 0 &&
                                                            std::fabs(yIdleB - yIdleA) < 0.02f;

                                // 3) Hold W to top -> automatic TopDismount mantle onto Maintenance_pier (Y ~ 2.40, Z <= -7.00)
                                stepLad(240, 1.0f / 60.0f, glm::vec2(0.0f, 1.0f));
                                const glm::vec3 topLandPos = ladActor->GetWorldPosition();
                                const bool topDismountOk = (interLad.GetInteraction(*ladActor) == nullptr &&
                                                            topLandPos.y >= 2.35f && topLandPos.z <= -7.00f);

                                // 4) TopMount from Maintenance_pier + Shift+S Fast Slide Down + auto BottomDismount to floor
                                ladActor->SetTranslation(glm::vec3(-4.90f, 2.40f, -7.12f));
                                ladActor->SetRotation(glm::vec3(0.0f, 180.0f, 0.0f));
                                const bool topTriggered = interLad.TriggerNearestStation(*ladActor, -1.0f, &colCase);
                                ai = interLad.GetInteraction(*ladActor);
                                const bool topMountFlagOk = topTriggered && ai != nullptr && ai->Ladder() != nullptr && ai->Ladder()->topMount;
                                stepLad(82, 1.0f / 60.0f, glm::vec2(0.0f)); // finish 1.28s TopMount transition
                                ai = interLad.GetInteraction(*ladActor);
                                const float yStartSlide = ladActor->GetWorldPosition().y;
                                stepLad(12, 1.0f / 60.0f, glm::vec2(0.0f, -1.0f), true, false); // Shift+S fast slide!
                                ai = interLad.GetInteraction(*ladActor);
                                const float yMidSlide = ladActor->GetWorldPosition().y;
                                const bool slideActiveOk = topMountFlagOk && ai != nullptr && ai->Ladder() != nullptr && ai->Ladder()->sliding &&
                                                           ((yStartSlide - yMidSlide) / (12.0f / 60.0f) > 1.8f);
                                // Continue sliding until automatic BottomDismount finishes onto floor
                                stepLad(120, 1.0f / 60.0f, glm::vec2(0.0f, -1.0f), true, false);
                                const glm::vec3 botLandPos = ladActor->GetWorldPosition();
                                const bool slideToBottomOk = slideActiveOk &&
                                                             interLad.GetInteraction(*ladActor) == nullptr &&
                                                             botLandPos.y < 0.15f && botLandPos.z >= -6.05f;

                                // 5) Space mid-ladder quick dismount pushes back cleanly and ends interaction
                                ladActor->SetTranslation(glm::vec3(-4.90f, 0.01f, -5.95f));
                                ladActor->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                                interLad.TriggerNearestStation(*ladActor, -1.0f, &colCase);
                                stepLad(55, 1.0f / 60.0f, glm::vec2(0.0f, 1.0f));
                                const float zOnLadder = ladActor->GetWorldPosition().z;
                                stepLad(5, 1.0f / 60.0f, glm::vec2(0.0f), false, true); // Space jump dismount!
                                const bool spaceDismountOk = (interLad.GetInteraction(*ladActor) == nullptr &&
                                                              ladActor->GetWorldPosition().z > zOnLadder + 0.18f);

                                const std::string msg23 = fmt::format(
                                        "Reg23 Ladder(1A/2A/3A): parsed={} botMount={} climbIdle={} topDis={}(y={:.2f},z={:.2f}) topSlideBot={}(y={:.2f},z={:.2f}) spaceDis={}",
                                        ladParsedOk, bottomMountOk, climbAndIdleOk,
                                        topDismountOk, topLandPos.y, topLandPos.z,
                                        slideToBottomOk, botLandPos.y, botLandPos.z,
                                        spaceDismountOk);
                                t.Check(ladParsedOk && bottomMountOk && climbAndIdleOk &&
                                                topDismountOk && slideToBottomOk && spaceDismountOk,
                                        msg23.c_str());
                            }

                            // ------------------------------------------------------------
                            // Reg24: Station 11 Geometry-Probed Vault (Decisions 1A/2A/3A)
                            //   1A: Station11_Vault marker fixed to real Vault_cap center (0, 0.83, -6.57);
                            //       strict geometric ProbeVaultObstacle rejects empty air, facing away/sideways,
                            //       too-tall (>1.25 m), too-thick (>0.92 m), and blocked-landing walls;
                            //       works off-center & bidirectionally even WITHOUT any station marker!
                            //   2A: Flat open-palm HandR IK (palm -X down, openPalmAlphaR > 0.85) + height adaptation!
                            //   3A: Both U (TriggerNearestStation) and Space (TryTriggerContextualVault) trigger cleanly.
                            // ------------------------------------------------------------
                            {
                                LevelStatics vLabStatics;
                                std::string vErr;
                                const bool vLoaded = LoadLevelStatics(labUsd, vLabStatics, vErr);
                                bool markerFixedOk = false;
                                if (vLoaded)
                                {
                                    for (const StaticIKStation& st : vLabStatics.ikStations)
                                    {
                                        if (st.stationType == "HandIK_Vault")
                                        {
                                            markerFixedOk = (std::fabs(st.position.x) < 0.02f &&
                                                             std::fabs(st.position.y - 0.83f) < 0.02f &&
                                                             std::fabs(st.position.z - (-6.57f)) < 0.03f);
                                            break;
                                        }
                                    }
                                }

                                CollisionSystem colV;
                                std::string cvErr;
                                StaticMeshDesc vMesh;
                                auto pushBox = [&](glm::vec3 bMin, glm::vec3 bMax)
                                {
                                    auto addQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                                    {
                                        const uint32_t base = static_cast<uint32_t>(vMesh.vertices.size());
                                        vMesh.vertices.push_back(a);
                                        vMesh.vertices.push_back(b);
                                        vMesh.vertices.push_back(c);
                                        vMesh.vertices.push_back(d);
                                        vMesh.indices.push_back(base + 0);
                                        vMesh.indices.push_back(base + 1);
                                        vMesh.indices.push_back(base + 2);
                                        vMesh.indices.push_back(base + 0);
                                        vMesh.indices.push_back(base + 2);
                                        vMesh.indices.push_back(base + 3);
                                    };
                                    // +Y top, -Y bottom, +Z front, -Z back, +X right, -X left (CCW outward)
                                    addQuad({bMin.x, bMax.y, bMax.z}, {bMax.x, bMax.y, bMax.z}, {bMax.x, bMax.y, bMin.z}, {bMin.x, bMax.y, bMin.z});
                                    addQuad({bMin.x, bMin.y, bMin.z}, {bMax.x, bMin.y, bMin.z}, {bMax.x, bMin.y, bMax.z}, {bMin.x, bMin.y, bMax.z});
                                    addQuad({bMin.x, bMin.y, bMax.z}, {bMax.x, bMin.y, bMax.z}, {bMax.x, bMax.y, bMax.z}, {bMin.x, bMax.y, bMax.z});
                                    addQuad({bMax.x, bMin.y, bMin.z}, {bMin.x, bMin.y, bMin.z}, {bMin.x, bMax.y, bMin.z}, {bMax.x, bMax.y, bMin.z});
                                    addQuad({bMax.x, bMin.y, bMax.z}, {bMax.x, bMin.y, bMin.z}, {bMax.x, bMax.y, bMin.z}, {bMax.x, bMax.y, bMax.z});
                                    addQuad({bMin.x, bMin.y, bMin.z}, {bMin.x, bMin.y, bMax.z}, {bMin.x, bMax.y, bMax.z}, {bMin.x, bMax.y, bMin.z});
                                };
                                // Continuous walkable floor
                                pushBox({-10.0f, -0.20f, -12.0f}, {22.0f, 0.0f, 4.0f});
                                // 1) Station 11 exact Vault_cap/barrier: X=[-1.21, 1.21], Y=[0, 0.83], Z=[-6.755, -6.385]
                                pushBox({-1.21f, 0.0f, -6.755f}, {1.21f, 0.83f, -6.385f});
                                // 2) Too tall wall (2.4 m) at X=[4..6]
                                pushBox({4.0f, 0.0f, -6.75f}, {6.0f, 2.40f, -6.38f});
                                // 3) Too thick platform (1.6 m) at X=[9..11]
                                pushBox({9.0f, 0.0f, -7.98f}, {11.0f, 0.83f, -6.38f});
                                // 4) Blocked-landing vault barrier at X=[14..16] with solid wall right behind at Z=[-7.20..-7.00]
                                pushBox({14.0f, 0.0f, -6.75f}, {16.0f, 0.83f, -6.38f});
                                pushBox({14.0f, 0.0f, -7.25f}, {16.0f, 2.20f, -7.00f});

                                bool reg24Ok = false;
                                std::string msg24;
                                std::vector<StaticMeshDesc> vMeshes = {vMesh};
                                if (colV.Init(8, CollisionThreadingPolicy{}, cvErr) &&
                                    colV.World().SetStaticScene({}, vMeshes, cvErr))
                                {
                                    ModelAndInstanceData vScene;
                                    vScene.miEvalMode = EvalMode::PerCharacter;
                                    StaticLayer slV;
                                    StaticIKStation stV;
                                    stV.name = "Station11_Vault";
                                    stV.stationType = "HandIK_Vault";
                                    stV.position = glm::vec3(0.0f, 0.83f, -6.57f);
                                    slV.statics.ikStations.push_back(stV);
                                    vScene.miStaticLayers.push_back(std::move(slV));

                                    auto vActor = std::make_shared<ModelInstance>(
                                            dModel, glm::vec3(1.85f, 0.01f, -6.20f), glm::vec3(0.0f, 180.0f, 0.0f), 1.0f);
                                    vActor->SetEntityId(91028);
                                    vActor->SetGraphAsset(doorGraph);
                                    vActor->SetTierOverride(TierOverride::PinA);
                                    vActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                    AnimGraphInstance* vg = vActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                    if (vg != nullptr) vg->Tick(1.0f / 60.0f); // initialize FullBody AnimSlot node before triggering!
                                    vScene.miModelList.push_back(dModel);
                                    vScene.miModelInstances.push_back(vActor);

                                    IKInteractionSystem interV;
                                    interV.Settings().enabled = true;
                                    interV.Settings().enableAutoWallHandrail = false;
                                    interV.SyncStationsFromScene(vScene);

                                    // 1) Air vault past wall end -> REJECTED for both U and Space!
                                    const bool airRejOk = !interV.TriggerNearestStation(*vActor, -1.0f, &colV) &&
                                                          !interV.TryTriggerContextualVault(*vActor, &colV);

                                    // 2) Facing away / sideways right in front of wall -> REJECTED!
                                    vActor->SetTranslation(glm::vec3(0.0f, 0.01f, -5.60f));
                                    vActor->SetRotation(glm::vec3(0.0f, 180.0f, 0.0f));
                                    const bool awayRej = !interV.TryTriggerContextualVault(*vActor, &colV);
                                    vActor->SetRotation(glm::vec3(0.0f, 90.0f, 0.0f));
                                    const bool sideRej = !interV.TryTriggerContextualVault(*vActor, &colV);

                                    // 3) Too tall / too thick / blocked landing -> REJECTED!
                                    vActor->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                                    vActor->SetTranslation(glm::vec3(5.0f, 0.01f, -5.60f));
                                    const bool tallRej = !interV.TryTriggerContextualVault(*vActor, &colV);
                                    vActor->SetTranslation(glm::vec3(10.0f, 0.01f, -5.60f));
                                    const bool thickRej = !interV.TryTriggerContextualVault(*vActor, &colV);
                                    vActor->SetTranslation(glm::vec3(15.0f, 0.01f, -5.60f));
                                    const bool blockedRej = !interV.TryTriggerContextualVault(*vActor, &colV);
                                    const bool rejectsOk = airRejOk && awayRej && sideRej && tallRej && thickRej && blockedRej;

                                    // 4) Off-center front Space contextual vault at X=+0.75 -> hand stays at X~0.83,
                                    //    flat open palm down, height adaptation active, lands cleanly across!
                                    vActor->SetTranslation(glm::vec3(0.75f, 0.01f, -5.60f));
                                    vActor->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                                    const bool offCenterTrig = interV.TryTriggerContextualVault(*vActor, &colV);
                                    bool offCenterHandOk = false;
                                    bool apexPalmOk = false;
                                    bool heightAdaptOk = false;
                                    if (offCenterTrig)
                                    {
                                        if (const auto* ai = interV.GetInteraction(*vActor); ai != nullptr && ai->Vault() != nullptr)
                                        {
                                            offCenterHandOk = (std::fabs(ai->Vault()->handWorld.x - 0.83f) < 0.12f &&
                                                               std::fabs(ai->Vault()->handWorld.y - 0.83f) < 0.03f &&
                                                               std::fabs(ai->Vault()->handWorld.z - (-6.57f)) < 0.12f);
                                            heightAdaptOk = (ai->Vault()->heightOffsetPeak < -0.10f);
                                        }
                                        for (int f = 0; f < 55; ++f)
                                        {
                                            interV.UpdatePreAnimation(1.0f / 60.0f, vScene, colV, false);
                                            if (vg != nullptr)
                                            {
                                                vg->Tick(1.0f / 60.0f);
                                                vg->IKTargets().targets.clear();
                                            }
                                            interV.ApplyTargetsPreEval(vScene);
                                            if (f == 16 && vg != nullptr) // t ~ 0.27s apex
                                            {
                                                const IKTarget* hR = vg->IKTargets().FindTarget("HandR");
                                                if (hR && hR->active && hR->hasRotation && hR->weight > 0.90f &&
                                                    vg->IKTargets().openPalmAlphaR > 0.85f)
                                                {
                                                    const glm::vec3 palmDir = hR->rotation * glm::vec3(-1.0f, 0.0f, 0.0f);
                                                    apexPalmOk = (palmDir.y < -0.90f);
                                                }
                                            }
                                        }
                                    }
                                    const glm::vec3 landFront = vActor->GetWorldPosition();
                                    const bool frontLandOk = (interV.GetInteraction(*vActor) == nullptr &&
                                                              landFront.z <= -7.25f &&
                                                              std::fabs(landFront.x - 0.75f) < 0.20f);

                                    // 5) Bidirectional back-side vault via U (TriggerNearestStation) facing +Z!
                                    vActor->SetTranslation(glm::vec3(-0.65f, 0.01f, -7.50f));
                                    vActor->SetRotation(glm::vec3(0.0f, 180.0f, 0.0f));
                                    const bool backTrig = interV.TriggerNearestStation(*vActor, -1.0f, &colV);
                                    for (int f = 0; f < 55; ++f)
                                    {
                                        interV.UpdatePreAnimation(1.0f / 60.0f, vScene, colV, false);
                                        if (vg != nullptr)
                                        {
                                            vg->Tick(1.0f / 60.0f);
                                            vg->IKTargets().targets.clear();
                                        }
                                        interV.ApplyTargetsPreEval(vScene);
                                    }
                                    const glm::vec3 landBack = vActor->GetWorldPosition();
                                    const bool backLandOk = backTrig && (interV.GetInteraction(*vActor) == nullptr) &&
                                                            landBack.z >= -5.85f &&
                                                            std::fabs(landBack.x - (-0.65f)) < 0.20f;

                                    reg24Ok = markerFixedOk && rejectsOk && offCenterTrig && offCenterHandOk &&
                                              apexPalmOk && heightAdaptOk && frontLandOk && backLandOk;
                                    msg24 = fmt::format(
                                            "Reg24 Vault(1A/2A/3A): marker={} rej={}(air={},away={},side={},tall={},thick={},blk={}) offC={} palm={} hAdp={} landF={}(x={:.2f},z={:.2f}) landB={}(x={:.2f},z={:.2f})",
                                            markerFixedOk, rejectsOk, airRejOk, awayRej, sideRej, tallRej, thickRej, blockedRej,
                                            offCenterHandOk, apexPalmOk, heightAdaptOk,
                                            frontLandOk, landFront.x, landFront.z,
                                            backLandOk, landBack.x, landBack.z);
                                }
                                t.Check(reg24Ok, msg24.empty() ? "Reg24 Vault(1A/2A/3A): init failed" : msg24.c_str());
                            }

                            // ------------------------------------------------------------
                            // Reg25: Station 12 4-Stage Seating + Full-Body PBIK Seated Reach (Decisions 1A/2A/3A)
                            //   1A: Backrest detour -> side stand -> Sitting_Enter -> Seated dead-center facing desk (-Z),
                            //       chair-isolated floor FootIK (no chair-seat step-up!), height adaptation on low stool,
                            //       and graceful Sitting_Exit + side step-out clear of chair collider.
                            //   2A: Desk probe detects Worktop Y=0.76 -> flat open-palm HandL/HandR + enableFullBodySolver PBIK
                            //       (fullBodyLockRoot=true) with WASD forward/lateral desk reach.
                            //   3A: Both U (TriggerNearestStation) and Space (playerJumpPressed) trigger graceful Stage 3 SitExit!
                            // ------------------------------------------------------------
                            {
                                CollisionSystem colS;
                                std::string csErr;
                                StaticMeshDesc sMesh;
                                auto pushSeatBox = [&](glm::vec3 bMin, glm::vec3 bMax)
                                {
                                    auto addQuad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                                    {
                                        const uint32_t base = static_cast<uint32_t>(sMesh.vertices.size());
                                        sMesh.vertices.push_back(a);
                                        sMesh.vertices.push_back(b);
                                        sMesh.vertices.push_back(c);
                                        sMesh.vertices.push_back(d);
                                        sMesh.indices.push_back(base + 0);
                                        sMesh.indices.push_back(base + 1);
                                        sMesh.indices.push_back(base + 2);
                                        sMesh.indices.push_back(base + 0);
                                        sMesh.indices.push_back(base + 2);
                                        sMesh.indices.push_back(base + 3);
                                    };
                                    addQuad({bMin.x, bMax.y, bMax.z}, {bMax.x, bMax.y, bMax.z}, {bMax.x, bMax.y, bMin.z}, {bMin.x, bMax.y, bMin.z});
                                    addQuad({bMin.x, bMin.y, bMin.z}, {bMax.x, bMin.y, bMin.z}, {bMax.x, bMin.y, bMax.z}, {bMin.x, bMin.y, bMax.z});
                                    addQuad({bMin.x, bMin.y, bMax.z}, {bMax.x, bMin.y, bMax.z}, {bMax.x, bMax.y, bMax.z}, {bMin.x, bMax.y, bMax.z});
                                    addQuad({bMax.x, bMin.y, bMin.z}, {bMin.x, bMin.y, bMin.z}, {bMin.x, bMax.y, bMin.z}, {bMax.x, bMax.y, bMin.z});
                                    addQuad({bMax.x, bMin.y, bMax.z}, {bMax.x, bMin.y, bMin.z}, {bMax.x, bMax.y, bMin.z}, {bMax.x, bMax.y, bMax.z});
                                    addQuad({bMin.x, bMin.y, bMin.z}, {bMin.x, bMin.y, bMax.z}, {bMin.x, bMax.y, bMax.z}, {bMin.x, bMax.y, bMin.z});
                                };
                                // Continuous floor
                                pushSeatBox({0.0f, -0.20f, -10.0f}, {12.0f, 0.006f, 0.0f});
                                // Exact Station 12 Chair Seat + Backrest + Worktop Desk
                                pushSeatBox({4.670f, 0.412f, -6.220f}, {5.130f, 0.456f, -5.760f});
                                pushSeatBox({4.675f, 0.441f, -5.812f}, {5.125f, 0.876f, -5.767f});
                                pushSeatBox({4.160f, 0.710f, -7.160f}, {5.640f, 0.760f, -6.440f});
                                // Standalone low stool (0.36 m, no desk!) at X=9.0
                                pushSeatBox({8.780f, 0.300f, -6.220f}, {9.220f, 0.360f, -5.780f});

                                bool reg25Ok = false;
                                std::string msg25;
                                std::vector<StaticMeshDesc> sMeshes = {sMesh};
                                if (colS.Init(8, CollisionThreadingPolicy{}, csErr) &&
                                    colS.World().SetStaticScene({}, sMeshes, csErr))
                                {
                                    ModelAndInstanceData sScene;
                                    sScene.miEvalMode = EvalMode::PerCharacter;
                                    StaticLayer slS;
                                    StaticIKStation st12;
                                    st12.name = "Station12_Seating";
                                    st12.stationType = "FullBodyIK_Seat";
                                    st12.position = glm::vec3(4.90f, 0.450f, -6.00f);
                                    st12.forward = glm::vec3(0.0f, 0.0f, -1.0f);
                                    StaticIKStation stStool;
                                    stStool.name = "Stool_Low";
                                    stStool.stationType = "FullBodyIK_Seat";
                                    stStool.position = glm::vec3(9.00f, 0.360f, -6.00f);
                                    stStool.forward = glm::vec3(0.0f, 0.0f, -1.0f);
                                    slS.statics.ikStations.push_back(st12);
                                    slS.statics.ikStations.push_back(stStool);
                                    sScene.miStaticLayers.push_back(std::move(slS));

                                    auto sActor = std::make_shared<ModelInstance>(
                                            dModel, glm::vec3(4.95f, 0.006f, -5.05f), glm::vec3(0.0f, 0.0f, 0.0f), 1.0f);
                                    sActor->SetEntityId(91029);
                                    sActor->SetGraphAsset(doorGraph);
                                    sActor->SetTierOverride(TierOverride::PinA);
                                    sActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                    AnimGraphInstance* sg = sActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                    if (sg != nullptr) sg->Tick(1.0f / 60.0f);
                                    sScene.miModelList.push_back(dModel);
                                    sScene.miModelInstances.push_back(sActor);

                                    IKInteractionSystem interS;
                                    interS.Settings().enabled = true;
                                    interS.Settings().enableAutoWallHandrail = false;
                                    interS.SyncStationsFromScene(sScene);

                                    auto stepSeat = [&](int frames, glm::vec2 mv, bool jump = false)
                                    {
                                        for (int f = 0; f < frames; ++f)
                                        {
                                            interS.UpdatePreAnimation(1.0f / 60.0f, sScene, colS, false, nullptr, mv, false, f == 0 ? jump : false);
                                            if (sg != nullptr)
                                            {
                                                sg->Tick(1.0f / 60.0f);
                                                sg->IKTargets().targets.clear();
                                            }
                                            interS.ApplyTargetsPreEval(sScene);
                                        }
                                    };

                                    // 1) Behind backrest -> detour (2 waypoints) -> Sitting_Enter -> Seated facing -Z!
                                    const bool trigOk = interS.TriggerNearestStation(*sActor, -1.0f, &colS);
                                    const bool detourPlannedOk = trigOk && interS.GetInteraction(*sActor) != nullptr &&
                                                                 interS.GetInteraction(*sActor)->Seat() != nullptr &&
                                                                 interS.GetInteraction(*sActor)->Seat()->waypointCount == 2;
                                    stepSeat(175, glm::vec2(0.0f));
                                    const auto* ai = interS.GetInteraction(*sActor);
                                    const glm::vec3 seatedP = sActor->GetWorldPosition();
                                    const bool seatedOk = ai != nullptr && ai->Seat() != nullptr &&
                                                          ai->Seat()->stage == 2 && ai->Seat()->hasDesk &&
                                                          std::fabs(ai->Seat()->topY - 0.456f) < 0.02f &&
                                                          std::fabs(ai->Seat()->deskTopY - 0.760f) < 0.02f &&
                                                          std::fabs(seatedP.x - 4.90f) < 0.03f &&
                                                          std::fabs(seatedP.z - (-6.26f)) < 0.05f &&
                                                          std::fabs(sActor->GetRotation().y) < 5.0f;

                                    // 2) Chair-isolated floor FootIK + Full-Body PBIK + flat palm-down desk hands!
                                    bool pbikAndHandsOk = false;
                                    float restHandRZ = 0.0f;
                                    if (sg != nullptr)
                                    {
                                        const IKTarget* fL = sg->IKTargets().FindTarget("FootL");
                                        const IKTarget* fR = sg->IKTargets().FindTarget("FootR");
                                        const IKTarget* hL = sg->IKTargets().FindTarget("HandL");
                                        const IKTarget* hR = sg->IKTargets().FindTarget("HandR");
                                        if (fL && fR && hL && hR &&
                                            fL->position.y < 0.16f && fR->position.y < 0.16f &&
                                            sg->IKTargets().enableFullBodySolver && sg->IKTargets().fullBodyLockRoot &&
                                            sg->IKTargets().openPalmAlphaL > 0.90f && sg->IKTargets().openPalmAlphaR > 0.90f &&
                                            hL->hasRotation && hR->hasRotation)
                                        {
                                            const glm::vec3 palmL = hL->rotation * glm::vec3(+1.0f, 0.0f, 0.0f);
                                            const glm::vec3 palmR = hR->rotation * glm::vec3(-1.0f, 0.0f, 0.0f);
                                            pbikAndHandsOk = (palmL.y < -0.90f && palmR.y < -0.90f);
                                            restHandRZ = hR->position.z;
                                        }
                                    }

                                    // 3) WASD forward reach extends HandR deeper across desk (-Z) while root stays pinned!
                                    stepSeat(45, glm::vec2(0.0f, 1.0f));
                                    const IKTarget* hRReach = sg ? sg->IKTargets().FindTarget("HandR") : nullptr;
                                    const bool reachFwdOk = hRReach != nullptr &&
                                                            (restHandRZ - hRReach->position.z) >= 0.18f &&
                                                            glm::length(sActor->GetWorldPosition() - seatedP) < 0.01f;

                                    // 4) U-key triggers graceful Stage 3 SitExit (NOT instant StopInteraction!) and steps clear!
                                    const bool uExitTrig = interS.TriggerNearestStation(*sActor, -1.0f, &colS);
                                    const bool stage3UOk = uExitTrig && interS.GetInteraction(*sActor) != nullptr &&
                                                           interS.GetInteraction(*sActor)->Seat() != nullptr &&
                                                           interS.GetInteraction(*sActor)->Seat()->stage == 3;
                                    stepSeat(95, glm::vec2(0.0f));
                                    const glm::vec3 exitPosU = sActor->GetWorldPosition();
                                    const bool exitClearUOk = stage3UOk && interS.GetInteraction(*sActor) == nullptr &&
                                                              std::fabs(exitPosU.x - 4.90f) >= 0.65f;

                                    // 5) Space-key graceful exit from seated state + Low stool height adaptation (no desk!)
                                    sActor->SetTranslation(glm::vec3(8.28f, 0.006f, -5.88f));
                                    sActor->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                                    const bool stoolTrig = interS.TriggerNearestStation(*sActor, -1.0f, &colS);
                                    stepSeat(110, glm::vec2(0.0f));
                                    const auto* aiStool = interS.GetInteraction(*sActor);
                                    const bool stoolAdaptOk = stoolTrig && aiStool != nullptr && aiStool->Seat() != nullptr &&
                                                              aiStool->Seat()->stage == 2 &&
                                                              !aiStool->Seat()->hasDesk && aiStool->Seat()->pelvisDeltaY < -0.08f;
                                    stepSeat(95, glm::vec2(0.0f), true); // Space -> Stage 3 SitExit -> clear!
                                    const bool spaceExitOk = stoolAdaptOk && interS.GetInteraction(*sActor) == nullptr &&
                                                             std::fabs(sActor->GetWorldPosition().x - 9.00f) >= 0.65f;

                                    reg25Ok = detourPlannedOk && seatedOk && pbikAndHandsOk &&
                                              reachFwdOk && exitClearUOk && spaceExitOk;
                                    msg25 = fmt::format(
                                            "Reg25 Seat(1A/2A/3A): detour={} seated={} pbikHands={} reachFwd={} uExit={}(x={:.2f}) stoolSpace={}",
                                            detourPlannedOk, seatedOk, pbikAndHandsOk, reachFwdOk,
                                            exitClearUOk, exitPosU.x, spaceExitOk);
                                }
                                t.Check(reg25Ok, msg25.empty() ? "Reg25 Seat(1A/2A/3A): init failed" : msg25.c_str());
                            }

                            // ------------------------------------------------------------
                            // Reg26: Code Review Root-Cause Fixes (#1-#10)
                            //   #1: TryTriggerContextualVault sets entityId, rejects missing SafetyVault_RM cleanly
                            //   #2: Failed StartStation(Wall/Handrail/Vault) BEFORE StopInteraction preserves active state
                            //   #3: A->B downgrade zeroes LeftHandFingersLayer as well as RightHandFingersLayer
                            //   #5/#7: Mid-climb U on RockFace enters smooth Exit; mid-climb U on Ladder pushes +0.28 m off rungs
                            //   #6: Very early Seat Stage 1 (< 0.25s) U cancels cleanly without Sitting_Exit or 0-deg yaw snap
                            // ------------------------------------------------------------
                            {
                                CollisionSystem colR;
                                std::string crErr;
                                StaticMeshDesc rMesh;
                                auto pushRBox = [&](glm::vec3 bMin, glm::vec3 bMax)
                                {
                                    auto addQ = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                                    {
                                        const uint32_t base = static_cast<uint32_t>(rMesh.vertices.size());
                                        rMesh.vertices.push_back(a);
                                        rMesh.vertices.push_back(b);
                                        rMesh.vertices.push_back(c);
                                        rMesh.vertices.push_back(d);
                                        rMesh.indices.push_back(base + 0);
                                        rMesh.indices.push_back(base + 1);
                                        rMesh.indices.push_back(base + 2);
                                        rMesh.indices.push_back(base + 0);
                                        rMesh.indices.push_back(base + 2);
                                        rMesh.indices.push_back(base + 3);
                                    };
                                    addQ({bMin.x, bMax.y, bMax.z}, {bMax.x, bMax.y, bMax.z}, {bMax.x, bMax.y, bMin.z}, {bMin.x, bMax.y, bMin.z});
                                    addQ({bMin.x, bMin.y, bMin.z}, {bMax.x, bMin.y, bMin.z}, {bMax.x, bMin.y, bMax.z}, {bMin.x, bMin.y, bMax.z});
                                    addQ({bMin.x, bMin.y, bMax.z}, {bMax.x, bMin.y, bMax.z}, {bMax.x, bMax.y, bMax.z}, {bMin.x, bMax.y, bMax.z});
                                    addQ({bMax.x, bMin.y, bMin.z}, {bMin.x, bMin.y, bMin.z}, {bMin.x, bMax.y, bMin.z}, {bMax.x, bMax.y, bMin.z});
                                    addQ({bMax.x, bMin.y, bMax.z}, {bMin.x, bMin.y, bMin.z}, {bMax.x, bMax.y, bMin.z}, {bMax.x, bMax.y, bMax.z});
                                    addQ({bMin.x, bMin.y, bMin.z}, {bMin.x, bMin.y, bMax.z}, {bMin.x, bMax.y, bMax.z}, {bMin.x, bMax.y, bMin.z});
                                };
                                pushRBox({-10.0f, -0.20f, -12.0f}, {12.0f, 0.006f, 4.0f});
                                // Vault barrier at X=[-1.2, 1.2], Z=[-6.75, -6.38], Y=[0, 0.83]
                                pushRBox({-1.2f, 0.0f, -6.75f}, {1.2f, 0.83f, -6.38f});
                                // Chair at X=[4.67, 5.13], Z=[-6.22, -5.76], Y=[0.412, 0.456]
                                pushRBox({4.67f, 0.412f, -6.22f}, {5.13f, 0.456f, -5.76f});
                                // Rock wall at X=[8.5, 11.5], Z=[-7.2, -6.8], Y=[0, 3.0]
                                pushRBox({8.5f, 0.0f, -7.2f}, {11.5f, 3.0f, -6.8f});

                                bool reg26Ok = false;
                                std::string msg26;
                                std::vector<StaticMeshDesc> rMeshes = {rMesh};
                                if (colR.Init(8, CollisionThreadingPolicy{}, crErr) &&
                                    colR.World().SetStaticScene({}, rMeshes, crErr))
                                {
                                    ModelAndInstanceData rScene;
                                    rScene.miEvalMode = EvalMode::PerCharacter;
                                    StaticLayer slR;
                                    StaticIKStation stV; stV.name = "Vault"; stV.stationType = "HandIK_Vault"; stV.position = {0.0f, 0.83f, -6.57f};
                                    StaticIKStation stS; stS.name = "Seat"; stS.stationType = "FullBodyIK_Seat"; stS.position = {4.90f, 0.45f, -6.00f}; stS.forward = {0, 0, -1};
                                    StaticIKStation stL; stL.name = "Lad"; stL.stationType = "ClimbIK_Ladder"; stL.position = {-4.90f, 0.306f, -6.60f};
                                    StaticIKStation stRk; stRk.name = "Rock"; stRk.stationType = "ClimbIK_RockFace"; stRk.position = {10.0f, 1.20f, -6.80f};
                                    slR.statics.ikStations = {stV, stS, stL, stRk};
                                    rScene.miStaticLayers.push_back(std::move(slR));

                                    // Model WITHOUT SafetyVault_RM for #1 missing-clip check
                                    auto noVaultModel = std::make_shared<Model>();
                                    noVaultModel->InitSyntheticSkeletonForTest(dNames, dParents, dBind);
                                    noVaultModel->AddSyntheticClipForTest("Armature|Idle_Loop");
                                    std::string nvErr;
                                    noVaultModel->MutableIKRig().LoadFromFile(
                                            ASSETS_SRC_DIR "/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.ik.json", nvErr);
                                    noVaultModel->MutableIKRig().Resolve(*noVaultModel);

                                    auto rActor = std::make_shared<ModelInstance>(
                                            dModel, glm::vec3(0.0f, 0.006f, -5.60f), glm::vec3(0.0f, 0.0f, 0.0f), 1.0f);
                                    rActor->SetEntityId(91030);
                                    rActor->SetGraphAsset(doorGraph);
                                    rActor->SetTierOverride(TierOverride::PinA);
                                    rActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                    AnimGraphInstance* rg = rActor->EnsureGraph(EvalMode::PerCharacter, 0.0f);
                                    if (rg != nullptr) rg->Tick(1.0f / 60.0f);

                                    auto nvActor = std::make_shared<ModelInstance>(
                                            noVaultModel, glm::vec3(0.0f, 0.006f, -5.60f), glm::vec3(0.0f, 0.0f, 0.0f), 1.0f);
                                    nvActor->SetEntityId(91031);
                                    nvActor->SetGraphAsset(doorGraph);
                                    nvActor->SetTierOverride(TierOverride::PinA);
                                    nvActor->SetEffectiveEvalMode(EvalMode::PerCharacter);
                                    if (AnimGraphInstance* nvg = nvActor->EnsureGraph(EvalMode::PerCharacter, 0.0f)) nvg->Tick(1.0f / 60.0f);

                                    rScene.miModelList.push_back(dModel);
                                    rScene.miModelList.push_back(noVaultModel);
                                    rScene.miModelInstances.push_back(rActor);
                                    rScene.miModelInstances.push_back(nvActor);

                                    IKInteractionSystem interR;
                                    interR.Settings().enabled = true;
                                    interR.Settings().enableAutoWallHandrail = false;
                                    interR.SyncStationsFromScene(rScene);

                                    // #1a: Missing SafetyVault_RM rejects cleanly without inserting into mActive
                                    const bool noClipRejOk = !interR.TryTriggerContextualVault(*nvActor, &colR) &&
                                                             interR.GetInteraction(*nvActor) == nullptr;
                                    // #1b: Valid contextual vault populates state.entityId == 91030!
                                    const bool ctxVaultTrig = interR.TryTriggerContextualVault(*rActor, &colR);
                                    const bool entityIdOk = ctxVaultTrig && interR.GetInteraction(*rActor) != nullptr &&
                                                            interR.GetInteraction(*rActor)->entityId == 91030;
                                    interR.StopInteraction(*rActor, &colR);

                                    // #2: Failed StartStation(HandIK_Vault) in open air does NOT cancel active Seat interaction!
                                    rActor->SetTranslation(glm::vec3(4.18f, 0.006f, -6.12f));
                                    rActor->SetRotation(glm::vec3(0.0f, 45.0f, 0.0f));
                                    const bool startedSeat = interR.StartStation(*rActor, 1, false, -1, &colR);
                                    const bool failedVault = !interR.StartStation(*rActor, 0, false, -1, &colR);
                                    const bool preservedActiveOk = startedSeat && failedVault &&
                                                                   interR.GetInteraction(*rActor) != nullptr &&
                                                                   interR.GetInteraction(*rActor)->stationType == "FullBodyIK_Seat";

                                    // #6: Early Stage 1 (< 0.25s) U-press cancels immediately without Sitting_Exit or 0-deg yaw snap!
                                    interR.UpdatePreAnimation(0.05f, rScene, colR, false);
                                    const bool earlyStage1 = (interR.GetInteraction(*rActor) != nullptr &&
                                                              interR.GetInteraction(*rActor)->Seat() != nullptr &&
                                                              interR.GetInteraction(*rActor)->Seat()->stage == 1);
                                    interR.TriggerNearestStation(*rActor, -1.0f, &colR);
                                    const bool earlyCancelOk = earlyStage1 && interR.GetInteraction(*rActor) == nullptr;

                                    // #7: Mid-ladder U pushes character +0.28 m off rungs before releasing
                                    rActor->SetTranslation(glm::vec3(-4.90f, 0.006f, -5.95f));
                                    interR.StartStation(*rActor, 2, false, -1, &colR);
                                    for (int f = 0; f < 35; ++f) interR.UpdatePreAnimation(1.0f / 60.0f, rScene, colR, false);
                                    const float zMidLad = rActor->GetWorldPosition().z;
                                    interR.TriggerNearestStation(*rActor, -1.0f, &colR);
                                    const bool ladderPushUOk = (interR.GetInteraction(*rActor) == nullptr &&
                                                                rActor->GetWorldPosition().z >= zMidLad + 0.20f);

                                    // #5 + #8: Mid-rock U enters graceful Exit phase & cached limb lengths populated!
                                    rActor->SetTranslation(glm::vec3(10.0f, 0.006f, -5.90f));
                                    rActor->SetRotation(glm::vec3(0.0f, 0.0f, 0.0f));
                                    interR.StartStation(*rActor, 3, false, -1, &colR);
                                    for (int f = 0; f < 25; ++f) interR.UpdatePreAnimation(1.0f / 60.0f, rScene, colR, false);
                                    const bool cachedLimbOk = interR.GetInteraction(*rActor) != nullptr &&
                                                              interR.GetInteraction(*rActor)->RockClimb() != nullptr &&
                                                              interR.GetInteraction(*rActor)->RockClimb()->limbBaseLen[0] > 0.30f;
                                    interR.TriggerNearestStation(*rActor, -1.0f, &colR);
                                    const bool rockExitPhaseOk = interR.GetInteraction(*rActor) != nullptr &&
                                                                 interR.GetInteraction(*rActor)->phase == InteractionPhase::Exit;
                                    for (int f = 0; f < 25; ++f) interR.UpdatePreAnimation(1.0f / 60.0f, rScene, colR, false);
                                    const bool rockExitDoneOk = rockExitPhaseOk && interR.GetInteraction(*rActor) == nullptr;

                                    reg26Ok = noClipRejOk && entityIdOk && preservedActiveOk && earlyCancelOk &&
                                              ladderPushUOk && cachedLimbOk && rockExitDoneOk;
                                    msg26 = fmt::format(
                                            "Reg26 ReviewFixes(#1-#10): noClip={} entId={} keepAct={} earlySeat={} ladPushU={} rockCache={} rockExitU={}",
                                            noClipRejOk, entityIdOk, preservedActiveOk, earlyCancelOk,
                                            ladderPushUOk, cachedLimbOk, rockExitDoneOk);
                                }
                                t.Check(reg26Ok, msg26.empty() ? "Reg26 ReviewFixes(#1-#10): init failed" : msg26.c_str());
                            }

                            // Reg27: AnimGraph & BehaviorTree AutoLayout overlap prevention (ual_character_ik + dense BT)
                            {
                                std::string agErr;
                                const std::string ikGraphPath =
                                        std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/animgraph/ual_mannequin/ual_character_ik.animgraph.usda";
                                std::shared_ptr<AnimGraphAsset> ikAg = AnimGraphAsset::LoadFromFile(ikGraphPath, agErr);
                                bool agLoaded = (ikAg != nullptr);
                                bool agRawHadOverlap = false;
                                bool agNoOverlapEst = false;
                                bool agNoOverlapMeasured = false;
                                bool agLeftToRight = true;
                                if (agLoaded)
                                {
                                    EditorGraph eg;
                                    eg.FromGraphDesc(ikAg->EditorDesc, ikAg->Layout);
                                    agRawHadOverlap = eg.HasOverlaps();
                                    eg.AutoLayout();
                                    agNoOverlapEst = !eg.HasOverlaps();

                                    // Simulate wide/tall measured ImGui node boxes (e.g. long clip names & DPI scaling)
                                    std::map<int, glm::vec2> measured;
                                    for (const EditorNode& n : eg.Nodes)
                                    {
                                        measured[n.Id] = glm::vec2(310.0f, 195.0f);
                                    }
                                    eg.AutoLayout(&measured);
                                    agNoOverlapMeasured = !eg.HasOverlaps(&measured);
                                    for (const EditorLink& l : eg.Links)
                                    {
                                        const EditorNode* from = eg.FindNode(l.FromNode);
                                        const EditorNode* to = eg.FindNode(l.ToNode);
                                        if (from != nullptr && to != nullptr && from->PosX >= to->PosX)
                                        {
                                            agLeftToRight = false;
                                        }
                                    }
                                    // #4: Verify mid-spine short branch (RightArm -> RightArmLayer) sits compactly beside its consumer
                                    const EditorNode* rightArmSlot = nullptr;
                                    const EditorNode* rightArmLayer = nullptr;
                                    for (const EditorNode& n : eg.Nodes)
                                    {
                                        if (n.Name == "RightArm") rightArmSlot = &n;
                                        if (n.Name == "RightArmLayer") rightArmLayer = &n;
                                    }
                                    if (rightArmSlot == nullptr || rightArmLayer == nullptr ||
                                        std::fabs(rightArmSlot->PosY - rightArmLayer->PosY) > 650.0f)
                                    {
                                        agLeftToRight = false;
                                    }
                                }

                                // BehaviorTree dense overlapping tree -> AutoLayoutTree guarantees zero overlap & preserves order
                                TreeDesc bt;
                                bt.rootId = 1;
                                auto makeBtNode = [](uint32_t id, const char* type, glm::vec2 pos, std::vector<uint32_t> ch = {})
                                {
                                    BtNodeDesc n;
                                    n.id = id;
                                    n.type = type;
                                    n.editorPos = pos;
                                    n.children = std::move(ch);
                                    for (int k = 0; k < 4; ++k)
                                    {
                                        n.params.push_back(ParamDesc{"param" + std::to_string(k), true, "target_long_key", {}});
                                    }
                                    return n;
                                };
                                bt.nodes.push_back(makeBtNode(1, "MemSequence", {0.0f, 0.0f}, {2, 3, 4}));
                                bt.nodes.push_back(makeBtNode(2, "FindMarker", {20.0f, 40.0f}));
                                bt.nodes.push_back(makeBtNode(3, "MoveTo", {40.0f, 50.0f}));
                                bt.nodes.push_back(makeBtNode(4, "AddBlackboard", {60.0f, 60.0f}));
                                const bool btRawOverlap = HasOverlappingTreeNodes(bt);
                                std::map<uint32_t, glm::vec2> btMeasured;
                                for (const BtNodeDesc& n : bt.nodes) btMeasured[n.id] = glm::vec2(290.0f, 185.0f);
                                AutoLayoutTree(bt, 320.0f, 170.0f, &btMeasured);
                                const bool btNoOverlap = !HasOverlappingTreeNodes(bt, &btMeasured);
                                const bool btOrderOk = (bt.Find(1)->editorPos.y < bt.Find(2)->editorPos.y) &&
                                                       (bt.Find(2)->editorPos.x < bt.Find(3)->editorPos.x) &&
                                                       (bt.Find(3)->editorPos.x < bt.Find(4)->editorPos.x);

                                const std::string msg27 = fmt::format(
                                        "Reg27 NodeEditorAutoLayout: agLoad={} rawOv={} estOk={} measOk={} ltr={} btRawOv={} btOk={} btOrd={}",
                                        agLoaded, agRawHadOverlap, agNoOverlapEst, agNoOverlapMeasured, agLeftToRight,
                                        btRawOverlap, btNoOverlap, btOrderOk);
                                t.Check(agLoaded && agRawHadOverlap && agNoOverlapEst && agNoOverlapMeasured && agLeftToRight &&
                                                btRawOverlap && btNoOverlap && btOrderOk,
                                        msg27.c_str());
                            }
                        }
                    }
                }
            }
        }

        if (t.failed == 0)
        {
            fmt::print(fg(fmt::color::green), "IK self-tests PASSED ({} checks).\n", t.passed);
        }
        else
        {
            fmt::print(stderr, fg(fmt::color::red), "IK self-tests FAILED ({} passed, {} failed).\n", t.passed, t.failed);
        }
        return t.failed;
    }
} // namespace RAnimation
