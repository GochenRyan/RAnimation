#include <IK/IKSelfTest.h>

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include <fmt/base.h>
#include <fmt/color.h>
#include <glm/gtc/constants.hpp>

#include <AnimGraph/AnimGraphAsset.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimGraphUsdIo.h>
#include <AnimGraph/AnimNode.h>
#include <AnimGraph/ExecPlan.h>
#include <AnimGraph/GraphDesc.h>
#include <AnimGraph/GraphRunner.h>
#include <AnimGraph/MontagePlayback.h>
#include <IK/HandReach.h>
#include <IK/IKInteractionSystem.h>
#include <IK/IKMath.h>
#include <IK/IKRigAsset.h>
#include <IK/IKSolvers.h>
#include <IK/IKTypes.h>
#include <IK/MotionWarping.h>
#include <Model/AnimClip.h>
#include <Model/Model.h>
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

            // 10f) Real 3D prop assets & contact_lab.level.usda PropConfig round-trip (Decisions 1A/2A/3A/4B + Iter3 GazeTarget)
            {
                const std::string levelPath = std::string(ASSETS_SRC_DIR) + "/SkeletalAnimIK/level/contact_lab.level.usda";
                if (std::filesystem::exists(levelPath))
                {
                    ImportedScene imp;
                    const bool ok = ImportSceneFromUsd(levelPath, imp);
                    int propCount = 0;
                    bool foundCup = false, foundLeaf = false, foundLever = false, foundCase = false, foundGaze = false;
                    EntityId leafId = kInvalidEntityId;
                    EntityId leverParent = kInvalidEntityId;
                    for (const ImportedSceneInstance& inst : imp.instances)
                    {
                        if (!inst.prop) continue;
                        ++propCount;
                        if (inst.prop->kind == "Cup") foundCup = std::filesystem::exists(inst.assetPath);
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
                        if (inst.prop->kind == "GazeTarget") foundGaze = std::filesystem::exists(inst.assetPath);
                    }
                    t.Check(ok && propCount == 5 && foundCup && foundLeaf && foundLever && foundCase && foundGaze &&
                                    leafId != kInvalidEntityId && leverParent == leafId,
                            "Iter3 Props: contact_lab.level.usda imports all 5 real prop USDAs (incl. GazeTarget) with DoorLever->DoorLeaf link");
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
