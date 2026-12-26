#include <Tools/GhostReplaySelfTest.h>

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include <fmt/base.h>
#include <fmt/color.h>
#include <glm/gtc/matrix_transform.hpp>

#include <Model/Model.h>
#include <Tools/GhostReplaySystem.h>

namespace RAnimation
{
    int RunGhostReplaySelfTests()
    {
        int passed = 0;
        int failed = 0;
        auto check = [&](bool cond, const char* name)
        {
            if (cond)
            {
                ++passed;
            }
            else
            {
                ++failed;
                fmt::print(stderr, fg(fmt::color::red), "  [FAIL] GhostReplay: {}\n", name);
            }
        };

        const std::filesystem::path tmpDir = std::filesystem::temp_directory_path() / "ranimation_ghost_selftest";
        std::filesystem::create_directories(tmpDir);

        // 1. ReplayClip JSON RLE round-trip
        {
            ReplayClip clip{};
            clip.name = "unit_test_walk";
            clip.scenePath = "Assets/SkeletalAnimIK/level/Contact_Lab.level.usda";
            clip.entityId = 7;
            clip.fixedDt = 1.0f / 60.0f;
            clip.totalFrames = 90;
            clip.startState.hasStartState = true;
            clip.startState.position = glm::vec3(3.5f, 0.25f, -4.0f);
            clip.startState.yawDeg = 135.0f;
            clip.startState.weaponArmed = true;

            clip.frames.resize(90);
            for (int f = 0; f < 45; ++f)
            {
                clip.frames[static_cast<size_t>(f)].input.moveY = 1.0f;
                clip.frames[static_cast<size_t>(f)].input.run = true;
                clip.frames[static_cast<size_t>(f)].rawMove = glm::vec2(0.0f, 1.0f);
            }
            for (int f = 45; f < 90; ++f)
            {
                clip.frames[static_cast<size_t>(f)].input.moveX = -0.5f;
                clip.frames[static_cast<size_t>(f)].input.hasTargetYaw = true;
                clip.frames[static_cast<size_t>(f)].input.targetYawDeg = 90.0f;
                clip.frames[static_cast<size_t>(f)].rawMove = glm::vec2(-0.5f, 0.0f);
            }
            clip.commands.push_back({30, ReplayCommandKind::Jump, ""});
            clip.commands.push_back({50, ReplayCommandKind::StationInteract, ""});
            clip.commands.push_back({70, ReplayCommandKind::Action, "punch"});
            clip.cameras.push_back({"side_cam", glm::vec3(6.0f, 1.5f, -4.0f), 180.0f, -8.0f, 52.0f, -1});
            clip.assertions.maxPosJumpCm = 20.0f;
            clip.assertions.maxRotJumpDeg = 30.0f;

            const std::string jsonPath = (tmpDir / "unit_test_walk.replay.json").string();
            std::string err;
            check(GhostReplaySystem::SaveReplayJson(jsonPath, clip, err), "SaveReplayJson succeeds");

            ReplayClip loaded{};
            check(GhostReplaySystem::LoadReplayJson(jsonPath, loaded, err), "LoadReplayJson succeeds");
            check(loaded.name == clip.name, "Replay name preserved");
            check(loaded.entityId == 7, "Replay entityId preserved");
            check(loaded.totalFrames == 90 && loaded.frames.size() == 90, "Replay frame count preserved");
            check(loaded.startState.hasStartState &&
                  glm::length(loaded.startState.position - clip.startState.position) < 1e-4f &&
                  std::abs(loaded.startState.yawDeg - 135.0f) < 1e-3f &&
                  loaded.startState.weaponArmed,
                  "StartState preserved");
            check(std::abs(loaded.frames[10].input.moveY - 1.0f) < 1e-4f && loaded.frames[10].input.run,
                  "RLE span 0..44 unpacked");
            check(std::abs(loaded.frames[60].input.moveX + 0.5f) < 1e-4f &&
                  loaded.frames[60].input.hasTargetYaw &&
                  std::abs(loaded.frames[60].input.targetYawDeg - 90.0f) < 1e-3f,
                  "RLE span 45..89 unpacked");
            check(loaded.commands.size() == 3 &&
                  loaded.commands[1].frame == 50 &&
                  loaded.commands[1].type == ReplayCommandKind::StationInteract &&
                  loaded.commands[2].montage == "punch",
                  "Commands preserved");
            check(loaded.cameras.size() == 1 && loaded.cameras[0].name == "side_cam", "Camera presets preserved");
            check(std::abs(loaded.assertions.maxPosJumpCm - 20.0f) < 1e-3f &&
                  std::abs(loaded.assertions.maxRotJumpDeg - 30.0f) < 1e-3f,
                  "Assertions preserved");

            // 2. ReplayBrain frame-indexed dispatch
            ReplayBrain brain(&loaded);
            DecisionContext dummyCtx{};
            AgentIntent intent{};
            bool sawJump30 = false;
            bool sawStation50 = false;
            for (int f = 0; f < 60; ++f)
            {
                brain.Tick(dummyCtx, intent);
                if (f == 30 && !intent.commands.empty() && intent.commands[0].type == CommandType::Jump)
                {
                    sawJump30 = true;
                }
                if (f == 50 && brain.ConsumeStationInteract())
                {
                    sawStation50 = true;
                }
            }
            check(sawJump30, "ReplayBrain dispatches Jump on exact frame 30");
            check(sawStation50, "ReplayBrain dispatches StationInteract on exact frame 50");
        }

        // 3. PoseTrack binary round-trip + Ghost interval selection + Jump/A-B quantitative analysis
        {
            PoseTrack base{};
            base.fixedDt = 1.0f / 60.0f;
            base.boneNames = {"pelvis", "foot_l", "foot_r", "hand_l", "hand_r"};
            const int N = 30;
            base.frames.resize(N);
            for (int f = 0; f < N; ++f)
            {
                PoseFrameSnapshot& s = base.frames[static_cast<size_t>(f)];
                s.frameIndex = f;
                s.timeSec = f * base.fixedDt;
                s.rootPosition = glm::vec3(0.0f, 0.0f, -0.05f * f); // 5 cm/frame = 1.45 m total
                s.rootYawDeg = 0.0f;
                s.stateName = f < 15 ? "Stand" : "Walk";
                s.skinMatrices.assign(5, glm::translate(glm::mat4(1.0f), s.rootPosition));
                s.boneWorldPos = {
                        s.rootPosition + glm::vec3(0.0f, 0.95f, 0.0f),
                        s.rootPosition + glm::vec3(-0.15f, 0.05f, 0.0f),
                        s.rootPosition + glm::vec3(0.15f, 0.05f, 0.0f),
                        s.rootPosition + glm::vec3(-0.35f, 1.20f, 0.0f),
                        s.rootPosition + glm::vec3(0.35f, 1.20f, 0.0f),
                };
                s.boneWorldRot.assign(5, glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
            }

            const std::string binPath = (tmpDir / "unit_test_walk.poses.bin").string();
            std::string err;
            check(GhostReplaySystem::SavePosesBin(binPath, base, err), "SavePosesBin succeeds");

            PoseTrack loadedPoses{};
            check(GhostReplaySystem::LoadPosesBin(binPath, loadedPoses, err), "LoadPosesBin succeeds");
            check(loadedPoses.FrameCount() == N && loadedPoses.boneNames.size() == 5, "PosesBin dimensions preserved");
            check(loadedPoses.frames[15].stateName == "Walk" &&
                  glm::length(loadedPoses.frames[20].boneWorldPos[4] - base.frames[20].boneWorldPos[4]) < 1e-5f,
                  "PosesBin frame data preserved");

            // Ghost sampling modes
            const auto byF = GhostReplaySystem::SelectGhostIndices(loadedPoses, 0, 29, GhostSampleMode::ByFrames, 10, 5, 0.1f, 0.25f);
            check(!byF.empty() && byF.front() == 0 && byF.back() == 29 && byF.size() <= 10, "SelectGhostIndices ByFrames");
            const auto byS = GhostReplaySystem::SelectGhostIndices(loadedPoses, 0, 29, GhostSampleMode::BySeconds, 8, 5, 0.10f, 0.25f);
            check(!byS.empty() && byS.front() == 0 && byS.back() == 29 && byS.size() <= 8, "SelectGhostIndices BySeconds");
            const auto byD = GhostReplaySystem::SelectGhostIndices(loadedPoses, 0, 29, GhostSampleMode::ByDistance, 6, 5, 0.10f, 0.25f);
            check(!byD.empty() && byD.front() == 0 && byD.back() == 29 && byD.size() <= 6, "SelectGhostIndices ByDistance");

            // Inject synthetic spikes into a perturbed "current" track:
            //  - frame 12: hand_r flips 170 degrees
            //  - frame 20: foot_l jumps +32 cm vertically
            PoseTrack perturbed = loadedPoses;
            perturbed.frames[12].boneWorldRot[4] = glm::angleAxis(glm::radians(170.0f), glm::vec3(0.0f, 1.0f, 0.0f));
            perturbed.frames[20].boneWorldPos[1].y += 0.32f;

            ReplayAssertions strict{};
            strict.maxPosJumpCm = 20.0f;
            strict.maxRotJumpDeg = 45.0f;
            strict.maxAbPosDiffCm = 15.0f;
            strict.maxAbRotDiffDeg = 30.0f;

            const ReplayAnalysisReport rep = GhostReplaySystem::AnalyzePoses("spike_test", perturbed, &loadedPoses, strict);
            check(rep.maxBoneRotJumpBone == "hand_r" && rep.maxBoneRotJumpFrame == 12 && rep.maxBoneRotJumpDeg > 165.0f,
                  "AnalyzePoses catches 170-deg hand_r rotation flip");
            check(rep.maxBonePosJumpBone == "foot_l" && rep.maxBonePosJumpFrame == 20 && rep.maxBonePosJumpCm > 30.0f,
                  "AnalyzePoses catches 32-cm foot_l jump");
            check(rep.abEnabled && rep.abComparedFrames == N &&
                  rep.abMaxPosDiffBone == "foot_l" && rep.abMaxPosDiffFrame == 20 &&
                  std::abs(rep.abMaxPosDiffCm - 32.0f) < 0.5f,
                  "AnalyzePoses computes exact A/B position diff");
            check(rep.abMaxRotDiffBone == "hand_r" && rep.abMaxRotDiffFrame == 12 && rep.abMaxRotDiffDeg > 165.0f,
                  "AnalyzePoses computes exact A/B rotation diff");
            check(!rep.assertionsPassed && rep.failedAssertions.size() == 4,
                  "AnalyzePoses fails all 4 exceeded assertions");
            check(rep.stateTransitions.size() == 2, "AnalyzePoses logs state transitions");

            const std::string repPath = (tmpDir / "spike_report.json").string();
            check(GhostReplaySystem::SaveReportJson(repPath, rep, err) && std::filesystem::exists(repPath),
                  "SaveReportJson writes file");

            // Clean baseline vs baseline passes strict assertions
            const ReplayAnalysisReport cleanRep =
                    GhostReplaySystem::AnalyzePoses("clean_test", loadedPoses, &loadedPoses, strict);
            check(cleanRep.assertionsPassed && cleanRep.abMaxPosDiffCm < 1e-4f && cleanRep.abMaxRotDiffDeg < 1e-4f,
                  "Identical A/B track passes strict assertions with zero diff");

            // 4. BuildGhostRenderList A/B dual-color output + bone trails
            GhostReplaySystem sys;
            sys.SetBaselinePoses(loadedPoses);
            // Put perturbed frames into active track via Freeze/load path by replaying or direct baseline + active:
            sys.Settings().displayMode = GhostDisplayMode::ABCompare;
            sys.Settings().ghostCount = 8;
            sys.Settings().showBoneTrails = true;
            Model dummyModel;
            GhostRenderList ghosts{};
            DebugLineList trails{};
            sys.BuildGhostRenderList(&dummyModel, ghosts, &trails);
            check(!ghosts.Empty() && ghosts.items[0].isBaseline && ghosts.items[0].color.r > 0.9f,
                  "BuildGhostRenderList emits orange-red baseline ghosts in ABCompare");
            check(trails.LineCount() > 0, "BuildGhostRenderList emits key-bone trail lines");

            // 5. ClearTrack clears in-memory clip/poses/rolling buffer while preserving baseline and disk files
            ReplayClip memClip{};
            memClip.name = "clear_track_test";
            memClip.totalFrames = 10;
            memClip.frames.resize(10);
            sys.SetActiveClip(memClip);
            sys.ClearTrack();
            check(!sys.HasActiveClip() && sys.ActivePoses().Empty() && sys.RollingPoses().Empty() &&
                          sys.Mode() == ReplayMode::Idle,
                  "ClearTrack clears active clip, active/rolling poses, and returns to Idle");
            check(sys.HasBaseline(), "ClearTrack preserves A/B baseline poses");
            check(std::filesystem::exists(binPath), "ClearTrack does not delete saved files on disk");
        }

        try
        {
            std::filesystem::remove_all(tmpDir);
        }
        catch (...)
        {
        }

        fmt::print("GhostReplay self-test: {}/{} passed\n", passed, passed + failed);
        return failed;
    }
} // namespace RAnimation
