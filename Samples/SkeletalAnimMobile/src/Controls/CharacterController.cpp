#include <Controls/CharacterController.h>

#include <algorithm>
#include <any>
#include <cmath>
#include <filesystem>
#include <limits>

#include <fmt/format.h>
#include <glm/glm.hpp>

#include <AnimGraph/AnimGraphAsset.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimNode.h>
#include <AnimGraph/AnimationSystem.h>
#include <AnimGraph/GraphBaker.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
#include <Platform/AssetVFS.h>
#include <StateMachine/StateMachineUsdIo.h>

namespace RAnimation
{
    namespace
    {
        constexpr int kSlotUpper = 0;
        constexpr int kSlotFull = 1;

        CharacterStateData* DataOf(StateContext& ctx) { return ctx.UserData<CharacterStateData>(); }

        const CharacterInput* InputOf(StateContext& ctx)
        {
            const CharacterStateData* data = DataOf(ctx);
            return data != nullptr ? data->input : nullptr;
        }

        const MotionState* MotionOf(StateContext& ctx)
        {
            const CharacterStateData* data = DataOf(ctx);
            return data != nullptr ? data->motion : nullptr;
        }

        const GraphFeedback* FeedbackOf(StateContext& ctx)
        {
            const CharacterStateData* data = DataOf(ctx);
            return data != nullptr ? data->graph : nullptr;
        }

        AnimParams* AnimOf(StateContext& ctx)
        {
            CharacterStateData* data = DataOf(ctx);
            return data != nullptr ? data->anim : nullptr;
        }

        const CharacterProfile* ProfileOf(StateContext& ctx)
        {
            const CharacterStateData* data = DataOf(ctx);
            return data != nullptr ? data->profile : nullptr;
        }

        // The montage name an "Action" event carries.
        std::string EventMontage(const Event* event)
        {
            if (event == nullptr)
            {
                return {};
            }
            if (const auto* a = std::any_cast<ActionPayload>(&event->payload))
            {
                return a->montage;
            }
            if (const auto* s = std::any_cast<std::string>(&event->payload))
            {
                return *s;
            }
            if (const auto* c = std::any_cast<const char*>(&event->payload))
            {
                return *c;
            }
            return {};
        }

        // The request id an "Action" / "CancelAction" event carries (0 = untracked / any).
        RequestId EventRequest(const Event* event)
        {
            if (event == nullptr)
            {
                return 0;
            }
            if (const auto* a = std::any_cast<ActionPayload>(&event->payload))
            {
                return a->request;
            }
            if (const auto* r = std::any_cast<RequestId>(&event->payload))
            {
                return *r;
            }
            return 0;
        }

        int SlotIndex(const std::string& slot) { return slot == CharacterController::kFullBodySlot ? kSlotFull : kSlotUpper; }

        float SpeedForRow(const CharacterProfile* profile, const std::string& row, bool run)
        {
            if (profile == nullptr)
            {
                return 0.0f;
            }
            if (row == "crouch")
            {
                return profile->crouchSpeed;
            }
            if (row == "sprint")
            {
                return profile->sprintSpeed;
            }
            return run ? profile->jogSpeed : profile->walkSpeed;
        }

        // Unified desired ground speed for the player's current stance/speed modifiers (crouch / sprint / jog / walk).
        float DesiredMoveSpeed(const CharacterProfile* profile, const CharacterInput* in)
        {
            if (profile == nullptr || in == nullptr)
            {
                return 0.0f;
            }
            const float mag = in->MoveMagnitude();
            if (mag <= 0.05f)
            {
                return 0.0f;
            }
            if (in->crouch)
            {
                return mag * profile->crouchSpeed;
            }
            if (in->sprint)
            {
                return mag * profile->sprintSpeed;
            }
            return mag * (in->run ? profile->jogSpeed : profile->walkSpeed);
        }

        // Counts updates & elapsed seconds since OnEnter: the graph applies a request one frame later, so
        // "done" and "idle" are only meaningful from the second update on.
        struct FrameCountData final : public IStateInstanceData
        {
            int frames = 0;
            float elapsedSec = 0.0f;
            void Serialize(ParamBag& out) const override
            {
                out.Set("frames", frames);
                out.Set("elapsedSec", elapsedSec);
            }
            void Deserialize(const ParamBag& in) override
            {
                frames = in.Get<int>("frames", 0);
                elapsedSec = in.Get<float>("elapsedSec", 0.0f);
            }
        };

        // Stand / Crouch / Sprint.Loop: selects a locomotion ring and moves at the row's speed.
        class LocomotionState final : public SMState
        {
        public:
            using SMState::SMState;

            void OnEnter(StateContext& ctx) override
            {
                if (AnimParams* anim = AnimOf(ctx))
                {
                    anim->locoSelect = GetParams().Get<std::string>("locoSelect", "stand");
                    anim->locoRestart = false;
                    anim->allowBraking = (GetParams().Get<std::string>("row", "stand") == "sprint");
                }
            }

            void OnUpdate(StateContext& ctx, float) override
            {
                const CharacterInput* in = InputOf(ctx);
                AnimParams* anim = AnimOf(ctx);
                if (in == nullptr || anim == nullptr)
                {
                    return;
                }
                const std::string row = GetParams().Get<std::string>("row", "stand");
                anim->allowBraking = (row == "sprint");
                anim->moveSpeed = in->MoveMagnitude() * SpeedForRow(ProfileOf(ctx), row, in->run);
            }

            void OnExit(StateContext&) override
            {
                // Do not zero anim->moveSpeed here: states with keepMoving=true (JumpStart, JumpLoop,
                // SprintEnter) need to inherit the takeoff / pre-sprint horizontal speed, while stopping
                // states explicitly manage or zero moveSpeed in their own OnEnter / OnUpdate.
            }
        };

        // One-shot branch of the selector (Sprint.Enter / Exit, Turn, Airborne.Start / Land, Dead): switches
        // the selector with a restart and completes when the graph reports the branch's clips ended.
        class SelectState final : public SMState
        {
        public:
            using SMState::SMState;

            std::unique_ptr<IStateInstanceData> CreateRuntimeData() const override { return std::make_unique<FrameCountData>(); }

            void OnEnter(StateContext& ctx) override
            {
                if (auto* data = ctx.GetStateData<FrameCountData>())
                {
                    data->frames = 0;
                    data->elapsedSec = 0.0f;
                }
                if (AnimParams* anim = AnimOf(ctx))
                {
                    anim->locoSelect = GetParams().Get<std::string>("locoSelect", "stand");
                    anim->locoRestart = GetParams().Get<bool>("restart", true);
                    const bool keepMoving = GetParams().Get<bool>("keepMoving", false);
                    const bool isSprintTrans = (anim->locoSelect == "sprint_enter" || anim->locoSelect == "sprint_exit");
                    anim->allowBraking = isSprintTrans;

                    if (keepMoving)
                    {
                        // Airborne keeps the horizontal speed it took off with; SprintEnter accelerates immediately.
                        if (anim->locoSelect == "sprint_enter")
                        {
                            if (const CharacterInput* in = InputOf(ctx))
                            {
                                anim->moveSpeed = in->MoveMagnitude() * SpeedForRow(ProfileOf(ctx), "sprint", true);
                            }
                        }
                    }
                    else if (anim->locoSelect == "jump_land")
                    {
                        const CharacterInput* in = InputOf(ctx);
                        anim->moveSpeed = DesiredMoveSpeed(ProfileOf(ctx), in);
                        if (in != nullptr && in->MoveMagnitude() > 0.05f)
                        {
                            // Decision 6A: trigger short Additive knee-bend cushion when landing on the move.
                            anim->landAdditiveTrigger = true;
                        }
                    }
                    else if (anim->locoSelect == "sprint_exit")
                    {
                        // Step down to walk/jog when moving, or initialize from current motion speed for braking glide.
                        const CharacterInput* in = InputOf(ctx);
                        const float mag = in != nullptr ? in->MoveMagnitude() : 0.0f;
                        if (mag > 0.05f)
                        {
                            anim->moveSpeed = mag * SpeedForRow(ProfileOf(ctx), in->crouch ? "crouch" : "stand", in->run);
                        }
                        else if (const MotionState* m = MotionOf(ctx); m != nullptr && m->speed > anim->moveSpeed)
                        {
                            anim->moveSpeed = m->speed;
                        }
                    }
                    else
                    {
                        anim->moveSpeed = 0.0f;
                    }
                    if (GetParams().Get<bool>("dead", false))
                    {
                        anim->dead = true;
                        anim->allowBraking = false;
                    }
                }
            }

            void OnUpdate(StateContext& ctx, float dt) override
            {
                if (auto* data = ctx.GetStateData<FrameCountData>())
                {
                    ++data->frames;
                    data->elapsedSec += std::max(0.0f, dt);
                }
                AnimParams* anim = AnimOf(ctx);
                const CharacterInput* in = InputOf(ctx);
                if (anim == nullptr || in == nullptr)
                {
                    return;
                }
                if (anim->locoSelect == "sprint_enter")
                {
                    anim->moveSpeed = in->MoveMagnitude() * SpeedForRow(ProfileOf(ctx), "sprint", true);
                }
                else if (anim->locoSelect == "jump_land")
                {
                    anim->moveSpeed = DesiredMoveSpeed(ProfileOf(ctx), in);
                }
                else if (anim->locoSelect == "sprint_exit")
                {
                    const float mag = in->MoveMagnitude();
                    if (mag > 0.05f)
                    {
                        anim->moveSpeed = mag * SpeedForRow(ProfileOf(ctx), in->crouch ? "crouch" : "stand", in->run);
                    }
                    else
                    {
                        anim->moveSpeed = std::max(0.0f, anim->moveSpeed - 14.0f * std::max(0.0f, dt));
                    }
                }
            }

            bool IsDone(StateContext& ctx) const override
            {
                const auto* data = ctx.GetStateData<FrameCountData>();
                const GraphFeedback* fb = FeedbackOf(ctx);
                if (data == nullptr || fb == nullptr || data->frames < 2)
                {
                    return false;
                }
                if (fb->locoDone)
                {
                    return true;
                }
                // Decision 6A: Early move-interrupt out of JumpLand after initial impact (~0.06 s) so moving
                // landings switch straight into running stride while LandAdditive plays the knee-bend cushion.
                const AnimParams* anim = AnimOf(ctx);
                const CharacterInput* in = InputOf(ctx);
                if (anim != nullptr && anim->locoSelect == "jump_land" &&
                    data->elapsedSec >= 0.06f && in != nullptr && in->MoveMagnitude() > 0.05f)
                {
                    return true;
                }
                // Transition JumpStart -> JumpLoop naturally once descending past apex (or stepping off a ledge),
                // since Jump_Start (1.33 s) outlasts flat-ground hang time (0.815 s).
                if (anim != nullptr && anim->locoSelect == "jump_start")
                {
                    const MotionState* motion = MotionOf(ctx);
                    if (motion != nullptr && motion->verticalVelocity < -0.5f && data->elapsedSec >= 0.25f)
                    {
                        return true;
                    }
                }
                return false;
            }
        };

        // Action region: a slot is busy with the montage named by the "Action" event that entered it.
        class SlotBusyState final : public SMState
        {
        public:
            using SMState::SMState;

            std::unique_ptr<IStateInstanceData> CreateRuntimeData() const override { return std::make_unique<FrameCountData>(); }

            void OnEnter(StateContext& ctx) override
            {
                if (auto* data = ctx.GetStateData<FrameCountData>())
                {
                    data->frames = 0;
                }
                AnimParams* anim = AnimOf(ctx);
                if (anim == nullptr)
                {
                    return;
                }
                const std::string slot = GetParams().Get<std::string>("slot", CharacterController::kUpperBodySlot);
                // OnEnter runs without the event; the transition's RememberMontage action parked the name.
                const std::string montage = anim->pendingMontage;
                anim->pendingMontage.clear();
                anim->slotRequests.push_back({slot, montage});
                anim->currentMontage[SlotIndex(slot)] = montage;
                anim->currentRequest[SlotIndex(slot)] = anim->pendingRequest;
                anim->pendingRequest = 0;
                const CharacterProfile* profile = ProfileOf(ctx);
                const ProfileMontage* pm = profile != nullptr ? profile->FindMontage(montage) : nullptr;
                anim->movementLock = pm != nullptr && pm->desc.lockMovement;
            }

            void OnUpdate(StateContext& ctx, float) override
            {
                if (auto* data = ctx.GetStateData<FrameCountData>())
                {
                    ++data->frames;
                }
            }

            void OnExit(StateContext& ctx) override
            {
                if (AnimParams* anim = AnimOf(ctx))
                {
                    const std::string slot = GetParams().Get<std::string>("slot", CharacterController::kUpperBodySlot);
                    const int index = SlotIndex(slot);
                    // Leaving because the slot ran empty = completed; any other exit (CancelAction, a higher
                    // priority montage replacing this one) = cancelled.
                    if (anim->currentRequest[index] != 0)
                    {
                        anim->endedRequests.emplace_back(anim->currentRequest[index], IsDone(ctx));
                        anim->currentRequest[index] = 0;
                    }
                    anim->currentMontage[index].clear();
                    anim->movementLock = false;
                }
            }

            bool IsDone(StateContext& ctx) const override
            {
                const auto* data = ctx.GetStateData<FrameCountData>();
                const GraphFeedback* fb = FeedbackOf(ctx);
                if (data == nullptr || fb == nullptr || data->frames < 2)
                {
                    return false;
                }
                const std::string slot = GetParams().Get<std::string>("slot", CharacterController::kUpperBodySlot);
                return SlotIndex(slot) == kSlotFull ? fb->fullBodyIdle : fb->upperBodyIdle;
            }
        };

        // Weapon region: sets the upper body layer target.
        class WeaponState final : public SMState
        {
        public:
            using SMState::SMState;

            void OnEnter(StateContext& ctx) override
            {
                if (AnimParams* anim = AnimOf(ctx))
                {
                    anim->upperBodyAlphaTarget = GetParams().Get<float>("alpha", 0.0f);
                }
            }
        };

        // The event's montage exists in the profile, targets `slot`, and the character is alive.
        bool ActionTargetsSlot(StateContext& ctx, const Event* event, const char* slot)
        {
            const CharacterProfile* profile = ProfileOf(ctx);
            const AnimParams* anim = AnimOf(ctx);
            const ProfileMontage* pm = profile != nullptr ? profile->FindMontage(EventMontage(event)) : nullptr;
            return pm != nullptr && pm->slot == slot && (anim == nullptr || !anim->dead);
        }

        // Strictly higher priority than whatever the busy states currently hold (either slot): a full-body
        // hit is not interrupted by an upper-body punch just because the upper slot happens to be free.
        bool ActionOutranks(StateContext& ctx, const Event* event)
        {
            const CharacterProfile* profile = ProfileOf(ctx);
            const AnimParams* anim = AnimOf(ctx);
            if (profile == nullptr || anim == nullptr)
            {
                return false;
            }
            const ProfileMontage* incoming = profile->FindMontage(EventMontage(event));
            if (incoming == nullptr)
            {
                return false;
            }
            int current = std::numeric_limits<int>::min();
            bool any = false;
            for (const std::string& name : anim->currentMontage)
            {
                if (const ProfileMontage* pm = profile->FindMontage(name))
                {
                    current = std::max(current, pm->desc.priority);
                    any = true;
                }
            }
            return !any || incoming->desc.priority > current;
        }

        // "CancelAction" addresses this slot's request (or every request) and the montage allows it (D4).
        bool CancelMatches(StateContext& ctx, const Event* event, const char* slot)
        {
            const CharacterProfile* profile = ProfileOf(ctx);
            const AnimParams* anim = AnimOf(ctx);
            if (anim == nullptr)
            {
                return false;
            }
            const int index = SlotIndex(slot);
            const RequestId wanted = EventRequest(event);
            if (wanted != 0 && wanted != anim->currentRequest[index])
            {
                return false;
            }
            const ProfileMontage* pm = profile != nullptr ? profile->FindMontage(anim->currentMontage[index]) : nullptr;
            return pm == nullptr || pm->cancelable;
        }
    } // namespace

    void CharacterController::RegisterCharacterTypes(StateTypeRegistry& registry)
    {
        registry.RegisterStateType("LocomotionState",
                                   [](const std::string& name, const ParamBag&)
                                   { return std::make_unique<LocomotionState>(name); });
        registry.RegisterStateType("SelectState",
                                   [](const std::string& name, const ParamBag&) { return std::make_unique<SelectState>(name); });
        registry.RegisterStateType("SlotBusyState",
                                   [](const std::string& name, const ParamBag&)
                                   { return std::make_unique<SlotBusyState>(name); });
        registry.RegisterStateType("WeaponState",
                                   [](const std::string& name, const ParamBag&) { return std::make_unique<WeaponState>(name); });

        // ---- motion / input guards (never animation state) ----------------------------------------------
        registry.RegisterGuard("Airborne",
                               [](StateContext& ctx, const Event*)
                               {
                                   const MotionState* m = MotionOf(ctx);
                                   const CharacterStateData* data = DataOf(ctx);
                                   const bool inAirborne = data != nullptr && data->airborneState != kInvalidStateId &&
                                                           ctx.Manager().IsActive(data->airborneState);
                                   const bool inJumpLand = data != nullptr && data->jumpLandState != kInvalidStateId &&
                                                           ctx.Manager().IsActive(data->jumpLandState);
                                   // JumpLand is a grounded recovery child inside Airborne: allow jumping or stepping
                                   // off a ledge during JumpLand to re-enter JumpStart immediately.
                                   const bool inAirFlight = inAirborne && !inJumpLand;
                                   return m != nullptr && m->airborne && !inAirFlight;
                               });
        registry.RegisterGuard("Grounded",
                               [](StateContext& ctx, const Event*)
                               {
                                   const MotionState* m = MotionOf(ctx);
                                   return m != nullptr && m->grounded;
                               });
        registry.RegisterGuard("WantCrouch",
                               [](StateContext& ctx, const Event*)
                               {
                                   const CharacterInput* in = InputOf(ctx);
                                   return in != nullptr && in->crouch;
                               });
        registry.RegisterGuard("WantStand",
                               [](StateContext& ctx, const Event*)
                               {
                                   const CharacterInput* in = InputOf(ctx);
                                   return in == nullptr || !in->crouch;
                               });
        registry.RegisterGuard("WantSprint",
                               [](StateContext& ctx, const Event*)
                               {
                                   const CharacterInput* in = InputOf(ctx);
                                   return in != nullptr && in->sprint && in->MoveMagnitude() > 0.0f && !in->crouch;
                               });
        registry.RegisterGuard("StopSprint",
                               [](StateContext& ctx, const Event*)
                               {
                                   const CharacterInput* in = InputOf(ctx);
                                   return in == nullptr || !in->sprint || in->MoveMagnitude() <= 0.0f;
                               });
        registry.RegisterGuard("WantTurnLeft",
                               [](StateContext& ctx, const Event*)
                               {
                                   const CharacterInput* in = InputOf(ctx);
                                   return in != nullptr && in->turn < -0.5f && in->MoveMagnitude() <= 0.0f;
                               });
        registry.RegisterGuard("WantTurnRight",
                               [](StateContext& ctx, const Event*)
                               {
                                   const CharacterInput* in = InputOf(ctx);
                                   return in != nullptr && in->turn > 0.5f && in->MoveMagnitude() <= 0.0f;
                               });
        registry.RegisterGuard("Alive",
                               [](StateContext& ctx, const Event*)
                               {
                                   const AnimParams* anim = AnimOf(ctx);
                                   return anim == nullptr || !anim->dead;
                               });
        // ---- action guards: the event carries the montage name, the profile says which slot ------------
        registry.RegisterAction("RememberMontage",
                                [](StateContext& ctx)
                                {
                                    if (AnimParams* anim = AnimOf(ctx))
                                    {
                                        anim->pendingMontage = EventMontage(ctx.CurrentEvent());
                                        anim->pendingRequest = EventRequest(ctx.CurrentEvent());
                                    }
                                });
        registry.RegisterGuard("CancelUpperBody",
                               [](StateContext& ctx, const Event* e) { return CancelMatches(ctx, e, kUpperBodySlot); });
        registry.RegisterGuard("CancelFullBody",
                               [](StateContext& ctx, const Event* e) { return CancelMatches(ctx, e, kFullBodySlot); });
        registry.RegisterAction("StopUpperBodySlot",
                                [](StateContext& ctx)
                                {
                                    if (AnimParams* anim = AnimOf(ctx))
                                    {
                                        anim->stopSlots.push_back(kUpperBodySlot);
                                    }
                                });
        registry.RegisterAction("StopFullBodySlot",
                                [](StateContext& ctx)
                                {
                                    if (AnimParams* anim = AnimOf(ctx))
                                    {
                                        anim->stopSlots.push_back(kFullBodySlot);
                                    }
                                });
        registry.RegisterGuard("ActionUpperBody",
                               [](StateContext& ctx, const Event* e) { return ActionTargetsSlot(ctx, e, kUpperBodySlot); });
        registry.RegisterGuard("ActionFullBody",
                               [](StateContext& ctx, const Event* e) { return ActionTargetsSlot(ctx, e, kFullBodySlot); });
        registry.RegisterGuard("ActionOutranksUpper",
                               [](StateContext& ctx, const Event* e)
                               { return ActionTargetsSlot(ctx, e, kUpperBodySlot) && ActionOutranks(ctx, e); });
        registry.RegisterGuard("ActionOutranksFull",
                               [](StateContext& ctx, const Event* e)
                               { return ActionTargetsSlot(ctx, e, kFullBodySlot) && ActionOutranks(ctx, e); });
    }

    std::shared_ptr<StateMachineDefinition> CharacterController::BuildDefaultDefinition(
            const StateTypeRegistry& registry, std::string& outError)
    {
        auto def = std::make_shared<StateMachineDefinition>();
        def->Name = "character";

        auto addState = [&](const char* type, const char* name, StateId parent, const ParamBag& params = ParamBag{})
        {
            std::unique_ptr<SMState> state = registry.CreateState(type, name, params);
            return state ? def->AddState(std::move(state), parent) : kInvalidStateId;
        };
        auto loco = [](const char* select, const char* row)
        {
            ParamBag p;
            p.Set("locoSelect", std::string(select));
            p.Set("row", std::string(row));
            return p;
        };
        auto select = [](const char* select, bool keepMoving = false, bool dead = false)
        {
            ParamBag p;
            p.Set("locoSelect", std::string(select));
            p.Set("restart", true);
            p.Set("keepMoving", keepMoving);
            p.Set("dead", dead);
            return p;
        };
        auto slot = [](const char* name)
        {
            ParamBag p;
            p.Set("slot", std::string(name));
            return p;
        };
        auto weapon = [](float alpha)
        {
            ParamBag p;
            p.Set("alpha", alpha);
            return p;
        };

        const StateId root = addState("Parallel", "Root", kInvalidStateId);
        const StateId locomotion = addState("Single", "Locomotion", root);
        const StateId stand = addState("LocomotionState", "Stand", locomotion, loco("stand", "stand"));
        const StateId crouch = addState("LocomotionState", "Crouch", locomotion, loco("crouch", "crouch"));
        const StateId sprint = addState("Single", "Sprint", locomotion);
        const StateId sprintEnter = addState("SelectState", "SprintEnter", sprint, select("sprint_enter", true));
        const StateId sprintLoop = addState("LocomotionState", "SprintLoop", sprint, loco("sprint_loop", "sprint"));
        const StateId sprintExit = addState("SelectState", "SprintExit", sprint, select("sprint_exit"));
        const StateId turn = addState("Single", "Turn", locomotion);
        const StateId turnLeft = addState("SelectState", "TurnLeft", turn, select("turn90_l"));
        const StateId turnRight = addState("SelectState", "TurnRight", turn, select("turn90_r"));
        const StateId airborne = addState("Single", "Airborne", locomotion);
        const StateId airStart = addState("SelectState", "JumpStart", airborne, select("jump_start", true));
        const StateId airLoop = addState("SelectState", "JumpLoop", airborne, select("jump_loop", true));
        const StateId airLand = addState("SelectState", "JumpLand", airborne, select("jump_land"));
        const StateId dead = addState("SelectState", "Dead", locomotion, select("death", false, true));
        const StateId action = addState("Single", "Action", root);
        const StateId free = addState("Leaf", "Free", action);
        const StateId upperBusy = addState("SlotBusyState", "UpperBodyBusy", action, slot(kUpperBodySlot));
        const StateId fullBusy = addState("SlotBusyState", "FullBodyBusy", action, slot(kFullBodySlot));
        const StateId weaponRegion = addState("Single", "Weapon", root);
        const StateId unarmed = addState("WeaponState", "Unarmed", weaponRegion, weapon(0.0f));
        const StateId pistol = addState("WeaponState", "Pistol", weaponRegion, weapon(1.0f));
        for (StateId id : {root, locomotion, stand, crouch, sprint, sprintEnter, sprintLoop, sprintExit, turn, turnLeft,
                           turnRight, airborne, airStart, airLoop, airLand, dead, action, free, upperBusy, fullBusy,
                           weaponRegion, unarmed, pistol})
        {
            if (id == kInvalidStateId)
            {
                outError = "character state types are not registered";
                return nullptr;
            }
        }
        def->SetRoot(root);
        static_cast<SingleState*>(def->GetState(locomotion))->SetInitialChild(stand);
        static_cast<SingleState*>(def->GetState(sprint))->SetInitialChild(sprintEnter);
        static_cast<SingleState*>(def->GetState(turn))->SetInitialChild(turnLeft);
        static_cast<SingleState*>(def->GetState(airborne))->SetInitialChild(airStart);
        static_cast<SingleState*>(def->GetState(action))->SetInitialChild(free);
        static_cast<SingleState*>(def->GetState(weaponRegion))->SetInitialChild(unarmed);

        const EventId evAction = def->RegisterEvent("Action");
        const EventId evToggleWeapon = def->RegisterEvent("ToggleWeapon");
        const EventId evDie = def->RegisterEvent("Die");
        const EventId evCancel = def->RegisterEvent("CancelAction");
        def->RegisterEvent("Notify"); // montage notifies, for guards of future transitions

        auto add = [&](StateId from, StateId to, const char* guard, EventId trigger = kInvalidEventId, int priority = 0,
                       const char* action = nullptr)
        {
            Transition t;
            t.source = from;
            t.target = to;
            t.trigger = trigger;
            t.priority = priority;
            if (guard != nullptr)
            {
                t.guardName = guard;
                t.guard = registry.CreateGuard(guard);
            }
            if (action != nullptr)
            {
                t.actionName = action;
                t.action = registry.CreateAction(action);
            }
            def->AddTransition(std::move(t));
        };

        // Locomotion: rings and one-shots
        add(stand, crouch, "WantCrouch");
        add(crouch, stand, "WantStand");
        add(stand, sprintEnter, "WantSprint");
        add(sprintEnter, sprintLoop, nullptr); // completion
        add(sprintLoop, sprintExit, "StopSprint");
        add(sprintExit, stand, nullptr);
        add(stand, turnLeft, "WantTurnLeft");
        add(stand, turnRight, "WantTurnRight");
        add(turnLeft, stand, nullptr);
        add(turnRight, stand, nullptr);
        // Airborne is a motion fact, not an event: any locomotion state leaves the ground the same way.
        add(locomotion, airStart, "Airborne", kInvalidEventId, 10);
        add(airStart, airLoop, nullptr);
        add(airStart, airLand, "Grounded", kInvalidEventId, 5); // touched down before the start clip ended
        add(airLoop, airLand, "Grounded");
        add(airLand, stand, nullptr);
        // Death is terminal (no outgoing transitions).
        add(locomotion, dead, "Alive", evDie, 20);

        // Action: three states no matter how many montages; priorities decide interruptions.
        add(free, upperBusy, "ActionUpperBody", evAction, 10, "RememberMontage");
        add(free, fullBusy, "ActionFullBody", evAction, 10, "RememberMontage");
        add(upperBusy, free, nullptr);
        add(fullBusy, free, nullptr);
        add(upperBusy, upperBusy, "ActionOutranksUpper", evAction, 10, "RememberMontage");
        add(fullBusy, fullBusy, "ActionOutranksFull", evAction, 10, "RememberMontage");
        add(upperBusy, fullBusy, "ActionOutranksFull", evAction, 10, "RememberMontage");
        add(fullBusy, upperBusy, "ActionOutranksUpper", evAction, 10, "RememberMontage");
        // CancelAction (D4): fade the slot out and free the region; a non-cancelable montage ignores it.
        add(upperBusy, free, "CancelUpperBody", evCancel, 15, "StopUpperBodySlot");
        add(fullBusy, free, "CancelFullBody", evCancel, 15, "StopFullBodySlot");

        // Weapon
        add(unarmed, pistol, nullptr, evToggleWeapon, 5);
        add(pistol, unarmed, nullptr, evToggleWeapon, 5);

        std::vector<std::string> errors;
        if (!def->Finalize(&errors))
        {
            outError = errors.front();
            return nullptr;
        }
        return def;
    }

    void CharacterController::BindStateData(const StateMachineDefinition& definition, CharacterStateData& data)
    {
        data.airborneState = definition.FindState("Airborne");
        data.jumpLandState = definition.FindState("JumpLand");
        data.deadState = definition.FindState("Dead");
    }

    std::shared_ptr<CharacterShared> CharacterController::CreateShared(const std::string& assetsDir, std::string& outError)
    {
        auto shared = std::make_shared<CharacterShared>();
        shared->assetsDir = assetsDir;
        RegisterCharacterTypes(shared->registry);

        const std::string path = (std::filesystem::path(assetsDir) / kDefinitionRelPath).generic_string();
        std::string error;
        if (AssetVFS::Get().FileExists(path))
        {
            shared->definition = StateMachineSerializer::DeserializeDefinition(path, shared->registry, shared->doc, error);
            if (shared->definition)
            {
                shared->source = path;
            }
            else
            {
                fmt::print(stderr,
                           "CharacterController: '{}' not loaded ({}), using the built-in definition\n",
                           path,
                           error);
            }
        }
        if (!shared->definition)
        {
            shared->definition = BuildDefaultDefinition(shared->registry, error);
            if (!shared->definition)
            {
                outError = error;
                return nullptr;
            }
            shared->source = "(built-in)";
            shared->doc = "Controllable character: Locomotion {Stand, Crouch, Sprint, Turn, Airborne, Dead} || Action {Free, "
                          "UpperBodyBusy, FullBodyBusy} || Weapon {Unarmed, Pistol}. Montages (with CancelAction) and graph "
                          "inputs by name; model data in <Stem>.profile.json.";
        }
        return shared;
    }

    bool CharacterController::Init(const std::string& assetsDir, std::string& outError)
    {
        mShared = CreateShared(assetsDir, outError);
        return mShared != nullptr;
    }

    const std::string& CharacterController::DefinitionSource() const
    {
        static const std::string kNone;
        return mShared ? mShared->source : kNone;
    }

    const std::string& CharacterController::DefinitionDoc() const
    {
        static const std::string kNone;
        return mShared ? mShared->doc : kNone;
    }

    bool CharacterController::SaveDefinition(const std::string& path, std::string& outError) const
    {
        if (!mShared || !mShared->definition)
        {
            outError = "no definition";
            return false;
        }
        return StateMachineSerializer::SerializeDefinition(*mShared->definition, mShared->doc, path, outError);
    }

    bool CharacterController::Attach(std::shared_ptr<ModelInstance> instance, std::string& outError)
    {
        if (!mShared || !mShared->definition)
        {
            outError = "controller is not initialised";
            return false;
        }
        if (!instance || !instance->GetModel())
        {
            outError = "instance has no model";
            return false;
        }
        const Model& model = *instance->GetModel();
        auto& mProfileCache = mShared->profileCache;
        auto& mGraphCache = mShared->graphCache;
        const std::shared_ptr<StateMachineDefinition>& mDefinition = mShared->definition;

        // profile (cached per path) ----------------------------------------------------------------------
        const std::string profilePath = CharacterProfile::PathForModel(model);
        std::shared_ptr<CharacterProfile> profile;
        if (auto it = mProfileCache.find(profilePath); it != mProfileCache.end())
        {
            profile = it->second;
        }
        else
        {
            profile = std::make_shared<CharacterProfile>();
            std::string error;
            if (!CharacterProfile::Load(profilePath, *profile, error))
            {
                outError = fmt::format("no character profile for '{}': {}", model.GetModelFileName(), error);
                return false;
            }
            mProfileCache[profilePath] = profile;
        }
        // graph (cached per path) ------------------------------------------------------------------------
        std::shared_ptr<AnimGraphAsset> graph;
        if (auto it = mGraphCache.find(profile->graphPath); it != mGraphCache.end())
        {
            graph = it->second;
        }
        else
        {
            std::string error;
            graph = AnimGraphAsset::LoadFromFile(profile->graphPath, error);
            if (!graph)
            {
                outError = fmt::format("could not load '{}': {}", profile->graphPath, error);
                return false;
            }
            mGraphCache[profile->graphPath] = graph;
        }

        Detach();
        mInstance = std::move(instance);
        mProfile = profile;
        mGraphAsset = graph;
        mPreviousAsset = mInstance->GetGraphAsset();
        mInstance->SetGraphAsset(mGraphAsset);
        mNodes = GraphNodes{};
        mInput = CharacterInput{};
        mMotion = MotionState{};
        mFeedback = GraphFeedback{};
        mAnim = AnimParams{};
        mEasedSpeed = 0.0f;
        mEasedDirectionDeg = 0.0f;
        mEasedAlpha = 0.0f;
        mLandAdditiveTimer = 0.0f;
        mPendingLandAdditive = false;
        mWantMirroredIdle = false;
        mIdleMirrorAlpha = 0.0f;
        mHorizontalVelocity = glm::vec3(0.0f);
        mAppliedLocoSelect.clear();
        mLog.clear();
        mNotifies.clear();
        mRequests.clear();
        mStatusChanges.clear();

        const InstanceSettings settings = mInstance->GetInstanceSettings();
        mMotion.position = settings.mWorldPosition;
        mMotion.yawDeg = settings.mWorldRotation.y;

        mManager = std::make_unique<SMManager>(mDefinition);
        CharacterStateData data;
        data.input = &mInput;
        data.motion = &mMotion;
        data.graph = &mFeedback;
        data.profile = mProfile.get();
        data.anim = &mAnim;
        BindStateData(*mDefinition, data);
        mManager->SetUserData(data);
        mManager->OnTransition = [this](const TransitionRecord& r)
        {
            const StateMachineDefinition& def = mManager->Definition();
            const SMState* from = def.GetState(r.from);
            const SMState* to = def.GetState(r.to);
            PushLog(fmt::format("{} -> {}", from != nullptr ? from->GetName() : "(start)", to != nullptr ? to->GetName() : "?"));
        };
        if (!mManager->Start())
        {
            outError = "definition is not finalized";
            mManager.reset();
            mInstance->SetGraphAsset(mPreviousAsset);
            mInstance.reset();
            return false;
        }
        return true;
    }

    void CharacterController::Detach()
    {
        if (mManager)
        {
            mManager->Stop();
            mManager.reset();
        }
        if (mNodes.graph != nullptr)
        {
            mNodes.graph->OnNotify = nullptr;
        }
        mNodes = GraphNodes{};
        if (mInstance)
        {
            mInstance->SetGraphAsset(mPreviousAsset);
            mInstance.reset();
        }
        mPreviousAsset = nullptr;
        mGraphAsset = nullptr;
        mProfile = nullptr;
    }

    void CharacterController::SetCarryLocomotionMode(bool active, float maxSpeedMps, bool blockWeapon)
    {
        mCarryLocomotionActive = active;
        mCarryMaxSpeedMps = std::max(0.4f, maxSpeedMps);
        mCarryBlockWeapon = blockWeapon;
        if (!active)
        {
            mPendingCarryDropOnJump = false;
        }
        else if (blockWeapon && Armed() && mManager)
        {
            // Disarm pistol cleanly when picking up a two-handed box (Decision 3A).
            mManager->DispatchEvent("ToggleWeapon");
        }
    }

    bool CharacterController::ConsumeCarryDropOnJumpRequest()
    {
        const bool was = mPendingCarryDropOnJump;
        mPendingCarryDropOnJump = false;
        return was;
    }

    void CharacterController::SetInput(const CharacterInput& input)
    {
        mInput = input;
        if (mCarryLocomotionActive)
        {
            // Decision 3A: Two-handed heavy carry suppresses sprint, jog/run, and crouch.
            mInput.sprint = false;
            mInput.run = false;
            mInput.crouch = false;
            mInput.aim = false;
        }
    }

    void CharacterController::Jump()
    {
        if (!mManager || !mProfile || mAnim.dead || !mMotion.grounded || mMotion.movementLocked)
        {
            return;
        }
        if (mCarryLocomotionActive)
        {
            // Decision 3A: Jumping while carrying a heavy two-handed box safely drops it in front of the character.
            mPendingCarryDropOnJump = true;
        }
        mMotion.verticalVelocity = mProfile->jumpSpeed;
        mMotion.grounded = false;
        mMotion.airborne = true;
    }

    bool CharacterController::RequestAction(const std::string& montage, RequestId request)
    {
        if (!mManager || !mProfile)
        {
            SetRequestStatus(request, RequestStatus::Rejected);
            return false;
        }
        if (mProfile->FindMontage(montage) == nullptr)
        {
            PushLog(fmt::format("action '{}' is not in the profile", montage));
            SetRequestStatus(request, RequestStatus::Rejected);
            return false;
        }
        SetRequestStatus(request, RequestStatus::Pending);
        Event e;
        e.id = mManager->Definition().FindEvent("Action");
        e.payload = ActionPayload{montage, request};
        mManager->DispatchEvent(e);
        return true;
    }

    void CharacterController::CancelAction(RequestId request)
    {
        if (!mManager)
        {
            return;
        }
        Event e;
        e.id = mManager->Definition().FindEvent("CancelAction");
        e.payload = request;
        if (e.id != kInvalidEventId)
        {
            mManager->DispatchEvent(e);
        }
    }

    void CharacterController::SetRequestStatus(RequestId id, RequestStatus status)
    {
        if (id == 0)
        {
            return;
        }
        auto it = mRequests.find(id);
        if (it != mRequests.end() && it->second == status)
        {
            return;
        }
        mRequests[id] = status;
        mStatusChanges.emplace_back(id, status);
        // Keep the table bounded: drop the oldest finished requests (an unknown id reads as Cancelled, which
        // is what a long-forgotten request is anyway).
        while (mRequests.size() > 128)
        {
            auto oldest = std::find_if(mRequests.begin(), mRequests.end(), [](const auto& r) { return IsFinished(r.second); });
            if (oldest == mRequests.end())
            {
                break;
            }
            mRequests.erase(oldest);
        }
    }

    // After the state machine ran: busy states that entered took their request (Accepted), busy states that
    // left report how (Completed / Cancelled), and a request still Pending was not taken by any transition.
    void CharacterController::UpdateRequests()
    {
        for (const RequestId id : mAnim.currentRequest)
        {
            if (id != 0)
            {
                auto it = mRequests.find(id);
                if (it == mRequests.end() || it->second == RequestStatus::Pending)
                {
                    SetRequestStatus(id, RequestStatus::Accepted);
                }
            }
        }
        for (const auto& [id, completed] : mAnim.endedRequests)
        {
            // a request that entered and left within one update still counts as accepted first
            SetRequestStatus(id, completed ? RequestStatus::Completed : RequestStatus::Cancelled);
        }
        mAnim.endedRequests.clear();
        std::vector<RequestId> undecided;
        for (const auto& [id, status] : mRequests)
        {
            if (status == RequestStatus::Pending)
            {
                undecided.push_back(id);
            }
        }
        for (RequestId id : undecided)
        {
            SetRequestStatus(id, RequestStatus::Rejected);
        }
    }

    bool CharacterController::Armed() const
    {
        if (!mManager)
        {
            return false;
        }
        const StateId pistol = mManager->Definition().FindState("Pistol");
        return pistol != kInvalidStateId && mManager->IsActive(pistol);
    }

    void CharacterController::BuildFeedback(ExecutionFeedback& out)
    {
        out.motion = mMotion;
        out.armed = Armed();
        out.dead = mAnim.dead;
        out.requests = mRequests;
        out.statusChanges = std::move(mStatusChanges);
        mStatusChanges.clear();
    }

    void CharacterController::SaveRuntime(SaveNode& out) const
    {
        SaveNode& motion = out.Child("Motion");
        motion.Set("grounded", mMotion.grounded);
        motion.Set("airborne", mMotion.airborne);
        motion.Set("speed", mMotion.speed);
        motion.Set("verticalVelocity", mMotion.verticalVelocity);
        motion.Set("yawDeg", mMotion.yawDeg);
        motion.Set("position", mMotion.position);
        motion.Set("movementLocked", mMotion.movementLocked);
        motion.Set("horizontalVelocity", mHorizontalVelocity);

        // AnimParams: the states write them in OnEnter, which a load does not replay. Slot requests are not
        // saved (that would replay a montage the graph no longer plays), so is the request bookkeeping.
        SaveNode& anim = out.Child("AnimParams");
        anim.Set("locoSelect", mAnim.locoSelect);
        anim.Set("locoRestart", mAnim.locoRestart);
        anim.Set("moveSpeed", mAnim.moveSpeed);
        anim.Set("allowBraking", mAnim.allowBraking);
        anim.Set("upperBodyAlphaTarget", mAnim.upperBodyAlphaTarget);
        anim.Set("currentMontageUpper", mAnim.currentMontage[0]);
        anim.Set("currentMontageFull", mAnim.currentMontage[1]);
        anim.Set("movementLock", mAnim.movementLock);
        anim.Set("dead", mAnim.dead);

        SaveNode& eased = out.Child("Eased");
        eased.Set("speed", mEasedSpeed);
        eased.Set("directionDeg", mEasedDirectionDeg);
        eased.Set("alpha", mEasedAlpha);

        SaveNode& sm = out.Child("StateMachine");
        if (mManager)
        {
            const StateMachineDefinition& def = mManager->Definition();
            sm.Set("definition", def.Name);
            sm.Set("running", mManager->IsRunning());
            std::vector<std::string> leaves;
            for (StateId leaf : mManager->ActiveLeaves())
            {
                leaves.push_back(def.GetState(leaf)->GetName());
            }
            sm.Set("activeLeaves", leaves);
            SaveNode& data = sm.Child("Data");
            for (const auto& [stateId, stateData] : mManager->Runtime().stateData)
            {
                ParamBag bag;
                stateData->Serialize(bag);
                if (bag.Values().empty())
                {
                    continue;
                }
                SaveNode& node = data.Child(def.GetState(stateId)->GetName());
                for (const auto& [key, value] : bag.Values())
                {
                    std::visit([&node, &key](const auto& v) { node.Set(key, v); }, value);
                }
            }
        }
    }

    bool CharacterController::LoadRuntime(const SaveNode& in, std::string& outError)
    {
        if (!mManager)
        {
            outError = "controller is not attached";
            return false;
        }
        if (const SaveNode* sm = in.FindChild("StateMachine"))
        {
            const StateMachineDefinition& def = mManager->Definition();
            const std::string name = sm->GetOr<std::string>("definition", "");
            if (name != def.Name)
            {
                outError = fmt::format("saved for state machine '{}', the controller runs '{}'", name, def.Name);
                return false;
            }
            std::vector<std::string> leafNames;
            sm->Get("activeLeaves", leafNames);
            std::vector<StateId> leaves;
            for (const std::string& leafName : leafNames)
            {
                const StateId id = def.FindState(leafName);
                if (id == kInvalidStateId)
                {
                    outError = fmt::format("unknown state '{}'", leafName);
                    return false;
                }
                leaves.push_back(id);
            }
            if (!mManager->RestoreActiveLeaves(leaves, outError))
            {
                return false;
            }
            if (const SaveNode* data = sm->FindChild("Data"))
            {
                for (const SaveNode& stateNode : data->children)
                {
                    const StateId id = def.FindState(stateNode.name);
                    IStateInstanceData* stateData = id != kInvalidStateId ? mManager->GetStateData(id) : nullptr;
                    if (stateData == nullptr)
                    {
                        continue;
                    }
                    ParamBag bag;
                    for (const auto& [key, value] : stateNode.values)
                    {
                        if (const bool* b = std::get_if<bool>(&value))
                            bag.Set(key, *b);
                        else if (const int* i = std::get_if<int>(&value))
                            bag.Set(key, *i);
                        else if (const float* f = std::get_if<float>(&value))
                            bag.Set(key, *f);
                        else if (const std::string* s = std::get_if<std::string>(&value))
                            bag.Set(key, *s);
                    }
                    stateData->Deserialize(bag);
                }
            }
        }
        mHorizontalVelocity = glm::vec3(0.0f);
        mLandAdditiveTimer = 0.0f;
        mPendingLandAdditive = false;
        mWantMirroredIdle = false;
        mIdleMirrorAlpha = 0.0f;
        if (const SaveNode* motion = in.FindChild("Motion"))
        {
            motion->Get("grounded", mMotion.grounded);
            motion->Get("airborne", mMotion.airborne);
            motion->Get("speed", mMotion.speed);
            motion->Get("verticalVelocity", mMotion.verticalVelocity);
            motion->Get("yawDeg", mMotion.yawDeg);
            motion->Get("position", mMotion.position);
            motion->Get("movementLocked", mMotion.movementLocked);
            motion->Get("horizontalVelocity", mHorizontalVelocity);
            if (mInstance)
            {
                InstanceSettings s = mInstance->GetInstanceSettings();
                s.mWorldPosition = mMotion.position;
                s.mWorldRotation.y = mMotion.yawDeg;
                mInstance->SetInstanceSettings(s);
            }
        }
        if (const SaveNode* anim = in.FindChild("AnimParams"))
        {
            AnimParams restored;
            anim->Get("locoSelect", restored.locoSelect);
            anim->Get("locoRestart", restored.locoRestart);
            anim->Get("moveSpeed", restored.moveSpeed);
            anim->Get("allowBraking", restored.allowBraking);
            anim->Get("upperBodyAlphaTarget", restored.upperBodyAlphaTarget);
            anim->Get("currentMontageUpper", restored.currentMontage[0]);
            anim->Get("currentMontageFull", restored.currentMontage[1]);
            anim->Get("movementLock", restored.movementLock);
            anim->Get("dead", restored.dead);
            mAnim = std::move(restored);
        }
        if (const SaveNode* eased = in.FindChild("Eased"))
        {
            eased->Get("speed", mEasedSpeed);
            eased->Get("directionDeg", mEasedDirectionDeg);
            eased->Get("alpha", mEasedAlpha);
        }
        // the request table starts empty: every request the decision layer still waits for reads Cancelled
        mRequests.clear();
        mStatusChanges.clear();
        mAppliedLocoSelect.clear(); // ApplyVisuals re-applies the saved selector input on the next frame
        mInput = CharacterInput{};
        return true;
    }

    void CharacterController::ToggleWeapon()
    {
        if (mCarryLocomotionActive && mCarryBlockWeapon && !Armed())
        {
            return;
        }
        if (mManager)
        {
            mManager->DispatchEvent("ToggleWeapon");
        }
    }

    void CharacterController::Die()
    {
        if (mManager)
        {
            mManager->DispatchEvent("Die");
        }
    }

    // Transitions and warnings go to the console; the deque only backs the --controller verification.
    void CharacterController::PushLog(std::string line)
    {
        fmt::print("character: {}\n", line);
        mLog.push_back(std::move(line));
        while (mLog.size() > 24)
        {
            mLog.pop_front();
        }
    }

    void CharacterController::SyncMotionFromInstance(bool clearAirborne)
    {
        if (!mInstance)
        {
            return;
        }
        const InstanceSettings s = mInstance->GetInstanceSettings();
        mMotion.position = s.mWorldPosition;
        mMotion.yawDeg = s.mWorldRotation.y;
        if (clearAirborne)
        {
            mMotion.verticalVelocity = 0.0f;
            mMotion.airborne = false;
            mMotion.grounded = true;
            mMotion.speed = 0.0f;
            mHorizontalVelocity = glm::vec3(0.0f);
        }
    }

    void CharacterController::HoldPreviousGround(const TerrainQuery& terrain,
                                                 const glm::vec3& prevPos,
                                                 float stepUp,
                                                 float stepDown,
                                                 float minGroundNormalY,
                                                 glm::vec3& candidatePos)
    {
        candidatePos = prevPos;
        mHorizontalVelocity = glm::vec3(0.0f);
        const glm::vec3 holdFrom(prevPos.x, prevPos.y + stepUp + 0.02f, prevPos.z);
        const glm::vec3 holdTo(prevPos.x, prevPos.y - stepDown, prevPos.z);
        const TerrainProbeResult holdHit = terrain.raycast(holdFrom, holdTo);
        if (holdHit.hit && holdHit.normal.y >= minGroundNormalY && holdHit.point.y <= prevPos.y + stepUp + 0.01f)
        {
            candidatePos.y = holdHit.point.y;
        }
        mMotion.grounded = true;
        mMotion.airborne = false;
    }

    void CharacterController::ResolveGroundedSteepSlope(float deltaTime,
                                                        const TerrainQuery& terrain,
                                                        const glm::vec3& prevPos,
                                                        const TerrainProbeResult& hit,
                                                        float stepUp,
                                                        float stepDown,
                                                        float minGroundNormalY,
                                                        float maxAllowedY,
                                                        glm::vec3& candidatePos)
    {
        // KCC grounded steep-slope handling (normal.y < cos(maxSlopeAngleDeg)):
        // Distinguish non-ascending downhill descent, uphill lateral contour sliding,
        // and unsupported downhill gravity slide (including when holding uphill input mid-cliff).
        constexpr float kMinSlideableNormalY = 0.35f; // ~70 deg: steeper faces drop straight to airborne

        const glm::vec3 moveXZ(candidatePos.x - prevPos.x, 0.0f, candidatePos.z - prevPos.z);
        const float moveLenXZ = glm::length(moveXZ);
        const glm::vec3 slopeN =
                glm::length(hit.normal) > 1e-5f ? glm::normalize(hit.normal) : glm::vec3(0.0f, 1.0f, 0.0f);
        const glm::vec3 slopeNXZ(slopeN.x, 0.0f, slopeN.z);
        const float slopeNXZLen = glm::length(slopeNXZ);
        const glm::vec3 downhillDir = slopeNXZLen > 1e-4f ? (slopeNXZ / slopeNXZLen) : glm::vec3(0.0f);

        auto dropAirborneFromCliff = [&](const glm::vec3& xzPos, float floorGuardY)
        {
            candidatePos.x = xzPos.x;
            candidatePos.z = xzPos.z;
            mMotion.grounded = false;
            mMotion.airborne = true;
            mMotion.verticalVelocity -= mProfile->gravity * deltaTime;
            candidatePos.y = std::max(floorGuardY, prevPos.y + mMotion.verticalVelocity * deltaTime);
        };

        auto slideDownhill = [&](const glm::vec3& surfNormal)
        {
            const glm::vec3 n =
                    glm::length(surfNormal) > 1e-5f ? glm::normalize(surfNormal) : glm::vec3(0.0f, 1.0f, 0.0f);
            const glm::vec3 nXZ(n.x, 0.0f, n.z);
            const float nXZLen = glm::length(nXZ);
            const glm::vec3 dir = nXZLen > 1e-4f ? (nXZ / nXZLen) : glm::vec3(0.0f);

            // Near-vertical cliff face (> ~70 deg): detach cleanly into airborne fall instead of gluing to the wall.
            if (n.y < kMinSlideableNormalY)
            {
                const glm::vec3 pushXZ = prevPos + dir * std::min(0.02f, 1.2f * std::max(0.0f, deltaTime));
                dropAirborneFromCliff(pushXZ, prevPos.y - stepDown);
                return;
            }
            if (nXZLen <= 1e-4f)
            {
                HoldPreviousGround(terrain, prevPos, stepUp, stepDown, minGroundNormalY, candidatePos);
                return;
            }

            const float slideSpeed = std::clamp(2.5f * nXZLen, 0.5f, 3.0f);
            const glm::vec3 slideXZ = dir * (slideSpeed * std::max(0.0f, deltaTime));
            glm::vec3 slidePos = prevPos + slideXZ;
            if (terrain.capsuleSweep && glm::length(slideXZ) > 1e-6f)
            {
                const float instScale = std::max(0.05f, mInstance->GetScale());
                const TerrainCapsuleSweepResult swSlide = terrain.capsuleSweep(
                        prevPos,
                        slideXZ,
                        terrain.capsuleRadius * instScale,
                        terrain.capsuleHeight * instScale,
                        stepUp,
                        terrain.maxSlopeAngleDeg,
                        /*grounded=*/true);
                slidePos.x = swSlide.endFootPos.x;
                slidePos.z = swSlide.endFootPos.z;
            }
            const glm::vec3 sFrom(slidePos.x, prevPos.y + stepUp + 0.02f, slidePos.z);
            const glm::vec3 sTo(slidePos.x, prevPos.y - stepDown, slidePos.z);
            const TerrainProbeResult sHit = terrain.raycast(sFrom, sTo);
            if (sHit.hit && sHit.point.y <= prevPos.y + 1e-3f)
            {
                if (sHit.normal.y >= kMinSlideableNormalY)
                {
                    candidatePos = glm::vec3(slidePos.x, sHit.point.y, slidePos.z);
                    mHorizontalVelocity = dir * slideSpeed;
                    mMotion.grounded = true;
                    mMotion.airborne = false;
                }
                else
                {
                    dropAirborneFromCliff(slidePos, sHit.point.y + 0.01f);
                }
            }
            else if (!sHit.hit)
            {
                dropAirborneFromCliff(slidePos, -std::numeric_limits<float>::infinity());
            }
            else
            {
                HoldPreviousGround(terrain, prevPos, stepUp, stepDown, minGroundNormalY, candidatePos);
            }
        };

        // Hold prevPos ONLY if prevPos itself rests on walkable ground; if already mid-cliff on an
        // unsupported steep slope, slide downhill under gravity instead of Spider-Man hovering.
        auto holdOrSlideIfUnsupported = [&]()
        {
            const glm::vec3 holdFrom(prevPos.x, prevPos.y + stepUp + 0.02f, prevPos.z);
            const glm::vec3 holdTo(prevPos.x, prevPos.y - stepDown, prevPos.z);
            const TerrainProbeResult holdHit = terrain.raycast(holdFrom, holdTo);
            if (holdHit.hit && holdHit.normal.y >= minGroundNormalY && holdHit.point.y <= prevPos.y + stepUp + 0.01f)
            {
                candidatePos = glm::vec3(prevPos.x, holdHit.point.y, prevPos.z);
                mHorizontalVelocity = glm::vec3(0.0f);
                mMotion.grounded = true;
                mMotion.airborne = false;
            }
            else if (holdHit.hit)
            {
                slideDownhill(holdHit.normal);
            }
            else
            {
                dropAirborneFromCliff(prevPos, -std::numeric_limits<float>::infinity());
            }
        };

        // Strict non-ascending downhill check (any uphill dot < 0 routes to lateral contour slide).
        const bool steppingDown = hit.point.y <= prevPos.y + 1e-3f;
        const bool movingDownhill =
                moveLenXZ > 1e-5f && (slopeNXZLen <= 1e-4f || glm::dot(moveXZ, downhillDir) >= 0.0f);

        if (steppingDown && movingDownhill)
        {
            // Walking downhill / stepping off a steep rock/ridge facet: never snap back to prevPos.
            // Keep grounded on slideable slopes (<= ~70 deg) so small rough-terrain bumps never trigger
            // false JumpStart/Fall animations; detach into airborne off near-vertical cliffs (> ~70 deg).
            if (slopeN.y >= kMinSlideableNormalY)
            {
                candidatePos.y = hit.point.y;
                mMotion.grounded = true;
                mMotion.airborne = false;
            }
            else
            {
                dropAirborneFromCliff(candidatePos, hit.point.y + 0.01f);
            }
            return;
        }

        if (moveLenXZ > 1e-5f && slopeNXZLen > 1e-4f)
        {
            // Pushing uphill or diagonally into a steep slope: strip any uphill component and slide laterally
            // along the slope contour, strictly forbidding elevation gain on non-walkable facets.
            const float intoSlope = glm::dot(moveXZ, downhillDir);
            glm::vec3 slideXZ = moveXZ;
            if (intoSlope < 0.0f)
            {
                slideXZ -= downhillDir * intoSlope;
            }
            if (glm::length(slideXZ) > 1e-5f)
            {
                glm::vec3 slidePos = prevPos + slideXZ;
                if (terrain.capsuleSweep)
                {
                    const float instScale = std::max(0.05f, mInstance->GetScale());
                    const TerrainCapsuleSweepResult swSlide = terrain.capsuleSweep(
                            prevPos,
                            slideXZ,
                            terrain.capsuleRadius * instScale,
                            terrain.capsuleHeight * instScale,
                            stepUp,
                            terrain.maxSlopeAngleDeg,
                            /*grounded=*/true);
                    slidePos.x = swSlide.endFootPos.x;
                    slidePos.z = swSlide.endFootPos.z;
                }
                const glm::vec3 sFrom(slidePos.x, prevPos.y + stepUp + 0.02f, slidePos.z);
                const glm::vec3 sTo(slidePos.x, prevPos.y - stepDown, slidePos.z);
                const TerrainProbeResult sHit = terrain.raycast(sFrom, sTo);
                if (sHit.hit && sHit.point.y <= maxAllowedY &&
                    (sHit.normal.y >= minGroundNormalY ||
                     (sHit.point.y <= prevPos.y + 1e-4f && sHit.normal.y >= kMinSlideableNormalY)))
                {
                    candidatePos = glm::vec3(slidePos.x, sHit.point.y, slidePos.z);
                    const float vn = glm::dot(mHorizontalVelocity, downhillDir);
                    if (vn < 0.0f)
                    {
                        mHorizontalVelocity -= downhillDir * vn;
                    }
                    mMotion.grounded = true;
                    mMotion.airborne = false;
                    return;
                }
            }
            holdOrSlideIfUnsupported();
            return;
        }

        if (moveLenXZ <= 1e-5f && steppingDown)
        {
            // Standing idle on an unsupported steep slope: slide downhill (or fall off near-vertical cliffs).
            slideDownhill(slopeN);
            return;
        }

        holdOrSlideIfUnsupported();
    }

    // Gameplay movement, owned here: the state machine only tells us how fast it wants to go.
    void CharacterController::Move(float deltaTime, const TerrainQuery* terrain)
    {
        if (!mProfile || !mInstance)
        {
            return;
        }
        InstanceSettings s = mInstance->GetInstanceSettings();
        mMotion.position = s.mWorldPosition;
        mMotion.yawDeg = s.mWorldRotation.y;

        // When an external system (e.g. Root Motion / Motion Warping interaction) owns the root,
        // keep MotionState synced to the instance transform and skip WASD, gravity & terrain snap.
        if (mExternalRootControl)
        {
            mMotion.speed = 0.0f;
            mMotion.verticalVelocity = 0.0f;
            mMotion.airborne = false;
            mMotion.grounded = true;
            mMotion.movementLocked = true;
            mHorizontalVelocity = glm::vec3(0.0f);
            return;
        }

        mMotion.movementLocked = mAnim.movementLock;

        const bool canMove = !mAnim.dead && !mMotion.movementLocked;
        if (canMove && mInput.hasTargetYaw)
        {
            const float errDeg = WrapDeltaDeg(mInput.targetYawDeg, mMotion.yawDeg);
            const float maxStep = std::max(0.0f, mInput.targetYawRateDeg) * std::max(0.0f, deltaTime);
            mMotion.yawDeg += std::clamp(errDeg, -maxStep, maxStep);
            if (mMotion.yawDeg > 180.0f || mMotion.yawDeg <= -180.0f)
            {
                mMotion.yawDeg = WrapDeltaDeg(mMotion.yawDeg, 0.0f);
            }
        }
        else if (canMove && mInput.turn != 0.0f)
        {
            mMotion.yawDeg -= mInput.turn * mProfile->turnDegPerSec * deltaTime;
        }

        float speed = 0.0f;
        glm::vec3 velocity(0.0f);
        const float rawLen = std::hypot(mInput.moveX, mInput.moveY);
        const float magnitude = mInput.MoveMagnitude();
        const float yaw = glm::radians(mMotion.yawDeg);
        const glm::vec3 forward(-std::sin(yaw), 0.0f, -std::cos(yaw));
        const glm::vec3 right(std::cos(yaw), 0.0f, -std::sin(yaw));

        if (!canMove)
        {
            mHorizontalVelocity = glm::vec3(0.0f);
        }
        else if (mMotion.airborne)
        {
            // Preserve horizontal takeoff momentum in the air, plus smooth Air Control steering when WASD is held.
            if (rawLen > 1e-5f)
            {
                const glm::vec3 local(mInput.moveX / rawLen, 0.0f, mInput.moveY / rawLen);
                const glm::vec3 desiredDir = forward * local.z + right * local.x;
                const float curHorizSpeed = glm::length(mHorizontalVelocity);
                const float airInputSpeed = magnitude * SpeedForRow(mProfile.get(), "stand", mInput.run);
                const float targetAirSpeed = std::min(mProfile->sprintSpeed, std::max(curHorizSpeed, airInputSpeed));
                const glm::vec3 targetVel = desiredDir * targetAirSpeed;
                const glm::vec3 diff = targetVel - mHorizontalVelocity;
                const float diffLen = glm::length(diff);
                const float maxDelta = 8.0f * std::max(0.0f, deltaTime);
                if (diffLen > maxDelta && diffLen > 1e-5f)
                {
                    mHorizontalVelocity += (diff / diffLen) * maxDelta;
                }
                else
                {
                    mHorizontalVelocity = targetVel;
                }
            }
            velocity = mHorizontalVelocity;
            speed = glm::length(velocity);
        }
        else if (rawLen > 1e-5f && mAnim.moveSpeed > 0.0f)
        {
            speed = mCarryLocomotionActive ? std::min(mAnim.moveSpeed, mCarryMaxSpeedMps) : mAnim.moveSpeed;
            const glm::vec3 local(mInput.moveX / rawLen, 0.0f, mInput.moveY / rawLen);
            velocity = (forward * local.z + right * local.x) * speed;
            mHorizontalVelocity = velocity;
        }
        else if (mAnim.allowBraking)
        {
            // Smooth braking glide when releasing WASD out of Sprint (SprintEnter / SprintLoop / SprintExit).
            const float curLen = glm::length(mHorizontalVelocity);
            const float decel = 14.0f * std::max(0.0f, deltaTime);
            if (curLen > decel && curLen > 1e-4f)
            {
                mHorizontalVelocity *= (curLen - decel) / curLen;
                velocity = mHorizontalVelocity;
                speed = curLen - decel;
            }
            else
            {
                mHorizontalVelocity = glm::vec3(0.0f);
            }
        }
        else
        {
            mHorizontalVelocity = glm::vec3(0.0f);
        }
        mMotion.speed = speed;

        if (terrain != nullptr && terrain->raycast)
        {
            const float stepUp = std::clamp(terrain->maxStepHeight, 0.0f, 1.5f);
            const float stepDown = std::max(stepUp, 0.35f);
            const float minGroundNormalY = std::cos(glm::radians(std::clamp(terrain->maxSlopeAngleDeg, 0.0f, 89.0f)));

            if (terrain->previewOnly)
            {
                const glm::vec3 rayFrom(mMotion.position.x, mMotion.position.y + stepUp + 0.02f, mMotion.position.z);
                const glm::vec3 rayTo(mMotion.position.x, mMotion.position.y - stepDown, mMotion.position.z);
                (void)terrain->raycast(rayFrom, rayTo);
            }
            else
            {
                const glm::vec3 prevPos = mMotion.position;
                const glm::vec3 desiredDeltaXZ(velocity.x * deltaTime, 0.0f, velocity.z * deltaTime);
                glm::vec3 candidatePos = prevPos + desiredDeltaXZ;

                // Continuous solid capsule sweep (5A + 4C-1) runs BEFORE ground snapping for BOTH grounded
                // and airborne movement so characters slide along walls/boxes and never tunnel into hollow MeshShapes.
                bool steppedUpFromSweep = false;
                float sweptFootY = prevPos.y;
                if (terrain->capsuleSweep && glm::length(desiredDeltaXZ) > 1e-6f)
                {
                    const float instScale = std::max(0.05f, mInstance->GetScale());
                    const TerrainCapsuleSweepResult sw = terrain->capsuleSweep(
                            prevPos,
                            desiredDeltaXZ,
                            terrain->capsuleRadius * instScale,
                            terrain->capsuleHeight * instScale,
                            stepUp,
                            terrain->maxSlopeAngleDeg,
                            !mMotion.airborne);
                    candidatePos.x = sw.endFootPos.x;
                    candidatePos.z = sw.endFootPos.z;
                    steppedUpFromSweep = sw.steppedUp;
                    sweptFootY = sw.endFootPos.y;
                    if (!mMotion.airborne && sw.endFootPos.y > prevPos.y)
                    {
                        candidatePos.y = sw.endFootPos.y;
                    }
                    if (sw.hitWall && glm::length(sw.wallNormal) > 1e-4f)
                    {
                        const float vn = glm::dot(mHorizontalVelocity, sw.wallNormal);
                        if (vn < 0.0f)
                        {
                            mHorizontalVelocity -= sw.wallNormal * vn;
                        }
                    }
                }

                if (!mMotion.airborne)
                {
                    // Standing on ground: do not apply gravity. Avoid double-stacking stepUp above a
                    // capsule-verified ramp ascent, and allow smooth low-FPS steep slope climbing up to candidatePos.y.
                    mMotion.verticalVelocity = 0.0f;
                    const float rayStartY = std::max(prevPos.y + stepUp + 0.02f, candidatePos.y + 0.10f);
                    const glm::vec3 rayFrom(candidatePos.x, rayStartY, candidatePos.z);
                    const glm::vec3 rayTo(candidatePos.x, prevPos.y - stepDown, candidatePos.z);
                    const TerrainProbeResult hit = terrain->raycast(rayFrom, rayTo);
                    if (hit.hit)
                    {
                        const bool walkableSlope = hit.normal.y >= minGroundNormalY;
                        const float maxAllowedY = std::max(prevPos.y + stepUp + 0.05f, candidatePos.y + 0.08f);
                        const bool climbableStep = hit.point.y <= maxAllowedY;
                        if (walkableSlope && climbableStep)
                        {
                            candidatePos.y = steppedUpFromSweep ? std::max(hit.point.y, sweptFootY) : hit.point.y;
                            mMotion.grounded = true;
                            mMotion.airborne = false;
                        }
                        else if (climbableStep && !walkableSlope)
                        {
                            ResolveGroundedSteepSlope(deltaTime,
                                                      *terrain,
                                                      prevPos,
                                                      hit,
                                                      stepUp,
                                                      stepDown,
                                                      minGroundNormalY,
                                                      maxAllowedY,
                                                      candidatePos);
                        }
                        else
                        {
                            // Unclimbable height jump (> maxAllowedY): block horizontal advance and hold ground.
                            HoldPreviousGround(*terrain, prevPos, stepUp, stepDown, minGroundNormalY, candidatePos);
                        }
                    }
                    else
                    {
                        // Stepped off a ledge: leave ground and start falling under gravity.
                        mMotion.grounded = false;
                        mMotion.airborne = true;
                        mMotion.verticalVelocity -= mProfile->gravity * deltaTime;
                        candidatePos.y = prevPos.y + mMotion.verticalVelocity * deltaTime;
                    }
                }
                else
                {
                    // Airborne: integrate gravity; only snap to ground while descending (vy <= 0).
                    mMotion.verticalVelocity -= mProfile->gravity * deltaTime;
                    candidatePos.y = prevPos.y + mMotion.verticalVelocity * deltaTime;
                    if (mMotion.verticalVelocity <= 0.0f)
                    {
                        const glm::vec3 rayFrom(candidatePos.x, prevPos.y + std::max(0.15f, stepUp * 0.5f), candidatePos.z);
                        const glm::vec3 rayTo(candidatePos.x, candidatePos.y - 0.05f, candidatePos.z);
                        const TerrainProbeResult hit = terrain->raycast(rayFrom, rayTo);
                        if (hit.hit && hit.point.y >= candidatePos.y - 0.05f)
                        {
                            if (hit.normal.y >= minGroundNormalY)
                            {
                                candidatePos.y = hit.point.y;
                                mMotion.verticalVelocity = 0.0f;
                                mMotion.airborne = false;
                                mMotion.grounded = true;
                            }
                            else
                            {
                                // Steep non-walkable slope: prevent tunneling through single-sided terrain mesh
                                // and slide downhill along the slope surface while staying airborne.
                                candidatePos.y = std::max(candidatePos.y, hit.point.y + 0.01f);
                                const glm::vec3 slopeN =
                                        glm::length(hit.normal) > 1e-5f ? glm::normalize(hit.normal) : glm::vec3(0.0f, 1.0f, 0.0f);
                                glm::vec3 vel3(mHorizontalVelocity.x, mMotion.verticalVelocity, mHorizontalVelocity.z);
                                const float vn = glm::dot(vel3, slopeN);
                                if (vn < 0.0f)
                                {
                                    vel3 -= slopeN * vn;
                                }
                                const glm::vec3 nXZ(slopeN.x, 0.0f, slopeN.z);
                                const float nXZLen = glm::length(nXZ);
                                if (nXZLen > 1e-4f)
                                {
                                    const glm::vec3 slideDir = nXZ / nXZLen;
                                    if (glm::dot(glm::vec3(vel3.x, 0.0f, vel3.z), slideDir) < 1.5f)
                                    {
                                        vel3.x += slideDir.x * (mProfile->gravity * 0.5f * deltaTime);
                                        vel3.z += slideDir.z * (mProfile->gravity * 0.5f * deltaTime);
                                    }
                                }
                                mHorizontalVelocity = glm::vec3(vel3.x, 0.0f, vel3.z);
                                mMotion.verticalVelocity = std::min(0.0f, vel3.y);
                            }
                        }
                    }
                }
                mMotion.position = candidatePos;
                // Sync grounded locomotion animation speed to actual horizontal displacement so being
                // genuinely blocked by a wall stops walk-in-place moonwalking.
                if (!mMotion.airborne && deltaTime > 1e-5f && glm::length(desiredDeltaXZ) > 1e-5f)
                {
                    const float actualSpeedXZ = std::hypot(candidatePos.x - prevPos.x, candidatePos.z - prevPos.z) / deltaTime;
                    mMotion.speed = std::min(mMotion.speed, actualSpeedXZ);
                }
            }
        }
        else
        {
            // Fallback (scenes without terrain meshes, e.g. unit tests): simple floor at y = 0.
            if (mMotion.airborne)
            {
                mMotion.verticalVelocity -= mProfile->gravity * deltaTime;
                velocity.y = mMotion.verticalVelocity;
            }
            mMotion.position += velocity * deltaTime;
            if (mMotion.airborne && mMotion.position.y <= 0.0f && mMotion.verticalVelocity <= 0.0f)
            {
                mMotion.position.y = 0.0f;
                mMotion.verticalVelocity = 0.0f;
                mMotion.airborne = false;
                mMotion.grounded = true;
            }
        }

        s.mWorldPosition = mMotion.position;
        s.mWorldRotation.y = mMotion.yawDeg;
        mInstance->SetInstanceSettings(s);
    }

    void CharacterController::ApplyPush(const glm::vec3& delta)
    {
        if (!mInstance || (delta.x == 0.0f && delta.y == 0.0f && delta.z == 0.0f))
        {
            return;
        }
        InstanceSettings s = mInstance->GetInstanceSettings();
        s.mWorldPosition += delta;
        mMotion.position = s.mWorldPosition;
        // Remove any horizontal velocity component pushing into the obstacle normal so airborne/gliding
        // characters slide cleanly along walls instead of fighting Jolt pushback every frame.
        const glm::vec3 pushXZ(delta.x, 0.0f, delta.z);
        const float pushLen = glm::length(pushXZ);
        if (pushLen > 1e-5f)
        {
            const glm::vec3 pushDir = pushXZ / pushLen;
            const float vn = glm::dot(mHorizontalVelocity, pushDir);
            if (vn < 0.0f)
            {
                mHorizontalVelocity -= pushDir * vn;
            }
        }
        mInstance->SetInstanceSettings(s);
    }

    CharacterController::GraphNodes* CharacterController::ResolveNodes(ModelAndInstanceData& scene)
    {
        if (!mInstance || !mGraphAsset)
        {
            return nullptr;
        }
        // Decision R4A: if an Agent is explicitly forced/pinned to Tier C (Tracks), pause graph
        // construction and state machine animation evaluation instead of building an unticked PerNpc graph.
        const EvalMode requested = mInstance->GetEffectiveEvalMode();
        if (requested == EvalMode::Tracks)
        {
            return nullptr;
        }
        const EvalMode mode = AnimationSystem::EffectiveMode(*mInstance->GetModel(), requested);
        AnimGraphInstance* graph = mInstance->EnsureGraph(mode, scene.miTrackGlobalTimeSec);
        if (graph == nullptr)
        {
            return nullptr;
        }
        if (graph != mNodes.graph || mGraphAsset->Revision != mNodes.revision || graph->FindNode(kLocoSelectNodeName) != mNodes.locoSelect)
        {
            mNodes.graph = graph;
            mNodes.revision = mGraphAsset->Revision;
            mNodes.locoSelect = graph->FindNode<CrossfadeSelect>(kLocoSelectNodeName);
            mNodes.stand = graph->FindNode<BlendSpace2D>(kStandNodeName);
            mNodes.crouch = graph->FindNode<BlendSpace2D>(kCrouchNodeName);
            mNodes.carry = graph->FindNode<BlendSpace2D>(kCarryNodeName);
            mNodes.aim = graph->FindNode<BlendSpace1D>(kAimNodeName);
            mNodes.upperBodyLayer = graph->FindNode<LayeredBlend>(kUpperBodyLayerNodeName);
            mNodes.landAdditive = graph->FindNode<AdditiveBlend>("LandAdditive");
            mNodes.landAdditiveClip = graph->FindNode<ClipPlayer>("LandAdditiveClip");
            mNodes.upperBodySlot = graph->FindSlot(kUpperBodySlot);
            mNodes.fullBodySlot = graph->FindSlot(kFullBodySlot);
            mAppliedLocoSelect.clear();
            if (mNodes.locoSelect != nullptr)
            {
                mNodes.locoSelect->BlendTimeSec = mProfile ? mProfile->locoBlendSec : 0.2f;
            }
            graph->OnNotify = [this](std::string_view slot, std::string_view notify)
            {
                fmt::print("character: notify {}:{}\n", slot, notify);
                mNotifies.push_back(fmt::format("{}:{}", slot, notify));
                while (mNotifies.size() > 16)
                {
                    mNotifies.pop_front();
                }
                if (mManager)
                {
                    Event e;
                    e.id = mManager->Definition().FindEvent("Notify");
                    e.payload = std::string(notify);
                    if (e.id != kInvalidEventId)
                    {
                        mManager->DispatchEvent(e);
                    }
                }
            };
        }
        return &mNodes;
    }

    void CharacterController::ReadFeedback(ModelAndInstanceData& scene)
    {
        GraphNodes* nodes = ResolveNodes(scene);
        mFeedback = GraphFeedback{};
        if (nodes == nullptr)
        {
            return;
        }
        if (nodes->locoSelect != nullptr)
        {
            mFeedback.locoDone = nodes->locoSelect->IsActiveDone();
            mFeedback.locoFading = nodes->locoSelect->IsFading();
        }
        mFeedback.upperBodyIdle = nodes->upperBodySlot == nullptr || nodes->upperBodySlot->IsIdle();
        mFeedback.fullBodyIdle = nodes->fullBodySlot == nullptr || nodes->fullBodySlot->IsIdle();
    }

    void CharacterController::Update(float deltaTime, ModelAndInstanceData& scene, const TerrainQuery* terrain)
    {
        if (!mManager || !mInstance)
        {
            return;
        }
        // The instance may have been deleted from the scene behind our back.
        if (std::find(scene.miModelInstances.begin(), scene.miModelInstances.end(), mInstance) ==
            scene.miModelInstances.end())
        {
            Detach();
            return;
        }
        mLastDeltaTime = deltaTime;
        Move(deltaTime, terrain);
        ReadFeedback(scene);
        mManager->Update(deltaTime);
        UpdateRequests();
        ApplyVisuals(scene);
    }

    void CharacterController::ApplyVisuals(ModelAndInstanceData& scene)
    {
        GraphNodes* nodes = ResolveNodes(scene);
        if (nodes == nullptr || !mProfile)
        {
            return;
        }
        const float dt = std::max(0.0f, mLastDeltaTime);

        // locomotion rings: eased speed and direction
        const float speedStep = mProfile->speedBlendRatePerSec * dt;
        mEasedSpeed += std::clamp(mMotion.speed - mEasedSpeed, -speedStep, speedStep);
        const float magnitude = mInput.MoveMagnitude();
        if (magnitude > 0.0f)
        {
            const float target = glm::degrees(std::atan2(mInput.moveX, mInput.moveY)); // 0 = forward, 90 = right
            float delta = std::fmod(target - mEasedDirectionDeg + 540.0f, 360.0f) - 180.0f;
            const float dirStep = mProfile->directionBlendRateDegPerSec * dt;
            delta = std::clamp(delta, -dirStep, dirStep);
            mEasedDirectionDeg = std::fmod(mEasedDirectionDeg + delta + 360.0f, 360.0f);
        }
        if (nodes->stand != nullptr)
        {
            nodes->stand->InputX = mEasedDirectionDeg;
            nodes->stand->InputY = mEasedSpeed;
        }
        if (nodes->crouch != nullptr)
        {
            nodes->crouch->InputX = mEasedDirectionDeg;
            nodes->crouch->InputY = mEasedSpeed;
        }
        if (nodes->carry != nullptr)
        {
            nodes->carry->InputX = mEasedDirectionDeg;
            nodes->carry->InputY = mEasedSpeed;
        }

        // selector (Decision 2A: route grounded Stand -> Carry BlendSpace2D while carrying two-handed boxes)
        const std::string desiredLocoSelect =
                (mCarryLocomotionActive && mAnim.locoSelect == "stand" && nodes->carry != nullptr)
                        ? std::string("carry")
                        : mAnim.locoSelect;
        bool exitedJumpLandFast = false;
        if (nodes->locoSelect != nullptr && desiredLocoSelect != mAppliedLocoSelect)
        {
            const bool fastJumpStart = (desiredLocoSelect == "jump_start");
            // Decision 6A: crisp 0.08 s exit crossfade when cancelling JumpLand directly into running stride.
            const bool fastLandExit = (mAppliedLocoSelect == "jump_land" && desiredLocoSelect != "jump_land" && magnitude > 0.05f);
            nodes->locoSelect->BlendTimeSec =
                    fastJumpStart ? 0.06f : (fastLandExit ? 0.08f : (mProfile ? mProfile->locoBlendSec : 0.2f));
            if (nodes->locoSelect->SetActiveByName(desiredLocoSelect, mAnim.locoRestart))
            {
                mAppliedLocoSelect = desiredLocoSelect;
                exitedJumpLandFast = fastLandExit;
                // Skip the first 2 ground crouch anticipation frames of Jump_Start (t = 0.00..0.067 s)
                // since physics launches immediately at v0 on Space press.
                if (fastJumpStart &&
                    nodes->locoSelect->ActiveIndex >= 0 &&
                    static_cast<size_t>(nodes->locoSelect->ActiveIndex) < nodes->locoSelect->Inputs.size())
                {
                    if (auto* jumpClip = dynamic_cast<ClipPlayer*>(
                                nodes->locoSelect->Inputs[static_cast<size_t>(nodes->locoSelect->ActiveIndex)].LinkedNode))
                    {
                        jumpClip->Time = 0.07f;
                    }
                }
            }
            else
            {
                PushLog(fmt::format("graph has no LocoSelect input '{}'", desiredLocoSelect));
                mAppliedLocoSelect = desiredLocoSelect; // report once
            }
        }

        // Decision 6A: moving JumpLand Additive knee-bend cushion (zero B-tier slots when Alpha == 0).
        // Defer launching the envelope until JumpLand exits to Stand so Base Jump_Land and LandAdditive
        // never double-stack into an exaggerated squat; cancel immediately on bunny-hop re-takeoff or death.
        constexpr float kLandAdditiveDurationSec = 0.22f;
        constexpr float kLandAdditiveStartTimeSec = 0.08f;
        constexpr float kLandAdditivePeakAlpha = 0.25f;
        const StateId deadId = (mShared && mShared->definition) ? mShared->definition->FindState("Dead") : kInvalidStateId;
        const bool isDead = (mManager != nullptr && deadId != kInvalidStateId && mManager->IsActive(deadId));
        if (mMotion.airborne || isDead)
        {
            mAnim.landAdditiveTrigger = false;
            mPendingLandAdditive = false;
            mLandAdditiveTimer = 0.0f;
        }
        else
        {
            if (mAnim.landAdditiveTrigger)
            {
                mAnim.landAdditiveTrigger = false;
                if (mAppliedLocoSelect == "jump_land")
                {
                    mPendingLandAdditive = true;
                }
                else
                {
                    mPendingLandAdditive = false;
                    mLandAdditiveTimer = kLandAdditiveDurationSec;
                    if (nodes->landAdditiveClip != nullptr)
                    {
                        nodes->landAdditiveClip->Time = kLandAdditiveStartTimeSec;
                    }
                }
            }
            if (mPendingLandAdditive && mAppliedLocoSelect != "jump_land")
            {
                mPendingLandAdditive = false;
                if (exitedJumpLandFast || magnitude > 0.05f)
                {
                    mLandAdditiveTimer = kLandAdditiveDurationSec;
                    if (nodes->landAdditiveClip != nullptr)
                    {
                        nodes->landAdditiveClip->Time = kLandAdditiveStartTimeSec;
                    }
                }
            }
        }
        if (mLandAdditiveTimer > 0.0f)
        {
            mLandAdditiveTimer = std::max(0.0f, mLandAdditiveTimer - dt);
        }
        if (nodes->landAdditive != nullptr)
        {
            if (mLandAdditiveTimer > 0.0f)
            {
                const float u = 1.0f - (mLandAdditiveTimer / kLandAdditiveDurationSec); // 0 -> 1
                // Smooth 0.055 s attack (0..0.25) and natural 0.165 s decay (0.25..1.0), peak 0.25 (~10 cm knee dip).
                const float env = (u < 0.25f) ? (u / 0.25f) : std::pow(1.0f - (u - 0.25f) / 0.75f, 1.6f);
                nodes->landAdditive->Alpha = std::clamp(env * kLandAdditivePeakAlpha, 0.0f, 1.0f);
            }
            else
            {
                nodes->landAdditive->Alpha = 0.0f;
            }
        }

        // Decision 2A + Airborne Foot IK gating: feed airborne state & runtime Idle stance mirroring to IKTargetContext.
        if (nodes->graph != nullptr)
        {
            IKTargetContext& ikCtx = nodes->graph->IKTargets();
            ikCtx.isAirborne = mMotion.airborne;
            if (!mMotion.airborne && mMotion.speed > 0.35f && ikCtx.hasPreIKFootSample)
            {
                // Canonical forward is -Z: smaller Z means farther forward.
                if (ikCtx.preIKFootRModel.z < ikCtx.preIKFootLModel.z - 0.025f)
                {
                    mWantMirroredIdle = true;
                }
                else if (ikCtx.preIKFootLModel.z < ikCtx.preIKFootRModel.z - 0.025f)
                {
                    mWantMirroredIdle = false;
                }
            }
            const bool inStandIdle = (mAnim.locoSelect == "stand" && !mMotion.airborne && mMotion.speed < 0.25f);
            const float targetMirror = (inStandIdle && mWantMirroredIdle) ? 1.0f : 0.0f;
            const float halfLife = (targetMirror > mIdleMirrorAlpha) ? 0.10f : 0.08f;
            const float k = (dt > 0.0f) ? (1.0f - std::exp(-0.693147f * dt / halfLife)) : 1.0f;
            mIdleMirrorAlpha += (targetMirror - mIdleMirrorAlpha) * k;
            if (mIdleMirrorAlpha < 1e-3f && targetMirror == 0.0f)
            {
                mIdleMirrorAlpha = 0.0f;
            }
            ikCtx.idleMirrorAlpha = mIdleMirrorAlpha;
        }

        // upper body layer + aim offset
        const float alphaTarget = mInput.aim || mAnim.upperBodyAlphaTarget > 0.0f ? mAnim.upperBodyAlphaTarget : 0.0f;
        const float alphaStep = mProfile->alphaBlendRatePerSec * dt;
        mEasedAlpha += std::clamp(alphaTarget - mEasedAlpha, -alphaStep, alphaStep);
        if (nodes->upperBodyLayer != nullptr)
        {
            // the slot's montages always show through; the aim pose only when armed
            const float slotWeight = nodes->upperBodySlot != nullptr ? nodes->upperBodySlot->MontageWeight() : 0.0f;
            nodes->upperBodyLayer->Alpha = std::max(mEasedAlpha, slotWeight);
        }
        if (nodes->aim != nullptr)
        {
            nodes->aim->Input = std::clamp(0.5f + 0.5f * mInput.aimPitch, 0.0f, 1.0f);
        }

        // CancelAction: fade the slot out (the busy state already left, so the montage name is gone)
        for (const std::string& slot : mAnim.stopSlots)
        {
            nodes->graph->StopMontage(slot, kCancelBlendOutSec);
        }
        mAnim.stopSlots.clear();

        // montage requests
        for (const SlotRequest& r : mAnim.slotRequests)
        {
            const ProfileMontage* pm = mProfile->FindMontage(r.montage);
            if (pm == nullptr || !nodes->graph->PlayMontage(r.slot, pm->desc))
            {
                PushLog(fmt::format("montage '{}' could not be played into slot '{}'", r.montage, r.slot));
            }
        }
        mAnim.slotRequests.clear();
    }

    std::string CharacterController::ActiveStatesText() const
    {
        if (!mManager || !mManager->IsRunning())
        {
            return "(not running)";
        }
        std::string text;
        for (StateId leaf : mManager->ActiveLeaves())
        {
            if (!text.empty())
            {
                text += "  |  ";
            }
            text += mManager->Definition().StatePath(leaf);
        }
        return text;
    }
} // namespace RAnimation
