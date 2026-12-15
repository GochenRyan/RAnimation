#pragma once

#include <cstdint>

namespace RAnimation
{
    // Evaluation tiers:
    //   Cpu          - legacy alias for CPU-authoritative single-pass evaluation
    //   PerCharacter - A (Hero): CPU-authoritative 1-pass -> 1-slot upload -> batched GPU FK + skinning
    //   PerNpc       - B (Mid NPC): GPU HybridEvaluator / PerNpc batched blending
    //   Tracks       - C (Crowd): GPU shared (clip, phase bucket) tracks; sparse active tracks
    enum class EvalMode : uint8_t
    {
        Cpu = 0,
        PerCharacter,
        PerNpc,
        Tracks,
        Count
    };

    inline const char* EvalModeName(EvalMode mode)
    {
        switch (mode)
        {
        case EvalMode::Cpu:
            return "A: CPU auth";
        case EvalMode::PerCharacter:
            return "A: Hero (CPU auth)";
        case EvalMode::PerNpc:
            return "B: Mid NPC (GPU)";
        case EvalMode::Tracks:
            return "C: Crowd (Tracks)";
        default:
            return "?";
        }
    }

    inline bool EvalModeIsCpuAuthoritative(EvalMode mode)
    {
        return mode == EvalMode::Cpu || mode == EvalMode::PerCharacter;
    }

    inline bool EvalModeUsesTrsTexture(EvalMode mode)
    {
        return mode == EvalMode::PerNpc || mode == EvalMode::Tracks;
    }
} // namespace RAnimation
