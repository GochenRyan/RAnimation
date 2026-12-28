#pragma once

namespace RAnimation
{
    // Headless unit tests for GhostReplaySystem (.replay.json RLE I/O, .poses.bin I/O,
    // ghost interval sampling, quantitative jump & A/B metrics, and assertion failure detection).
    // Returns the number of failed checks (0 on pass).
    int RunGhostReplaySelfTests();
} // namespace RAnimation
