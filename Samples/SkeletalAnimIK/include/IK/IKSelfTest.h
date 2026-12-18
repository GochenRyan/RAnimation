#pragma once

namespace RAnimation
{
    // Runs headless unit tests for Layer 0/1 IK math, joint limits, twist, GPU IK CPU mirror,
    // IKRigAsset JSON I/O, and AnimGraph IK node USD I/O + B-tier ExecPlan invariants.
    // Returns the number of failed assertions (0 = PASS).
    int RunIKSelfTests();
} // namespace RAnimation
