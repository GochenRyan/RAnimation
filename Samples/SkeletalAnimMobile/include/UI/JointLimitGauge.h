#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <imgui.h>

#include <IK/IKMath.h>
#include <IK/IKTypes.h>

namespace RAnimation
{
    // Shared live 2D Hinge / 4-Quadrant Swing-Twist joint limit gauge (used by both Win64 T-Pose
    // Skeleton Visualizer and iOS Mobile Drawer so thresholds & visual language stay 100% identical).
    inline void DrawJointLimitGauge2D(const IKJointLimit& lim,
                                      const glm::quat& qDelta,
                                      float uiScale = 1.0f,
                                      const char* idSuffix = "")
    {
        const float s = std::max(0.75f, uiScale);
        constexpr float kPi = 3.14159265359f;
        constexpr float kRadToDeg = 180.0f / kPi;
        const float soft = std::clamp(lim.softness, 0.0f, kMaxJointLimitSoftness);

        if (lim.type == IKLimitType::Hinge)
        {
            const glm::vec3 axis = glm::length(lim.hingeAxis) > 1e-4f
                                           ? glm::normalize(lim.hingeAxis)
                                           : glm::vec3(1.0f, 0.0f, 0.0f);
            glm::quat qSwing, qTwist;
            float angRad = 0.0f;
            DecomposeSwingTwist(qDelta, axis, qSwing, qTwist, angRad);
            float angDeg = angRad * kRadToDeg;
            while (angDeg > 180.0f) angDeg -= 360.0f;
            while (angDeg < -180.0f) angDeg += 360.0f;

            const float availW = ImGui::GetContentRegionAvail().x;
            const float gW = std::max(1.0f, std::min(availW, 210.0f * s));
            const float gH = 148.0f * s;
            const ImVec2 gPos = ImGui::GetCursorScreenPos();
            char btnId[64];
            std::snprintf(btnId, sizeof(btnId), "##HingeGauge_%s", idSuffix);
            ImGui::InvisibleButton(btnId, ImVec2(gW, gH));
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(gPos, ImVec2(gPos.x + gW, gPos.y + gH), IM_COL32(20, 24, 32, 255), 4.0f * s);
            dl->AddRect(gPos, ImVec2(gPos.x + gW, gPos.y + gH), IM_COL32(70, 82, 102, 200), 4.0f * s, 0, 1.0f * s);

            const ImVec2 c(gPos.x + gW * 0.5f, gPos.y + gH * 0.50f);
            const float R = std::min(gW, gH - 26.0f * s) * 0.42f;
            dl->AddCircle(c, R, IM_COL32(60, 72, 92, 180), 36, 1.0f * s);

            const int segs = 32;
            for (int seg = 0; seg < segs; ++seg)
            {
                const float a0 = glm::radians(glm::mix(lim.minAngleDeg, lim.maxAngleDeg, static_cast<float>(seg) / segs)) - kPi * 0.5f;
                const float a1 = glm::radians(glm::mix(lim.minAngleDeg, lim.maxAngleDeg, static_cast<float>(seg + 1) / segs)) - kPi * 0.5f;
                const ImVec2 p0(c.x + std::cos(a0) * R, c.y + std::sin(a0) * R);
                const ImVec2 p1(c.x + std::cos(a1) * R, c.y + std::sin(a1) * R);
                dl->AddTriangleFilled(c, p0, p1, IM_COL32(255, 220, 60, 55));
                dl->AddLine(p0, p1, IM_COL32(255, 220, 60, 230), 2.0f * s);
            }
            dl->AddLine(c, ImVec2(c.x, c.y - R - 4.0f * s), IM_COL32(180, 195, 215, 180), 1.0f * s);

            const float curA = glm::radians(angDeg) - kPi * 0.5f;
            const float span = std::max(1.0f, lim.maxAngleDeg - lim.minAngleDeg);
            const float softMarginDeg = soft * 0.5f * span;
            const bool atLim = (angDeg <= lim.minAngleDeg + 0.5f || angDeg >= lim.maxAngleDeg - 0.5f);
            const bool inSoft = (!atLim) && (soft > 1e-4f) &&
                                (angDeg >= lim.maxAngleDeg - softMarginDeg ||
                                 (lim.minAngleDeg < -0.1f && angDeg <= lim.minAngleDeg + softMarginDeg));
            const ImU32 nCol = atLim ? IM_COL32(255, 70, 70, 255)
                                     : (inSoft ? IM_COL32(255, 220, 55, 255)
                                               : IM_COL32(75, 245, 110, 255));
            dl->AddLine(c, ImVec2(c.x + std::cos(curA) * (R * 1.05f), c.y + std::sin(curA) * (R * 1.05f)), nCol, 2.8f * s);
            dl->AddCircleFilled(c, 3.5f * s, nCol);

            char buf[64];
            std::snprintf(buf, sizeof(buf), "Hinge: %.1f deg [%.0f, %.0f]", angDeg, lim.minAngleDeg, lim.maxAngleDeg);
            dl->AddText(ImVec2(gPos.x + 8.0f * s, gPos.y + gH - 18.0f * s), IM_COL32(220, 232, 245, 240), buf);
            return;
        }

        // Asymmetric 4-quadrant Swing-Twist
        const glm::vec3 tAxis = glm::length(lim.twistAxis) > 1e-4f
                                        ? glm::normalize(lim.twistAxis)
                                        : glm::vec3(0.0f, 1.0f, 0.0f);
        glm::vec3 xAxis = glm::vec3(1.0f, 0.0f, 0.0f);
        if (std::abs(glm::dot(xAxis, tAxis)) > 0.9f) xAxis = glm::vec3(0.0f, 0.0f, 1.0f);
        xAxis = glm::normalize(xAxis - tAxis * glm::dot(xAxis, tAxis));
        const glm::vec3 zAxis = glm::normalize(glm::cross(xAxis, tAxis));

        glm::quat qSwing, qTwist;
        float twistRad = 0.0f;
        DecomposeSwingTwist(qDelta, tAxis, qSwing, qTwist, twistRad);
        float twistDeg = twistRad * kRadToDeg;
        while (twistDeg > 180.0f) twistDeg -= 360.0f;
        while (twistDeg < -180.0f) twistDeg += 360.0f;

        glm::vec3 sv(qSwing.x, qSwing.y, qSwing.z);
        const float slen = glm::length(sv);
        float sxDeg = 0.0f, szDeg = 0.0f;
        if (slen > 1e-5f)
        {
            const float sAng = 2.0f * std::atan2(slen, qSwing.w) * kRadToDeg;
            const glm::vec3 sVec = (sv / slen) * sAng;
            sxDeg = glm::dot(sVec, xAxis);
            szDeg = glm::dot(sVec, zAxis);
        }
        const float lx = std::max(1.0f, sxDeg >= 0.0f ? lim.swingPosXDeg : lim.swingNegXDeg);
        const float lz = std::max(1.0f, szDeg >= 0.0f ? lim.swingPosZDeg : lim.swingNegZDeg);
        const float u = std::sqrt((sxDeg / lx) * (sxDeg / lx) + (szDeg / lz) * (szDeg / lz));

        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float gaugeW = std::max(125.0f * s, (ImGui::GetContentRegionAvail().x - gap) * 0.5f);
        const float gaugeH = 154.0f * s;

        // (a) 2D 4-Quadrant Swing Ellipse Gauge
        {
            const ImVec2 gPos = ImGui::GetCursorScreenPos();
            char btnId[64];
            std::snprintf(btnId, sizeof(btnId), "##SwingGauge_%s", idSuffix);
            ImGui::InvisibleButton(btnId, ImVec2(gaugeW, gaugeH));
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(20, 24, 32, 255), 4.0f * s);
            dl->AddRect(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(70, 82, 102, 200), 4.0f * s, 0, 1.0f * s);

            const ImVec2 c(gPos.x + gaugeW * 0.5f, gPos.y + gaugeH * 0.46f);
            const float maxSpanDeg = std::max({35.0f, lim.swingPosXDeg, lim.swingNegXDeg,
                                               lim.swingPosZDeg, lim.swingNegZDeg,
                                               std::abs(sxDeg), std::abs(szDeg)}) * 1.15f;
            const float R = std::min(gaugeW, gaugeH - 28.0f * s) * 0.42f;
            const float degToPx = R / maxSpanDeg;

            dl->AddLine(ImVec2(c.x - R - 4.0f * s, c.y), ImVec2(c.x + R + 4.0f * s, c.y), IM_COL32(65, 78, 98, 170), 1.0f * s);
            dl->AddLine(ImVec2(c.x, c.y - R - 4.0f * s), ImVec2(c.x, c.y + R + 4.0f * s), IM_COL32(65, 78, 98, 170), 1.0f * s);
            dl->AddText(ImVec2(c.x + R - 12.0f * s, c.y + 2.0f * s), IM_COL32(255, 110, 90, 200), "+X");
            dl->AddText(ImVec2(c.x - R - 6.0f * s, c.y + 2.0f * s), IM_COL32(255, 150, 90, 200), "-X");
            dl->AddText(ImVec2(c.x + 3.0f * s, c.y - R - 6.0f * s), IM_COL32(100, 175, 255, 200), "+Z");
            dl->AddText(ImVec2(c.x + 3.0f * s, c.y + R - 10.0f * s), IM_COL32(120, 210, 255, 200), "-Z");

            const int segs = 48;
            ImVec2 prevOuter{}, prevInner{};
            for (int seg = 0; seg <= segs; ++seg)
            {
                const float phi = (static_cast<float>(seg) / segs) * 2.0f * kPi;
                const float cp = std::cos(phi);
                const float sp = std::sin(phi);
                const float ex = cp * (cp >= 0.0f ? lim.swingPosXDeg : lim.swingNegXDeg);
                const float ez = sp * (sp >= 0.0f ? lim.swingPosZDeg : lim.swingNegZDeg);
                const ImVec2 ptO(c.x + ex * degToPx, c.y - ez * degToPx);
                const ImVec2 ptI(c.x + ex * (1.0f - soft) * degToPx, c.y - ez * (1.0f - soft) * degToPx);
                if (seg > 0)
                {
                    dl->AddTriangleFilled(c, prevOuter, ptO, IM_COL32(255, 150, 50, 38));
                    dl->AddLine(prevOuter, ptO, IM_COL32(255, 150, 50, 235), 2.0f * s);
                    if (soft > 0.01f)
                    {
                        dl->AddLine(prevInner, ptI, IM_COL32(255, 225, 110, 140), 1.0f * s);
                    }
                }
                prevOuter = ptO;
                prevInner = ptI;
            }

            const ImVec2 livePt(c.x + sxDeg * degToPx, c.y - szDeg * degToPx);
            const ImU32 dCol = (u >= 0.98f) ? IM_COL32(255, 70, 70, 255)
                                            : ((soft > 1e-4f && u >= 1.0f - soft) ? IM_COL32(255, 220, 55, 255)
                                                                                  : IM_COL32(75, 245, 110, 255));
            dl->AddLine(c, livePt, dCol, 1.8f * s);
            dl->AddCircleFilled(livePt, 4.5f * s, dCol);

            char buf[64];
            std::snprintf(buf, sizeof(buf), "Swing X:%.0f Z:%.0f (%.0f%%)", sxDeg, szDeg, u * 100.0f);
            dl->AddText(ImVec2(gPos.x + 6.0f * s, gPos.y + gaugeH - 18.0f * s), IM_COL32(220, 232, 245, 240), buf);
        }

        ImGui::SameLine();

        // (b) 2D Twist Fan Gauge
        {
            const ImVec2 gPos = ImGui::GetCursorScreenPos();
            char btnId[64];
            std::snprintf(btnId, sizeof(btnId), "##TwistGauge_%s", idSuffix);
            ImGui::InvisibleButton(btnId, ImVec2(gaugeW, gaugeH));
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(20, 24, 32, 255), 4.0f * s);
            dl->AddRect(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(70, 82, 102, 200), 4.0f * s, 0, 1.0f * s);

            const ImVec2 c(gPos.x + gaugeW * 0.5f, gPos.y + gaugeH * 0.46f);
            const float R = std::min(gaugeW, gaugeH - 28.0f * s) * 0.42f;
            dl->AddCircle(c, R, IM_COL32(60, 72, 92, 180), 36, 1.0f * s);

            const int segs = 32;
            for (int seg = 0; seg < segs; ++seg)
            {
                const float a0 = glm::radians(glm::mix(lim.twistMinDeg, lim.twistMaxDeg, static_cast<float>(seg) / segs)) - kPi * 0.5f;
                const float a1 = glm::radians(glm::mix(lim.twistMinDeg, lim.twistMaxDeg, static_cast<float>(seg + 1) / segs)) - kPi * 0.5f;
                const ImVec2 p0(c.x + std::cos(a0) * R, c.y + std::sin(a0) * R);
                const ImVec2 p1(c.x + std::cos(a1) * R, c.y + std::sin(a1) * R);
                dl->AddTriangleFilled(c, p0, p1, IM_COL32(190, 85, 255, 58));
                dl->AddLine(p0, p1, IM_COL32(195, 95, 255, 235), 2.0f * s);
            }
            dl->AddLine(c, ImVec2(c.x, c.y - R - 4.0f * s), IM_COL32(180, 195, 215, 180), 1.0f * s);

            const float curA = glm::radians(twistDeg) - kPi * 0.5f;
            const float span = std::max(1.0f, lim.twistMaxDeg - lim.twistMinDeg);
            const float twSoftDeg = soft * 0.5f * span;
            const bool twAtLim = (twistDeg <= lim.twistMinDeg + 0.5f || twistDeg >= lim.twistMaxDeg - 0.5f);
            const bool twInSoft = (!twAtLim) && (soft > 1e-4f) &&
                                  (twistDeg >= lim.twistMaxDeg - twSoftDeg || twistDeg <= lim.twistMinDeg + twSoftDeg);
            const ImU32 nCol = twAtLim ? IM_COL32(255, 70, 70, 255)
                                       : (twInSoft ? IM_COL32(255, 220, 55, 255)
                                                   : IM_COL32(80, 235, 255, 255));
            dl->AddLine(c, ImVec2(c.x + std::cos(curA) * (R * 1.05f), c.y + std::sin(curA) * (R * 1.05f)), nCol, 2.8f * s);
            dl->AddCircleFilled(c, 3.5f * s, nCol);

            char buf[64];
            std::snprintf(buf, sizeof(buf), "Twist: %.0f [%.0f, %.0f]", twistDeg, lim.twistMinDeg, lim.twistMaxDeg);
            dl->AddText(ImVec2(gPos.x + 6.0f * s, gPos.y + gaugeH - 18.0f * s), IM_COL32(220, 232, 245, 240), buf);
        }
    }
} // namespace RAnimation
