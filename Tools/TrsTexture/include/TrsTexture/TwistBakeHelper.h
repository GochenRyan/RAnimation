#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace RAnimation
{
    struct BakedTwistDriver
    {
        std::string drivenBone;
        std::string sourceBone;
        int32_t drivenNode = -1;
        int32_t sourceNode = -1;
        glm::vec3 twistAxis = glm::vec3(0.0f, 1.0f, 0.0f);
        float ratio = 0.0f;
    };

    inline std::string IkConfigPathForAsset(const std::string& assetUsdPath)
    {
        const std::filesystem::path asset(assetUsdPath);
        std::string stem = asset.filename().generic_string();
        for (const char* suffix : {".asset.usda", ".asset.usd", ".asset.usdc", ".usda", ".usd", ".usdc"})
        {
            const std::string s = suffix;
            if (stem.size() > s.size() && stem.compare(stem.size() - s.size(), s.size(), s) == 0)
            {
                stem.erase(stem.size() - s.size());
                break;
            }
        }
        return (asset.parent_path() / (stem + ".ik.json")).generic_string();
    }

    // Minimal zero-dependency parser for the "twistDrivers" array in <Stem>.ik.json so TrsTextureBaker
    // can bake Twist bone rotations into .trstex without pulling in extra JSON libraries.
    inline std::vector<BakedTwistDriver> LoadTwistDriversFromIkJson(
            const std::string& ikJsonPath,
            const std::unordered_map<std::string, int32_t>& nodeIndexByName)
    {
        std::vector<BakedTwistDriver> result;
        std::ifstream file(ikJsonPath);
        if (!file.is_open())
        {
            return result;
        }
        std::ostringstream ss;
        ss << file.rdbuf();
        const std::string text = ss.str();

        const size_t keyPos = text.find("\"twistDrivers\"");
        if (keyPos == std::string::npos)
        {
            return result;
        }
        const size_t arrStart = text.find('[', keyPos);
        if (arrStart == std::string::npos)
        {
            return result;
        }
        int depth = 0;
        size_t arrEnd = arrStart;
        for (size_t i = arrStart; i < text.size(); ++i)
        {
            if (text[i] == '[')
            {
                ++depth;
            }
            else if (text[i] == ']')
            {
                --depth;
                if (depth == 0)
                {
                    arrEnd = i;
                    break;
                }
            }
        }
        if (arrEnd <= arrStart)
        {
            return result;
        }

        const std::string section = text.substr(arrStart, arrEnd - arrStart + 1);
        size_t pos = 0;
        const std::regex reDriven("\"drivenBone\"\\s*:\\s*\"([^\"]+)\"");
        const std::regex reSource("\"sourceBone\"\\s*:\\s*\"([^\"]+)\"");
        const std::regex reRatio("\"ratio\"\\s*:\\s*([-+0-9.eE]+)");
        const std::regex reAxis("\"twistAxis\"\\s*:\\s*\\[\\s*([-+0-9.eE]+)\\s*,\\s*([-+0-9.eE]+)\\s*,\\s*([-+0-9.eE]+)\\s*\\]");

        while (true)
        {
            const size_t objStart = section.find('{', pos);
            if (objStart == std::string::npos)
            {
                break;
            }
            const size_t objEnd = section.find('}', objStart);
            if (objEnd == std::string::npos)
            {
                break;
            }
            const std::string obj = section.substr(objStart, objEnd - objStart + 1);
            pos = objEnd + 1;

            std::smatch mD, mS, mR, mA;
            if (!std::regex_search(obj, mD, reDriven) || !std::regex_search(obj, mS, reSource) || !std::regex_search(obj, mR, reRatio))
            {
                continue;
            }
            BakedTwistDriver d;
            d.drivenBone = mD[1].str();
            d.sourceBone = mS[1].str();
            d.ratio = std::stof(mR[1].str());
            if (std::regex_search(obj, mA, reAxis))
            {
                glm::vec3 ax(std::stof(mA[1].str()), std::stof(mA[2].str()), std::stof(mA[3].str()));
                const float len = glm::length(ax);
                if (len > 1e-5f)
                {
                    d.twistAxis = ax / len;
                }
            }
            if (auto it = nodeIndexByName.find(d.drivenBone); it != nodeIndexByName.end())
            {
                d.drivenNode = it->second;
            }
            if (auto it = nodeIndexByName.find(d.sourceBone); it != nodeIndexByName.end())
            {
                d.sourceNode = it->second;
            }
            if (d.drivenNode >= 0 && d.sourceNode >= 0 && std::fabs(d.ratio) > 1e-5f)
            {
                result.push_back(std::move(d));
            }
        }
        return result;
    }

    // Exact axial twist angle of delta rotation q_delta = inverse(q_rest) * q_local around unit axis u.
    inline float ExtractAxialTwistAngleRad(const glm::quat& restRot, const glm::quat& localRot, const glm::vec3& unitAxis)
    {
        glm::quat qDelta = glm::normalize(glm::inverse(glm::normalize(restRot)) * glm::normalize(localRot));
        if (qDelta.w < 0.0f)
        {
            qDelta = -qDelta;
        }
        const float proj = qDelta.x * unitAxis.x + qDelta.y * unitAxis.y + qDelta.z * unitAxis.z;
        const float mag = std::sqrt(qDelta.w * qDelta.w + proj * proj);
        if (mag < 1e-6f)
        {
            return 0.0f;
        }
        return 2.0f * std::atan2(proj, qDelta.w);
    }

    template <typename TransformT>
    inline void ApplyBakedTwistDrivers(const std::vector<TransformT>& bindPose,
                                       const std::vector<BakedTwistDriver>& drivers,
                                       TransformT* pose,
                                       size_t nodeCount)
    {
        for (const BakedTwistDriver& d : drivers)
        {
            if (d.drivenNode < 0 || d.sourceNode < 0 ||
                static_cast<size_t>(d.drivenNode) >= nodeCount ||
                static_cast<size_t>(d.sourceNode) >= nodeCount)
            {
                continue;
            }
            const float twistRad =
                    ExtractAxialTwistAngleRad(bindPose[static_cast<size_t>(d.sourceNode)].R,
                                              pose[static_cast<size_t>(d.sourceNode)].R,
                                              d.twistAxis);
            const glm::quat qTwist = glm::angleAxis(twistRad * d.ratio, d.twistAxis);
            pose[static_cast<size_t>(d.drivenNode)].R =
                    glm::normalize(bindPose[static_cast<size_t>(d.drivenNode)].R * qTwist);
        }
    }

    // Folds baked twist driver parameters into the TRS texture source fingerprint (no-op when empty so
    // non-IK assets keep identical fingerprints).
    inline uint64_t FoldTwistDriversIntoFingerprint(uint64_t baseFingerprint, const std::vector<BakedTwistDriver>& drivers)
    {
        if (drivers.empty())
        {
            return baseFingerprint;
        }
        auto mixBytes = [&](const void* data, size_t len)
        {
            const auto* bytes = static_cast<const uint8_t*>(data);
            for (size_t i = 0; i < len; ++i)
            {
                baseFingerprint ^= static_cast<uint64_t>(bytes[i]);
                baseFingerprint *= 1099511628211ULL;
            }
        };
        auto mixFloat = [&](float v)
        {
            const float norm = (v == 0.0f) ? 0.0f : v;
            uint32_t bits = 0;
            std::memcpy(&bits, &norm, sizeof(bits));
            mixBytes(&bits, sizeof(bits));
        };
        const uint32_t tag = 0x54575354u; // "TWST"
        mixBytes(&tag, sizeof(tag));
        const uint32_t cnt = static_cast<uint32_t>(drivers.size());
        mixBytes(&cnt, sizeof(cnt));
        for (const BakedTwistDriver& d : drivers)
        {
            mixBytes(&d.drivenNode, sizeof(d.drivenNode));
            mixBytes(&d.sourceNode, sizeof(d.sourceNode));
            mixFloat(d.twistAxis.x);
            mixFloat(d.twistAxis.y);
            mixFloat(d.twistAxis.z);
            mixFloat(d.ratio);
        }
        return baseFingerprint;
    }
} // namespace RAnimation
