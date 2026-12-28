#include <Controls/CharacterProfile.h>

#include <filesystem>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <Model/Model.h>
#include <Platform/AssetVFS.h>

namespace RAnimation
{
    namespace
    {
        using Json = nlohmann::json;

        float NumberOr(const Json& obj, const char* key, float fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end() || !it->is_number())
            {
                return fallback;
            }
            return it->get<float>();
        }

        int IntOr(const Json& obj, const char* key, int fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end() || !it->is_number())
            {
                return fallback;
            }
            return it->get<int>();
        }

        bool BoolOr(const Json& obj, const char* key, bool fallback)
        {
            auto it = obj.find(key);
            return it != obj.end() && it->is_boolean() ? it->get<bool>() : fallback;
        }

        std::string StringOr(const Json& obj, const char* key, const std::string& fallback)
        {
            auto it = obj.find(key);
            return it != obj.end() && it->is_string() ? it->get<std::string>() : fallback;
        }
    } // namespace

    std::string CharacterProfile::PathForModel(const Model& model)
    {
        std::filesystem::path p(model.GetModelFileNamePath());
        std::string stem = p.filename().generic_string();
        for (int guard = 0; guard < 3; ++guard)
        {
            const size_t dot = stem.rfind('.');
            if (dot == std::string::npos)
            {
                break;
            }
            stem = stem.substr(0, dot);
        }
        const std::string logicalProfile = "profile/" + stem + ".profile.json";
        if (AssetVFS::Get().FileExists(logicalProfile))
        {
            return logicalProfile;
        }
        return AssetVFS::NormalizeLogicalPath((p.parent_path() / (stem + ".profile.json")).generic_string());
    }

    bool CharacterProfile::Load(const std::string& path, CharacterProfile& out, std::string& outError)
    {
        std::string content;
        if (!AssetVFS::Get().ReadFileText(path, content, outError))
        {
            outError = fmt::format("could not open '{}' ({})", path, outError);
            return false;
        }

        Json root;
        try
        {
            root = Json::parse(content);
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("'{}': {}", path, e.what());
            return false;
        }
        if (!root.is_object())
        {
            outError = fmt::format("'{}': root is not an object", path);
            return false;
        }

        out = CharacterProfile{};
        out.path = path;
        const std::string logicalSelf = AssetVFS::NormalizeLogicalPath(path);
        const std::filesystem::path dir = std::filesystem::path(logicalSelf).parent_path();

        const std::string graph = StringOr(root, "graph", "");
        if (graph.empty())
        {
            outError = fmt::format("'{}' has no \"graph\" entry", path);
            return false;
        }
        out.graphPath = AssetVFS::NormalizeLogicalPath((dir / graph).lexically_normal().generic_string());

        if (auto it = root.find("speeds"); it != root.end() && it->is_object())
        {
            out.walkSpeed = NumberOr(*it, "walk", out.walkSpeed);
            out.jogSpeed = NumberOr(*it, "jog", out.jogSpeed);
            out.sprintSpeed = NumberOr(*it, "sprint", out.sprintSpeed);
            out.crouchSpeed = NumberOr(*it, "crouch", out.crouchSpeed);
            out.jumpSpeed = NumberOr(*it, "jump", out.jumpSpeed);
            out.gravity = NumberOr(*it, "gravity", out.gravity);
            out.turnDegPerSec = NumberOr(*it, "turnDegPerSec", out.turnDegPerSec);
        }
        if (auto it = root.find("blend"); it != root.end() && it->is_object())
        {
            out.locoBlendSec = NumberOr(*it, "loco", out.locoBlendSec);
            out.speedBlendRatePerSec = NumberOr(*it, "speedRate", out.speedBlendRatePerSec);
            out.directionBlendRateDegPerSec = NumberOr(*it, "directionRate", out.directionBlendRateDegPerSec);
            out.alphaBlendRatePerSec = NumberOr(*it, "alphaRate", out.alphaBlendRatePerSec);
        }
        out.upperBodyMaskRoot = StringOr(root, "upperBodyMaskRoot", "");

        if (auto it = root.find("montages"); it != root.end() && it->is_object())
        {
            for (auto mit = it->begin(); mit != it->end(); ++mit)
            {
                if (!mit.value().is_object())
                {
                    continue;
                }
                const std::string name = mit.key();
                const Json& m = mit.value();
                ProfileMontage pm;
                pm.slot = StringOr(m, "slot", "FullBody");
                pm.desc.name = name;
                pm.desc.clipName = StringOr(m, "clip", "");
                pm.desc.playRate = NumberOr(m, "playRate", 1.0f);
                pm.desc.blendInSec = NumberOr(m, "blendIn", 0.1f);
                pm.desc.blendOutSec = NumberOr(m, "blendOut", 0.2f);
                pm.desc.loop = BoolOr(m, "loop", false);
                pm.desc.priority = IntOr(m, "priority", 0);
                pm.desc.lockMovement = BoolOr(m, "lockMove", false);
                pm.cancelable = BoolOr(m, "cancelable", true);
                if (auto n = m.find("notifies"); n != m.end() && n->is_array())
                {
                    for (const Json& nv : *n)
                    {
                        if (!nv.is_object())
                        {
                            continue;
                        }
                        pm.desc.notifies.push_back({NumberOr(nv, "time", 0.0f), StringOr(nv, "name", "")});
                    }
                }
                if (pm.desc.clipName.empty())
                {
                    outError = fmt::format("'{}': montage '{}' has no clip", path, name);
                    return false;
                }
                out.montages[name] = std::move(pm);
            }
        }
        return true;
    }
} // namespace RAnimation
