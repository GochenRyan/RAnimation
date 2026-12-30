#include <Model/UsdSceneExporter.h>

#include <filesystem>
#include <fstream>

#include <fmt/base.h>
#include <fmt/color.h>
#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <Model/Model.h>
#include <Model/ModelInstance.h>
#include <Platform/AssetVFS.h>

namespace RAnimation
{
    namespace
    {
        using Json = nlohmann::json;

        Json Vec3ToJson(const glm::vec3& v)
        {
            return Json::array({v.x, v.y, v.z});
        }

        glm::vec3 JsonToVec3(const Json& j, const glm::vec3& fallback)
        {
            if (!j.is_array() || j.size() < 3)
            {
                return fallback;
            }
            return glm::vec3(j[0].get<float>(), j[1].get<float>(), j[2].get<float>());
        }

        Json SerializeCommon(const CameraCommon& c)
        {
            return Json{
                    {"projection", static_cast<int>(c.projection)},
                    {"fovDeg", c.fovDeg},
                    {"nearZ", c.nearZ},
                    {"farZ", c.farZ},
                    {"orthoHalfHeight", c.orthoHalfHeight},
            };
        }

        void DeserializeCommon(const Json& j, CameraCommon& c)
        {
            if (!j.is_object()) return;
            c.projection = static_cast<ProjectionType>(j.value("projection", static_cast<int>(c.projection)));
            c.fovDeg = j.value("fovDeg", c.fovDeg);
            c.nearZ = j.value("nearZ", c.nearZ);
            c.farZ = j.value("farZ", c.farZ);
            c.orthoHalfHeight = j.value("orthoHalfHeight", c.orthoHalfHeight);
        }

        Json SerializeCameraRig(const CameraRig& rig)
        {
            Json j = Json::object();
            j["active"] = rig.active;
            j["free"] = Json{
                    {"common", SerializeCommon(rig.free.common)},
                    {"position", Vec3ToJson(rig.free.position)},
                    {"yawDeg", rig.free.yawDeg},
                    {"pitchDeg", rig.free.pitchDeg},
                    {"moveSpeed", rig.free.moveSpeed},
                    {"mouseSensitivity", rig.free.mouseSensitivity},
            };
            j["firstPerson"] = Json{
                    {"common", SerializeCommon(rig.firstPerson.common)},
                    {"headBoneName", rig.firstPerson.headBoneName},
                    {"eyeOffset", Vec3ToJson(rig.firstPerson.eyeOffset)},
                    {"forwardPush", rig.firstPerson.forwardPush},
                    {"yawDeg", rig.firstPerson.yawDeg},
                    {"pitchDeg", rig.firstPerson.pitchDeg},
                    {"rollDeg", rig.firstPerson.rollDeg},
                    {"mouseSensitivity", rig.firstPerson.mouseSensitivity},
            };
            j["thirdPerson"] = Json{
                    {"common", SerializeCommon(rig.thirdPerson.common)},
                    {"headBoneName", rig.thirdPerson.headBoneName},
                    {"pivotHeight", rig.thirdPerson.pivotHeight},
                    {"distance", rig.thirdPerson.distance},
                    {"pitchDeg", rig.thirdPerson.pitchDeg},
                    {"yawDeg", rig.thirdPerson.yawDeg},
                    {"damping", rig.thirdPerson.damping},
                    {"zoomDamping", rig.thirdPerson.zoomDamping},
                    {"mouseSensitivity", rig.thirdPerson.mouseSensitivity},
                    {"scrollSpeed", rig.thirdPerson.scrollSpeed},
                    {"controlMode", static_cast<int>(rig.thirdPerson.controlMode)},
                    {"characterTurnRateDeg", rig.thirdPerson.characterTurnRateDeg},
                    {"springArmCollision", rig.thirdPerson.springArmCollision},
                    {"springArmMargin", rig.thirdPerson.springArmMargin},
            };
            j["stationary"] = Json{
                    {"common", SerializeCommon(rig.stationary.common)},
                    {"position", Vec3ToJson(rig.stationary.position)},
                    {"damping", rig.stationary.damping},
            };
            return j;
        }

        void DeserializeCameraRig(const Json& j, CameraRig& rig)
        {
            if (!j.is_object()) return;
            rig.active = j.value("active", rig.active);
            if (auto it = j.find("free"); it != j.end() && it->is_object())
            {
                if (it->contains("common")) DeserializeCommon((*it)["common"], rig.free.common);
                if (it->contains("position")) rig.free.position = JsonToVec3((*it)["position"], rig.free.position);
                rig.free.yawDeg = it->value("yawDeg", rig.free.yawDeg);
                rig.free.pitchDeg = it->value("pitchDeg", rig.free.pitchDeg);
                rig.free.moveSpeed = it->value("moveSpeed", rig.free.moveSpeed);
                rig.free.mouseSensitivity = it->value("mouseSensitivity", rig.free.mouseSensitivity);
            }
            if (auto it = j.find("firstPerson"); it != j.end() && it->is_object())
            {
                if (it->contains("common")) DeserializeCommon((*it)["common"], rig.firstPerson.common);
                rig.firstPerson.headBoneName = it->value("headBoneName", rig.firstPerson.headBoneName);
                if (it->contains("eyeOffset")) rig.firstPerson.eyeOffset = JsonToVec3((*it)["eyeOffset"], rig.firstPerson.eyeOffset);
                rig.firstPerson.forwardPush = it->value("forwardPush", rig.firstPerson.forwardPush);
                rig.firstPerson.yawDeg = it->value("yawDeg", rig.firstPerson.yawDeg);
                rig.firstPerson.pitchDeg = it->value("pitchDeg", rig.firstPerson.pitchDeg);
                rig.firstPerson.rollDeg = it->value("rollDeg", rig.firstPerson.rollDeg);
                rig.firstPerson.mouseSensitivity = it->value("mouseSensitivity", rig.firstPerson.mouseSensitivity);
            }
            if (auto it = j.find("thirdPerson"); it != j.end() && it->is_object())
            {
                if (it->contains("common")) DeserializeCommon((*it)["common"], rig.thirdPerson.common);
                rig.thirdPerson.headBoneName = it->value("headBoneName", rig.thirdPerson.headBoneName);
                rig.thirdPerson.pivotHeight = it->value("pivotHeight", rig.thirdPerson.pivotHeight);
                rig.thirdPerson.distance = it->value("distance", rig.thirdPerson.distance);
                rig.thirdPerson.pitchDeg = it->value("pitchDeg", rig.thirdPerson.pitchDeg);
                rig.thirdPerson.yawDeg = it->value("yawDeg", rig.thirdPerson.yawDeg);
                rig.thirdPerson.damping = it->value("damping", rig.thirdPerson.damping);
                rig.thirdPerson.zoomDamping = it->value("zoomDamping", rig.thirdPerson.zoomDamping);
                rig.thirdPerson.mouseSensitivity = it->value("mouseSensitivity", rig.thirdPerson.mouseSensitivity);
                rig.thirdPerson.scrollSpeed = it->value("scrollSpeed", rig.thirdPerson.scrollSpeed);
                rig.thirdPerson.controlMode = static_cast<ThirdPersonControlMode>(
                        it->value("controlMode", static_cast<int>(rig.thirdPerson.controlMode)));
                rig.thirdPerson.characterTurnRateDeg = it->value("characterTurnRateDeg", rig.thirdPerson.characterTurnRateDeg);
                rig.thirdPerson.springArmCollision = it->value("springArmCollision", rig.thirdPerson.springArmCollision);
                rig.thirdPerson.springArmMargin = it->value("springArmMargin", rig.thirdPerson.springArmMargin);
            }
            if (auto it = j.find("stationary"); it != j.end() && it->is_object())
            {
                if (it->contains("common")) DeserializeCommon((*it)["common"], rig.stationary.common);
                if (it->contains("position")) rig.stationary.position = JsonToVec3((*it)["position"], rig.stationary.position);
                rig.stationary.damping = it->value("damping", rig.stationary.damping);
            }
        }
    } // namespace

    bool ExportSceneToUsd(const ModelAndInstanceData& modInstData, const CameraRig& cameraRig, const std::string& outPath)
    {
        Json root = Json::object();
        root["version"] = 1;
        root["camera"] = SerializeCameraRig(cameraRig);

        Json staticLayers = Json::array();
        for (const StaticLayer& layer : modInstData.miStaticLayers)
        {
            staticLayers.push_back(AssetVFS::NormalizeLogicalPath(layer.path));
        }
        root["staticLayers"] = std::move(staticLayers);

        Json instances = Json::array();
        for (const auto& inst : modInstData.miModelInstances)
        {
            if (!inst || !inst->GetModel())
            {
                continue;
            }
            if (modInstData.IsStaticLayerModel(inst->GetModel().get()))
            {
                continue;
            }
            const InstanceSettings& s = inst->GetInstanceSettings();
            Json ij = Json::object();
            ij["assetPath"] = AssetVFS::NormalizeLogicalPath(inst->GetModel()->GetModelFileNamePath());
            ij["entityId"] = static_cast<uint64_t>(inst->GetEntityId());
            ij["position"] = Vec3ToJson(s.mWorldPosition);
            ij["rotation"] = Vec3ToJson(s.mWorldRotation);
            ij["scale"] = s.mScale;
            ij["animClipNr"] = s.mAnimClipNr;
            ij["animPlayTimePos"] = s.mAnimPlayTimePos;
            ij["animSpeedFactor"] = s.mAnimSpeedFactor;
            ij["animPhase"] = s.mAnimPhase;

            if (inst->GetAgentConfig().has_value())
            {
                const AgentConfig& a = *inst->GetAgentConfig();
                ij["agent"] = Json{
                        {"tree", AssetVFS::NormalizeLogicalPath(a.tree)},
                        {"tickHz", a.tickHz},
                        {"proximityRadius", a.proximityRadius},
                        {"fovHalfDeg", a.fovHalfDeg},
                        {"sightRange", a.sightRange},
                        {"possessed", a.possessed},
                };
            }
            if (inst->GetPropConfig().has_value())
            {
                const PropConfig& p = *inst->GetPropConfig();
                ij["prop"] = Json{
                        {"kind", p.kind},
                        {"stationType", p.stationType},
                        {"gripArchetype", p.gripArchetype},
                        {"gripOffsetLocalR", Vec3ToJson(p.gripOffsetLocalR)},
                        {"gripOffsetLocalL", Vec3ToJson(p.gripOffsetLocalL)},
                        {"handGripOffsetLocalR", Vec3ToJson(p.handGripOffsetLocalR)},
                        {"handGripOffsetLocalL", Vec3ToJson(p.handGripOffsetLocalL)},
                        {"gripRotationEulerLocalR", Vec3ToJson(p.gripRotationEulerLocalR)},
                        {"gripRotationEulerLocalL", Vec3ToJson(p.gripRotationEulerLocalL)},
                        {"parentLocalOffset", Vec3ToJson(p.parentLocalOffset)},
                        {"parentEntity", static_cast<uint64_t>(p.parentEntity)},
                        {"twoHanded", p.twoHanded},
                        {"attachable", p.attachable},
                };
            }
            instances.push_back(std::move(ij));
        }
        root["instances"] = std::move(instances);

        try
        {
            const std::filesystem::path p(outPath);
            if (p.has_parent_path())
            {
                std::filesystem::create_directories(p.parent_path());
            }
        }
        catch (const std::exception& e)
        {
            fmt::print(stderr, fg(fmt::color::red), "ExportSceneToUsd(mobile): {}\n", e.what());
            return false;
        }

        std::ofstream os(outPath, std::ios::binary | std::ios::trunc);
        if (!os.is_open())
        {
            fmt::print(stderr, fg(fmt::color::red), "ExportSceneToUsd(mobile): cannot write '{}'\n", outPath);
            return false;
        }
        os << root.dump(2) << "\n";
        return os.good();
    }

    bool ImportSceneFromUsd(const std::string& scenePath, ImportedScene& out)
    {
        std::string text;
        std::string err;
        if (!AssetVFS::Get().ReadFileText(scenePath, text, err))
        {
            fmt::print(stderr, fg(fmt::color::red), "ImportSceneFromUsd(mobile) failed '{}': {}\n", scenePath, err);
            return false;
        }

        Json root;
        try
        {
            root = Json::parse(text);
        }
        catch (const std::exception& e)
        {
            fmt::print(stderr, fg(fmt::color::red), "ImportSceneFromUsd(mobile) JSON parse error '{}': {}\n", scenePath, e.what());
            return false;
        }

        out = ImportedScene{};
        try
        {
            if (root.contains("camera"))
            {
                DeserializeCameraRig(root["camera"], out.camera);
            }

        if (root.contains("staticLayers") && root["staticLayers"].is_array())
        {
            for (const Json& sl : root["staticLayers"])
            {
                if (!sl.is_string()) continue;
                ImportedStaticLayer layer{};
                layer.path = AssetVFS::NormalizeLogicalPath(sl.get<std::string>());
                std::string staticsErr;
                if (!LoadLevelStatics(layer.path, layer.statics, staticsErr))
                {
                    fmt::print(stderr, fg(fmt::color::yellow),
                               "ImportSceneFromUsd(mobile): failed to load statics '{}': {}\n",
                               layer.path, staticsErr);
                }
                out.staticLayers.push_back(std::move(layer));
            }
        }

        if (root.contains("instances") && root["instances"].is_array())
        {
            for (const Json& ij : root["instances"])
            {
                if (!ij.is_object()) continue;
                ImportedSceneInstance inst{};
                inst.assetPath = AssetVFS::NormalizeLogicalPath(ij.value("assetPath", std::string()));
                inst.primPath = ij.value("primPath", std::string());
                inst.entityId = static_cast<EntityId>(ij.value("entityId", uint64_t{0}));
                if (ij.contains("position")) inst.settings.mWorldPosition = JsonToVec3(ij["position"], glm::vec3(0.0f));
                if (ij.contains("rotation")) inst.settings.mWorldRotation = JsonToVec3(ij["rotation"], glm::vec3(0.0f));
                inst.settings.mScale = ij.value("scale", 1.0f);
                inst.settings.mAnimClipNr = ij.value("animClipNr", 0u);
                inst.settings.mAnimPlayTimePos = ij.value("animPlayTimePos", 0.0f);
                inst.settings.mAnimSpeedFactor = ij.value("animSpeedFactor", 1.0f);
                inst.settings.mAnimPhase = ij.value("animPhase", 0.0f);

                if (auto it = ij.find("agent"); it != ij.end() && it->is_object())
                {
                    AgentConfig a{};
                    a.tree = AssetVFS::NormalizeLogicalPath(it->value("tree", std::string()));
                    a.tickHz = it->value("tickHz", 0.0f);
                    a.proximityRadius = it->value("proximityRadius", 8.0f);
                    a.fovHalfDeg = it->value("fovHalfDeg", 60.0f);
                    a.sightRange = it->value("sightRange", 20.0f);
                    a.possessed = it->value("possessed", false);
                    inst.agent = a;
                }

                if (auto it = ij.find("prop"); it != ij.end() && it->is_object())
                {
                    PropConfig p{};
                    p.kind = it->value("kind", std::string());
                    p.stationType = it->value("stationType", std::string());
                    p.gripArchetype = it->value("gripArchetype", std::string());
                    if (it->contains("gripOffsetLocalR")) p.gripOffsetLocalR = JsonToVec3((*it)["gripOffsetLocalR"], glm::vec3(0.0f));
                    if (it->contains("gripOffsetLocalL")) p.gripOffsetLocalL = JsonToVec3((*it)["gripOffsetLocalL"], glm::vec3(0.0f));
                    if (it->contains("handGripOffsetLocalR")) p.handGripOffsetLocalR = JsonToVec3((*it)["handGripOffsetLocalR"], glm::vec3(0.0f));
                    if (it->contains("handGripOffsetLocalL")) p.handGripOffsetLocalL = JsonToVec3((*it)["handGripOffsetLocalL"], glm::vec3(0.0f));
                    if (it->contains("gripRotationEulerLocalR")) p.gripRotationEulerLocalR = JsonToVec3((*it)["gripRotationEulerLocalR"], glm::vec3(0.0f));
                    if (it->contains("gripRotationEulerLocalL")) p.gripRotationEulerLocalL = JsonToVec3((*it)["gripRotationEulerLocalL"], glm::vec3(0.0f));
                    if (it->contains("parentLocalOffset")) p.parentLocalOffset = JsonToVec3((*it)["parentLocalOffset"], glm::vec3(0.0f));
                    p.parentEntity = static_cast<EntityId>(it->value("parentEntity", uint64_t{0}));
                    p.twoHanded = it->value("twoHanded", false);
                    p.attachable = it->value("attachable", true);
                    inst.prop = p;
                }

                out.instances.push_back(std::move(inst));
            }
        }
        }
        catch (const std::exception& e)
        {
            fmt::print(stderr, fg(fmt::color::red), "ImportSceneFromUsd(mobile) JSON schema error '{}': {}\n", scenePath, e.what());
            return false;
        }

        return true;
    }
} // namespace RAnimation
