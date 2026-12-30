#include <AnimGraph/AnimGraphUsdIo.h>

#include <filesystem>
#include <fstream>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <Platform/AssetVFS.h>

namespace RAnimation
{
    using Json = nlohmann::json;

    bool SaveAnimGraphUsd(const GraphDesc& editorDesc,
                          const GraphLayout& layout,
                          const std::string& doc,
                          const std::string& path,
                          std::string& outError)
    {
        Json root = Json::object();
        root["version"] = kAnimGraphFormatVersion;
        root["doc"] = doc;
        root["outputNode"] = editorDesc.OutputNode;

        Json nodes = Json::array();
        for (size_t i = 0; i < editorDesc.Nodes.size(); ++i)
        {
            const NodeDesc& n = editorDesc.Nodes[i];
            Json j = Json::object();
            j["type"] = n.Type;
            if (!n.Name.empty()) j["name"] = n.Name;
            j["clipIndex"] = n.ClipIndex;
            if (!n.ClipName.empty()) j["clipName"] = n.ClipName;
            j["param"] = n.Param;
            j["playRate"] = n.PlayRate;
            j["looping"] = n.bLooping;
            if (!n.CacheName.empty()) j["cacheName"] = n.CacheName;
            j["activeIndex"] = n.ActiveIndex;
            j["blendTimeSec"] = n.BlendTimeSec;
            if (!n.InputNames.empty()) j["inputNames"] = n.InputNames;
            if (!n.SlotName.empty()) j["slotName"] = n.SlotName;
            if (!n.MaskRoot.empty()) j["maskRoot"] = n.MaskRoot;
            j["blendDepth"] = n.BlendDepth;
            if (!n.AdditiveSpace.empty()) j["additiveSpace"] = n.AdditiveSpace;
            if (!n.ChainName.empty()) j["chainName"] = n.ChainName;
            if (!n.TargetName.empty()) j["targetName"] = n.TargetName;
            if (!n.SolverName.empty()) j["solverName"] = n.SolverName;
            j["ikAlpha"] = n.IKAlpha;
            if (!n.SamplePositions.empty()) j["samplePositions"] = n.SamplePositions;
            if (!n.SamplePositions2.empty()) j["samplePositions2"] = n.SamplePositions2;
            j["param2"] = n.Param2;
            j["wrapX"] = n.bWrapX;
            j["forceCpu"] = n.bForceCpu;

            Json inputs = Json::array();
            for (const auto& [pin, src] : n.Inputs)
            {
                inputs.push_back(Json{{"pin", pin}, {"source", src}});
            }
            j["inputs"] = std::move(inputs);

            if (i < layout.NodePos.size())
            {
                j["editorPos"] = Json::array({layout.NodePos[i].x, layout.NodePos[i].y});
            }
            nodes.push_back(std::move(j));
        }
        root["nodes"] = std::move(nodes);

        try
        {
            const std::filesystem::path p(path);
            if (p.has_parent_path())
            {
                std::filesystem::create_directories(p.parent_path());
            }
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return false;
        }

        std::ofstream os(path, std::ios::binary | std::ios::trunc);
        if (!os.is_open())
        {
            outError = fmt::format("cannot open '{}' for writing", path);
            return false;
        }
        os << root.dump(2) << "\n";
        return os.good();
    }

    bool LoadAnimGraphUsd(const std::string& path,
                          GraphDesc& outEditorDesc,
                          GraphLayout& outLayout,
                          std::string& outDoc,
                          std::string& outError)
    {
        std::string text;
        if (!AssetVFS::Get().ReadFileText(path, text, outError))
        {
            return false;
        }

        Json root;
        try
        {
            root = Json::parse(text);
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("animgraph JSON parse error in '{}': {}", path, e.what());
            return false;
        }
        if (!root.is_object())
        {
            outError = fmt::format("animgraph root in '{}' is not an object", path);
            return false;
        }

        GraphDesc desc{};
        GraphLayout layout{};
        try
        {
            outDoc = root.value("doc", std::string());
            desc.OutputNode = root.value("outputNode", -1);

            if (auto it = root.find("nodes"); it != root.end() && it->is_array())
            {
                desc.Nodes.reserve(it->size());
                layout.NodePos.reserve(it->size());
                for (const Json& j : *it)
                {
                    if (!j.is_object()) continue;
                    NodeDesc n{};
                    n.Type = j.value("type", std::string());
                    n.Name = j.value("name", std::string());
                    n.ClipIndex = j.value("clipIndex", 0);
                    n.ClipName = j.value("clipName", std::string());
                    n.Param = j.value("param", 0.0f);
                    n.PlayRate = j.value("playRate", 1.0f);
                    n.bLooping = j.value("looping", true);
                    n.CacheName = j.value("cacheName", std::string());
                    n.ActiveIndex = j.value("activeIndex", 0);
                    n.BlendTimeSec = j.value("blendTimeSec", 0.2f);
                    if (j.contains("inputNames") && j["inputNames"].is_array())
                    {
                        n.InputNames = j["inputNames"].get<std::vector<std::string>>();
                    }
                    n.SlotName = j.value("slotName", std::string());
                    n.MaskRoot = j.value("maskRoot", std::string());
                    n.BlendDepth = j.value("blendDepth", 0);
                    n.AdditiveSpace = j.value("additiveSpace", std::string("Local"));
                    n.ChainName = j.value("chainName", std::string());
                    n.TargetName = j.value("targetName", std::string());
                    n.SolverName = j.value("solverName", std::string());
                    n.IKAlpha = j.value("ikAlpha", 1.0f);
                    if (j.contains("samplePositions") && j["samplePositions"].is_array())
                    {
                        n.SamplePositions = j["samplePositions"].get<std::vector<float>>();
                    }
                    if (j.contains("samplePositions2") && j["samplePositions2"].is_array())
                    {
                        n.SamplePositions2 = j["samplePositions2"].get<std::vector<float>>();
                    }
                    n.Param2 = j.value("param2", 0.0f);
                    n.bWrapX = j.value("wrapX", true);
                    n.bForceCpu = j.value("forceCpu", false);

                    if (j.contains("inputs") && j["inputs"].is_array())
                    {
                        for (const Json& inp : j["inputs"])
                        {
                            if (inp.is_object())
                            {
                                n.Inputs.emplace_back(inp.value("pin", std::string()), inp.value("source", -1));
                            }
                        }
                    }

                    glm::vec2 pos(0.0f);
                    if (j.contains("editorPos") && j["editorPos"].is_array() && j["editorPos"].size() >= 2 &&
                        j["editorPos"][0].is_number() && j["editorPos"][1].is_number())
                    {
                        pos.x = j["editorPos"][0].get<float>();
                        pos.y = j["editorPos"][1].get<float>();
                    }
                    desc.Nodes.push_back(std::move(n));
                    layout.NodePos.push_back(pos);
                }
            }
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("animgraph JSON schema error in '{}': {}", path, e.what());
            return false;
        }

        outEditorDesc = std::move(desc);
        outLayout = std::move(layout);
        return true;
    }
} // namespace RAnimation
