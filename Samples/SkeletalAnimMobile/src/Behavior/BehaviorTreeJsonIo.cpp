#include <Behavior/BehaviorSystem.h>

#include <filesystem>
#include <fstream>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <Behavior/BehaviorTreeAsset.h>
#include <Behavior/NodeTypes.h>
#include <Platform/AssetVFS.h>
#include <Tools/SaveTree.h>

namespace RAnimation
{
    namespace
    {
        using Json = nlohmann::json;

        Json SerializeBbValue(const BbValue& val)
        {
            Json j = Json::object();
            if (const auto* b = std::get_if<bool>(&val)) { j["type"] = "Bool"; j["value"] = *b; }
            else if (const auto* i = std::get_if<int>(&val)) { j["type"] = "Int"; j["value"] = *i; }
            else if (const auto* f = std::get_if<float>(&val)) { j["type"] = "Float"; j["value"] = *f; }
            else if (const auto* v = std::get_if<glm::vec3>(&val))
            {
                j["type"] = "Vec3";
                j["value"] = Json::array({v->x, v->y, v->z});
            }
            else if (const auto* s = std::get_if<std::string>(&val)) { j["type"] = "String"; j["value"] = *s; }
            else if (const auto* e = std::get_if<EntityId>(&val)) { j["type"] = "Entity"; j["value"] = static_cast<uint64_t>(*e); }
            return j;
        }

        BbValue DeserializeBbValue(const Json& j, BbType fallbackType = BbType::Float)
        {
            if (!j.is_object() || !j.contains("value"))
            {
                return DefaultValueFor(fallbackType);
            }
            BbType t = fallbackType;
            if (j.contains("type") && j["type"].is_string())
            {
                ParseBbType(j["type"].get<std::string>(), t);
            }
            const Json& v = j["value"];
            switch (t)
            {
                case BbType::Bool: return v.is_boolean() ? BbValue(v.get<bool>()) : BbValue(false);
                case BbType::Int: return v.is_number() ? BbValue(v.get<int>()) : BbValue(0);
                case BbType::Float: return v.is_number() ? BbValue(v.get<float>()) : BbValue(0.0f);
                case BbType::Vec3:
                    if (v.is_array() && v.size() >= 3)
                    {
                        return BbValue(glm::vec3(v[0].get<float>(), v[1].get<float>(), v[2].get<float>()));
                    }
                    return BbValue(glm::vec3(0.0f));
                case BbType::String: return v.is_string() ? BbValue(v.get<std::string>()) : BbValue(std::string());
                case BbType::Entity: return v.is_number() ? BbValue(static_cast<EntityId>(v.get<uint64_t>())) : BbValue(kInvalidEntityId);
            }
            return DefaultValueFor(fallbackType);
        }

        Json SerializeKeyDecl(const BlackboardKeyDecl& k)
        {
            Json j = Json::object();
            j["name"] = k.name;
            j["type"] = BbTypeName(k.type);
            j["scope"] = BbScopeName(k.scope);
            j["defaultValue"] = SerializeBbValue(k.defaultValue);
            j["wakeOnChange"] = k.wakeOnChange;
            j["ownerNode"] = k.ownerNode;
            return j;
        }

        bool DeserializeKeyDecl(const Json& j, BlackboardKeyDecl& out)
        {
            if (!j.is_object()) return false;
            out = BlackboardKeyDecl{};
            out.name = j.value("name", std::string());
            if (out.name.empty()) return false;
            ParseBbType(j.value("type", std::string("Float")), out.type);
            ParseBbScope(j.value("scope", std::string("Instance")), out.scope);
            out.defaultValue = j.contains("defaultValue") ? DeserializeBbValue(j["defaultValue"], out.type)
                                                          : DefaultValueFor(out.type);
            out.wakeOnChange = j.value("wakeOnChange", false);
            out.ownerNode = j.value("ownerNode", kNoOwnerNode);
            return true;
        }

        Json SerializeSaveValue(const SaveValue& val)
        {
            Json j = Json::object();
            if (const auto* b = std::get_if<bool>(&val)) { j["t"] = "b"; j["v"] = *b; }
            else if (const auto* i = std::get_if<int>(&val)) { j["t"] = "i"; j["v"] = *i; }
            else if (const auto* u = std::get_if<uint64_t>(&val)) { j["t"] = "u"; j["v"] = *u; }
            else if (const auto* f = std::get_if<float>(&val)) { j["t"] = "f"; j["v"] = *f; }
            else if (const auto* v3 = std::get_if<glm::vec3>(&val)) { j["t"] = "v3"; j["v"] = Json::array({v3->x, v3->y, v3->z}); }
            else if (const auto* s = std::get_if<std::string>(&val)) { j["t"] = "s"; j["v"] = *s; }
            else if (const auto* sa = std::get_if<std::vector<std::string>>(&val)) { j["t"] = "sa"; j["v"] = *sa; }
            return j;
        }

        bool DeserializeSaveValue(const Json& j, SaveValue& out)
        {
            if (!j.is_object() || !j.contains("t") || !j.contains("v")) return false;
            const std::string t = j["t"].get<std::string>();
            const Json& v = j["v"];
            if (t == "b") { out = v.get<bool>(); return true; }
            if (t == "i") { out = v.get<int>(); return true; }
            if (t == "u") { out = v.get<uint64_t>(); return true; }
            if (t == "f") { out = v.get<float>(); return true; }
            if (t == "v3" && v.is_array() && v.size() >= 3)
            {
                out = glm::vec3(v[0].get<float>(), v[1].get<float>(), v[2].get<float>());
                return true;
            }
            if (t == "s") { out = v.get<std::string>(); return true; }
            if (t == "sa" && v.is_array()) { out = v.get<std::vector<std::string>>(); return true; }
            return false;
        }

        Json SerializeSaveNodeRec(const SaveNode& node)
        {
            Json j = Json::object();
            j["name"] = node.name;
            Json vals = Json::array();
            for (const auto& [k, v] : node.values)
            {
                Json entry = SerializeSaveValue(v);
                entry["k"] = k;
                vals.push_back(std::move(entry));
            }
            j["values"] = std::move(vals);
            Json children = Json::array();
            for (const SaveNode& c : node.children)
            {
                children.push_back(SerializeSaveNodeRec(c));
            }
            j["children"] = std::move(children);
            return j;
        }

        SaveNode DeserializeSaveNodeRec(const Json& j)
        {
            SaveNode node{};
            node.name = j.value("name", std::string());
            if (j.contains("values") && j["values"].is_array())
            {
                for (const Json& entry : j["values"])
                {
                    const std::string k = entry.value("k", std::string());
                    SaveValue sv{};
                    if (!k.empty() && DeserializeSaveValue(entry, sv))
                    {
                        node.values.emplace_back(k, std::move(sv));
                    }
                }
            }
            if (j.contains("children") && j["children"].is_array())
            {
                for (const Json& c : j["children"])
                {
                    node.children.push_back(DeserializeSaveNodeRec(c));
                }
            }
            return node;
        }

        bool WriteJsonFile(const std::string& path, const Json& root, std::string& outError)
        {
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
    } // namespace

    bool WriteTreeDesc(const TreeDesc& desc, const NodeTypeRegistry&, const std::string& path, std::string& outError)
    {
        Json root = Json::object();
        root["version"] = 1;
        root["name"] = desc.name;
        root["doc"] = desc.doc;
        root["tickHz"] = desc.tickHz;
        root["rootId"] = desc.rootId;
        root["nextId"] = desc.nextId;

        Json keys = Json::array();
        for (const BlackboardKeyDecl& k : desc.keys)
        {
            keys.push_back(SerializeKeyDecl(k));
        }
        root["keys"] = std::move(keys);

        Json nodes = Json::array();
        for (const BtNodeDesc& n : desc.nodes)
        {
            Json nj = Json::object();
            nj["id"] = n.id;
            nj["type"] = n.type;
            nj["label"] = n.label;
            nj["children"] = n.children;
            nj["editorPos"] = Json::array({n.editorPos.x, n.editorPos.y});

            Json params = Json::array();
            for (const ParamDesc& p : n.params)
            {
                Json pj = Json::object();
                pj["name"] = p.name;
                pj["bound"] = p.bound;
                if (p.bound)
                {
                    pj["key"] = p.key;
                }
                else
                {
                    pj["literal"] = SerializeBbValue(p.literal);
                }
                params.push_back(std::move(pj));
            }
            nj["params"] = std::move(params);

            Json nkeys = Json::array();
            for (const BlackboardKeyDecl& nk : n.nodeKeys)
            {
                nkeys.push_back(SerializeKeyDecl(nk));
            }
            nj["nodeKeys"] = std::move(nkeys);
            nodes.push_back(std::move(nj));
        }
        root["nodes"] = std::move(nodes);
        return WriteJsonFile(path, root, outError);
    }

    bool ReadTreeDesc(const std::string& path, TreeDesc& out, std::string& outError)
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
            outError = fmt::format("BT JSON parse error in '{}': {}", path, e.what());
            return false;
        }

        TreeDesc desc{};
        desc.name = root.value("name", std::string());
        desc.doc = root.value("doc", std::string());
        desc.tickHz = root.value("tickHz", 10.0f);
        desc.rootId = root.value("rootId", uint32_t{0});
        desc.nextId = root.value("nextId", uint32_t{1});

        if (root.contains("keys") && root["keys"].is_array())
        {
            for (const Json& kj : root["keys"])
            {
                BlackboardKeyDecl k{};
                if (DeserializeKeyDecl(kj, k))
                {
                    desc.keys.push_back(std::move(k));
                }
            }
        }

        if (root.contains("nodes") && root["nodes"].is_array())
        {
            for (const Json& nj : root["nodes"])
            {
                BtNodeDesc n{};
                n.id = nj.value("id", uint32_t{0});
                n.type = nj.value("type", std::string());
                n.label = nj.value("label", std::string());
                if (nj.contains("children") && nj["children"].is_array())
                {
                    n.children = nj["children"].get<std::vector<uint32_t>>();
                }
                if (nj.contains("editorPos") && nj["editorPos"].is_array() && nj["editorPos"].size() >= 2)
                {
                    n.editorPos = glm::vec2(nj["editorPos"][0].get<float>(), nj["editorPos"][1].get<float>());
                }
                if (nj.contains("params") && nj["params"].is_array())
                {
                    for (const Json& pj : nj["params"])
                    {
                        ParamDesc p{};
                        p.name = pj.value("name", std::string());
                        p.bound = pj.value("bound", false);
                        if (p.bound)
                        {
                            p.key = pj.value("key", std::string());
                        }
                        else if (pj.contains("literal"))
                        {
                            p.literal = DeserializeBbValue(pj["literal"]);
                        }
                        n.params.push_back(std::move(p));
                    }
                }
                if (nj.contains("nodeKeys") && nj["nodeKeys"].is_array())
                {
                    for (const Json& nkj : nj["nodeKeys"])
                    {
                        BlackboardKeyDecl nk{};
                        if (DeserializeKeyDecl(nkj, nk))
                        {
                            nk.scope = BbScope::Node;
                            nk.ownerNode = n.id;
                            n.nodeKeys.push_back(std::move(nk));
                        }
                    }
                }
                desc.nodes.push_back(std::move(n));
            }
        }

        out = std::move(desc);
        return true;
    }

    bool WriteBlackboardSchema(const BlackboardSchema& schema, const std::string& path, std::string& outError)
    {
        Json root = Json::object();
        root["version"] = 1;
        Json keys = Json::array();
        for (const BlackboardKeyDecl& k : schema.keys)
        {
            keys.push_back(SerializeKeyDecl(k));
        }
        root["keys"] = std::move(keys);
        return WriteJsonFile(path, root, outError);
    }

    bool ReadBlackboardSchema(const std::string& path, BlackboardSchema& out, std::string& outError)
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
            outError = fmt::format("blackboard JSON parse error in '{}': {}", path, e.what());
            return false;
        }
        BlackboardSchema schema{};
        if (root.contains("keys") && root["keys"].is_array())
        {
            for (const Json& kj : root["keys"])
            {
                BlackboardKeyDecl k{};
                if (DeserializeKeyDecl(kj, k))
                {
                    schema.keys.push_back(std::move(k));
                }
            }
        }
        out = std::move(schema);
        return true;
    }

    bool WriteSaveTree(const SaveNode& root, const std::string& path, std::string& outError)
    {
        return WriteJsonFile(path, SerializeSaveNodeRec(root), outError);
    }

    bool ReadSaveTree(const std::string& path, SaveNode& out, std::string& outError)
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
            outError = fmt::format("save JSON parse error in '{}': {}", path, e.what());
            return false;
        }
        out = DeserializeSaveNodeRec(root);
        return true;
    }
} // namespace RAnimation
