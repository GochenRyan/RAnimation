#include <StateMachine/StateMachineUsdIo.h>

#include <filesystem>
#include <fstream>
#include <unordered_map>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <Platform/AssetVFS.h>

namespace RAnimation
{
    namespace
    {
        using Json = nlohmann::json;

        Json SerializeParamBag(const ParamBag& bag)
        {
            Json arr = Json::array();
            for (const auto& [k, v] : bag.Values())
            {
                Json entry = Json::object();
                entry["key"] = k;
                if (const auto* b = std::get_if<bool>(&v))
                {
                    entry["type"] = "bool";
                    entry["value"] = *b;
                }
                else if (const auto* i = std::get_if<int>(&v))
                {
                    entry["type"] = "int";
                    entry["value"] = *i;
                }
                else if (const auto* f = std::get_if<float>(&v))
                {
                    entry["type"] = "float";
                    entry["value"] = *f;
                }
                else if (const auto* s = std::get_if<std::string>(&v))
                {
                    entry["type"] = "string";
                    entry["value"] = *s;
                }
                arr.push_back(std::move(entry));
            }
            return arr;
        }

        ParamBag DeserializeParamBag(const Json& arr)
        {
            ParamBag bag;
            if (!arr.is_array())
            {
                return bag;
            }
            for (const Json& entry : arr)
            {
                if (!entry.is_object()) continue;
                const std::string key = entry.value("key", std::string());
                const std::string type = entry.value("type", std::string());
                if (key.empty() || !entry.contains("value")) continue;
                if (type == "bool") bag.Set(key, entry["value"].get<bool>());
                else if (type == "int") bag.Set(key, entry["value"].get<int>());
                else if (type == "float") bag.Set(key, entry["value"].get<float>());
                else if (type == "string") bag.Set(key, entry["value"].get<std::string>());
            }
            return bag;
        }

        Json SerializeStateRec(const StateMachineDefinition& def, StateId id)
        {
            const SMState* st = def.GetState(id);
            Json j = Json::object();
            j["name"] = st->GetName();
            j["kind"] = StateKindName(st->GetKind());
            j["stateType"] = st->GetTypeName();
            j["params"] = SerializeParamBag(st->GetParams());

            if (st->GetKind() == StateKind::Single)
            {
                const auto* single = static_cast<const SingleState*>(st);
                if (const SMState* init = def.GetState(single->GetInitialChild()))
                {
                    j["initialChild"] = init->GetName();
                }
            }
            else if (st->GetKind() == StateKind::Parallel)
            {
                const auto* par = static_cast<const ParallelState*>(st);
                j["completionPolicy"] = CompletionPolicyName(par->GetCompletionPolicy());
            }

            Json children = Json::array();
            for (StateId childId : st->GetChildren())
            {
                children.push_back(SerializeStateRec(def, childId));
            }
            j["children"] = std::move(children);
            return j;
        }

        bool DeserializeStateRec(const Json& j,
                                 StateId parentId,
                                 StateMachineDefinition& def,
                                 const StateTypeRegistry& registry,
                                 std::vector<std::pair<StateId, std::string>>& deferredInitials,
                                 std::string& outError)
        {
            const std::string name = j.value("name", std::string());
            const std::string kindStr = j.value("kind", std::string("Leaf"));
            const std::string stateType = j.value("stateType", std::string());
            StateKind kind = StateKind::Leaf;
            if (!ParseStateKind(kindStr, kind))
            {
                outError = fmt::format("unknown state kind '{}' on '{}'", kindStr, name);
                return false;
            }
            ParamBag params = j.contains("params") ? DeserializeParamBag(j["params"]) : ParamBag{};

            std::unique_ptr<SMState> state;
            if (!stateType.empty())
            {
                state = registry.CreateState(stateType, name, params);
                if (!state)
                {
                    outError = fmt::format("unregistered state type '{}' on '{}'", stateType, name);
                    return false;
                }
                state->SetTypeName(stateType);
                state->Params() = params;
            }
            else if (kind == StateKind::Single)
            {
                state = std::make_unique<SingleState>(name);
                state->Params() = params;
            }
            else if (kind == StateKind::Parallel)
            {
                state = std::make_unique<ParallelState>(name);
                state->Params() = params;
            }
            else
            {
                state = std::make_unique<SMState>(name);
                state->Params() = params;
            }

            if (kind == StateKind::Parallel && state->GetKind() == StateKind::Parallel)
            {
                CompletionPolicy policy = CompletionPolicy::All;
                if (ParseCompletionPolicy(j.value("completionPolicy", std::string("All")), policy))
                {
                    static_cast<ParallelState*>(state.get())->SetCompletionPolicy(policy);
                }
            }

            const StateId id = def.AddState(std::move(state), parentId);
            if (id == kInvalidStateId)
            {
                outError = fmt::format("failed to add state '{}'", name);
                return false;
            }

            if (kind == StateKind::Single && j.contains("initialChild") && j["initialChild"].is_string())
            {
                deferredInitials.emplace_back(id, j["initialChild"].get<std::string>());
            }

            if (j.contains("children") && j["children"].is_array())
            {
                for (const Json& child : j["children"])
                {
                    if (!DeserializeStateRec(child, id, def, registry, deferredInitials, outError))
                    {
                        return false;
                    }
                }
            }
            return true;
        }
    } // namespace

    bool StateMachineSerializer::SerializeDefinition(const StateMachineDefinition& definition,
                                                     const std::string& doc,
                                                     const std::string& path,
                                                     std::string& outError)
    {
        if (!definition.IsFinalized())
        {
            outError = "StateMachineDefinition must be finalized before serialization";
            return false;
        }

        Json root = Json::object();
        root["version"] = kStateMachineFormatVersion;
        root["doc"] = doc;
        root["name"] = definition.Name;

        Json events = Json::array();
        for (size_t i = 0; i < definition.EventCount(); ++i)
        {
            events.push_back(definition.EventName(static_cast<EventId>(i)));
        }
        root["events"] = std::move(events);

        if (const SMState* rootSt = definition.GetState(definition.GetRoot()))
        {
            root["rootName"] = rootSt->GetName();
            root["root"] = SerializeStateRec(definition, definition.GetRoot());
        }

        Json transitions = Json::array();
        for (size_t i = 0; i < definition.TransitionCount(); ++i)
        {
            const Transition* t = definition.GetTransition(static_cast<TransitionId>(i));
            const SMState* src = definition.GetState(t->source);
            const SMState* dst = definition.GetState(t->target);
            Json tj = Json::object();
            tj["name"] = t->name;
            tj["source"] = src ? src->GetName() : std::string();
            tj["target"] = dst ? dst->GetName() : std::string();
            tj["trigger"] = t->trigger != kInvalidEventId ? definition.EventName(t->trigger) : std::string();
            tj["guard"] = t->guardName;
            tj["action"] = t->actionName;
            tj["priority"] = t->priority;
            transitions.push_back(std::move(tj));
        }
        root["transitions"] = std::move(transitions);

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

    std::shared_ptr<StateMachineDefinition> StateMachineSerializer::DeserializeDefinition(
            const std::string& path,
            const StateTypeRegistry& registry,
            std::string& outDoc,
            std::string& outError)
    {
        std::string text;
        if (!AssetVFS::Get().ReadFileText(path, text, outError))
        {
            return nullptr;
        }

        Json root;
        try
        {
            root = Json::parse(text);
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("statemachine JSON parse error in '{}': {}", path, e.what());
            return nullptr;
        }

        auto def = std::make_shared<StateMachineDefinition>();
        def->Name = root.value("name", std::string("character"));
        outDoc = root.value("doc", std::string());

        if (root.contains("events") && root["events"].is_array())
        {
            for (const Json& ev : root["events"])
            {
                if (ev.is_string())
                {
                    def->RegisterEvent(ev.get<std::string>());
                }
            }
        }

        std::vector<std::pair<StateId, std::string>> deferredInitials;
        if (!root.contains("root") || !root["root"].is_object())
        {
            outError = fmt::format("'{}': missing root state", path);
            return nullptr;
        }
        if (!DeserializeStateRec(root["root"], kInvalidStateId, *def, registry, deferredInitials, outError))
        {
            return nullptr;
        }

        const std::string rootName = root.value("rootName", root["root"].value("name", std::string()));
        def->SetRoot(def->FindState(rootName));

        for (const auto& [singleId, childName] : deferredInitials)
        {
            const StateId cid = def->FindState(childName);
            if (cid == kInvalidStateId)
            {
                outError = fmt::format("'{}': unknown initialChild '{}'", path, childName);
                return nullptr;
            }
            static_cast<SingleState*>(def->GetState(singleId))->SetInitialChild(cid);
        }

        if (root.contains("transitions") && root["transitions"].is_array())
        {
            for (const Json& tj : root["transitions"])
            {
                Transition t{};
                t.name = tj.value("name", std::string());
                t.source = def->FindState(tj.value("source", std::string()));
                t.target = def->FindState(tj.value("target", std::string()));
                const std::string trig = tj.value("trigger", std::string());
                if (!trig.empty())
                {
                    t.trigger = def->RegisterEvent(trig);
                }
                t.priority = tj.value("priority", 0);
                t.guardName = tj.value("guard", std::string());
                t.actionName = tj.value("action", std::string());
                if (!t.guardName.empty())
                {
                    t.guard = registry.CreateGuard(t.guardName);
                    if (!t.guard)
                    {
                        outError = fmt::format("'{}': unknown guard '{}'", path, t.guardName);
                        return nullptr;
                    }
                }
                if (!t.actionName.empty())
                {
                    t.action = registry.CreateAction(t.actionName);
                    if (!t.action)
                    {
                        outError = fmt::format("'{}': unknown action '{}'", path, t.actionName);
                        return nullptr;
                    }
                }
                def->AddTransition(std::move(t));
            }
        }

        std::vector<std::string> errors;
        if (!def->Finalize(&errors))
        {
            outError = errors.empty() ? "StateMachineDefinition::Finalize failed" : errors.front();
            return nullptr;
        }
        return def;
    }

    bool StateMachineSerializer::SerializeRuntime(const SMManager& manager, const std::string& path, std::string& outError)
    {
        const StateMachineDefinition& def = manager.Definition();

        Json root = Json::object();
        root["version"] = kStateMachineFormatVersion;
        root["definition"] = def.Name;
        root["running"] = manager.IsRunning();

        Json activeLeaves = Json::array();
        Json stateData = Json::object();
        for (StateId id : manager.ActiveLeaves())
        {
            if (const SMState* st = def.GetState(id))
            {
                activeLeaves.push_back(st->GetName());
            }
        }
        for (const auto& [stateId, data] : manager.Runtime().stateData)
        {
            if (!data) continue;
            ParamBag bag;
            data->Serialize(bag);
            if (!bag.Values().empty())
            {
                if (const SMState* st = def.GetState(stateId))
                {
                    stateData[st->GetName()] = SerializeParamBag(bag);
                }
            }
        }
        root["activeLeaves"] = std::move(activeLeaves);
        root["data"] = std::move(stateData);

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

    bool StateMachineSerializer::DeserializeRuntime(const std::string& path, SMManager& manager, std::string& outError)
    {
        const StateMachineDefinition& def = manager.Definition();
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
            outError = fmt::format("smstate JSON parse error in '{}': {}", path, e.what());
            return false;
        }
        const std::string defName = root.value("definition", std::string());
        if (defName != def.Name)
        {
            outError = fmt::format("definition mismatch '{}' vs '{}'", defName, def.Name);
            return false;
        }
        const bool running = root.value("running", false);
        if (!running)
        {
            manager.Stop();
            return true;
        }
        std::vector<StateId> leaves;
        if (root.contains("activeLeaves") && root["activeLeaves"].is_array())
        {
            for (const Json& ln : root["activeLeaves"])
            {
                if (!ln.is_string()) continue;
                const StateId id = def.FindState(ln.get<std::string>());
                if (id == kInvalidStateId)
                {
                    outError = fmt::format("unknown active leaf '{}'", ln.get<std::string>());
                    return false;
                }
                leaves.push_back(id);
            }
        }
        if (!manager.RestoreActiveLeaves(leaves, outError))
        {
            return false;
        }
        if (root.contains("data") && root["data"].is_object())
        {
            for (auto it = root["data"].begin(); it != root["data"].end(); ++it)
            {
                const StateId id = def.FindState(it.key());
                if (id == kInvalidStateId) continue;
                ParamBag bag = DeserializeParamBag(it.value());
                if (IStateInstanceData* data = manager.GetStateData(id))
                {
                    data->Deserialize(bag);
                }
            }
        }
        return true;
    }
} // namespace RAnimation
