#include <Collision/CollisionProfile.h>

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

        bool ReadNumber(const Json& v, float& out)
        {
            if (v.is_number())
            {
                out = v.get<float>();
                return true;
            }
            return false;
        }

        float NumberOr(const Json& obj, const char* key, float fallback)
        {
            auto it = obj.find(key);
            float v = fallback;
            if (it != obj.end())
            {
                ReadNumber(*it, v);
            }
            return v;
        }

        std::string StringOr(const Json& obj, const char* key, const std::string& fallback)
        {
            auto it = obj.find(key);
            return it != obj.end() && it->is_string() ? it->get<std::string>() : fallback;
        }

        bool ReadArray(const Json& obj, const char* key, float* out, size_t count, bool& present)
        {
            auto it = obj.find(key);
            present = it != obj.end();
            if (!present)
            {
                return true;
            }
            if (!it->is_array() || it->size() != count)
            {
                return false;
            }
            for (size_t i = 0; i < count; ++i)
            {
                if (!ReadNumber((*it)[i], out[i]))
                {
                    return false;
                }
            }
            return true;
        }
    } // namespace

    const char* CollisionShapeTypeName(CollisionShapeDesc::Type type)
    {
        switch (type)
        {
            case CollisionShapeDesc::Type::Capsule: return "capsule";
            case CollisionShapeDesc::Type::Box: return "box";
            case CollisionShapeDesc::Type::Sphere: return "sphere";
        }
        return "?";
    }

    std::string CollisionProfile::PathForStem(const std::string& stem)
    {
        return "collision/" + stem + ".collision.json";
    }

    std::string CollisionProfile::PathForModel(const Model& model)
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
        return PathForStem(stem);
    }

    bool CollisionProfile::Load(const std::string& path, CollisionProfile& out, std::string& outError)
    {
        std::string content;
        if (!AssetVFS::Get().ReadFileText(path, content, outError))
        {
            outError = fmt::format("could not open '{}' ({})", path, outError);
            return false;
        }
        if (!Parse(content, path, out, outError))
        {
            return false;
        }
        out.path = path;
        return true;
    }

    bool CollisionProfile::Parse(const std::string& json, const std::string& sourceName, CollisionProfile& out, std::string& outError)
    {
        Json root;
        try
        {
            root = Json::parse(json);
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("'{}': {}", sourceName, e.what());
            return false;
        }
        if (!root.is_object())
        {
            outError = fmt::format("'{}': root is not a JSON object", sourceName);
            return false;
        }

        out = CollisionProfile{};
        out.path = sourceName;
        out.skeleton = StringOr(root, "skeleton", "");
        out.margin = NumberOr(root, "margin", 0.0f);

        if (auto it = root.find("wholeBody"); it != root.end() && it->is_object())
        {
            out.hasWholeBody = true;
            out.wholeBodyHalfHeight = NumberOr(*it, "halfHeight", 0.0f);
            out.wholeBodyRadius = NumberOr(*it, "radius", 0.0f);
        }

        auto shapesIt = root.find("shapes");
        if (shapesIt == root.end() || !shapesIt->is_array())
        {
            outError = fmt::format("'{}' has no \"shapes\" array", sourceName);
            return false;
        }

        size_t index = 0;
        for (const Json& value : *shapesIt)
        {
            const size_t i = index++;
            if (!value.is_object())
            {
                outError = fmt::format("'{}' shapes[{}] is not an object", sourceName, i);
                return false;
            }
            CollisionShapeDesc d;
            d.bone = StringOr(value, "bone", "");
            if (d.bone.empty())
            {
                outError = fmt::format("'{}' shapes[{}] has no \"bone\"", sourceName, i);
                return false;
            }
            const std::string type = StringOr(value, "type", "");
            if (type == "capsule")
            {
                d.type = CollisionShapeDesc::Type::Capsule;
            }
            else if (type == "box")
            {
                d.type = CollisionShapeDesc::Type::Box;
            }
            else if (type == "sphere")
            {
                d.type = CollisionShapeDesc::Type::Sphere;
            }
            else
            {
                outError = fmt::format("'{}' shapes[{}] ({}): unknown type '{}'", sourceName, i, d.bone, type);
                return false;
            }

            bool present = false;
            float v[4] = {0.0f, 0.0f, 0.0f, 1.0f};
            if (!ReadArray(value, "center", v, 3, present))
            {
                outError = fmt::format("'{}' shapes[{}] ({}): \"center\" must be 3 numbers", sourceName, i, d.bone);
                return false;
            }
            if (present)
            {
                d.center = glm::vec3(v[0], v[1], v[2]);
            }
            v[0] = v[1] = v[2] = 0.0f;
            v[3] = 1.0f;
            if (!ReadArray(value, "rotation", v, 4, present))
            {
                outError = fmt::format("'{}' shapes[{}] ({}): \"rotation\" must be 4 numbers (x,y,z,w)", sourceName, i, d.bone);
                return false;
            }
            if (present)
            {
                d.rotation = glm::normalize(glm::quat(v[3], v[0], v[1], v[2]));
            }

            switch (d.type)
            {
                case CollisionShapeDesc::Type::Capsule:
                    d.halfHeight = NumberOr(value, "halfHeight", -1.0f);
                    d.radius = NumberOr(value, "radius", -1.0f);
                    if (d.halfHeight < 0.0f || d.radius <= 0.0f)
                    {
                        outError = fmt::format("'{}' shapes[{}] ({}): capsule needs halfHeight >= 0 and radius > 0", sourceName, i, d.bone);
                        return false;
                    }
                    break;
                case CollisionShapeDesc::Type::Sphere:
                    d.radius = NumberOr(value, "radius", -1.0f);
                    if (d.radius <= 0.0f)
                    {
                        outError = fmt::format("'{}' shapes[{}] ({}): sphere needs radius > 0", sourceName, i, d.bone);
                        return false;
                    }
                    break;
                case CollisionShapeDesc::Type::Box:
                    if (!ReadArray(value, "halfExtents", v, 3, present) || !present || v[0] <= 0.0f || v[1] <= 0.0f || v[2] <= 0.0f)
                    {
                        outError = fmt::format("'{}' shapes[{}] ({}): box needs 3 positive halfExtents", sourceName, i, d.bone);
                        return false;
                    }
                    d.halfExtents = glm::vec3(v[0], v[1], v[2]);
                    break;
            }

            if (auto m = value.find("merged"); m != value.end() && m->is_array())
            {
                for (const Json& name : *m)
                {
                    if (name.is_string())
                    {
                        d.merged.push_back(name.get<std::string>());
                    }
                }
            }
            out.shapes.push_back(std::move(d));
        }

        if (out.shapes.empty())
        {
            outError = fmt::format("'{}' has no shapes", sourceName);
            return false;
        }
        return true;
    }

    bool CollisionProfile::Resolve(const Model& model, std::string& outError)
    {
        std::string missing;
        for (CollisionShapeDesc& d : shapes)
        {
            d.nodeIndex = model.FindNodeIndex(d.bone);
            if (d.nodeIndex < 0)
            {
                missing += missing.empty() ? d.bone : ", " + d.bone;
            }
        }
        if (!missing.empty())
        {
            outError = fmt::format("'{}': bones not in '{}': {}", path, model.GetModelFileName(), missing);
            return false;
        }
        return true;
    }
} // namespace RAnimation
