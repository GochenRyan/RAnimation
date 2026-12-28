#include <MobileAssetFormat/MobileManifest.h>

#include <fstream>
#include <vector>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

namespace RAnimation::MobileFormat
{
    std::string ComputeContentHashHex(const uint8_t* data, size_t size)
    {
        uint64_t h1 = 14695981039346656037ull;
        uint64_t h2 = 0x9e3779b97f4a7c15ull ^ static_cast<uint64_t>(size);
        for (size_t i = 0; i < size; ++i)
        {
            const uint64_t b = data[i];
            h1 ^= b;
            h1 *= 1099511628211ull;
            h2 ^= (b + 0x9e3779b97f4a7c15ull + (h2 << 6) + (h2 >> 2));
            h2 *= 0xbf58476d1ce4e5b9ull;
        }
        return fmt::format("{:016x}{:016x}", h1, h2);
    }

    bool ComputeFileHashAndSize(const std::string& filePath, std::string& outHashHex, uint64_t& outSize)
    {
        std::ifstream is(filePath, std::ios::binary | std::ios::ate);
        if (!is.is_open())
        {
            return false;
        }
        const std::streamoff sz = is.tellg();
        if (sz < 0)
        {
            return false;
        }
        outSize = static_cast<uint64_t>(sz);
        std::vector<uint8_t> buf(static_cast<size_t>(sz));
        is.seekg(0, std::ios::beg);
        if (sz > 0 && !is.read(reinterpret_cast<char*>(buf.data()), sz))
        {
            return false;
        }
        outHashHex = ComputeContentHashHex(buf.data(), buf.size());
        return true;
    }

    bool ParseManifestJson(const std::string& jsonText, MobileManifest& outManifest, std::string& outError)
    {
        try
        {
            const nlohmann::json root = nlohmann::json::parse(jsonText);
            if (!root.is_object())
            {
                outError = "manifest root is not a JSON object";
                return false;
            }
            MobileManifest m{};
            m.version = root.value("version", 1);
            m.defaultLevel = root.value("defaultLevel", std::string("level/contact_lab.level.json"));
            if (root.contains("levels") && root["levels"].is_array())
            {
                for (const auto& lv : root["levels"])
                {
                    if (lv.is_string())
                    {
                        m.levels.push_back(lv.get<std::string>());
                    }
                }
            }
            if (root.contains("files") && root["files"].is_object())
            {
                for (auto it = root["files"].begin(); it != root["files"].end(); ++it)
                {
                    if (!it.value().is_object())
                    {
                        continue;
                    }
                    ManifestEntry e{};
                    e.logicalPath = it.key();
                    e.size = it.value().value("size", uint64_t{0});
                    e.hashHex = it.value().value("hash", std::string());
                    m.files[e.logicalPath] = std::move(e);
                }
            }
            outManifest = std::move(m);
            return true;
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return false;
        }
    }

    std::string SerializeManifestJson(const MobileManifest& manifest)
    {
        nlohmann::json root = nlohmann::json::object();
        root["version"] = manifest.version;
        root["defaultLevel"] = manifest.defaultLevel;
        root["levels"] = manifest.levels;
        nlohmann::json files = nlohmann::json::object();
        for (const auto& [path, entry] : manifest.files)
        {
            files[path] = nlohmann::json{{"size", entry.size}, {"hash", entry.hashHex}};
        }
        root["files"] = std::move(files);
        return root.dump(2) + "\n";
    }
} // namespace RAnimation::MobileFormat
