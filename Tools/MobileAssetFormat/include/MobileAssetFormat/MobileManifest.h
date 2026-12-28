#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace RAnimation::MobileFormat
{
    struct ManifestEntry
    {
        std::string logicalPath; // forward-slash relative path inside MobileBundle
        uint64_t size = 0;
        std::string hashHex;     // 64-bit FNV-1a + size fingerprint hex (fast, zero OpenSSL dep)
    };

    struct MobileManifest
    {
        int version = 1;
        std::string defaultLevel = "level/contact_lab.level.json";
        std::vector<std::string> levels;
        std::map<std::string, ManifestEntry> files;
    };

    // Fast, deterministic 128-bit content hash (dual FNV-1a/SplitMix64) encoded as 32-char lowercase hex.
    std::string ComputeContentHashHex(const uint8_t* data, size_t size);
    bool ComputeFileHashAndSize(const std::string& filePath, std::string& outHashHex, uint64_t& outSize);

    bool ParseManifestJson(const std::string& jsonText, MobileManifest& outManifest, std::string& outError);
    std::string SerializeManifestJson(const MobileManifest& manifest);
} // namespace RAnimation::MobileFormat
