#include <Platform/AssetVFS.h>

#include <Platform/HttpClient.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

namespace RAnimation
{
    namespace
    {
        std::string ToForwardSlashes(std::string s)
        {
            std::replace(s.begin(), s.end(), '\\', '/');
            while (s.size() >= 2 && s[0] == '.' && s[1] == '/')
            {
                s.erase(0, 2);
            }
            return s;
        }

        bool EndsWith(const std::string& s, const char* suffix)
        {
            const size_t n = std::char_traits<char>::length(suffix);
            return s.size() >= n && s.compare(s.size() - n, n, suffix) == 0;
        }

        void ReplaceSuffix(std::string& s, const char* oldSuffix, const char* newSuffix)
        {
            const size_t n = std::char_traits<char>::length(oldSuffix);
            if (s.size() >= n && s.compare(s.size() - n, n, oldSuffix) == 0)
            {
                s.replace(s.size() - n, n, newSuffix);
            }
        }

        bool ReadDiskBytes(const std::string& path, std::vector<uint8_t>& outBytes)
        {
            std::ifstream is(path, std::ios::binary | std::ios::ate);
            if (!is.is_open())
            {
                return false;
            }
            const std::streamoff sz = is.tellg();
            if (sz < 0)
            {
                return false;
            }
            outBytes.resize(static_cast<size_t>(sz));
            is.seekg(0, std::ios::beg);
            if (sz > 0 && !is.read(reinterpret_cast<char*>(outBytes.data()), sz))
            {
                outBytes.clear();
                return false;
            }
            return true;
        }

        bool WriteDiskBytes(const std::string& path, const uint8_t* data, size_t size)
        {
            try
            {
                const std::filesystem::path p(path);
                if (p.has_parent_path())
                {
                    std::filesystem::create_directories(p.parent_path());
                }
            }
            catch (...)
            {
                return false;
            }
            std::ofstream os(path, std::ios::binary | std::ios::trunc);
            if (!os.is_open())
            {
                return false;
            }
            if (size > 0)
            {
                os.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
            }
            return os.good();
        }

        std::string TrimTrailingSlash(std::string url)
        {
            while (!url.empty() && url.back() == '/')
            {
                url.pop_back();
            }
            return url;
        }

        std::string UrlEncodePath(const std::string& relPath)
        {
            std::string out;
            out.reserve(relPath.size() + 16);
            for (unsigned char c : relPath)
            {
                if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                    c == '/' || c == '.' || c == '_' || c == '-' || c == '~')
                {
                    out.push_back(static_cast<char>(c));
                }
                else
                {
                    out += fmt::format("%{:02X}", static_cast<unsigned int>(c));
                }
            }
            return out;
        }
    } // namespace

    AssetVFS& AssetVFS::Get()
    {
        static AssetVFS instance;
        return instance;
    }

    void AssetVFS::Configure(const std::string& bundleRoot,
                             const std::string& cacheRoot,
                             const std::string& writableRoot,
                             const std::string& remoteServerUrl)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        mBundleRoot = ToForwardSlashes(bundleRoot);
        mCacheRoot = ToForwardSlashes(cacheRoot);
        mWritableRoot = ToForwardSlashes(writableRoot);
        mInitialized = true;

        if (mRemoteStatus.serverUrl.empty())
        {
            if (!remoteServerUrl.empty())
            {
                mRemoteStatus.serverUrl = TrimTrailingSlash(remoteServerUrl);
                mRemoteStatus.enabled = true;
            }
            else if (const char* envUrl = std::getenv("RANIM_FILE_SERVER"); envUrl != nullptr && envUrl[0] != '\0')
            {
                mRemoteStatus.serverUrl = TrimTrailingSlash(envUrl);
                mRemoteStatus.enabled = true;
            }
        }

        loadLocalManifestsLocked();
    }

    void AssetVFS::EnsureInitialized()
    {
        std::lock_guard<std::mutex> lock(mMutex);
        if (mInitialized)
        {
            return;
        }

        std::filesystem::path bundle = "_MobileBundle";
#ifdef RANIM_MOBILE_BUNDLE_DIR
        bundle = std::filesystem::path(RANIM_MOBILE_BUNDLE_DIR);
#endif
        mBundleRoot = ToForwardSlashes(bundle.lexically_normal().generic_string());
        mCacheRoot = ToForwardSlashes((bundle / "_Cache").lexically_normal().generic_string());
        mWritableRoot = ToForwardSlashes((bundle / "_UserData").lexically_normal().generic_string());
        mInitialized = true;

        if (const char* envUrl = std::getenv("RANIM_FILE_SERVER"); envUrl != nullptr && envUrl[0] != '\0')
        {
            mRemoteStatus.serverUrl = TrimTrailingSlash(envUrl);
            mRemoteStatus.enabled = true;
        }

        loadLocalManifestsLocked();
    }

    std::string AssetVFS::NormalizeLogicalPath(const std::string& pathOrLogical)
    {
        std::string s = ToForwardSlashes(pathOrLogical);
        if (s.empty())
        {
            return s;
        }

        // Collapse ".." segments cleanly when possible.
        s = ToForwardSlashes(std::filesystem::path(s).lexically_normal().generic_string());

        // Strip known desktop source tree prefixes to produce MobileBundle-relative logical paths.
        const auto stripAfter = [&](const char* marker, const char* logicalPrefix) -> bool
        {
            const size_t pos = s.find(marker);
            if (pos == std::string::npos)
            {
                return false;
            }
            s = std::string(logicalPrefix) + s.substr(pos + std::char_traits<char>::length(marker));
            return true;
        };

        if (!stripAfter("_MobileBundle/", ""))
        {
            if (!stripAfter("MobileBundle/", ""))
            {
                if (!stripAfter("Assets/SkeletalAnimMobile/", ""))
                {
                    if (!stripAfter("Assets/SkeletalAnimIK/", ""))
                    {
                        if (!stripAfter("Assets/SkeletalAnimCollision/", ""))
                        {
                            if (!stripAfter("Assets/SkeletalAnimControls/", ""))
                            {
                                if (!stripAfter("Assets/SkeletalAnimation/", ""))
                                {
                                    if (!stripAfter("_Shaders/SkeletalAnimMobile/", "shaders/"))
                                    {
                                        stripAfter("_Shaders/SkeletalAnimIK/", "shaders/");
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // Map legacy USD extensions to their cooked mobile counterparts.
        if (EndsWith(s, ".asset.usda") || EndsWith(s, ".asset.usd") || EndsWith(s, ".asset.usdc"))
        {
            ReplaceSuffix(s, ".asset.usda", ".rmodel");
            ReplaceSuffix(s, ".asset.usd", ".rmodel");
            ReplaceSuffix(s, ".asset.usdc", ".rmodel");
        }
        else if (EndsWith(s, ".static.usda") || EndsWith(s, ".static.usd") || EndsWith(s, ".static.usdc"))
        {
            ReplaceSuffix(s, ".static.usda", ".rmodel");
            ReplaceSuffix(s, ".static.usd", ".rmodel");
            ReplaceSuffix(s, ".static.usdc", ".rmodel");
        }
        else if (EndsWith(s, ".level.usda"))
        {
            ReplaceSuffix(s, ".level.usda", ".level.json");
        }
        else if (EndsWith(s, ".animgraph.usda"))
        {
            ReplaceSuffix(s, ".animgraph.usda", ".animgraph.json");
        }
        else if (EndsWith(s, ".statemachine.usda"))
        {
            ReplaceSuffix(s, ".statemachine.usda", ".statemachine.json");
        }
        else if (EndsWith(s, ".behaviortree.usda"))
        {
            ReplaceSuffix(s, ".behaviortree.usda", ".behaviortree.json");
        }
        else if (EndsWith(s, ".blackboard.usda"))
        {
            ReplaceSuffix(s, ".blackboard.usda", ".blackboard.json");
        }
        else if (EndsWith(s, ".behaviorsave.usda"))
        {
            ReplaceSuffix(s, ".behaviorsave.usda", ".behaviorsave.json");
        }
        else if (EndsWith(s, ".usda"))
        {
            // Fallback for prop/static .usda files like Prop_Cup.usda
            ReplaceSuffix(s, ".usda", ".rmodel");
        }

        while (!s.empty() && s.front() == '/')
        {
            s.erase(s.begin());
        }

        // Normalize and strip any leading '..' segments so logical paths cannot escape VFS roots.
        std::filesystem::path clean;
        for (const auto& part : std::filesystem::path(s).lexically_normal())
        {
            const std::string seg = part.generic_string();
            if (seg.empty() || seg == "." || seg == ".." || seg == "/")
            {
                continue;
            }
            clean /= part;
        }
        return clean.generic_string();
    }

    void AssetVFS::loadLocalManifestsLocked()
    {
        mBundleManifest = MobileFormat::MobileManifest{};
        mCacheManifest = MobileFormat::MobileManifest{};
        mCachedFileHashes.clear();

        auto tryLoad = [](const std::string& root, MobileFormat::MobileManifest& out)
        {
            if (root.empty())
            {
                return;
            }
            std::vector<uint8_t> bytes;
            const std::string path = (std::filesystem::path(root) / "manifest.json").generic_string();
            if (ReadDiskBytes(path, bytes))
            {
                std::string text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
                std::string err;
                MobileFormat::ParseManifestJson(text, out, err);
            }
        };

        tryLoad(mBundleRoot, mBundleManifest);
        tryLoad(mCacheRoot, mCacheManifest);

        for (const auto& [k, e] : mCacheManifest.files)
        {
            mCachedFileHashes[k] = e.hashHex;
        }

        mActiveManifest = !mCacheManifest.levels.empty() ? mCacheManifest : mBundleManifest;
    }

    bool AssetVFS::needsRemoteFetchLocked(const std::string& logicalPath) const
    {
        if (!mRemoteStatus.enabled || !mRemoteStatus.reachable)
        {
            return false;
        }
        auto rit = mRemoteManifest.files.find(logicalPath);
        if (rit == mRemoteManifest.files.end())
        {
            return false;
        }
        const std::string& remoteHash = rit->second.hashHex;

        // Already up to date in cache?
        if (auto cit = mCachedFileHashes.find(logicalPath); cit != mCachedFileHashes.end() && cit->second == remoteHash)
        {
            const std::filesystem::path cached = std::filesystem::path(mCacheRoot) / logicalPath;
            std::error_code ec;
            if (std::filesystem::exists(cached, ec))
            {
                return false;
            }
        }

        // Already identical inside read-only bundle?
        if (auto bit = mBundleManifest.files.find(logicalPath);
            bit != mBundleManifest.files.end() && bit->second.hashHex == remoteHash)
        {
            const std::filesystem::path bundled = std::filesystem::path(mBundleRoot) / logicalPath;
            std::error_code ec;
            if (std::filesystem::exists(bundled, ec))
            {
                return false;
            }
        }

        return true;
    }

    bool AssetVFS::fetchFromRemoteLocked(const std::string& logicalPath,
                                         std::string& outCachedPath,
                                         std::string& outError)
    {
        if (mRemoteStatus.serverUrl.empty())
        {
            outError = "remote server URL is empty";
            return false;
        }
        const std::string url = mRemoteStatus.serverUrl + "/files/" + UrlEncodePath(logicalPath);
        std::vector<uint8_t> body;
        int statusCode = 0;
        std::string httpErr;
        if (!HttpGet(url, 4000, body, statusCode, httpErr))
        {
            outError = fmt::format("GET {} failed: {}", url, httpErr);
            return false;
        }
        if (statusCode != 200)
        {
            outError = fmt::format("GET {} returned HTTP {}", url, statusCode);
            return false;
        }

        const std::filesystem::path cachePath = std::filesystem::path(mCacheRoot) / logicalPath;
        const std::string cachePathStr = cachePath.lexically_normal().generic_string();
        if (!WriteDiskBytes(cachePathStr, body.data(), body.size()))
        {
            outError = fmt::format("failed to write cache file '{}'", cachePathStr);
            return false;
        }

        const std::string hash = MobileFormat::ComputeContentHashHex(body.data(), body.size());
        mCachedFileHashes[logicalPath] = hash;
        MobileFormat::ManifestEntry entry{};
        entry.logicalPath = logicalPath;
        entry.size = body.size();
        entry.hashHex = hash;
        mCacheManifest.files[logicalPath] = entry;
        if (!mRemoteManifest.levels.empty())
        {
            mCacheManifest.levels = mRemoteManifest.levels;
            mCacheManifest.defaultLevel = mRemoteManifest.defaultLevel;
        }
        const std::string cacheManifestText = MobileFormat::SerializeManifestJson(mCacheManifest);
        const std::string cacheManifestPath = (std::filesystem::path(mCacheRoot) / "manifest.json").generic_string();
        WriteDiskBytes(cacheManifestPath,
                       reinterpret_cast<const uint8_t*>(cacheManifestText.data()),
                       cacheManifestText.size());

        ++mRemoteStatus.downloadedCount;
        outCachedPath = cachePathStr;
        return true;
    }

    std::string AssetVFS::ResolveReadablePath(const std::string& pathOrLogical, std::string* outError)
    {
        EnsureInitialized();
        std::lock_guard<std::mutex> lock(mMutex);

        const std::string logical = NormalizeLogicalPath(pathOrLogical);
        std::error_code ec;

        // 0. User-writable override layer (e.g. locally saved .ik.json / level overrides).
        if (!mWritableRoot.empty() && !logical.empty())
        {
            const std::filesystem::path userFile = std::filesystem::path(mWritableRoot) / logical;
            if (std::filesystem::is_regular_file(userFile, ec))
            {
                return userFile.lexically_normal().generic_string();
            }
        }

        // 1. Remote mount: fetch if remote has a newer or missing copy.
        if (needsRemoteFetchLocked(logical))
        {
            std::string cachedPath;
            std::string fetchErr;
            if (fetchFromRemoteLocked(logical, cachedPath, fetchErr))
            {
                return cachedPath;
            }
            if (outError != nullptr)
            {
                *outError = fetchErr;
            }
        }

        // 2. LocalCache mount (updated assets downloaded from PC File Server).
        if (!mCacheRoot.empty())
        {
            const std::filesystem::path cached = std::filesystem::path(mCacheRoot) / logical;
            if (std::filesystem::exists(cached, ec))
            {
                return cached.lexically_normal().generic_string();
            }
        }

        // 3. AppBundle mount (offline cooked bundle packaged inside .app or _MobileBundle).
        if (!mBundleRoot.empty())
        {
            const std::filesystem::path bundled = std::filesystem::path(mBundleRoot) / logical;
            if (std::filesystem::exists(bundled, ec))
            {
                return bundled.lexically_normal().generic_string();
            }
        }

        // 4. Direct path fallback (for user-writable files, temp test files, or desktop paths).
        const std::filesystem::path raw(pathOrLogical);
        if (std::filesystem::exists(raw, ec))
        {
            return raw.lexically_normal().generic_string();
        }

        // 5. Fallback: if remote is reachable and file wasn't in manifest, try direct GET.
        if (mRemoteStatus.enabled && mRemoteStatus.reachable)
        {
            std::string cachedPath;
            std::string fetchErr;
            if (fetchFromRemoteLocked(logical, cachedPath, fetchErr))
            {
                return cachedPath;
            }
            if (outError != nullptr)
            {
                *outError = fetchErr;
            }
        }

        if (outError != nullptr && outError->empty())
        {
            *outError = fmt::format("asset '{}' (logical '{}') not found in cache/bundle", pathOrLogical, logical);
        }
        return {};
    }

    bool AssetVFS::ReadFileBytes(const std::string& pathOrLogical,
                                 std::vector<uint8_t>& outBytes,
                                 std::string& outError)
    {
        const std::string resolved = ResolveReadablePath(pathOrLogical, &outError);
        if (resolved.empty())
        {
            return false;
        }
        if (!ReadDiskBytes(resolved, outBytes))
        {
            outError = fmt::format("failed to read '{}'", resolved);
            return false;
        }
        return true;
    }

    bool AssetVFS::ReadFileText(const std::string& pathOrLogical,
                                std::string& outText,
                                std::string& outError)
    {
        std::vector<uint8_t> bytes;
        if (!ReadFileBytes(pathOrLogical, bytes, outError))
        {
            return false;
        }
        outText.assign(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        return true;
    }

    bool AssetVFS::FileExists(const std::string& pathOrLogical)
    {
        EnsureInitialized();
        std::lock_guard<std::mutex> lock(mMutex);
        const std::string logical = NormalizeLogicalPath(pathOrLogical);
        std::error_code ec;
        if (!mWritableRoot.empty() && !logical.empty() &&
            std::filesystem::is_regular_file(std::filesystem::path(mWritableRoot) / logical, ec))
        {
            return true;
        }
        if (mRemoteStatus.enabled && mRemoteStatus.reachable &&
            mRemoteManifest.files.find(logical) != mRemoteManifest.files.end())
        {
            return true;
        }
        if (!mCacheRoot.empty() && std::filesystem::exists(std::filesystem::path(mCacheRoot) / logical, ec))
        {
            return true;
        }
        if (!mBundleRoot.empty() && std::filesystem::exists(std::filesystem::path(mBundleRoot) / logical, ec))
        {
            return true;
        }
        return std::filesystem::exists(std::filesystem::path(pathOrLogical), ec);
    }

    std::string AssetVFS::ResolveWritablePath(const std::string& relativePath)
    {
        EnsureInitialized();
        std::string writableRoot;
        {
            std::lock_guard<std::mutex> lock(mMutex);
            writableRoot = mWritableRoot;
        }

        // Sanitize relative path to prevent '..' traversal outside the sandbox writable root.
        std::filesystem::path safeRel;
        for (const auto& part : std::filesystem::path(ToForwardSlashes(relativePath)).lexically_normal())
        {
            const std::string seg = part.generic_string();
            if (seg.empty() || seg == "." || seg == ".." || seg == "/" || seg.find(':') != std::string::npos)
            {
                continue;
            }
            safeRel /= part;
        }

        std::filesystem::path p = std::filesystem::path(writableRoot) / safeRel;
        try
        {
            if (p.has_parent_path())
            {
                std::filesystem::create_directories(p.parent_path());
            }
        }
        catch (...)
        {
        }
        return p.lexically_normal().generic_string();
    }

    void AssetVFS::SetRemoteServer(const std::string& url, bool enabled)
    {
        EnsureInitialized();
        std::lock_guard<std::mutex> lock(mMutex);
        mRemoteStatus.serverUrl = TrimTrailingSlash(url);
        mRemoteStatus.enabled = enabled && !mRemoteStatus.serverUrl.empty();
        if (!mRemoteStatus.enabled)
        {
            mRemoteStatus.reachable = false;
            mRemoteStatus.lastMessage = "Remote File Server disabled (offline bundle mode)";
        }
    }

    bool AssetVFS::SyncRemoteManifest(int timeoutMs, std::string* outMessage)
    {
        EnsureInitialized();
        std::lock_guard<std::mutex> lock(mMutex);

        if (!mRemoteStatus.enabled || mRemoteStatus.serverUrl.empty())
        {
            mRemoteStatus.reachable = false;
            mRemoteStatus.lastMessage = "Offline mode";
            if (outMessage) *outMessage = mRemoteStatus.lastMessage;
            return false;
        }

        const std::string url = mRemoteStatus.serverUrl + "/manifest.json";
        std::vector<uint8_t> body;
        int statusCode = 0;
        std::string err;
        if (!HttpGet(url, timeoutMs, body, statusCode, err) || statusCode != 200)
        {
            mRemoteStatus.reachable = false;
            mRemoteStatus.lastMessage = fmt::format("Offline fallback (HTTP {}, {})", statusCode, err);
            if (outMessage) *outMessage = mRemoteStatus.lastMessage;
            return false;
        }

        MobileFormat::MobileManifest parsed{};
        std::string parseErr;
        const std::string text(reinterpret_cast<const char*>(body.data()), body.size());
        if (!MobileFormat::ParseManifestJson(text, parsed, parseErr))
        {
            mRemoteStatus.reachable = false;
            mRemoteStatus.lastMessage = fmt::format("Invalid remote manifest: {}", parseErr);
            if (outMessage) *outMessage = mRemoteStatus.lastMessage;
            return false;
        }

        mRemoteManifest = std::move(parsed);
        mActiveManifest = mRemoteManifest;
        mRemoteStatus.reachable = true;
        mRemoteStatus.remoteFileCount = static_cast<uint32_t>(mRemoteManifest.files.size());

        uint32_t pending = 0;
        for (const auto& [logicalPath, entry] : mRemoteManifest.files)
        {
            (void)entry;
            if (needsRemoteFetchLocked(logicalPath))
            {
                ++pending;
            }
        }
        mRemoteStatus.pendingUpdateCount = pending;
        mRemoteStatus.lastMessage = fmt::format("Connected ({} files, {} updates available)",
                                                mRemoteStatus.remoteFileCount,
                                                pending);
        if (outMessage) *outMessage = mRemoteStatus.lastMessage;
        return true;
    }

    bool AssetVFS::UploadBytesToServer(const uint8_t* data,
                                       size_t size,
                                       const std::string& remoteRelPath,
                                       const char* contentType,
                                       std::string& outMessage,
                                       int timeoutMs)
    {
        EnsureInitialized();
        std::string serverUrl;
        {
            std::lock_guard<std::mutex> lock(mMutex);
            serverUrl = mRemoteStatus.serverUrl;
        }
        if (serverUrl.empty())
        {
            outMessage = "Remote File Server URL is not configured";
            return false;
        }

        const std::string cleanRel = ToForwardSlashes(remoteRelPath);
        const std::string url = serverUrl + "/uploads/" + UrlEncodePath(cleanRel);
        int statusCode = 0;
        std::string err;
        if (!HttpPut(url, data, size, contentType, timeoutMs, statusCode, err))
        {
            outMessage = fmt::format("Upload failed: {}", err);
            return false;
        }
        if (statusCode < 200 || statusCode >= 300)
        {
            outMessage = fmt::format("Upload HTTP {}", statusCode);
            return false;
        }
        outMessage = fmt::format("Uploaded {} ({} bytes) -> PC", cleanRel, size);
        return true;
    }

    bool AssetVFS::UploadFileToServer(const std::string& localFilePath,
                                      const std::string& remoteRelPath,
                                      std::string& outMessage,
                                      int timeoutMs)
    {
        std::vector<uint8_t> bytes;
        if (!ReadDiskBytes(localFilePath, bytes))
        {
            outMessage = fmt::format("Cannot read local file '{}'", localFilePath);
            return false;
        }
        const char* contentType = EndsWith(remoteRelPath, ".json") ? "application/json" : "application/octet-stream";
        return UploadBytesToServer(bytes.data(), bytes.size(), remoteRelPath, contentType, outMessage, timeoutMs);
    }
} // namespace RAnimation
