#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <MobileAssetFormat/MobileManifest.h>

namespace RAnimation
{
    struct RemoteSyncStatus
    {
        bool enabled = false;
        bool reachable = false;
        std::string serverUrl;
        uint32_t remoteFileCount = 0;
        uint32_t pendingUpdateCount = 0;
        uint32_t downloadedCount = 0;
        std::string lastMessage;
    };

    // Platform-level Virtual File System for SkeletalAnimMobile.
    // Lookup priority:
    //   1. RemoteHttpMount (when enabled + reachable + file missing locally or remote hash differs -> pulls to LocalCache)
    //   2. LocalCacheMount (SDL_GetPrefPath() / cache)
    //   3. AppBundleMount  (SDL_GetBasePath() on iOS, or _MobileBundle on desktop)
    //   4. Direct path fallback (for absolute paths during desktop dev / self-tests)
    class AssetVFS
    {
    public:
        static AssetVFS& Get();

        // Configures roots explicitly (called by SDLPlatform::Initialize or unit tests).
        void Configure(const std::string& bundleRoot,
                       const std::string& cacheRoot,
                       const std::string& writableRoot,
                       const std::string& remoteServerUrl = "");

        // Ensures sensible desktop/mobile defaults even when invoked without SDLPlatform (e.g. --selftest).
        void EnsureInitialized();

        // Normalizes any legacy/absolute/USD path into a MobileBundle-relative logical path.
        // Examples:
        //   ".../SkeletalAnimIK/level/contact_lab.level.usda"      -> "level/contact_lab.level.json"
        //   ".../characters/ual_mannequin/UAL_Mannequin.asset.usda"-> "characters/ual_mannequin/UAL_Mannequin.rmodel"
        //   ".../environments/contact_lab/Contact_Lab.static.usda" -> "environments/contact_lab/Contact_Lab.rmodel"
        //   ".../SkeletalAnimCollision/collision/X.collision.json" -> "collision/X.collision.json"
        //   ".../SkeletalAnimation/textures/white.png"             -> "textures/white.png"
        //   ".../_Shaders/SkeletalAnimMobile/foo.vs.spirv"         -> "shaders/foo.vs.spirv"
        static std::string NormalizeLogicalPath(const std::string& pathOrLogical);

        // Returns a real local filesystem path (downloading from Remote File Server to LocalCache if needed).
        // Empty string if the asset does not exist in any mount.
        std::string ResolveReadablePath(const std::string& pathOrLogical, std::string* outError = nullptr);

        // Reads full file bytes through the VFS mount chain.
        bool ReadFileBytes(const std::string& pathOrLogical,
                           std::vector<uint8_t>& outBytes,
                           std::string& outError);

        // Reads full text file through the VFS mount chain.
        bool ReadFileText(const std::string& pathOrLogical,
                          std::string& outText,
                          std::string& outError);

        bool FileExists(const std::string& pathOrLogical);

        // Resolves a writable file path under the sandbox writable root (creates parent directories).
        std::string ResolveWritablePath(const std::string& relativePath);

        // Remote File Server controls.
        void SetRemoteServer(const std::string& url, bool enabled);
        bool SyncRemoteManifest(int timeoutMs = 500, std::string* outMessage = nullptr);
        bool UploadFileToServer(const std::string& localFilePath,
                                const std::string& remoteRelPath,
                                std::string& outMessage,
                                int timeoutMs = 5000);
        bool UploadBytesToServer(const uint8_t* data,
                                 size_t size,
                                 const std::string& remoteRelPath,
                                 const char* contentType,
                                 std::string& outMessage,
                                 int timeoutMs = 5000);

        RemoteSyncStatus GetRemoteStatus() const
        {
            std::lock_guard<std::mutex> lock(mMutex);
            return mRemoteStatus;
        }
        MobileFormat::MobileManifest GetActiveManifest() const
        {
            std::lock_guard<std::mutex> lock(mMutex);
            return mActiveManifest;
        }
        std::string BundleRoot() const
        {
            std::lock_guard<std::mutex> lock(mMutex);
            return mBundleRoot;
        }
        std::string CacheRoot() const
        {
            std::lock_guard<std::mutex> lock(mMutex);
            return mCacheRoot;
        }
        std::string WritableRoot() const
        {
            std::lock_guard<std::mutex> lock(mMutex);
            return mWritableRoot;
        }

    private:
        AssetVFS() = default;

        void loadLocalManifestsLocked();
        bool fetchFromRemoteLocked(const std::string& logicalPath,
                                   std::string& outCachedPath,
                                   std::string& outError);
        bool needsRemoteFetchLocked(const std::string& logicalPath) const;

        mutable std::mutex mMutex;
        bool mInitialized = false;
        std::string mBundleRoot;
        std::string mCacheRoot;
        std::string mWritableRoot;

        RemoteSyncStatus mRemoteStatus{};
        MobileFormat::MobileManifest mBundleManifest{};
        MobileFormat::MobileManifest mCacheManifest{};
        MobileFormat::MobileManifest mRemoteManifest{};
        MobileFormat::MobileManifest mActiveManifest{};
        std::unordered_map<std::string, std::string> mCachedFileHashes;
    };
} // namespace RAnimation
