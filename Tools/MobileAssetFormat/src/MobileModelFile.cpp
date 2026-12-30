#include <MobileAssetFormat/MobileModelFile.h>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>

#include <fmt/format.h>
#include <lz4/lz4.h>

namespace RAnimation::MobileFormat
{
    namespace
    {
        struct FileHeader
        {
            char magic[4] = {'R', 'M', 'D', 'L'};
            uint32_t version = kModelFormatVersion;
            uint32_t compression = static_cast<uint32_t>(CompressionType::LZ4);
            uint32_t flags = 0;
            uint64_t uncompressedSize = 0;
            uint64_t compressedSize = 0;
        };
        static_assert(sizeof(FileHeader) == 32, "FileHeader must be 32 bytes");

        class ByteWriter
        {
        public:
            void Reserve(size_t n) { mBuf.reserve(n); }
            const std::vector<uint8_t>& Data() const { return mBuf; }
            std::vector<uint8_t>& MutableData() { return mBuf; }

            template <typename T>
            void WritePod(const T& v)
            {
                const size_t off = mBuf.size();
                mBuf.resize(off + sizeof(T));
                std::memcpy(mBuf.data() + off, &v, sizeof(T));
            }

            template <typename T>
            void WritePodArray(const std::vector<T>& arr)
            {
                const uint32_t count = static_cast<uint32_t>(arr.size());
                WritePod(count);
                if (count > 0)
                {
                    const size_t bytes = static_cast<size_t>(count) * sizeof(T);
                    const size_t off = mBuf.size();
                    mBuf.resize(off + bytes);
                    std::memcpy(mBuf.data() + off, arr.data(), bytes);
                }
            }

            void WriteString(const std::string& s)
            {
                const uint32_t len = static_cast<uint32_t>(s.size());
                WritePod(len);
                if (len > 0)
                {
                    const size_t off = mBuf.size();
                    mBuf.resize(off + len);
                    std::memcpy(mBuf.data() + off, s.data(), len);
                }
            }

            void WriteBool(bool v)
            {
                const uint8_t b = v ? 1u : 0u;
                WritePod(b);
            }

        private:
            std::vector<uint8_t> mBuf;
        };

        class ByteReader
        {
        public:
            ByteReader(const uint8_t* data, size_t size) : mData(data), mSize(size) {}

            template <typename T>
            bool ReadPod(T& v)
            {
                if (sizeof(T) > mSize - mOffset)
                {
                    return false;
                }
                std::memcpy(&v, mData + mOffset, sizeof(T));
                mOffset += sizeof(T);
                return true;
            }

            template <typename T>
            bool ReadPodArray(std::vector<T>& arr, uint32_t maxCount = (1u << 26))
            {
                uint32_t count = 0;
                if (!ReadPod(count) || count > maxCount)
                {
                    return false;
                }
                if (sizeof(T) > 0 && static_cast<size_t>(count) > (mSize - mOffset) / sizeof(T))
                {
                    return false;
                }
                const size_t bytes = static_cast<size_t>(count) * sizeof(T);
                arr.resize(count);
                if (bytes > 0)
                {
                    std::memcpy(arr.data(), mData + mOffset, bytes);
                    mOffset += bytes;
                }
                return true;
            }

            bool ReadString(std::string& s, uint32_t maxLen = (1u << 20))
            {
                uint32_t len = 0;
                if (!ReadPod(len) || len > maxLen || static_cast<size_t>(len) > mSize - mOffset)
                {
                    return false;
                }
                s.assign(reinterpret_cast<const char*>(mData + mOffset), len);
                mOffset += len;
                return true;
            }

            bool ReadBool(bool& v)
            {
                uint8_t b = 0;
                if (!ReadPod(b))
                {
                    return false;
                }
                v = (b != 0);
                return true;
            }

            size_t Offset() const { return mOffset; }

        private:
            const uint8_t* mData = nullptr;
            size_t mSize = 0;
            size_t mOffset = 0;
        };
    } // namespace

    bool SerializeMobileModel(const MobileModelBlob& blob,
                              std::vector<uint8_t>& outBytes,
                              CompressionType compression,
                              std::string& outError)
    {
        ByteWriter w;
        w.Reserve(65536);

        w.WritePod(blob.rootTransform);

        w.WritePod(static_cast<uint32_t>(blob.nodes.size()));
        for (const NodeBlob& n : blob.nodes)
        {
            w.WriteString(n.name);
            w.WritePod(n.parentIndex);
            w.WritePod(n.localTransform);
        }

        w.WritePod(static_cast<uint32_t>(blob.bones.size()));
        for (const BoneBlob& b : blob.bones)
        {
            w.WriteString(b.name);
            w.WritePod(b.inverseBindMatrix);
        }

        w.WritePod(static_cast<uint32_t>(blob.meshes.size()));
        for (const MeshBlob& m : blob.meshes)
        {
            w.WriteBool(m.usesPBRColors);
            w.WritePodArray(m.vertices);
            w.WritePodArray(m.indices);
            w.WritePod(static_cast<uint32_t>(m.textures.size()));
            for (const MeshTextureBindingBlob& tb : m.textures)
            {
                w.WritePod(tb.type);
                w.WriteString(tb.name);
            }
        }

        w.WritePod(static_cast<uint32_t>(blob.animClips.size()));
        for (const AnimClipBlob& clip : blob.animClips)
        {
            w.WriteString(clip.name);
            w.WritePod(clip.duration);
            w.WritePod(clip.ticksPerSecond);
            w.WriteBool(clip.loop);
            w.WriteBool(clip.hasRootMotion);
            w.WriteString(clip.overlayMask);

            w.WritePod(static_cast<uint32_t>(clip.markers.size()));
            for (const AnimClipMarkerBlob& mk : clip.markers)
            {
                w.WritePod(mk.frame);
                w.WritePod(mk.timeSec);
                w.WriteString(mk.name);
            }

            w.WritePod(static_cast<uint32_t>(clip.channels.size()));
            for (const AnimChannelBlob& ch : clip.channels)
            {
                w.WriteString(ch.nodeName);
                w.WritePod(ch.preState);
                w.WritePod(ch.postState);
                w.WritePodArray(ch.translationTimings);
                w.WritePodArray(ch.translations);
                w.WritePodArray(ch.rotationTimings);
                w.WritePodArray(ch.rotations);
                w.WritePodArray(ch.scaleTimings);
                w.WritePodArray(ch.scalings);
            }
        }

        w.WritePod(static_cast<uint32_t>(blob.textures.size()));
        for (const TextureRefBlob& t : blob.textures)
        {
            w.WriteString(t.name);
            w.WriteString(t.logicalPath);
        }

        w.WritePod(static_cast<uint32_t>(blob.collisionLods.size()));
        for (const CollisionLodBlob& lod : blob.collisionLods)
        {
            w.WriteString(lod.variantName);
            w.WritePodArray(lod.vertices);
            w.WritePodArray(lod.indices);
        }

        w.WriteBool(blob.hasLevelStatics);
        if (blob.hasLevelStatics)
        {
            const LevelStaticsBlob& ls = blob.levelStatics;
            w.WritePod(static_cast<uint32_t>(ls.colliders.size()));
            for (const StaticColliderBlob& c : ls.colliders)
            {
                w.WriteString(c.name);
                w.WriteString(c.path);
                w.WritePod(c.tag);
                w.WritePod(c.box);
            }

            w.WritePod(static_cast<uint32_t>(ls.zones.size()));
            for (const StaticZoneBlob& z : ls.zones)
            {
                w.WriteString(z.name);
                w.WriteString(z.path);
                w.WritePod(z.box);
            }

            w.WritePod(static_cast<uint32_t>(ls.markers.size()));
            for (const StaticMarkerBlob& mk : ls.markers)
            {
                w.WriteString(mk.name);
                w.WriteString(mk.path);
                w.WritePod(mk.kind);
                w.WriteString(mk.route);
                w.WritePod(mk.index);
                w.WritePod(mk.position);
                w.WritePod(mk.forward);
                w.WritePod(mk.radius);
            }

            w.WritePod(static_cast<uint32_t>(ls.ikStations.size()));
            for (const StaticIKStationBlob& st : ls.ikStations)
            {
                w.WriteString(st.name);
                w.WriteString(st.path);
                w.WriteString(st.stationType);
                w.WritePod(st.position);
                w.WritePod(st.forward);
            }

            w.WritePod(static_cast<uint32_t>(ls.handrails.size()));
            for (const StaticHandrailBlob& hr : ls.handrails)
            {
                w.WriteString(hr.name);
                w.WritePod(hr.tubeRadius);
                w.WritePodArray(hr.points);
            }

            w.WritePod(static_cast<uint32_t>(ls.ladders.size()));
            for (const StaticLadderBlob& ld : ls.ladders)
            {
                w.WriteString(ld.name);
                w.WritePod(ld.bottomCenter);
                w.WritePod(ld.topCenter);
                w.WritePod(ld.frontNormal);
                w.WritePod(ld.rungRadius);
                w.WritePod(ld.rungSpacing);
                w.WritePod(ld.width);
                w.WritePod(ld.topLandingDepth);
            }

            w.WritePod(static_cast<uint32_t>(ls.warnings.size()));
            for (const std::string& warn : ls.warnings)
            {
                w.WriteString(warn);
            }
        }

        const std::vector<uint8_t>& raw = w.Data();
        FileHeader hdr{};
        hdr.version = kModelFormatVersion;
        hdr.flags = (!blob.collisionLods.empty() ? 1u : 0u) | (blob.hasLevelStatics ? 2u : 0u);
        hdr.uncompressedSize = raw.size();

        CompressionType effectiveCompression = compression;
        std::vector<uint8_t> compressed;
        if (effectiveCompression == CompressionType::LZ4)
        {
            if (raw.size() > static_cast<size_t>(LZ4_MAX_INPUT_SIZE))
            {
                effectiveCompression = CompressionType::None;
            }
            else
            {
                const int maxDst = LZ4_compressBound(static_cast<int>(raw.size()));
                compressed.resize(static_cast<size_t>(maxDst));
                const int written = LZ4_compress_default(reinterpret_cast<const char*>(raw.data()),
                                                         reinterpret_cast<char*>(compressed.data()),
                                                         static_cast<int>(raw.size()),
                                                         maxDst);
                if (written <= 0 || static_cast<size_t>(written) >= raw.size())
                {
                    effectiveCompression = CompressionType::None;
                    compressed.clear();
                }
                else
                {
                    compressed.resize(static_cast<size_t>(written));
                }
            }
        }

        hdr.compression = static_cast<uint32_t>(effectiveCompression);
        const std::vector<uint8_t>& payload = (effectiveCompression == CompressionType::LZ4) ? compressed : raw;
        hdr.compressedSize = payload.size();

        outBytes.resize(sizeof(FileHeader) + payload.size());
        std::memcpy(outBytes.data(), &hdr, sizeof(FileHeader));
        if (!payload.empty())
        {
            std::memcpy(outBytes.data() + sizeof(FileHeader), payload.data(), payload.size());
        }
        (void)outError;
        return true;
    }

    bool DeserializeMobileModel(const uint8_t* data,
                                size_t size,
                                MobileModelBlob& outBlob,
                                std::string& outError)
    {
        if (data == nullptr || size < sizeof(FileHeader))
        {
            outError = "RMDL buffer too small";
            return false;
        }

        FileHeader hdr{};
        std::memcpy(&hdr, data, sizeof(FileHeader));
        if (std::memcmp(hdr.magic, kModelMagic, 4) != 0)
        {
            outError = "invalid RMDL magic";
            return false;
        }
        if (hdr.version != kModelFormatVersion)
        {
            outError = fmt::format("unsupported RMDL version {}", hdr.version);
            return false;
        }
        if (hdr.compressedSize > static_cast<uint64_t>(size - sizeof(FileHeader)))
        {
            outError = "truncated RMDL payload";
            return false;
        }

        const uint8_t* payloadPtr = data + sizeof(FileHeader);
        std::vector<uint8_t> decompressed;
        const uint8_t* rawPtr = payloadPtr;
        size_t rawSize = static_cast<size_t>(hdr.uncompressedSize);

        if (hdr.compression == static_cast<uint32_t>(CompressionType::LZ4))
        {
            const uint64_t kMaxInt = static_cast<uint64_t>((std::numeric_limits<int>::max)());
            if (hdr.uncompressedSize > (512ull << 20) || hdr.compressedSize > kMaxInt)
            {
                outError = fmt::format("implausible RMDL size (comp={}, uncomp={})", hdr.compressedSize, hdr.uncompressedSize);
                return false;
            }
            decompressed.resize(rawSize);
            const int decoded = LZ4_decompress_safe(reinterpret_cast<const char*>(payloadPtr),
                                                    reinterpret_cast<char*>(decompressed.data()),
                                                    static_cast<int>(hdr.compressedSize),
                                                    static_cast<int>(rawSize));
            if (decoded < 0 || static_cast<size_t>(decoded) != rawSize)
            {
                outError = fmt::format("LZ4 decompression failed (decoded={}, expected={})", decoded, rawSize);
                return false;
            }
            rawPtr = decompressed.data();
        }
        else if (hdr.compression == static_cast<uint32_t>(CompressionType::None))
        {
            if (hdr.compressedSize != hdr.uncompressedSize)
            {
                outError = "uncompressed RMDL size mismatch";
                return false;
            }
        }
        else
        {
            outError = fmt::format("unknown RMDL compression {}", hdr.compression);
            return false;
        }

        ByteReader r(rawPtr, rawSize);
        MobileModelBlob blob{};

        if (!r.ReadPod(blob.rootTransform))
        {
            outError = "RMDL truncated rootTransform";
            return false;
        }

        uint32_t count = 0;
        if (!r.ReadPod(count) || count > 65536)
        {
            outError = "RMDL bad node count";
            return false;
        }
        blob.nodes.resize(count);
        for (uint32_t i = 0; i < count; ++i)
        {
            NodeBlob& n = blob.nodes[i];
            if (!r.ReadString(n.name) || !r.ReadPod(n.parentIndex) || !r.ReadPod(n.localTransform))
            {
                outError = "RMDL truncated node";
                return false;
            }
            if (n.parentIndex < -1 || n.parentIndex >= static_cast<int32_t>(count) ||
                n.parentIndex == static_cast<int32_t>(i))
            {
                outError = fmt::format("RMDL invalid node parentIndex {} at node {}", n.parentIndex, i);
                return false;
            }
        }

        if (!r.ReadPod(count) || count > 65536)
        {
            outError = "RMDL bad bone count";
            return false;
        }
        blob.bones.resize(count);
        for (BoneBlob& b : blob.bones)
        {
            if (!r.ReadString(b.name) || !r.ReadPod(b.inverseBindMatrix))
            {
                outError = "RMDL truncated bone";
                return false;
            }
        }

        if (!r.ReadPod(count) || count > 65536)
        {
            outError = "RMDL bad mesh count";
            return false;
        }
        blob.meshes.resize(count);
        for (MeshBlob& m : blob.meshes)
        {
            uint32_t texCount = 0;
            if (!r.ReadBool(m.usesPBRColors) || !r.ReadPodArray(m.vertices) || !r.ReadPodArray(m.indices) ||
                !r.ReadPod(texCount) || texCount > 1024)
            {
                outError = "RMDL truncated mesh";
                return false;
            }
            m.textures.resize(texCount);
            for (MeshTextureBindingBlob& tb : m.textures)
            {
                if (!r.ReadPod(tb.type) || !r.ReadString(tb.name))
                {
                    outError = "RMDL truncated mesh texture binding";
                    return false;
                }
            }
        }

        if (!r.ReadPod(count) || count > 65536)
        {
            outError = "RMDL bad clip count";
            return false;
        }
        blob.animClips.resize(count);
        for (AnimClipBlob& clip : blob.animClips)
        {
            uint32_t markerCount = 0;
            uint32_t channelCount = 0;
            if (!r.ReadString(clip.name) || !r.ReadPod(clip.duration) || !r.ReadPod(clip.ticksPerSecond) ||
                !r.ReadBool(clip.loop) || !r.ReadBool(clip.hasRootMotion) || !r.ReadString(clip.overlayMask) ||
                !r.ReadPod(markerCount) || markerCount > 65536)
            {
                outError = "RMDL truncated anim clip header";
                return false;
            }
            clip.markers.resize(markerCount);
            for (AnimClipMarkerBlob& mk : clip.markers)
            {
                if (!r.ReadPod(mk.frame) || !r.ReadPod(mk.timeSec) || !r.ReadString(mk.name))
                {
                    outError = "RMDL truncated anim clip marker";
                    return false;
                }
            }
            if (!r.ReadPod(channelCount) || channelCount > 65536)
            {
                outError = "RMDL bad anim channel count";
                return false;
            }
            clip.channels.resize(channelCount);
            for (AnimChannelBlob& ch : clip.channels)
            {
                if (!r.ReadString(ch.nodeName) || !r.ReadPod(ch.preState) || !r.ReadPod(ch.postState) ||
                    !r.ReadPodArray(ch.translationTimings) || !r.ReadPodArray(ch.translations) ||
                    !r.ReadPodArray(ch.rotationTimings) || !r.ReadPodArray(ch.rotations) ||
                    !r.ReadPodArray(ch.scaleTimings) || !r.ReadPodArray(ch.scalings))
                {
                    outError = "RMDL truncated anim channel";
                    return false;
                }
                if (ch.translationTimings.size() != ch.translations.size() ||
                    ch.rotationTimings.size() != ch.rotations.size() ||
                    ch.scaleTimings.size() != ch.scalings.size())
                {
                    outError = "RMDL mismatched anim channel keyframe counts";
                    return false;
                }
            }
        }

        if (!r.ReadPod(count) || count > 65536)
        {
            outError = "RMDL bad texture ref count";
            return false;
        }
        blob.textures.resize(count);
        for (TextureRefBlob& t : blob.textures)
        {
            if (!r.ReadString(t.name) || !r.ReadString(t.logicalPath))
            {
                outError = "RMDL truncated texture ref";
                return false;
            }
        }

        if (!r.ReadPod(count) || count > 256)
        {
            outError = "RMDL bad collision LOD count";
            return false;
        }
        blob.collisionLods.resize(count);
        for (CollisionLodBlob& lod : blob.collisionLods)
        {
            if (!r.ReadString(lod.variantName) || !r.ReadPodArray(lod.vertices) || !r.ReadPodArray(lod.indices))
            {
                outError = "RMDL truncated collision LOD";
                return false;
            }
        }

        if (!r.ReadBool(blob.hasLevelStatics))
        {
            outError = "RMDL truncated hasLevelStatics";
            return false;
        }
        if (blob.hasLevelStatics)
        {
            LevelStaticsBlob& ls = blob.levelStatics;
            if (!r.ReadPod(count) || count > 65536) { outError = "RMDL bad collider count"; return false; }
            ls.colliders.resize(count);
            for (StaticColliderBlob& c : ls.colliders)
            {
                if (!r.ReadString(c.name) || !r.ReadString(c.path) || !r.ReadPod(c.tag) || !r.ReadPod(c.box))
                {
                    outError = "RMDL truncated collider";
                    return false;
                }
            }

            if (!r.ReadPod(count) || count > 65536) { outError = "RMDL bad zone count"; return false; }
            ls.zones.resize(count);
            for (StaticZoneBlob& z : ls.zones)
            {
                if (!r.ReadString(z.name) || !r.ReadString(z.path) || !r.ReadPod(z.box))
                {
                    outError = "RMDL truncated zone";
                    return false;
                }
            }

            if (!r.ReadPod(count) || count > 65536) { outError = "RMDL bad marker count"; return false; }
            ls.markers.resize(count);
            for (StaticMarkerBlob& mk : ls.markers)
            {
                if (!r.ReadString(mk.name) || !r.ReadString(mk.path) || !r.ReadPod(mk.kind) ||
                    !r.ReadString(mk.route) || !r.ReadPod(mk.index) || !r.ReadPod(mk.position) ||
                    !r.ReadPod(mk.forward) || !r.ReadPod(mk.radius))
                {
                    outError = "RMDL truncated marker";
                    return false;
                }
            }

            if (!r.ReadPod(count) || count > 65536) { outError = "RMDL bad ikStation count"; return false; }
            ls.ikStations.resize(count);
            for (StaticIKStationBlob& st : ls.ikStations)
            {
                if (!r.ReadString(st.name) || !r.ReadString(st.path) || !r.ReadString(st.stationType) ||
                    !r.ReadPod(st.position) || !r.ReadPod(st.forward))
                {
                    outError = "RMDL truncated ikStation";
                    return false;
                }
            }

            if (!r.ReadPod(count) || count > 65536) { outError = "RMDL bad handrail count"; return false; }
            ls.handrails.resize(count);
            for (StaticHandrailBlob& hr : ls.handrails)
            {
                if (!r.ReadString(hr.name) || !r.ReadPod(hr.tubeRadius) || !r.ReadPodArray(hr.points))
                {
                    outError = "RMDL truncated handrail";
                    return false;
                }
            }

            if (!r.ReadPod(count) || count > 65536) { outError = "RMDL bad ladder count"; return false; }
            ls.ladders.resize(count);
            for (StaticLadderBlob& ld : ls.ladders)
            {
                if (!r.ReadString(ld.name) || !r.ReadPod(ld.bottomCenter) || !r.ReadPod(ld.topCenter) ||
                    !r.ReadPod(ld.frontNormal) || !r.ReadPod(ld.rungRadius) || !r.ReadPod(ld.rungSpacing) ||
                    !r.ReadPod(ld.width) || !r.ReadPod(ld.topLandingDepth))
                {
                    outError = "RMDL truncated ladder";
                    return false;
                }
            }

            if (!r.ReadPod(count) || count > 65536) { outError = "RMDL bad warning count"; return false; }
            ls.warnings.resize(count);
            for (std::string& warn : ls.warnings)
            {
                if (!r.ReadString(warn))
                {
                    outError = "RMDL truncated warning";
                    return false;
                }
            }
        }

        outBlob = std::move(blob);
        return true;
    }

    bool WriteMobileModelFile(const std::string& path,
                              const MobileModelBlob& blob,
                              CompressionType compression,
                              std::string& outError,
                              size_t* outRawSize,
                              size_t* outFinalSize)
    {
        std::vector<uint8_t> bytes;
        if (!SerializeMobileModel(blob, bytes, compression, outError))
        {
            return false;
        }
        if (outRawSize != nullptr && bytes.size() >= sizeof(FileHeader))
        {
            FileHeader hdr{};
            std::memcpy(&hdr, bytes.data(), sizeof(FileHeader));
            *outRawSize = static_cast<size_t>(hdr.uncompressedSize);
        }
        if (outFinalSize != nullptr)
        {
            *outFinalSize = bytes.size();
        }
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
            outError = fmt::format("create_directories('{}') failed: {}", path, e.what());
            return false;
        }
        std::ofstream os(path, std::ios::binary | std::ios::trunc);
        if (!os.is_open())
        {
            outError = fmt::format("cannot open '{}' for writing", path);
            return false;
        }
        os.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        if (!os.good())
        {
            outError = fmt::format("write error on '{}'", path);
            return false;
        }
        return true;
    }

    bool ReadMobileModelFile(const std::string& path,
                             MobileModelBlob& outBlob,
                             std::string& outError)
    {
        std::ifstream is(path, std::ios::binary | std::ios::ate);
        if (!is.is_open())
        {
            outError = fmt::format("cannot open '{}'", path);
            return false;
        }
        const std::streamoff sz = is.tellg();
        if (sz <= 0)
        {
            outError = fmt::format("empty file '{}'", path);
            return false;
        }
        is.seekg(0, std::ios::beg);
        std::vector<uint8_t> buf(static_cast<size_t>(sz));
        if (!is.read(reinterpret_cast<char*>(buf.data()), sz))
        {
            outError = fmt::format("read error on '{}'", path);
            return false;
        }
        return DeserializeMobileModel(buf.data(), buf.size(), outBlob, outError);
    }
} // namespace RAnimation::MobileFormat
