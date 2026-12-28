// © 2021 NVIDIA Corporation

#pragma once

#undef OPAQUE
#undef TRANSPARENT

#include <NRI.h>
#include <Extensions/NRIHelper.h>
#include <cstdint>
#include <string>
#include <vector>

namespace utils
{
    struct Texture;

    typedef std::vector<std::vector<uint8_t>> ShaderCodeStorage;
    typedef void* Mip;
    typedef uint32_t Index;

    constexpr uint32_t InvalidIndex = uint32_t(-1);

    enum StaticTexture : uint32_t
    {
        Black,
        White,
        Invalid,
        FlatNormal,
        ScramblingRanking,
        SobolSequence
    };

    enum class AlphaMode : uint32_t
    {
        OPAQUE,
        PREMULTIPLIED,
        TRANSPARENT,
        OFF // alpha is 0 everywhere
    };

    enum class DataFolder : uint8_t
    {
        ROOT,
        SHADERS,
        TEXTURES,
        SCENES,
        TESTS
    };

    const char* GetFileName(const std::string& path);
    std::string GetFullPath(const std::string& localPath, DataFolder dataFolder);
    bool LoadFile(const std::string& path, std::vector<uint8_t>& data);
    nri::ShaderDesc LoadShader(nri::GraphicsAPI graphicsAPI,
                               const std::string& path,
                               ShaderCodeStorage& storage,
                               const char* entryPointName = nullptr);
    bool LoadTexture(const std::string& path, Texture& texture, bool computeAvgColorAndAlphaMode = false);
    void LoadTextureFromMemory(
            nri::Format format, uint32_t width, uint32_t height, const uint8_t* pixels, Texture& texture);
    bool LoadTextureFromMemory(const std::string& name,
                               const uint8_t* data,
                               int dataSize,
                               Texture& texture,
                               bool computeAvgColorAndAlphaMode);

    struct Texture
    {
        std::string name;
        Mip* mips = nullptr;
        AlphaMode alphaMode = AlphaMode::OPAQUE;
        nri::Format format = nri::Format::UNKNOWN;
        uint16_t width = 0;
        uint16_t height = 0;
        uint16_t depth = 0;
        uint8_t mipNum = 0;
        uint16_t layerNum = 0;

        ~Texture();

        bool IsBlockCompressed() const;
        void GetSubresource(nri::TextureSubresourceUploadDesc& subresource,
                            uint32_t mipIndex,
                            uint32_t arrayIndex = 0) const;

        inline void OverrideFormat(nri::Format fmt) { this->format = fmt; }

        inline uint16_t GetArraySize() const { return layerNum; }

        inline uint8_t GetMipNum() const { return mipNum; }

        inline uint16_t GetWidth() const { return width; }

        inline uint16_t GetHeight() const { return height; }

        inline uint16_t GetDepth() const { return depth; }

        inline nri::Format GetFormat() const { return format; }
    };
} // namespace utils
