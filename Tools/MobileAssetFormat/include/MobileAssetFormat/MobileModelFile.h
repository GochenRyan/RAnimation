#pragma once

#include <cstdint>
#include <string>
#include <type_traits>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace RAnimation::MobileFormat
{
    constexpr char kModelMagic[4] = {'R', 'M', 'D', 'L'};
    constexpr uint32_t kModelFormatVersion = 1;

    enum class CompressionType : uint32_t
    {
        None = 0,
        LZ4 = 1,
    };

    struct VertexBlob
    {
        glm::vec3 position = glm::vec3(0.0f);
        glm::vec4 color = glm::vec4(1.0f);
        glm::vec3 normal = glm::vec3(0.0f);
        glm::vec2 uv = glm::vec2(0.0f);
        glm::uvec4 boneNumber = glm::uvec4(0);
        glm::vec4 boneWeight = glm::vec4(0.0f);
    };
    static_assert(std::is_trivially_copyable_v<VertexBlob>, "VertexBlob must be trivially copyable");
    static_assert(sizeof(VertexBlob) == 80, "VertexBlob binary layout mismatch across toolchains");

    struct MeshTextureBindingBlob
    {
        uint8_t type = 0; // 0 = Diffuse
        std::string name;
    };

    struct MeshBlob
    {
        std::vector<VertexBlob> vertices;
        std::vector<uint32_t> indices;
        std::vector<MeshTextureBindingBlob> textures;
        bool usesPBRColors = false;
    };

    struct NodeBlob
    {
        std::string name;
        int32_t parentIndex = -1;
        glm::mat4 localTransform = glm::mat4(1.0f);
    };

    struct BoneBlob
    {
        std::string name;
        glm::mat4 inverseBindMatrix = glm::mat4(1.0f);
    };

    struct AnimChannelBlob
    {
        std::string nodeName;
        std::vector<float> translationTimings;
        std::vector<glm::vec3> translations;
        std::vector<float> rotationTimings;
        std::vector<glm::quat> rotations;
        std::vector<float> scaleTimings;
        std::vector<glm::vec3> scalings;
        uint8_t preState = 0;
        uint8_t postState = 0;
    };

    struct AnimClipMarkerBlob
    {
        int32_t frame = 0;
        float timeSec = 0.0f;
        std::string name;
    };

    struct AnimClipBlob
    {
        std::string name;
        float duration = 0.0f;
        float ticksPerSecond = 0.0f;
        bool loop = true;
        bool hasRootMotion = false;
        std::string overlayMask;
        std::vector<AnimClipMarkerBlob> markers;
        std::vector<AnimChannelBlob> channels;
    };

    struct TextureRefBlob
    {
        std::string name;
        std::string logicalPath; // Relative to MobileBundle root (e.g. "textures/rock_face_02_diff_2k.jpg")
    };

    struct CollisionLodBlob
    {
        std::string variantName; // e.g. "LOD0", "LOD1", "LOD2", or "" for default
        std::vector<glm::vec3> vertices;
        std::vector<uint32_t> indices;
    };

    struct StaticBoxBlob
    {
        glm::vec3 center = glm::vec3(0.0f);
        glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::vec3 halfExtents = glm::vec3(0.5f);
    };
    static_assert(std::is_trivially_copyable_v<StaticBoxBlob>, "StaticBoxBlob must be trivially copyable");
    static_assert(sizeof(StaticBoxBlob) == 40, "StaticBoxBlob binary layout mismatch across toolchains");

    struct StaticColliderBlob
    {
        std::string name;
        std::string path;
        uint8_t tag = 0; // 0=Obstacle, 1=Boundary, 2=StairRamp
        StaticBoxBlob box;
    };

    struct StaticZoneBlob
    {
        std::string name;
        std::string path;
        StaticBoxBlob box;
    };

    struct StaticMarkerBlob
    {
        std::string name;
        std::string path;
        uint8_t kind = 0; // 0=Waypoint, 1=Spawn
        std::string route;
        int32_t index = -1;
        glm::vec3 position = glm::vec3(0.0f);
        glm::vec3 forward = glm::vec3(0.0f, 0.0f, -1.0f);
        float radius = 0.0f;
    };

    struct StaticIKStationBlob
    {
        std::string name;
        std::string path;
        std::string stationType;
        glm::vec3 position = glm::vec3(0.0f);
        glm::vec3 forward = glm::vec3(0.0f, 0.0f, -1.0f);
    };

    struct StaticHandrailBlob
    {
        std::string name;
        float tubeRadius = 0.032f;
        std::vector<glm::vec3> points;
    };

    struct StaticLadderBlob
    {
        std::string name;
        glm::vec3 bottomCenter = glm::vec3(0.0f);
        glm::vec3 topCenter = glm::vec3(0.0f);
        glm::vec3 frontNormal = glm::vec3(0.0f, 0.0f, 1.0f);
        float rungRadius = 0.019f;
        float rungSpacing = 0.30f;
        float width = 0.52f;
        float topLandingDepth = 0.58f;
    };

    struct LevelStaticsBlob
    {
        std::vector<StaticColliderBlob> colliders;
        std::vector<StaticZoneBlob> zones;
        std::vector<StaticMarkerBlob> markers;
        std::vector<StaticIKStationBlob> ikStations;
        std::vector<StaticHandrailBlob> handrails;
        std::vector<StaticLadderBlob> ladders;
        std::vector<std::string> warnings;
    };

    struct MobileModelBlob
    {
        glm::mat4 rootTransform = glm::mat4(1.0f);
        std::vector<NodeBlob> nodes;
        std::vector<BoneBlob> bones;
        std::vector<MeshBlob> meshes;
        std::vector<AnimClipBlob> animClips;
        std::vector<TextureRefBlob> textures;
        std::vector<CollisionLodBlob> collisionLods;
        bool hasLevelStatics = false;
        LevelStaticsBlob levelStatics;
    };

    bool SerializeMobileModel(const MobileModelBlob& blob,
                              std::vector<uint8_t>& outBytes,
                              CompressionType compression,
                              std::string& outError);

    bool DeserializeMobileModel(const uint8_t* data,
                                size_t size,
                                MobileModelBlob& outBlob,
                                std::string& outError);

    bool WriteMobileModelFile(const std::string& path,
                              const MobileModelBlob& blob,
                              CompressionType compression,
                              std::string& outError,
                              size_t* outRawSize = nullptr,
                              size_t* outFinalSize = nullptr);

    bool ReadMobileModelFile(const std::string& path,
                             MobileModelBlob& outBlob,
                             std::string& outError);
} // namespace RAnimation::MobileFormat
