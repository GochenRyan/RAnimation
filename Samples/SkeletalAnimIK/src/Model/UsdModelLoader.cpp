// The ONLY translation unit that includes OpenUSD (pxr) headers. Everything USD/boost/TBB stays here so
// it never pollutes the rest of the sample. The loader translates a UsdSkel asset into the plain CPU data
// declared in UsdModelLoader.h; Model owns the GPU upload and the runtime Node/Bone/AnimClip objects.

#include <Model/UsdModelLoader.h>

#include "UsdPluginRegistration.h"
#include "UsdConversion.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <fmt/base.h>
#include <fmt/color.h>
#include <glm/gtc/matrix_transform.hpp>

#include <pxr/pxr.h>
#include <pxr/base/plug/registry.h>
#include <pxr/base/js/json.h>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/gf/quatf.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/gf/vec3h.h>
#include <pxr/base/gf/vec2f.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>
#include <pxr/base/vt/dictionary.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/variantSets.h>
#include <pxr/usd/sdf/assetPath.h>
#include <pxr/usd/usdGeom/imageable.h>
#include <pxr/usd/usdGeom/mesh.h>
#include <pxr/usd/usdGeom/primvarsAPI.h>
#include <pxr/usd/usdGeom/primvar.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include <pxr/usd/usdGeom/metrics.h>
#include <pxr/usd/usdShade/material.h>
#include <pxr/usd/usdShade/materialBindingAPI.h>
#include <pxr/usd/usdShade/shader.h>
#include <pxr/usd/usdSkel/skeleton.h>
#include <pxr/usd/usdSkel/bindingAPI.h>
#include <pxr/usd/usdSkel/animation.h>

PXR_NAMESPACE_USING_DIRECTIVE

using namespace RAnimation;

namespace
{
    // ----- conversions --------------------------------------------------------------------------------

    // USD<->glm and canonical-space conversions live in the shared module (UsdConversion.h).
    using detail::usdconv::GlmFromGf;

    std::string jointLeaf(const std::string& jointPath)
    {
        const size_t slash = jointPath.find_last_of('/');
        return slash == std::string::npos ? jointPath : jointPath.substr(slash + 1);
    }

    std::string jointParentPath(const std::string& jointPath)
    {
        const size_t slash = jointPath.find_last_of('/');
        return slash == std::string::npos ? std::string() : jointPath.substr(0, slash);
    }

    // Interpolation of a USD attribute/primvar, used to pick which index feeds a face corner.
    enum class Interp
    {
        Constant,
        Uniform,
        Vertex,
        FaceVarying
    };

    Interp toInterp(const TfToken& token)
    {
        if (token == UsdGeomTokens->uniform)
        {
            return Interp::Uniform;
        }
        if (token == UsdGeomTokens->faceVarying)
        {
            return Interp::FaceVarying;
        }
        if (token == UsdGeomTokens->constant)
        {
            return Interp::Constant;
        }
        return Interp::Vertex; // vertex / varying
    }

    // Resolves the element index to sample for a given interpolation at a face corner.
    int sampleIndex(Interp interp, int faceIndex, int cornerIndex, int pointIndex)
    {
        switch (interp)
        {
            case Interp::Constant:
                return 0;
            case Interp::Uniform:
                return faceIndex;
            case Interp::FaceVarying:
                return cornerIndex;
            case Interp::Vertex:
            default:
                return pointIndex;
        }
    }

    // ----- skeleton -----------------------------------------------------------------------------------

    // Reads the Skeleton, builds the flattened node list (parent-before-child) and the bone list. Returns
    // maps from full joint-path token to the chosen node name and to the bone id, reused for skinning/anim.
    //
    // A synthetic root node carrying the skeleton prim's local-to-world transform is prepended so skinned
    // bones inherit the SkelRoot/Armature orientation (e.g. the Z-up -> Y-up conversion). It owns no bone,
    // so node indices are shifted by +1 relative to bone ids (which stay equal to the joint index).
    bool buildSkeleton(const UsdSkelSkeleton& skel,
                       const glm::mat4& skeletonLocalToWorld,
                       const std::string& syntheticRootName,
                       UsdLoadedModel& out,
                       std::unordered_map<std::string, std::string>& jointToName,
                       std::unordered_map<std::string, int>& jointToBoneId)
    {
        VtTokenArray joints;
        if (!skel.GetJointsAttr().Get(&joints) || joints.empty())
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: skeleton has no joints\n");
            return false;
        }

        VtMatrix4dArray bindXforms; // world-space bind
        VtMatrix4dArray restXforms; // local-space rest
        const bool hasBind = skel.GetBindTransformsAttr().Get(&bindXforms) && bindXforms.size() == joints.size();
        const bool hasRest = skel.GetRestTransformsAttr().Get(&restXforms) && restXforms.size() == joints.size();

        if (!hasBind)
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: skeleton missing bindTransforms\n");
            return false;
        }

        // index of each joint path -> for parent lookup
        std::unordered_map<std::string, int> jointPathToIndex;
        for (size_t i = 0; i < joints.size(); ++i)
        {
            jointPathToIndex.emplace(joints[i].GetString(), static_cast<int>(i));
        }

        std::unordered_map<std::string, int> usedNames; // leaf name -> count, to disambiguate collisions
        usedNames.emplace(syntheticRootName, 1);

        // node 0 is the synthetic skeleton-space anchor; joint i lands at node i+1
        out.nodes.resize(joints.size() + 1);
        out.bones.resize(joints.size());
        out.nodes[0] = {syntheticRootName, -1, skeletonLocalToWorld};

        for (size_t i = 0; i < joints.size(); ++i)
        {
            const std::string jointPath = joints[i].GetString();

            // pick a unique, friendly node/bone name (leaf, full path on rare collision)
            std::string name = jointLeaf(jointPath);
            if (usedNames.find(name) != usedNames.end())
            {
                name = jointPath; // full path is guaranteed unique
            }
            usedNames.emplace(name, 1);

            jointToName.emplace(jointPath, name);
            jointToBoneId.emplace(jointPath, static_cast<int>(i));

            // parent: the joint whose path is the prefix, shifted by +1; root joints hang off the anchor
            int parentNodeIndex = 0;
            const std::string parentPath = jointParentPath(jointPath);
            if (!parentPath.empty())
            {
                const auto it = jointPathToIndex.find(parentPath);
                if (it != jointPathToIndex.end())
                {
                    parentNodeIndex = it->second + 1;
                }
            }

            // local rest transform; fall back to bind_i * inverse(bind_parent) when rest is absent
            glm::mat4 localTransform(1.0f);
            if (hasRest)
            {
                localTransform = GlmFromGf(restXforms[i]);
            }
            else if (parentPath.empty() || jointPathToIndex.find(parentPath) == jointPathToIndex.end())
            {
                localTransform = GlmFromGf(bindXforms[i]);
            }
            else
            {
                const int parentJoint = jointPathToIndex.at(parentPath);
                localTransform = glm::inverse(GlmFromGf(bindXforms[static_cast<size_t>(parentJoint)])) *
                                 GlmFromGf(bindXforms[i]);
            }

            out.nodes[i + 1] = {name, parentNodeIndex, localTransform};
            out.bones[i] = {name, glm::inverse(GlmFromGf(bindXforms[i]))};
        }

        return true;
    }

    // ----- mesh ---------------------------------------------------------------------------------------

    // Pulls a flattened (de-indexed) primvar plus its interpolation. Returns false when absent.
    template <typename ArrayT>
    bool fetchPrimvar(const UsdGeomPrimvarsAPI& api, const TfToken& name, ArrayT& values, Interp& interp)
    {
        UsdGeomPrimvar pv = api.GetPrimvar(name);
        if (!pv || !pv.HasValue())
        {
            return false;
        }
        if (!pv.ComputeFlattened(&values))
        {
            return false;
        }
        interp = toInterp(pv.GetInterpolation());
        return true;
    }

    // bake: extra transform folded into points and normals after geomBindTransform. Identity for skinned
    // meshes (their placement comes from the skeleton); the static path passes the mesh's full
    // stage-to-canonical * local-to-world so every mesh of an un-rigged asset lands in one model space.
    void buildMesh(const UsdGeomMesh& usdMesh,
                   const std::unordered_map<std::string, int>& jointToBoneId,
                   const std::string& diffuseTexName,
                   UsdLoadedModel& out,
                   const glm::mat4& bake = glm::mat4(1.0f),
                   const glm::vec3& defaultColor = glm::vec3(1.0f))
    {
        const UsdPrim prim = usdMesh.GetPrim();

        // Canonical winding is rightHanded; a leftHanded mesh would be culled inside-out. The publish
        // pipeline guarantees rightHanded, so this only warns (no winding fixup) for third-party assets.
        if (!detail::usdconv::IsMeshOrientationCanonical(usdMesh))
        {
            fmt::print(stderr, fg(fmt::color::yellow),
                       "UsdModelLoader: mesh '{}' authors orientation=leftHanded (canonical is rightHanded); "
                       "faces may render inside-out\n",
                       prim.GetPath().GetString());
        }

        VtVec3fArray points;
        VtIntArray faceVertexCounts;
        VtIntArray faceVertexIndices;
        usdMesh.GetPointsAttr().Get(&points);
        usdMesh.GetFaceVertexCountsAttr().Get(&faceVertexCounts);
        usdMesh.GetFaceVertexIndicesAttr().Get(&faceVertexIndices);

        if (points.empty() || faceVertexIndices.empty())
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: mesh '{}' has no geometry\n",
                       prim.GetName().GetString());
            return;
        }

        UsdGeomPrimvarsAPI pvApi(prim);

        // normals: prefer primvars:normals, fall back to the Mesh normals attr
        VtVec3fArray normals;
        Interp normalsInterp = Interp::Vertex;
        bool hasNormals = fetchPrimvar(pvApi, TfToken("normals"), normals, normalsInterp);
        if (!hasNormals)
        {
            if (usdMesh.GetNormalsAttr().Get(&normals) && !normals.empty())
            {
                hasNormals = true;
                normalsInterp = toInterp(usdMesh.GetNormalsInterpolation());
            }
        }

        VtVec2fArray uvs;
        Interp uvInterp = Interp::FaceVarying;
        bool hasUv = fetchPrimvar(pvApi, TfToken("st"), uvs, uvInterp);

        VtVec3fArray displayColors;
        Interp colorInterp = Interp::Constant;
        const bool hasColor = fetchPrimvar(pvApi, TfToken("displayColor"), displayColors, colorInterp);

        // skinning influences (per point, vertex interpolation)
        UsdSkelBindingAPI binding(prim);
        VtIntArray jointIndices;
        VtFloatArray jointWeights;
        binding.GetJointIndicesAttr().Get(&jointIndices);
        binding.GetJointWeightsAttr().Get(&jointWeights);

        int influencesPerPoint = 0;
        UsdGeomPrimvar jiPv = binding.GetJointIndicesPrimvar();
        if (jiPv && jiPv.GetElementSize() > 0 && !points.empty())
        {
            influencesPerPoint = jiPv.GetElementSize();
        }
        else if (!jointIndices.empty() && !points.empty())
        {
            influencesPerPoint = static_cast<int>(jointIndices.size() / points.size());
        }

        // map the mesh-local joint order onto global bone ids (identity when the mesh omits skel:joints)
        VtTokenArray meshJoints;
        binding.GetJointsAttr().Get(&meshJoints);
        std::vector<int> localToBone(meshJoints.size(), 0);
        for (size_t i = 0; i < meshJoints.size(); ++i)
        {
            const auto it = jointToBoneId.find(meshJoints[i].GetString());
            localToBone[i] = it != jointToBoneId.end() ? it->second : 0;
        }
        const auto remapBone = [&](int localIndex) -> int
        {
            if (meshJoints.empty())
            {
                return localIndex; // mesh joint order already matches the skeleton
            }
            return localIndex >= 0 && localIndex < static_cast<int>(localToBone.size()) ? localToBone[localIndex] : 0;
        };

        // geomBindTransform applied to points/normals before skinning
        GfMatrix4d geomBind(1.0);
        binding.GetGeomBindTransformAttr().Get(&geomBind);
        const GfMatrix4d geomBindNormal = geomBind.GetInverse().GetTranspose();

        // Bake: normals take the inverse transpose (correct under non-uniform scale); a mirroring bake
        // (negative determinant) would turn every triangle inside-out, so the winding is swapped below.
        const glm::mat3 bakeNormal = glm::transpose(glm::inverse(glm::mat3(bake)));
        const bool bakeMirrors = glm::determinant(glm::mat3(bake)) < 0.0f;

        // Pre-transform points once (reused for vertices and normal generation).
        std::vector<glm::vec3> pointPositions(points.size());
        for (size_t i = 0; i < points.size(); ++i)
        {
            const GfVec3d p = geomBind.Transform(GfVec3d(points[i]));
            pointPositions[i] = glm::vec3(bake * glm::vec4(static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2]), 1.0f));
        }

        // These USD assets ship no authored normal values, so synthesize smooth (area-weighted) per-point
        // normals from the topology - equivalent to the old assimp aiProcess_GenNormals. Without this the
        // skinning shader's N.L term is 0 and the model renders solid black.
        std::vector<glm::vec3> generatedNormals;
        if (!hasNormals)
        {
            generatedNormals.assign(points.size(), glm::vec3(0.0f));
            int gc = 0;
            for (size_t f = 0; f < faceVertexCounts.size(); ++f)
            {
                const int count = faceVertexCounts[f];
                for (int k = 1; k + 1 < count; ++k)
                {
                    const int i0 = faceVertexIndices[static_cast<size_t>(gc)];
                    const int i1 = faceVertexIndices[static_cast<size_t>(gc + k)];
                    const int i2 = faceVertexIndices[static_cast<size_t>(gc + k + 1)];
                    const glm::vec3 faceNormal = (bakeMirrors ? -1.0f : 1.0f) *
                                                 glm::cross(pointPositions[i1] - pointPositions[i0],
                                                            pointPositions[i2] - pointPositions[i0]);
                    generatedNormals[i0] += faceNormal;
                    generatedNormals[i1] += faceNormal;
                    generatedNormals[i2] += faceNormal;
                }
                gc += count;
            }
            for (glm::vec3& n : generatedNormals)
            {
                n = glm::length(n) > 1e-8f ? glm::normalize(n) : glm::vec3(0.0f, 1.0f, 0.0f);
            }
        }

        RMesh mesh;
        mesh.usesPBRColors = true; // vertex/display colors drive shading; Draw binds the white texture
        if (!diffuseTexName.empty())
        {
            mesh.textures.insert({TextureType::Diffuse, diffuseTexName});
        }

        const auto buildVertex = [&](int faceIndex, int cornerIndex) -> RVertex
        {
            const int pointIndex = faceVertexIndices[static_cast<size_t>(cornerIndex)];

            RVertex v;

            v.position = pointPositions[static_cast<size_t>(pointIndex)];

            if (hasNormals)
            {
                const int ni = sampleIndex(normalsInterp, faceIndex, cornerIndex, pointIndex);
                if (ni >= 0 && ni < static_cast<int>(normals.size()))
                {
                    // GfMatrix4d::TransformDir returns GfVec3d (the matrix's scalar type)
                    const GfVec3d n = geomBindNormal.TransformDir(GfVec3d(normals[static_cast<size_t>(ni)]));
                    v.normal = glm::normalize(bakeNormal *
                            glm::vec3(static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])));
                }
            }
            else
            {
                v.normal = generatedNormals[static_cast<size_t>(pointIndex)];
            }

            if (hasUv)
            {
                const int ui = sampleIndex(uvInterp, faceIndex, cornerIndex, pointIndex);
                if (ui >= 0 && ui < static_cast<int>(uvs.size()))
                {
                    // flip V for Vulkan (matches the old assimp aiProcess_FlipUVs)
                    v.uv = glm::vec2(uvs[static_cast<size_t>(ui)][0], 1.0f - uvs[static_cast<size_t>(ui)][1]);
                }
            }

            if (hasColor)
            {
                const int ci = sampleIndex(colorInterp, faceIndex, cornerIndex, pointIndex);
                if (ci >= 0 && ci < static_cast<int>(displayColors.size()))
                {
                    const GfVec3f c = displayColors[static_cast<size_t>(ci)];
                    v.color = glm::vec4(c[0], c[1], c[2], 1.0f);
                }
            }
            else
            {
                v.color = glm::vec4(defaultColor, 1.0f);
            }

            // The 4 strongest bone influences from the per-point block. Exporters may author more (UAL
            // uses 7 per vertex, mostly zero); the vertex format and the skinning shader take 4, so keep
            // the heaviest ones and renormalise rather than the first four in authoring order.
            if (influencesPerPoint > 0)
            {
                const int base = pointIndex * influencesPerPoint;
                std::vector<std::pair<float, int>> influences; // weight, element index
                influences.reserve(static_cast<size_t>(influencesPerPoint));
                for (int k = 0; k < influencesPerPoint; ++k)
                {
                    const int idx = base + k;
                    if (idx < 0 || idx >= static_cast<int>(jointIndices.size()) ||
                        idx >= static_cast<int>(jointWeights.size()))
                    {
                        break;
                    }
                    influences.emplace_back(jointWeights[static_cast<size_t>(idx)], idx);
                }
                std::stable_sort(influences.begin(),
                                 influences.end(),
                                 [](const auto& a, const auto& b) { return a.first > b.first; });
                for (size_t k = 0; k < influences.size() && k < 4; ++k)
                {
                    const int idx = influences[k].second;
                    v.boneNumber[static_cast<int>(k)] = static_cast<uint32_t>(remapBone(jointIndices[static_cast<size_t>(idx)]));
                    v.boneWeight[static_cast<int>(k)] = influences[k].first;
                }

                const float sum = v.boneWeight.x + v.boneWeight.y + v.boneWeight.z + v.boneWeight.w;
                if (sum > 0.0f)
                {
                    v.boneWeight /= sum;
                }
            }

            return v;
        };

        // per-corner expansion + fan triangulation (robust against faceVarying normals/uv)
        int corner = 0;
        for (size_t f = 0; f < faceVertexCounts.size(); ++f)
        {
            const int count = faceVertexCounts[f];
            for (int k = 1; k + 1 < count; ++k)
            {
                const int c0 = corner;
                const int c1 = bakeMirrors ? corner + k + 1 : corner + k;
                const int c2 = bakeMirrors ? corner + k : corner + k + 1;

                const uint32_t startIndex = static_cast<uint32_t>(mesh.vertices.size());
                mesh.vertices.emplace_back(buildVertex(static_cast<int>(f), c0));
                mesh.vertices.emplace_back(buildVertex(static_cast<int>(f), c1));
                mesh.vertices.emplace_back(buildVertex(static_cast<int>(f), c2));
                mesh.indices.emplace_back(startIndex);
                mesh.indices.emplace_back(startIndex + 1);
                mesh.indices.emplace_back(startIndex + 2);
            }
            corner += count;
        }

        out.meshes.emplace_back(std::move(mesh));
    }

    // ----- animation ----------------------------------------------------------------------------------

    void loadClip(const std::string& assetDir,
                  const std::string& clipName,
                  const std::string& clipFile,
                  int startFrame,
                  int endFrame,
                  bool loop,
                  const std::unordered_map<std::string, std::string>& jointToName,
                  UsdLoadedModel& out)
    {
        const std::string clipPath = (std::filesystem::path(assetDir) / clipFile).generic_string();

        UsdStageRefPtr animStage = UsdStage::Open(clipPath);
        if (!animStage)
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: could not open clip '{}'\n", clipPath);
            return;
        }

        // first SkelAnimation prim in the clip
        UsdSkelAnimation anim;
        for (const UsdPrim& prim : animStage->Traverse())
        {
            if (prim.IsA<UsdSkelAnimation>())
            {
                anim = UsdSkelAnimation(prim);
                break;
            }
        }
        if (!anim)
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: clip '{}' has no SkelAnimation\n", clipPath);
            return;
        }

        VtTokenArray animJoints;
        anim.GetJointsAttr().Get(&animJoints);
        if (animJoints.empty())
        {
            return;
        }

        double fps = animStage->GetFramesPerSecond();
        if (fps <= 0.0)
        {
            fps = 24.0;
        }

        UsdAnimClipData clip;
        clip.name = clipName;
        clip.ticksPerSecond = static_cast<float>(fps);
        clip.duration = static_cast<float>(std::max(0, endFrame - startFrame));
        clip.loop = loop;
        clip.channels.resize(animJoints.size());

        for (size_t j = 0; j < animJoints.size(); ++j)
        {
            const std::string jointPath = animJoints[j].GetString();
            const auto it = jointToName.find(jointPath);
            clip.channels[j].nodeName = it != jointToName.end() ? it->second : jointLeaf(jointPath);
        }

        // sample each integer frame in [start, end]; timings are clip-local (0..duration)
        for (int frame = startFrame; frame <= endFrame; ++frame)
        {
            const UsdTimeCode time(static_cast<double>(frame));
            VtVec3fArray translations;
            VtQuatfArray rotations;
            VtVec3hArray scales;
            anim.GetTranslationsAttr().Get(&translations, time);
            anim.GetRotationsAttr().Get(&rotations, time);
            anim.GetScalesAttr().Get(&scales, time);

            const float t = static_cast<float>(frame - startFrame);

            for (size_t j = 0; j < animJoints.size(); ++j)
            {
                UsdAnimChannelData& ch = clip.channels[j];

                if (j < translations.size())
                {
                    const GfVec3f& tr = translations[j];
                    ch.translationTimings.push_back(t);
                    ch.translations.push_back(glm::vec3(tr[0], tr[1], tr[2]));
                }
                if (j < rotations.size())
                {
                    const GfQuatf& q = rotations[j];
                    const GfVec3f im = q.GetImaginary();
                    ch.rotationTimings.push_back(t);
                    ch.rotations.push_back(glm::quat(q.GetReal(), im[0], im[1], im[2]));
                }
                if (j < scales.size())
                {
                    const GfVec3h& sc = scales[j];
                    ch.scaleTimings.push_back(t);
                    ch.scalings.push_back(
                            glm::vec3(static_cast<float>(sc[0]), static_cast<float>(sc[1]), static_cast<float>(sc[2])));
                }
            }
        }

        out.animClips.emplace_back(std::move(clip));
    }

    void loadClipsFromMetadata(const UsdStageRefPtr& stage,
                               const std::string& assetDir,
                               const std::unordered_map<std::string, std::string>& jointToName,
                               UsdLoadedModel& out)
    {
        // the asset layer records the clips index in customLayerData["clips"] (a path relative to the asset)
        const VtDictionary customData = stage->GetRootLayer()->GetCustomLayerData();
        const auto it = customData.find("clips");
        if (it == customData.end() || !it->second.IsHolding<std::string>())
        {
            fmt::print("UsdModelLoader: no clips metadata; loading static model\n");
            return;
        }

        const std::string clipsRel = it->second.Get<std::string>();
        const std::string clipsPath = (std::filesystem::path(assetDir) / clipsRel).generic_string();

        std::ifstream in(clipsPath, std::ios::binary);
        if (!in.is_open())
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: could not open clips file '{}'\n", clipsPath);
            return;
        }
        const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());

        JsParseError parseError;
        const JsValue root = JsParseString(content, &parseError);
        if (!root.IsObject())
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: failed to parse clips json '{}'\n", clipsPath);
            return;
        }

        const JsObject rootObj = root.GetJsObject();
        const auto clipsIt = rootObj.find("clips");
        if (clipsIt == rootObj.end() || !clipsIt->second.IsArray())
        {
            return;
        }

        for (const JsValue& clipVal : clipsIt->second.GetJsArray())
        {
            if (!clipVal.IsObject())
            {
                continue;
            }
            const JsObject clip = clipVal.GetJsObject();

            const auto nameIt = clip.find("name");
            const auto fileIt = clip.find("file");
            const auto startIt = clip.find("start") != clip.end() ? clip.find("start") : clip.find("startFrame");
            const auto endIt = clip.find("end") != clip.end() ? clip.find("end") : clip.find("endFrame");
            if (fileIt == clip.end() || !fileIt->second.IsString())
            {
                continue;
            }

            const std::string name = nameIt != clip.end() && nameIt->second.IsString() ? nameIt->second.GetString()
                                                                                       : fileIt->second.GetString();
            const std::string file = fileIt->second.GetString();
            const int start = startIt != clip.end() ? startIt->second.GetInt() : 0;
            const int end = endIt != clip.end() ? endIt->second.GetInt() : 0;
            const auto loopIt = clip.find("loop");
            const bool loop = loopIt != clip.end() && loopIt->second.IsBool() ? loopIt->second.GetBool() : true;
            const auto rmIt = clip.find("hasRootMotion");
            const bool hasRootMotion = rmIt != clip.end() && rmIt->second.IsBool() ? rmIt->second.GetBool() : false;
            const auto maskIt = clip.find("overlayMask");
            const std::string overlayMask = (maskIt != clip.end() && maskIt->second.IsString()) ? maskIt->second.GetString() : std::string();

            std::vector<UsdAnimClipMarkerData> markers;
            if (const auto mIt = clip.find("markers"); mIt != clip.end() && mIt->second.IsArray())
            {
                for (const JsValue& mv : mIt->second.GetJsArray())
                {
                    if (!mv.IsObject()) continue;
                    const JsObject mo = mv.GetJsObject();
                    UsdAnimClipMarkerData md;
                    if (const auto fIt = mo.find("frame"); fIt != mo.end() && fIt->second.IsInt())
                    {
                        md.frame = fIt->second.GetInt();
                    }
                    if (const auto tIt = mo.find("timeSec"); tIt != mo.end() && tIt->second.IsReal())
                    {
                        md.timeSec = static_cast<float>(tIt->second.GetReal());
                    }
                    else if (const auto tIt2 = mo.find("timeSec"); tIt2 != mo.end() && tIt2->second.IsInt())
                    {
                        md.timeSec = static_cast<float>(tIt2->second.GetInt());
                    }
                    if (const auto nIt = mo.find("name"); nIt != mo.end() && nIt->second.IsString())
                    {
                        md.name = nIt->second.GetString();
                    }
                    if (!md.name.empty())
                    {
                        markers.push_back(std::move(md));
                    }
                }
            }

            const size_t beforeCount = out.animClips.size();
            loadClip(assetDir, name, file, start, end, loop, jointToName, out);
            if (out.animClips.size() > beforeCount)
            {
                UsdAnimClipData& added = out.animClips.back();
                added.hasRootMotion = hasRootMotion;
                added.overlayMask = overlayMask;
                added.markers = std::move(markers);
            }
        }
    }

    // ----- material -----------------------------------------------------------------------------------

    // Best-effort diffuse texture: the first UsdUVTexture whose 'file' actually exists on disk. Many of
    // these assets bake an absolute authoring-machine path that is absent at runtime, so existence-check.
    std::string findDiffuseTexture(const UsdStageRefPtr& stage, UsdLoadedModel& out)
    {
        for (const UsdPrim& prim : stage->Traverse())
        {
            if (!prim.IsA<UsdShadeShader>())
            {
                continue;
            }
            UsdShadeShader shader(prim);
            TfToken id;
            shader.GetIdAttr().Get(&id);
            if (id != TfToken("UsdUVTexture"))
            {
                continue;
            }

            UsdShadeInput fileInput = shader.GetInput(TfToken("file"));
            SdfAssetPath assetPath;
            if (!fileInput || !fileInput.Get(&assetPath))
            {
                continue;
            }

            std::string resolved = assetPath.GetResolvedPath();
            if (resolved.empty())
            {
                resolved = assetPath.GetAssetPath();
            }
            if (resolved.empty() || !std::filesystem::exists(resolved))
            {
                continue;
            }

            const std::string name = std::filesystem::path(resolved).filename().generic_string();
            out.textures.push_back({name, resolved});
            return name;
        }
        return std::string();
    }

    // ----- static (un-rigged) assets ------------------------------------------------------------------

    // Meshes that are not drawn: hidden, guide/proxy purpose, or gameplay volumes (ranim:marker, e.g. a
    // ZONE_ box authored as a cube in the DCC).
    bool isDisplayMesh(const UsdPrim& prim)
    {
        const UsdGeomImageable imageable(prim);
        if (imageable.ComputeVisibility(UsdTimeCode::Default()) == UsdGeomTokens->invisible)
        {
            return false;
        }
        const TfToken purpose = imageable.ComputePurpose();
        if (purpose == UsdGeomTokens->guide || purpose == UsdGeomTokens->proxy)
        {
            return false;
        }
        return !prim.HasAttribute(TfToken("ranim:marker"));
    }

    float linearToSrgbChannel(float x)
    {
        x = std::clamp(x, 0.0f, 1.0f);
        return x <= 0.0031308f ? 12.92f * x : 1.055f * std::pow(x, 1.0f / 2.4f) - 0.055f;
    }

    // Per-mesh UsdShade material lookup: resolves either a connected UsdUVTexture on diffuseColor
    // or a constant diffuseColor (converted from linear UsdPreviewSurface space to display sRGB
    // to match 8-bit sRGB diffuse textures). Falls back to white with no texture when unbound.
    void resolveMeshMaterial(const UsdPrim& meshPrim,
                             UsdLoadedModel& out,
                             std::unordered_map<std::string, std::string>& registeredTextures,
                             std::string& outDiffuseTex,
                             glm::vec3& outDiffuseColor)
    {
        outDiffuseTex.clear();
        outDiffuseColor = glm::vec3(1.0f);

        const UsdShadeMaterialBindingAPI bindApi(meshPrim);
        const UsdShadeMaterial mat = bindApi.ComputeBoundMaterial();
        if (!mat)
        {
            return;
        }
        const UsdShadeShader surface = mat.ComputeSurfaceSource();
        if (!surface)
        {
            return;
        }
        const UsdShadeInput diffuseIn = surface.GetInput(TfToken("diffuseColor"));
        if (!diffuseIn)
        {
            return;
        }

        UsdShadeConnectableAPI source;
        TfToken sourceName;
        UsdShadeAttributeType sourceType;
        if (diffuseIn.GetConnectedSource(&source, &sourceName, &sourceType) && source)
        {
            const UsdShadeShader texShader(source.GetPrim());
            TfToken id;
            if (texShader && texShader.GetIdAttr().Get(&id) && id == TfToken("UsdUVTexture"))
            {
                const UsdShadeInput fileInput = texShader.GetInput(TfToken("file"));
                SdfAssetPath assetPath;
                if (fileInput && fileInput.Get(&assetPath))
                {
                    std::string resolved = assetPath.GetResolvedPath();
                    if (resolved.empty())
                    {
                        resolved = assetPath.GetAssetPath();
                    }
                    if (!resolved.empty() && std::filesystem::exists(resolved))
                    {
                        auto it = registeredTextures.find(resolved);
                        if (it != registeredTextures.end())
                        {
                            outDiffuseTex = it->second;
                        }
                        else
                        {
                            const std::string name = std::filesystem::path(resolved).filename().generic_string();
                            registeredTextures.emplace(resolved, name);
                            out.textures.push_back({name, resolved});
                            outDiffuseTex = name;
                        }
                        return;
                    }
                }
            }
        }

        GfVec3f color(1.0f, 1.0f, 1.0f);
        if (diffuseIn.Get(&color))
        {
            outDiffuseColor = glm::vec3(linearToSrgbChannel(color[0]),
                                        linearToSrgbChannel(color[1]),
                                        linearToSrgbChannel(color[2]));
        }
    }

    // Finds the prim carrying the "lod" VariantSet (prefers defaultPrim, then first top-level child).
    UsdPrim findLodVariantPrim(const UsdStageRefPtr& stage)
    {
        if (!stage)
        {
            return UsdPrim();
        }
        const UsdPrim def = stage->GetDefaultPrim();
        if (def && def.GetVariantSets().HasVariantSet("lod"))
        {
            return def;
        }
        for (const UsdPrim& child : stage->GetPseudoRoot().GetChildren())
        {
            if (child.GetVariantSets().HasVariantSet("lod"))
            {
                return child;
            }
        }
        return UsdPrim();
    }

    // A stage without a Skeleton: one synthetic root node, no bones, no clips, and EVERY display mesh with
    // its stage-to-canonical * local-to-world baked into the vertices. DCC exporters put their unit / axis
    // conversion on the root prim (Maya unit="m": scale 0.01; Blender: Rx(-90)), so only the full
    // local-to-world places the geometry correctly.
    bool loadStaticModel(const UsdStageRefPtr& stage, const std::string& assetUsdPath, UsdLoadedModel& out)
    {
        const glm::mat4 stageToCanonical = detail::usdconv::StageToCanonicalMatrix(stage);
        std::unordered_map<std::string, std::string> registeredTextures;

        UsdGeomXformCache xformCache(UsdTimeCode::Default());
        int skipped = 0;
        for (const UsdPrim& prim : stage->Traverse())
        {
            if (!prim.IsA<UsdGeomMesh>())
            {
                continue;
            }
            if (!isDisplayMesh(prim))
            {
                ++skipped;
                continue;
            }
            std::string meshDiffuseTex;
            glm::vec3 meshDiffuseColor(1.0f);
            resolveMeshMaterial(prim, out, registeredTextures, meshDiffuseTex, meshDiffuseColor);
            const glm::mat4 bake = stageToCanonical * GlmFromGf(xformCache.GetLocalToWorldTransform(prim));
            buildMesh(UsdGeomMesh(prim), {}, meshDiffuseTex, out, bake, meshDiffuseColor);
        }

        if (out.meshes.empty())
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: '{}' has neither a UsdSkel Skeleton nor a visible Mesh\n", assetUsdPath);
            return false;
        }

        const UsdPrim defaultPrim = stage->GetDefaultPrim();
        out.nodes = {{defaultPrim ? defaultPrim.GetPath().GetString() : std::string("/"), -1, glm::mat4(1.0f)}};
        out.rootTransform = glm::mat4(1.0f);

        fmt::print("UsdModelLoader: loaded static '{}' - {} meshes, {} textures ({} hidden / marker meshes skipped)\n",
                   assetUsdPath,
                   out.meshes.size(),
                   out.textures.size(),
                   skipped);
        return true;
    }
} // namespace

namespace RAnimation
{
    bool LoadUsdModel(const std::string& assetUsdPath, UsdLoadedModel& out)
    {
        detail::RegisterUsdPluginsOnce();

        UsdStageRefPtr stage = UsdStage::Open(assetUsdPath);
        if (!stage)
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: could not open stage '{}'\n", assetUsdPath);
            return false;
        }

        // locate the first Skeleton and the first Mesh in the composed stage
        UsdSkelSkeleton skeleton;
        UsdGeomMesh mesh;
        for (const UsdPrim& prim : stage->Traverse())
        {
            if (!skeleton && prim.IsA<UsdSkelSkeleton>())
            {
                skeleton = UsdSkelSkeleton(prim);
            }
            if (!mesh && prim.IsA<UsdGeomMesh>())
            {
                mesh = UsdGeomMesh(prim);
            }
        }

        if (!skeleton)
        {
            return loadStaticModel(stage, assetUsdPath, out);
        }

        // skeleton-local -> world (SkelRoot/Armature orientation), carried by the synthetic root node,
        // folded into canonical engine space (Y-up, metres). StageToCanonicalMatrix reads STAGE METADATA
        // only (upAxis Z -> Rx(-90), metersPerUnit -> uniform scale); authored prim xforms arrive through
        // GetLocalToWorldTransform - the two sources are disjoint, so the Z-up correction cannot
        // double-apply on assets like animated_woman that bake their own Armature rotation (see
        // UsdConversion.h).
        UsdGeomXformCache xformCache(UsdTimeCode::Default());
        glm::mat4 skeletonLocalToWorld = detail::usdconv::StageToCanonicalMatrix(stage) *
                                         GlmFromGf(xformCache.GetLocalToWorldTransform(skeleton.GetPrim()));
        const std::string syntheticRootName = skeleton.GetPrim().GetPath().GetString();

        std::unordered_map<std::string, std::string> jointToName;
        std::unordered_map<std::string, int> jointToBoneId;
        if (!buildSkeleton(skeleton, skeletonLocalToWorld, syntheticRootName, out, jointToName, jointToBoneId))
        {
            return false;
        }

        const std::string diffuseTexName = findDiffuseTexture(stage, out);

        if (mesh)
        {
            buildMesh(mesh, jointToBoneId, diffuseTexName, out);
        }
        else
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: no Mesh found in '{}'\n", assetUsdPath);
        }

        const std::string assetDir = std::filesystem::path(assetUsdPath).parent_path().generic_string();
        loadClipsFromMetadata(stage, assetDir, jointToName, out);

        out.rootTransform = glm::mat4(1.0f);

        fmt::print("UsdModelLoader: loaded '{}' - {} joints, {} meshes, {} clips\n",
                   assetUsdPath,
                   out.nodes.size(),
                   out.meshes.size(),
                   out.animClips.size());
        return true;
    }

    std::vector<std::string> QueryUsdLodVariants(const std::string& assetUsdPath)
    {
        detail::RegisterUsdPluginsOnce();
        UsdStageRefPtr stage = UsdStage::Open(assetUsdPath, UsdStage::LoadNone);
        if (!stage)
        {
            return {};
        }
        UsdPrim lodPrim = findLodVariantPrim(stage);
        if (!lodPrim)
        {
            return {};
        }
        return lodPrim.GetVariantSet("lod").GetVariantNames();
    }

    bool LoadUsdCollisionMesh(const std::string& assetUsdPath, const std::string& lodVariant, UsdCollisionMesh& out)
    {
        detail::RegisterUsdPluginsOnce();
        out.vertices.clear();
        out.indices.clear();

        UsdStageRefPtr stage = UsdStage::Open(assetUsdPath, UsdStage::LoadAll);
        if (!stage)
        {
            fmt::print(stderr, fg(fmt::color::red), "UsdModelLoader: could not open collision stage '{}'\n", assetUsdPath);
            return false;
        }

        if (!lodVariant.empty())
        {
            UsdPrim lodPrim = findLodVariantPrim(stage);
            if (lodPrim)
            {
                UsdVariantSet vset = lodPrim.GetVariantSet("lod");
                const std::vector<std::string> names = vset.GetVariantNames();
                if (std::find(names.begin(), names.end(), lodVariant) != names.end())
                {
                    vset.SetVariantSelection(lodVariant);
                }
            }
        }

        const glm::mat4 stageToCanonical = detail::usdconv::StageToCanonicalMatrix(stage);
        UsdGeomXformCache xformCache(UsdTimeCode::Default());

        for (const UsdPrim& prim : stage->Traverse())
        {
            if (!prim.IsA<UsdGeomMesh>() || !isDisplayMesh(prim) || prim.HasAttribute(TfToken("ranim:collider")))
            {
                continue;
            }
            const UsdGeomMesh usdMesh(prim);
            VtVec3fArray points;
            VtIntArray faceVertexCounts;
            VtIntArray faceVertexIndices;
            usdMesh.GetPointsAttr().Get(&points);
            usdMesh.GetFaceVertexCountsAttr().Get(&faceVertexCounts);
            usdMesh.GetFaceVertexIndicesAttr().Get(&faceVertexIndices);
            if (points.empty() || faceVertexIndices.empty())
            {
                continue;
            }

            GfMatrix4d geomBind(1.0);
            UsdSkelBindingAPI(prim).GetGeomBindTransformAttr().Get(&geomBind);
            const glm::mat4 bake = stageToCanonical * GlmFromGf(xformCache.GetLocalToWorldTransform(prim));
            const bool bakeMirrors = glm::determinant(glm::mat3(bake)) < 0.0f;

            const uint32_t baseVertex = static_cast<uint32_t>(out.vertices.size());
            out.vertices.reserve(out.vertices.size() + points.size());
            for (const GfVec3f& pt : points)
            {
                const GfVec3d p = geomBind.Transform(GfVec3d(pt));
                const glm::vec4 wp = bake * glm::vec4(static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2]), 1.0f);
                out.vertices.emplace_back(wp.x, wp.y, wp.z);
            }

            int corner = 0;
            for (size_t f = 0; f < faceVertexCounts.size(); ++f)
            {
                const int count = faceVertexCounts[f];
                for (int k = 1; k + 1 < count; ++k)
                {
                    const int i0 = faceVertexIndices[static_cast<size_t>(corner)];
                    const int i1 = faceVertexIndices[static_cast<size_t>(bakeMirrors ? corner + k + 1 : corner + k)];
                    const int i2 = faceVertexIndices[static_cast<size_t>(bakeMirrors ? corner + k : corner + k + 1)];
                    if (i0 < 0 || i1 < 0 || i2 < 0 ||
                        i0 >= static_cast<int>(points.size()) ||
                        i1 >= static_cast<int>(points.size()) ||
                        i2 >= static_cast<int>(points.size()) ||
                        i0 == i1 || i1 == i2 || i2 == i0)
                    {
                        continue;
                    }
                    const glm::vec3& v0 = out.vertices[baseVertex + static_cast<uint32_t>(i0)];
                    const glm::vec3& v1 = out.vertices[baseVertex + static_cast<uint32_t>(i1)];
                    const glm::vec3& v2 = out.vertices[baseVertex + static_cast<uint32_t>(i2)];
                    const glm::vec3 cross = glm::cross(v1 - v0, v2 - v0);
                    if (glm::dot(cross, cross) <= 1e-12f)
                    {
                        continue;
                    }
                    out.indices.push_back(baseVertex + static_cast<uint32_t>(i0));
                    out.indices.push_back(baseVertex + static_cast<uint32_t>(i1));
                    out.indices.push_back(baseVertex + static_cast<uint32_t>(i2));
                }
                corner += count;
            }
        }

        return !out.indices.empty();
    }
} // namespace RAnimation
