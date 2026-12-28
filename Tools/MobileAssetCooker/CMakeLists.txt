project(MobileAssetCooker)

# Desktop-only offline asset cooker (requires OpenUSD).
# Compiles SkeletalAnimIK's pure-CPU USD readers directly (no NRI, no SDL, no Jolt) and emits:
#   - LZ4-compressed .rmodel binary files (meshes, skeletons, clips, collision LODs, LevelStatics)
#   - .level.json / .animgraph.json / .statemachine.json / .behaviortree.json / .blackboard.json
#   - Copied .trstex, .ik.json, .profile.json, .collision.json, textures, and SPIR-V shaders
#   - manifest.json (128-bit content hashes + file sizes for AssetVFS and Remote File Server)
set(RANIM_IK_DIR ${CMAKE_SOURCE_DIR}/Samples/SkeletalAnimIK)

add_executable(MobileAssetCooker
    src/CookerMain.cpp
    ${RANIM_IK_DIR}/src/Model/UsdModelLoader.cpp
    ${RANIM_IK_DIR}/src/Model/LevelStatics.cpp
    ${RANIM_IK_DIR}/src/AnimGraph/AnimGraphUsdIo.cpp
    ${RANIM_IK_DIR}/src/AnimGraph/GraphDesc.cpp
    ${RANIM_IK_DIR}/src/Behavior/BehaviorTreeUsdIo.cpp
    ${RANIM_IK_DIR}/src/Behavior/BehaviorSystem.cpp
    ${RANIM_IK_DIR}/src/Behavior/Blackboard.cpp
    ${RANIM_IK_DIR}/src/Behavior/BehaviorTreeAsset.cpp
    ${RANIM_IK_DIR}/src/Behavior/BehaviorTreeBrain.cpp
    ${RANIM_IK_DIR}/src/Behavior/NodeTypes.cpp
    ${RANIM_IK_DIR}/src/Agent/PerceptionKeys.cpp
    ${RANIM_IK_DIR}/src/Tools/Camera.cpp
)

setup_output_directories(MobileAssetCooker)

target_include_directories(MobileAssetCooker PRIVATE
    ${RANIM_IK_DIR}/include
    ${RANIM_IK_DIR}/src/Model
    ${CMAKE_SOURCE_DIR}/Packages/glm
)

target_link_libraries(MobileAssetCooker PRIVATE
    MobileAssetFormat
    TrsTexture
    fmt::fmt
)

ranim_target_use_usd(MobileAssetCooker)

set_property(TARGET MobileAssetCooker PROPERTY COMPILE_WARNING_AS_ERROR OFF)
if(MSVC)
    target_compile_options(MobileAssetCooker PRIVATE /WX- /wd4459)
endif()
