cmake_minimum_required(VERSION 3.19)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED True)

project(RAnimation LANGUAGES C CXX)

if(WIN32)
    add_definitions(-D_UNICODE)
    add_definitions(-DUNICODE)
    add_definitions(-DNOMINMAX -D_USE_MATH_DEFINES)
endif()

if(PROJECT_BINARY_DIR STREQUAL PROJECT_SOURCE_DIR)
    message(WARNING "The Binary directory of CMake cannot be the same as source directory!")
endif()

if (MSVC OR CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC")
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
    add_compile_options(/Zc:preprocessor)
endif()

if(IOS)
    # All libraries must be static on iOS (only embedded .xcframeworks like MoltenVK are dynamic).
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "Static libs on iOS" FORCE)
endif()

include(CMake/OutputDirectories.cmake)
include(CMake/Release/fmt_release.cmake)
include(CMake/Release/detex_release.cmake)

if(IOS)
    # Minimal iOS dependency graph: zero OpenUSD, zero Assimp, zero ShaderMake, zero desktop editors.
    set(NRI_STATIC_LIBRARY ON CACHE BOOL "Static NRI library on iOS" FORCE)
    set(NRI_ENABLE_DEBUG_NAMES_AND_ANNOTATIONS OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_NVTX_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_VALIDATION_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_IMGUI_EXTENSION ON CACHE BOOL "" FORCE)
    set(NRI_ENABLE_NIS_SDK OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_NONE_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_VK_SUPPORT ON CACHE BOOL "" FORCE)
    set(NRI_ENABLE_D3D11_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_D3D12_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_AMDAGS OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_NVAPI OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_AGILITY_SDK_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_XLIB_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_WAYLAND_SUPPORT OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_NGX_SDK OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_FFX_SDK OFF CACHE BOOL "" FORCE)
    set(NRI_ENABLE_XESS_SDK OFF CACHE BOOL "" FORCE)
    set(NRI_STREAMER_THREAD_SAFE ON CACHE BOOL "" FORCE)
    add_subdirectory(${CMAKE_SOURCE_DIR}/Packages/NRI)

    include(CMake/sdl_options.cmake)
    include(CMake/imgui_options.cmake)
    include(CMake/jolt_options.cmake)

    add_subdirectory(Tools/TrsTexture)
    add_subdirectory(Tools/MobileAssetFormat)
    add_subdirectory(Samples/SkeletalAnimMobile)
else()
    include(CMake/add_shader_make_target.cmake)

    # Assimp defines _USE_MATH_DEFINES internally in some translation units.
    # Keep the global define for the rest of the project, but temporarily remove it
    # while configuring Assimp to avoid MSVC C4005 macro redefinition promoted by /WX.
    if(WIN32)
        remove_definitions(-D_USE_MATH_DEFINES)
    endif()

    if (CMAKE_BUILD_TYPE STREQUAL "Debug")
        include(CMake/Debug/assimp_debug.cmake)
    else()
        include(CMake/Release/assimp_release.cmake)
    endif()

    if(WIN32)
        add_definitions(-D_USE_MATH_DEFINES)
    endif()

    if (CMAKE_BUILD_TYPE STREQUAL "Debug")
        include(CMake/Debug/nri_debug.cmake)
    else()
        include(CMake/Release/nri_release.cmake)
    endif()

    include(CMake/sdl_options.cmake)
    include(CMake/shadermake_options.cmake)
    include(CMake/imgui_options.cmake)
    include(CMake/imgui_node_editor_options.cmake)
    include(CMake/imgui_file_dialog_options.cmake)

    # vcpkg-delivered dependencies (OpenUSD + Vulkan validation layer). Probed here; samples opt in per
    # target via ranim_target_use_usd() / ranim_target_use_vulkan_validation_layer(). Not linked globally.
    include(CMake/usd_options.cmake)
    include(CMake/vulkan_validation_options.cmake)

    # Assets
    set(ASSETS_SRC_DIR "${CMAKE_SOURCE_DIR}/Assets")
    add_compile_definitions(ASSETS_SRC_DIR="${ASSETS_SRC_DIR}")
    set(SHADER_SRC_DIR "${CMAKE_SOURCE_DIR}/_Shaders")
    add_compile_definitions(SHADER_SRC_DIR="${SHADER_SRC_DIR}")

    add_subdirectory(Samples/SkeletalAnimation)
    add_subdirectory(Samples/SkeletalAnimCompute)

    # Shared USD-free runtime libraries (always built on desktop & mobile).
    include(CMake/jolt_options.cmake)
    add_subdirectory(Tools/TrsTexture)
    add_subdirectory(Tools/MobileAssetFormat)
    add_subdirectory(Samples/SkeletalAnimMobile)

    # Samples that load OpenUSD assets are only added when USD is available (see CMake/usd_options.cmake).
    if(RANIM_HAS_USD)
        add_subdirectory(Samples/SkeletalAnimHelper)
        add_subdirectory(Samples/SkeletalAnimControls)
        add_subdirectory(Samples/SkeletalAnimCollision)
        add_subdirectory(Samples/SkeletalAnimBehavior)
        add_subdirectory(Samples/SkeletalAnimIK)
        add_subdirectory(Tools/MobileAssetCooker)

        add_custom_target(BakeMobileBundle
            COMMAND $<TARGET_FILE:MobileAssetCooker> --repo "${CMAKE_SOURCE_DIR}" --out "${CMAKE_SOURCE_DIR}/_MobileBundle"
            DEPENDS MobileAssetCooker SkeletalAnimMobileShaders BakeTrsTextures
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            COMMENT "Cooking _MobileBundle (LZ4 .rmodel + JSON + SPIR-V + manifest.json)"
            VERBATIM
        )
        set_target_properties(BakeMobileBundle PROPERTIES FOLDER "Tools")
    else()
        message(STATUS "Skipping USD-dependent targets (OpenUSD not found): SkeletalAnimHelper, SkeletalAnimControls, SkeletalAnimCollision, SkeletalAnimBehavior, SkeletalAnimIK, MobileAssetCooker.")
    endif()
endif()

function(get_all_targets result dir)
    get_property(subdirs DIRECTORY ${dir} PROPERTY SUBDIRECTORIES)

    foreach(subdir ${subdirs})
        get_all_targets(${result} ${subdir})
    endforeach()

    get_property(current_targets DIRECTORY ${dir} PROPERTY BUILDSYSTEM_TARGETS)

    set(${result} ${${result}} ${current_targets} PARENT_SCOPE)
endfunction()

get_all_targets(ALL_TARGETS ${CMAKE_SOURCE_DIR})

set_property(GLOBAL PROPERTY USE_FOLDERS ON)

foreach(t ${ALL_TARGETS})
    if(NOT IOS)
        setup_output_directories(${t})
    endif()

    get_target_property(t_type ${t} TYPE)
    if(t_type STREQUAL "INTERFACE_LIBRARY")
        continue()
    endif()

    get_target_property(t_folder ${t} FOLDER)
    if(t_folder)
        continue()
    endif()

    get_target_property(t_source_dir ${t} SOURCE_DIR)
    string(FIND "${t_source_dir}" "${CMAKE_SOURCE_DIR}/Packages/" is_package)
    string(FIND "${t_source_dir}" "${CMAKE_SOURCE_DIR}/Samples/" is_sample)
    string(FIND "${t_source_dir}" "${CMAKE_SOURCE_DIR}/Tools/" is_tool)
    if(is_package EQUAL 0)
        set_target_properties(${t} PROPERTIES FOLDER "Packages")
    elseif(is_sample EQUAL 0)
        set_target_properties(${t} PROPERTIES FOLDER "Samples")
    elseif(is_tool EQUAL 0)
        set_target_properties(${t} PROPERTIES FOLDER "Tools")
    endif()
endforeach()
