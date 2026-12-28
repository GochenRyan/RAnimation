project(SkeletalAnimMobile LANGUAGES CXX)

if(APPLE)
    enable_language(OBJCXX)
endif()

file(GLOB_RECURSE RANIM_MOBILE_SOURCES CONFIGURE_DEPENDS
    "src/*.cpp"
    "include/*.h"
)

if(APPLE)
    file(GLOB_RECURSE RANIM_MOBILE_OBJCXX CONFIGURE_DEPENDS "src/*.mm")
    list(APPEND RANIM_MOBILE_SOURCES ${RANIM_MOBILE_OBJCXX})
    # Exclude Win32-only HTTP client on Apple builds
    list(FILTER RANIM_MOBILE_SOURCES EXCLUDE REGEX "HttpClientWin32\\.cpp$")
endif()

if(IOS)
    add_executable(SkeletalAnimMobile MACOSX_BUNDLE ${RANIM_MOBILE_SOURCES})
else()
    add_executable(SkeletalAnimMobile ${RANIM_MOBILE_SOURCES})
    setup_output_directories(SkeletalAnimMobile)
endif()

# Shaders are compiled on desktop via ShaderMake; on iOS precompiled SPIR-V blobs live inside MobileBundle/shaders/.
if(NOT IOS AND TARGET ShaderMake)
    add_shader_make_target(
        SkeletalAnimMobileShaders
        "${CMAKE_SOURCE_DIR}/Assets/SkeletalAnimMobile/shader"
        "${CMAKE_SOURCE_DIR}/Assets/SkeletalAnimMobile/shader/Shaders.cfg"
        "SkeletalAnimMobile"
    )
    add_dependencies(SkeletalAnimMobile SkeletalAnimMobileShaders)
endif()

target_include_directories(SkeletalAnimMobile PRIVATE ${CMAKE_SOURCE_DIR}/Packages/glm)
target_include_directories(SkeletalAnimMobile PUBLIC include)

target_link_libraries(SkeletalAnimMobile PRIVATE
    detex::detex
    fmt::fmt
    NRI
    SDL3::SDL3
    imgui
    Jolt
    TrsTexture
    MobileAssetFormat
)

if(WIN32)
    target_link_libraries(SkeletalAnimMobile PRIVATE winhttp)
endif()

if(DEFINED RANIM_MOBILE_BUNDLE_DIR AND NOT "${RANIM_MOBILE_BUNDLE_DIR}" STREQUAL "")
    target_compile_definitions(SkeletalAnimMobile PRIVATE RANIM_MOBILE_BUNDLE_DIR="${RANIM_MOBILE_BUNDLE_DIR}")
else()
    target_compile_definitions(SkeletalAnimMobile PRIVATE RANIM_MOBILE_BUNDLE_DIR="${CMAKE_SOURCE_DIR}/_MobileBundle")
endif()

if(DEFINED RANIM_DEFAULT_FILE_SERVER_URL AND NOT "${RANIM_DEFAULT_FILE_SERVER_URL}" STREQUAL "")
    target_compile_definitions(SkeletalAnimMobile PRIVATE RANIM_DEFAULT_FILE_SERVER_URL="${RANIM_DEFAULT_FILE_SERVER_URL}")
endif()

if(NOT IOS)
    ranim_target_use_vulkan_validation_layer(SkeletalAnimMobile)
endif()

if(IOS)
    target_compile_definitions(SkeletalAnimMobile PRIVATE ASSETS_SRC_DIR="" SHADER_SRC_DIR="")
    set(RANIM_IOS_BUNDLE_ID "com.ranimation.skeletalanimmobile" CACHE STRING "iOS Bundle Identifier")
    set(RANIM_IOS_TEAM_ID "" CACHE STRING "Apple Development Team ID")
    set(RANIM_IOS_PROVISIONING_PROFILE "" CACHE STRING "Optional manual provisioning profile UUID or name")
    set(RANIM_IOS_MOBILE_BUNDLE_PATH "${CMAKE_SOURCE_DIR}/_MobileBundle" CACHE PATH "Path to cooked MobileBundle directory to embed in .app")

    set_target_properties(SkeletalAnimMobile PROPERTIES
        MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_INFO_PLIST "${CMAKE_CURRENT_SOURCE_DIR}/ios/Info.plist.in"
        XCODE_ATTRIBUTE_PRODUCT_BUNDLE_IDENTIFIER "${RANIM_IOS_BUNDLE_ID}"
        XCODE_ATTRIBUTE_TARGETED_DEVICE_FAMILY "1,2"
        XCODE_ATTRIBUTE_IPHONEOS_DEPLOYMENT_TARGET "16.0"
        XCODE_ATTRIBUTE_ENABLE_BITCODE "NO"
        XCODE_ATTRIBUTE_CLANG_ENABLE_OBJC_ARC "YES"
        XCODE_ATTRIBUTE_LD_RUNPATH_SEARCH_PATHS "@executable_path/Frameworks"
    )
    if(NOT "${RANIM_IOS_PROVISIONING_PROFILE}" STREQUAL "")
        set_target_properties(SkeletalAnimMobile PROPERTIES
            XCODE_ATTRIBUTE_CODE_SIGN_STYLE "Manual"
            XCODE_ATTRIBUTE_CODE_SIGN_IDENTITY "Apple Development"
            XCODE_ATTRIBUTE_PROVISIONING_PROFILE_SPECIFIER "${RANIM_IOS_PROVISIONING_PROFILE}"
        )
    else()
        set_target_properties(SkeletalAnimMobile PROPERTIES
            XCODE_ATTRIBUTE_CODE_SIGN_STYLE "Automatic"
        )
    endif()
    if(NOT "${RANIM_IOS_TEAM_ID}" STREQUAL "")
        set_target_properties(SkeletalAnimMobile PROPERTIES
            XCODE_ATTRIBUTE_DEVELOPMENT_TEAM "${RANIM_IOS_TEAM_ID}"
        )
    endif()

    target_link_libraries(SkeletalAnimMobile PRIVATE
        "-framework Foundation"
        "-framework UIKit"
        "-framework Metal"
        "-framework QuartzCore"
        "-framework CoreGraphics"
        "-framework GameController"
        "-framework CoreHaptics"
        "-framework CoreMotion"
        "-framework IOSurface"
        "-framework AVFoundation"
        "-framework CoreAudio"
        "-framework AudioToolbox"
    )

    if(DEFINED RANIM_MOLTENVK_XCFRAMEWORK AND EXISTS "${RANIM_MOLTENVK_XCFRAMEWORK}")
        target_link_libraries(SkeletalAnimMobile PRIVATE "${RANIM_MOLTENVK_XCFRAMEWORK}")
        set_target_properties(SkeletalAnimMobile PROPERTIES
            XCODE_EMBED_FRAMEWORKS "${RANIM_MOLTENVK_XCFRAMEWORK}"
            XCODE_EMBED_FRAMEWORKS_CODE_SIGN_ON_COPY ON
        )
    endif()

    if(EXISTS "${RANIM_IOS_MOBILE_BUNDLE_PATH}")
        add_custom_command(TARGET SkeletalAnimMobile POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                    "${RANIM_IOS_MOBILE_BUNDLE_PATH}"
                    "$<TARGET_BUNDLE_CONTENT_DIR:SkeletalAnimMobile>/MobileBundle"
            COMMENT "Copying MobileBundle into iOS .app"
            VERBATIM
        )
    endif()
endif()

set_property(TARGET SkeletalAnimMobile PROPERTY COMPILE_WARNING_AS_ERROR OFF)
if(MSVC)
    set_property(TARGET SkeletalAnimMobile APPEND_STRING PROPERTY COMPILE_OPTIONS " /WX-")
    target_compile_options(SkeletalAnimMobile PRIVATE /wd4459)
endif()
