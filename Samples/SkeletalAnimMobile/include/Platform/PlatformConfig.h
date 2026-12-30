#pragma once

// Standardized engine platform & feature macros wrapping compiler/OS SDK macros.
// Compiler/OS standard macros used underneath:
//   - Apple SDK <TargetConditionals.h>: __APPLE__, TARGET_OS_IOS, TARGET_OS_OSX
//   - MSVC / Windows SDK:               _WIN32
//   - Android NDK:                      __ANDROID__
//
// Feature macros (configured by CMake; defaults derived from platform if omitted):
//   - RANIM_ENABLE_DESKTOP_UI : Full multi-panel desktop ImGui workbench (1 on Win64/Desktop, 0 on iOS)
//   - RANIM_ENABLE_MOBILE_UI  : Touch HUD + collapsible drawer (1 on iOS, also 1 on Desktop for preview)

#if defined(__APPLE__)
#    include <TargetConditionals.h>
#endif

#if defined(__APPLE__) && defined(TARGET_OS_IOS) && TARGET_OS_IOS
#    define RANIM_PLATFORM_IOS 1
#else
#    define RANIM_PLATFORM_IOS 0
#endif

#if defined(__APPLE__) && defined(TARGET_OS_OSX) && TARGET_OS_OSX
#    define RANIM_PLATFORM_MACOS 1
#else
#    define RANIM_PLATFORM_MACOS 0
#endif

#if defined(_WIN32)
#    define RANIM_PLATFORM_WINDOWS 1
#else
#    define RANIM_PLATFORM_WINDOWS 0
#endif

#if defined(__ANDROID__)
#    define RANIM_PLATFORM_ANDROID 1
#else
#    define RANIM_PLATFORM_ANDROID 0
#endif

#if RANIM_PLATFORM_IOS || RANIM_PLATFORM_ANDROID
#    define RANIM_PLATFORM_MOBILE 1
#    define RANIM_PLATFORM_DESKTOP 0
#else
#    define RANIM_PLATFORM_MOBILE 0
#    define RANIM_PLATFORM_DESKTOP 1
#endif

#ifndef RANIM_ENABLE_DESKTOP_UI
#    if RANIM_PLATFORM_DESKTOP
#        define RANIM_ENABLE_DESKTOP_UI 1
#    else
#        define RANIM_ENABLE_DESKTOP_UI 0
#    endif
#endif

#ifndef RANIM_ENABLE_MOBILE_UI
#    define RANIM_ENABLE_MOBILE_UI 1
#endif
