project(MobileAssetFormat LANGUAGES C CXX)

add_library(MobileAssetFormat STATIC
    third_party/lz4/lz4.c
    src/MobileModelFile.cpp
    src/MobileManifest.cpp
)

target_include_directories(MobileAssetFormat
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party
        ${CMAKE_SOURCE_DIR}/Packages/glm
)

target_link_libraries(MobileAssetFormat
    PUBLIC
        fmt::fmt
)

set_property(TARGET MobileAssetFormat PROPERTY COMPILE_WARNING_AS_ERROR OFF)
if(MSVC)
    target_compile_options(MobileAssetFormat PRIVATE /WX- /wd4459)
endif()
