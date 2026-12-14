cmake_minimum_required(VERSION 3.22)
project(xrprobe CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Khronos OpenXR loader (built as a subdirectory).
# third_party lives at android-pico-sender/third_party = 4 levels up from cpp/.
add_subdirectory(
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../third_party/OpenXR-SDK-main
    ${CMAKE_CURRENT_BINARY_DIR}/openxr-sdk
)

add_library(xrprobe SHARED probe.cpp)

target_compile_definitions(xrprobe PRIVATE
    XR_USE_PLATFORM_ANDROID
    XR_USE_GRAPHICS_API_OPENGL_ES
)

target_include_directories(xrprobe PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../third_party/OpenXR-SDK-main/include
)

target_link_libraries(xrprobe
    openxr_loader
    EGL
    GLESv2
    android
    log
)
