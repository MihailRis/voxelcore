cmake_minimum_required(VERSION 3.5)
project(VoxelCore)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

execute_process(COMMAND ${CMAKE_COMMAND} --version)

option(VOXELENGINE_BUILD_APPDIR "Pack linux build" OFF)
option(VOXELENGINE_BUILD_MACOS_APP "Build macOS application bundle" OFF)
option(VOXELENGINE_BUILD_TESTS "Build tests" OFF)

add_compile_definitions(VC_BUILD_NAME="${VC_BUILD_NAME}")

set(VC_VERSION_PATCH "" CACHE STRING "Engine version patch number")
if(NOT VC_VERSION_PATCH STREQUAL "")
    if(NOT VC_VERSION_PATCH MATCHES "^[0-9]+$")
        message(FATAL_ERROR "invalid VC_VERSION_PATCH: '${VC_VERSION_PATCH}'")
    endif()
    add_compile_definitions(VC_VERSION_PATCH=${VC_VERSION_PATCH})
endif()

# Need for static compilation on Windows with MSVC clang TODO: Make single build
# on Windows to avoid dependence on combinations of platforms and compilers and
# make it independent
if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
    # We use two types linking: for clang build is static (vcpkg triplet
    # x64-windows-static) and for msvc build is dynamic linking (vcpkg triplet
    # x64-windows) By default CMAKE_MSVC_RUNTIME_LIBRARY set by
    # MultiThreaded$<$<CONFIG:Debug>:Debug>DLL
    if(VCPKG_TARGET_TRIPLET MATCHES "static")
        # Need for MSVC clang
        set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
    endif()
endif()

add_subdirectory(src)
add_executable(VoxelCore src/main.cpp)

if(VOXELENGINE_BUILD_APPDIR)
    include(${CMAKE_CURRENT_SOURCE_DIR}/dev/cmake/BuildAppdir.cmake)
endif()

set(VOXELENGINE_RES_DIR $<TARGET_FILE_DIR:VoxelCore>/res)
if(APPLE AND VOXELENGINE_BUILD_MACOS_APP)
    include(${CMAKE_CURRENT_SOURCE_DIR}/dev/cmake/BuildMacApp.cmake)
    set(VOXELENGINE_RES_DIR
        $<TARGET_BUNDLE_CONTENT_DIR:VoxelCore>/Resources/res)
endif()

target_link_libraries(VoxelCore PRIVATE VoxelCoreSrc
                                          $<$<PLATFORM_ID:Windows>:winmm>)

target_link_options(VoxelCore PRIVATE $<$<CXX_COMPILER_ID:GNU>:-no-pie>)

# Deploy res to build dir
add_custom_command(
    TARGET VoxelCore
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_CURRENT_SOURCE_DIR}/res ${VOXELENGINE_RES_DIR})

if(VOXELENGINE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()

add_subdirectory(vctest)
