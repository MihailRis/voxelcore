# Builds VoxelCore as a macOS application bundle.
#
# cmake --install <build dir> --prefix <dir>  - create self-contained VoxelCore.app
# cpack --config <build dir>/CPackConfig.cmake - create a .dmg disk image

set(VOXELENGINE_MACOS_SIGN_IDENTITY "-" CACHE STRING
    "Code signing identity, '-' is for ad-hoc signing")

set(MACOS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/dev/macos)

# Engine version is defined in the sources
file(READ ${CMAKE_CURRENT_SOURCE_DIR}/src/constants.hpp constants)
foreach(part MAJOR MINOR)
    if(NOT constants MATCHES "ENGINE_VERSION_${part} = ([0-9]+)")
        message(FATAL_ERROR "could not read ENGINE_VERSION_${part}")
    endif()
    set(version_${part} ${CMAKE_MATCH_1})
endforeach()
set(app_version "${version_MAJOR}.${version_MINOR}")
if(NOT VC_VERSION_PATCH STREQUAL "")
    string(APPEND app_version ".${VC_VERSION_PATCH}")
endif()

set(app_icon ${CMAKE_CURRENT_BINARY_DIR}/VoxelCore.icns)
add_custom_command(
    OUTPUT ${app_icon}
    COMMAND ${MACOS_DIR}/make_icns.sh ${CMAKE_CURRENT_SOURCE_DIR}/dev/VoxelCore.png
            ${app_icon}
    DEPENDS ${MACOS_DIR}/make_icns.sh ${CMAKE_CURRENT_SOURCE_DIR}/dev/VoxelCore.png
    VERBATIM)
target_sources(VoxelCore PRIVATE ${app_icon})
set_source_files_properties(${app_icon} PROPERTIES MACOSX_PACKAGE_LOCATION Resources)

set_target_properties(
    VoxelCore
    PROPERTIES MACOSX_BUNDLE ON
               MACOSX_BUNDLE_INFO_PLIST ${MACOS_DIR}/Info.plist.in
               MACOSX_BUNDLE_BUNDLE_NAME VoxelCore
               MACOSX_BUNDLE_GUI_IDENTIFIER io.github.mihailris.voxelcore
               MACOSX_BUNDLE_ICON_FILE VoxelCore.icns
               MACOSX_BUNDLE_SHORT_VERSION_STRING ${app_version}
               MACOSX_BUNDLE_BUNDLE_VERSION ${app_version})

install(TARGETS VoxelCore BUNDLE DESTINATION .)
install(CODE "
    set(APP \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/VoxelCore.app\")
    set(SIGN_IDENTITY \"${VOXELENGINE_MACOS_SIGN_IDENTITY}\")
    set(ENTITLEMENTS \"${MACOS_DIR}/entitlements.plist\")
    include(\"${CMAKE_CURRENT_SOURCE_DIR}/dev/cmake/PackageMacApp.cmake\")
")
if(VOXELENGINE_MACOS_SIGN_IDENTITY STREQUAL "-")
    install(FILES "${MACOS_DIR}/How to open.txt" DESTINATION .)
endif()

set(CPACK_GENERATOR DragNDrop)
set(CPACK_PACKAGE_NAME VoxelCore)
set(CPACK_PACKAGE_VERSION ${app_version})
set(CPACK_PACKAGE_FILE_NAME VoxelCoreMacApp)
set(CPACK_DMG_VOLUME_NAME VoxelCore)
set(CPACK_DMG_FORMAT UDZO)
set(CPACK_PACKAGE_ICON ${app_icon})
include(CPack)
