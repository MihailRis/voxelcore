# Makes an application bundle self-contained and signs it.
# Runs at install time. Variables: APP, SIGN_IDENTITY, ENTITLEMENTS

function(run)
    execute_process(COMMAND ${ARGN} RESULT_VARIABLE result
                    OUTPUT_VARIABLE output ERROR_VARIABLE output)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "'${ARGN}' failed:\n${output}")
    endif()
endfunction()

set(EXECUTABLE "${APP}/Contents/MacOS/VoxelCore")
set(FRAMEWORKS "${APP}/Contents/Frameworks")
set(SYSTEM_LIBRARIES "^/usr/lib/" "^/System/")

# Get install names of all non-system libraries the binary is linked with
function(get_linked_libraries binary output_var)
    execute_process(COMMAND otool -L "${binary}" OUTPUT_VARIABLE output
                    COMMAND_ERROR_IS_FATAL ANY)
    string(REGEX MATCHALL "\n\t[^\n]+ \\(compatibility" names "${output}")
    list(TRANSFORM names REPLACE "\n\t(.+) \\(compatibility" "\\1")
    foreach(regex ${SYSTEM_LIBRARIES})
        list(FILTER names EXCLUDE REGEX "${regex}")
    endforeach()
    set(${output_var} ${names} PARENT_SCOPE)
endfunction()

# Copy all non-system libraries into the bundle, including indirect dependencies
file(GET_RUNTIME_DEPENDENCIES
     EXECUTABLES "${EXECUTABLE}"
     RESOLVED_DEPENDENCIES_VAR dependencies
     CONFLICTING_DEPENDENCIES_PREFIX conflicts
     PRE_EXCLUDE_REGEXES ${SYSTEM_LIBRARIES})
# The same library may be referred to by different paths
foreach(name ${conflicts_FILENAMES})
    list(GET conflicts_${name} 0 path)
    list(APPEND dependencies "${path}")
endforeach()
file(REMOVE_RECURSE "${FRAMEWORKS}")
file(MAKE_DIRECTORY "${FRAMEWORKS}")
foreach(path ${dependencies})
    get_filename_component(name "${path}" NAME)
    run(cp -L "${path}" "${FRAMEWORKS}/${name}")
    run(chmod u+w "${FRAMEWORKS}/${name}")
endforeach()

# Make the bundle refer to its own copies only
file(GLOB libraries "${FRAMEWORKS}/*.dylib")
foreach(binary "${EXECUTABLE}" ${libraries})
    get_filename_component(binary_name "${binary}" NAME)
    set(changes)
    get_linked_libraries("${binary}" names)
    foreach(name ${names})
        get_filename_component(library "${name}" NAME)
        if(EXISTS "${FRAMEWORKS}/${library}")
            list(APPEND changes
                 -change "${name}" "@executable_path/../Frameworks/${library}")
        endif()
    endforeach()
    if(NOT binary STREQUAL EXECUTABLE)
        list(APPEND changes -id "@executable_path/../Frameworks/${binary_name}")
    endif()
    run(install_name_tool ${changes} "${binary}")

    get_linked_libraries("${binary}" names)
    list(FILTER names EXCLUDE REGEX "^@executable_path/\\.\\./Frameworks/")
    if(names)
        message(FATAL_ERROR "${binary_name} depends on libraries "
                            "outside of the bundle: ${names}")
    endif()
endforeach()

# The app can not run on a system older than any of its binaries is built for
set(min_version 0)
foreach(binary "${EXECUTABLE}" ${libraries})
    execute_process(COMMAND otool -l "${binary}" OUTPUT_VARIABLE load_commands)
    if(load_commands MATCHES "(minos|LC_VERSION_MIN_MACOSX[^v]*version) ([0-9.]+)"
       AND CMAKE_MATCH_2 VERSION_GREATER min_version)
        set(min_version ${CMAKE_MATCH_2})
    endif()
endforeach()
message(STATUS "Minimum macOS version: ${min_version}")
run(plutil -replace LSMinimumSystemVersion -string "${min_version}"
    "${APP}/Contents/Info.plist")

# Changing libraries paths breaks signatures, and Apple Silicon refuses to run
# unsigned code. Nested code must be signed before the bundle itself.
set(sign codesign --force --sign "${SIGN_IDENTITY}")
if(NOT SIGN_IDENTITY STREQUAL "-")
    # Required for notarization
    list(APPEND sign --timestamp --options runtime)
endif()
foreach(library ${libraries})
    run(${sign} "${library}")
endforeach()
run(${sign} --entitlements "${ENTITLEMENTS}" "${APP}")
run(codesign --verify --deep --strict "${APP}")
