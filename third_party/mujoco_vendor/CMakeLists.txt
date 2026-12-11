# Using FetchContent causes dependencies of mujoco to leak into with gz-physics.
include(ExternalProject)
set(MUJOCO_INSTALL_DIR "${CMAKE_CURRENT_BINARY_DIR}/install")

include(GNUInstallDirs)

if(WIN32)
    set(MUJOCO_IMPLIB_FILE "${MUJOCO_INSTALL_DIR}/lib/mujoco.lib")
    set(MUJOCO_SHARED_FILE "${MUJOCO_INSTALL_DIR}/bin/mujoco.dll")
    set(MUJOCO_BYPRODUCTS "${MUJOCO_SHARED_FILE}" "${MUJOCO_IMPLIB_FILE}")
elseif(APPLE)
    set(MUJOCO_SHARED_FILE "${MUJOCO_INSTALL_DIR}/lib/libmujoco.dylib")
    set(MUJOCO_BYPRODUCTS "${MUJOCO_SHARED_FILE}")
else()
    set(MUJOCO_SHARED_FILE "${MUJOCO_INSTALL_DIR}/${CMAKE_INSTALL_LIBDIR}/libmujoco.so")
    set(MUJOCO_BYPRODUCTS "${MUJOCO_SHARED_FILE}")
endif()

# MuJoCo fetches its own tinyxml2, which could clash with the system tinyxml2
# used by sdformat on Linux. Since 4.0.0, MuJoCo builds with hidden visibility
# and links libmujoco.so with its own version script (mj* only), so tinyxml2
# stays hidden without a gz-side script; test_mujoco_symbols below checks it.

ExternalProject_Add(
  mujoco_ext
  GIT_REPOSITORY https://github.com/google-deepmind/mujoco
  GIT_TAG 86d5b4407bb22242dfed458c1be8d7e0997ed492 # 4.1.0
  INSTALL_DIR    "${MUJOCO_INSTALL_DIR}"
  BUILD_BYPRODUCTS ${MUJOCO_BYPRODUCTS} # Needed for Ninja
  LOG_BUILD ON
  # MuJoCo's cmake/FindOrFetch.cmake fetches each dependency with git init +
  # fetch, which prints several "hint: Using 'master' as the name for the
  # initial branch" blocks on hosts without init.defaultBranch (e.g. CI).
  # Log the configure step to a file to keep that out of the gz-physics
  # output; with LOG_OUTPUT_ON_FAILURE the full log is still printed on
  # failure.
  LOG_CONFIGURE ON
  LOG_OUTPUT_ON_FAILURE ON
  UPDATE_DISCONNECTED ON # Avoids configure/build steps everytime gz-physics built
  CMAKE_ARGS
    -Wno-dev # Suppress any CMake warnings from mujoco
    -DCMAKE_INSTALL_PREFIX=<INSTALL_DIR>
    -DCMAKE_INSTALL_LIBDIR=${CMAKE_INSTALL_LIBDIR}
    -DBUILD_SHARED_LIBS=ON
    -DMUJOCO_BUILD_EXAMPLES=OFF
    -DMUJOCO_BUILD_TESTS=OFF
    -DMUJOCO_BUILD_SIMULATE=OFF
    -DMUJOCO_TEST_PYTHON_UTIL=OFF
    -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
)

# Create the IMPORTED target for gz-physics to link against
add_library(mujoco_internal INTERFACE)
add_dependencies(mujoco_internal mujoco_ext)

# Create the missing include directory so CMake doesn't complain at configure time
file(MAKE_DIRECTORY "${MUJOCO_INSTALL_DIR}/include")

target_include_directories(mujoco_internal INTERFACE "${MUJOCO_INSTALL_DIR}/include")

if(WIN32)
    # Windows links against the .lib, but needs the .dll at runtime
    target_link_libraries(mujoco_internal INTERFACE "${MUJOCO_IMPLIB_FILE}")
    install(PROGRAMS "${MUJOCO_SHARED_FILE}" DESTINATION bin)
    install(FILES "${MUJOCO_IMPLIB_FILE}" DESTINATION lib)
else()
    # Unix links directly against the .so / .dylib
    target_link_libraries(mujoco_internal INTERFACE "${MUJOCO_SHARED_FILE}")
    install(DIRECTORY "${MUJOCO_INSTALL_DIR}/${CMAKE_INSTALL_LIBDIR}/"
            DESTINATION ${CMAKE_INSTALL_LIBDIR}
            FILES_MATCHING
            PATTERN "*mujoco.so*"
            PATTERN "*mujoco*.dylib*"
    )
endif()

# Create the nice namespace alias for the main project to use. This is also
# what the target would be if mujoco was built/installed externally.
add_library(mujoco::mujoco ALIAS mujoco_internal)

if(BUILD_TESTING)
  enable_testing()
  if(UNIX AND NOT APPLE)
    add_test(NAME test_mujoco_symbols
             COMMAND ${CMAKE_COMMAND} -D LIB_PATH=${MUJOCO_SHARED_FILE} -P ${CMAKE_CURRENT_SOURCE_DIR}/test_symbols.cmake
    )
    set_tests_properties(test_mujoco_symbols PROPERTIES REQUIRED_FILES "${MUJOCO_SHARED_FILE}")
  endif()
endif()
