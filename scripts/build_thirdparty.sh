#!/usr/bin/env bash
# Build ALL third-party dependencies from the vendored sources in third_party/src
# into the workspace-local prefix third_party/install. No system/ROS/robotpkg
# libraries are used.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/third_party/src"
PREFIX="$ROOT/third_party/install"
BUILD="$ROOT/third_party/build"
JOBS="${JOBS:-4}"          # keep memory usage moderate
PIN_JOBS="${PIN_JOBS:-2}"  # pinocchio templates can be memory hungry

mkdir -p "$PREFIX" "$BUILD"

# Isolate from host ROS/robotpkg environments.
unset CMAKE_PREFIX_PATH LD_LIBRARY_PATH PKG_CONFIG_PATH PYTHONPATH || true
export CMAKE_PREFIX_PATH="$PREFIX"
COMMON_FLAGS=(
  "-DCMAKE_INSTALL_PREFIX=$PREFIX"
  "-DCMAKE_BUILD_TYPE=Release"
  "-DCMAKE_POLICY_VERSION_MINIMUM=3.5"
  "-DCMAKE_IGNORE_PREFIX_PATH=/opt/openrobots;/opt/ros"
)

run_cmake_install() { # <src> <build> [extra cmake args...]
  local srcdir="$1" blddir="$2"; shift 2
  cmake -S "$srcdir" -B "$blddir" "${COMMON_FLAGS[@]}" "$@" > "$blddir.cfg.log" 2>&1
  cmake --build "$blddir" -j"$JOBS" --target install > "$blddir.build.log" 2>&1
}

echo "[1/12] Eigen 3.4.0 (header-only)"
run_cmake_install "$SRC/eigen" "$BUILD/eigen" -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF

echo "[2/12] tinyxml2 9.0.0"
run_cmake_install "$SRC/tinyxml2" "$BUILD/tinyxml2" -DBUILD_SHARED_LIBS=ON

echo "[3/12] console_bridge 1.0.2"
run_cmake_install "$SRC/console_bridge" "$BUILD/console_bridge" -DBUILD_SHARED_LIBS=ON

echo "[4/12] urdfdom_headers 1.1.0"
run_cmake_install "$SRC/urdfdom_headers" "$BUILD/urdfdom_headers"

echo "[5/12] urdfdom 4.0.0"
run_cmake_install "$SRC/urdfdom" "$BUILD/urdfdom" -DBUILD_TESTING=OFF

echo "[6/12] assimp 5.2.2 (minimal: no importers/exporters/tests)"
run_cmake_install "$SRC/assimp" "$BUILD/assimp" \
  -DBUILD_SHARED_LIBS=ON -DASSIMP_BUILD_TESTS=OFF -DASSIMP_BUILD_ASSIMP_TOOLS=OFF \
  -DASSIMP_BUILD_SAMPLES=OFF -DASSIMP_BUILD_ALL_IMPORTERS_BY_DEFAULT=OFF \
  -DASSIMP_BUILD_ALL_EXPORTERS_BY_DEFAULT=OFF -DASSIMP_WARNINGS_AS_ERRORS=OFF \
  -DASSIMP_NO_EXPORT=ON -DASSIMP_BUILD_ZLIB=ON

echo "[7/12] Boost 1.85.0 (selected shared libraries)"
BOOST_SRC="$SRC/boost_1_85_0"
( cd "$BOOST_SRC"
  ./bootstrap.sh --prefix="$PREFIX" \
    --with-libraries=system,filesystem,serialization,thread,chrono,regex,atomic,date_time,log \
    > /tmp/boost_bootstrap.log 2>&1
  ./b2 -j"$JOBS" variant=release link=shared threading=multi runtime-link=shared \
    --prefix="$PREFIX" install > /tmp/boost_build.log 2>&1
)
# Generate CMake CONFIG package files for the installed Boost (b2 layout only
# installs headers/libraries; OCS2/pinocchio request Boost CONFIG components).
mkdir -p "$PREFIX/lib/cmake/Boost-1.85.0"
cat > "$PREFIX/lib/cmake/Boost-1.85.0/BoostConfigVersion.cmake" <<'EOF'
set(PACKAGE_VERSION "1.85.0")
if(PACKAGE_VERSION VERSION_LESS PACKAGE_FIND_VERSION)
  set(PACKAGE_VERSION_COMPATIBLE FALSE)
else()
  set(PACKAGE_VERSION_COMPATIBLE TRUE)
  if(PACKAGE_FIND_VERSION STREQUAL PACKAGE_VERSION)
    set(PACKAGE_VERSION_EXACT TRUE)
  endif()
endif()
EOF
cat > "$PREFIX/lib/cmake/Boost-1.85.0/BoostConfig.cmake" <<'EOF'
set(Boost_VERSION 1.85.0)
set(Boost_VERSION_STRING "1.85.0")
set(Boost_INCLUDE_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../../include")
set(Boost_LIBRARY_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../../lib")
set(_boost_prefix "${CMAKE_CURRENT_LIST_DIR}/../../..")
if(NOT TARGET Boost::headers)
  add_library(Boost::headers INTERFACE IMPORTED)
  set_target_properties(Boost::headers PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${_boost_prefix}/include")
endif()
foreach(_comp system filesystem serialization thread chrono regex atomic date_time log log_setup)
  if(NOT TARGET Boost::${_comp})
    add_library(Boost::${_comp} SHARED IMPORTED)
    set_target_properties(Boost::${_comp} PROPERTIES
      INTERFACE_INCLUDE_DIRECTORIES "${_boost_prefix}/include"
      IMPORTED_LOCATION "${_boost_prefix}/lib/libboost_${_comp}.so.1.85.0"
      IMPORTED_SONAME "libboost_${_comp}.so.1.85.0")
    set(Boost_${_comp}_FOUND TRUE)
    string(TOUPPER "${_comp}" _compU)
    set(Boost_${_compU}_FOUND TRUE)
    set(Boost_LIBRARIES ${Boost_LIBRARIES} Boost::${_comp})
  endif()
endforeach()
set_target_properties(Boost::filesystem PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers;Boost::system")
set_target_properties(Boost::serialization PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers")
set_target_properties(Boost::thread PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers;Boost::chrono;Boost::atomic;Boost::date_time;Boost::system")
set_target_properties(Boost::chrono PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers;Boost::system")
set_target_properties(Boost::regex PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers")
set_target_properties(Boost::atomic PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers")
set_target_properties(Boost::date_time PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers")
set_target_properties(Boost::system PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers")
set_target_properties(Boost::log PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers;Boost::log_setup;Boost::filesystem;Boost::thread;Boost::date_time;Boost::regex;Boost::atomic;Boost::system")
set_target_properties(Boost::log_setup PROPERTIES INTERFACE_LINK_LIBRARIES "Boost::headers;Boost::filesystem;Boost::thread;Boost::date_time;Boost::regex;Boost::atomic;Boost::system")
set(Boost_FOUND TRUE)
foreach(_c ${Boost_FIND_COMPONENTS})
  if(NOT TARGET Boost::${_c})
    set(Boost_FOUND FALSE)
    set(Boost_${_c}_FOUND FALSE)
  else()
    set(Boost_${_c}_FOUND TRUE)
  endif()
endforeach()
EOF

echo "[8/12] qpOASES (legged_control pinned commit)"
run_cmake_install "$SRC/qpOASES" "$BUILD/qpOASES" \
  -DBUILD_SHARED_LIBS=ON -DQPOASES_BUILD_EXAMPLES=OFF

echo "[9/12] coal 3.0.4 (= hpp-fcl successor, collision backend)"
# Disable octomap (unused) and python bindings.
run_cmake_install "$SRC/coal" "$BUILD/coal" \
  -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_TESTING=OFF -DINSTALL_DOCUMENTATION=OFF \
  -DCMAKE_DISABLE_FIND_PACKAGE_octomap=TRUE

echo "[10/12] pinocchio 4.1.0 (URDF + collision/coal, no casadi/autodiff/python)"
# Use a lower parallel level: template-heavy translation units need memory.
cmake -S "$SRC/pinocchio" -B "$BUILD/pinocchio" "${COMMON_FLAGS[@]}" \
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_UTILS=OFF -DBUILD_BENCHMARK=OFF \
  -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_WITH_URDF_SUPPORT=ON -DBUILD_WITH_SDF_SUPPORT=OFF \
  -DBUILD_WITH_COLLISION_SUPPORT=ON -DBUILD_WITH_CASADI_SUPPORT=OFF \
  -DBUILD_WITH_AUTODIFF_SUPPORT=OFF -DBUILD_WITH_CODEGEN_SUPPORT=OFF \
  -DBUILD_WITH_OPENMP_SUPPORT=OFF -DPINOCCHIO_BUILD_VISUALIZERS=OFF \
  > "$BUILD/pinocchio.cfg.log" 2>&1
cmake --build "$BUILD/pinocchio" -j"$PIN_JOBS" --target install > "$BUILD/pinocchio.build.log" 2>&1

echo "[11/13] GLFW 3.4.0 (viewer window backend, X11/Wayland platform libs from OS graphics stack)"
run_cmake_install "$SRC/glfw" "$BUILD/glfw" \
  -DBUILD_SHARED_LIBS=ON -DGLFW_BUILD_WAYLAND=OFF -DGLFW_BUILD_X11=ON \
  -DGLFW_BUILD_EXAMPLES=OFF -DGLFW_BUILD_TESTS=OFF -DGLFW_BUILD_DOCS=OFF

echo "[12/13] MuJoCo 4.2.0 (from source, native simulate UI + vendored deps)"
MJ_DEPS="$SRC/mujoco_deps"
run_cmake_install "$SRC/mujoco" "$BUILD/mujoco" \
  -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=ON -DMUJOCO_BUILD_STUDIO=OFF \
  -DMUJOCO_BUILD_TESTS=OFF -DBUILD_TESTING=OFF -DMUJOCO_TEST_PYTHON_UTIL=OFF \
  -DMUJOCO_WITH_USD=OFF \
  -DFETCHCONTENT_SOURCE_DIR_GLFW3="$SRC/glfw" \
  -DFETCHCONTENT_SOURCE_DIR_LODEPNG="$MJ_DEPS/lodepng" \
  -DFETCHCONTENT_SOURCE_DIR_MARCHINGCUBECPP="$MJ_DEPS/marchingcubecpp" \
  -DFETCHCONTENT_SOURCE_DIR_QHULL="$MJ_DEPS/qhull" \
  -DFETCHCONTENT_SOURCE_DIR_TINYXML2="$MJ_DEPS/tinyxml2" \
  -DFETCHCONTENT_SOURCE_DIR_TINYOBJLOADER="$MJ_DEPS/tinyobjloader" \
  -DFETCHCONTENT_SOURCE_DIR_CCD="$MJ_DEPS/ccd" \
  -DFETCHCONTENT_SOURCE_DIR_MINIZ="$MJ_DEPS/miniz"

echo "[13/13] Done. Third-party prefix: $PREFIX"
echo "       Now build the project:"
echo "       cmake -S \"$ROOT\" -B \"$ROOT/build\" -DCMAKE_BUILD_TYPE=RelWithDebInfo"
echo "       cmake --build \"$ROOT/build\" -j$JOBS"
