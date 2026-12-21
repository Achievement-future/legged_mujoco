cmake_minimum_required(VERSION 3.16)
project(legged_modular_controller LANGUAGES CXX)

# Standalone modular-controller reference project.
# Reuses only the generic vendored libraries (MuJoCo / GLFW / Eigen) from the parent
# repository's third_party/install; it does NOT include any header or target from
# the parent repository's src/ or apps/.

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.0)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)
endif()

# Locate the reusable third-party prefix (override with -DMODULAR_VENDOR_PREFIX=...).
set(MODULAR_VENDOR_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/install"
        CACHE PATH "Prefix containing vendored MuJoCo/GLFW/Eigen/libsimulate.a")
get_filename_component(MODULAR_VENDOR_PREFIX "${MODULAR_VENDOR_PREFIX}" ABSOLUTE)
if(NOT EXISTS "${MODULAR_VENDOR_PREFIX}")
    message(FATAL_ERROR
            "Vendored dependency prefix not found: ${MODULAR_VENDOR_PREFIX}\n"
            "Build the parent project's third_party deps first (scripts/build_thirdparty.sh) "
            "or pass -DMODULAR_VENDOR_PREFIX=<prefix>.")
endif()
list(PREPEND CMAKE_PREFIX_PATH "${MODULAR_VENDOR_PREFIX}")
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.23)
    list(APPEND CMAKE_IGNORE_PREFIX_PATH "/opt/openrobots")
endif()

# Resolve vendored shared libs at runtime via inherited DT_RPATH.
add_link_options(-Wl,--disable-new-dtags)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(mujoco CONFIG REQUIRED)
find_package(glfw3 CONFIG QUIET)
find_package(Threads REQUIRED)

# ---- Pure algorithm module: no MuJoCo / GLFW / OCS2 / ROS dependency ----
add_library(example_controller
        src/JointPdStandController.cpp
)
target_include_directories(example_controller PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_compile_features(example_controller PUBLIC cxx_std_17)
target_link_libraries(example_controller PUBLIC Eigen3::Eigen)

# ---- Generic MuJoCo platform layer (local copy, no parent src/ dependency) ----
add_library(standalone_sim
        src/MujocoSim.cpp
)
target_include_directories(standalone_sim PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_compile_features(standalone_sim PUBLIC cxx_std_17)
target_link_libraries(standalone_sim PUBLIC mujoco::mujoco Eigen3::Eigen)

set(MODULAR_SIMULATE_LIB "${MODULAR_VENDOR_PREFIX}/lib/libsimulate.a")
if(glfw3_FOUND AND EXISTS "${MODULAR_SIMULATE_LIB}")
    target_sources(standalone_sim PRIVATE src/MujocoViewer.cpp)
    target_include_directories(standalone_sim PRIVATE
            "${MODULAR_VENDOR_PREFIX}/include/simulate"
            "${MODULAR_VENDOR_PREFIX}/include"
    )
    # libsimulate.a must precede glfw on the link line for static archive symbol resolution.
    target_link_libraries(standalone_sim PUBLIC "${MODULAR_SIMULATE_LIB}" glfw Threads::Threads)
    target_compile_definitions(standalone_sim PUBLIC MODULAR_WITH_VIEWER=1)
    message(STATUS "legged_modular_controller: native MuJoCo viewer enabled")
else()
    message(STATUS "legged_modular_controller: viewer disabled (need GLFW + libsimulate.a)")
endif()

# ---- Thin application shell ----
add_executable(run_pd_stand
        app/run_pd_stand.cpp
)
target_compile_features(run_pd_stand PRIVATE cxx_std_17)
target_compile_definitions(run_pd_stand PRIVATE
        MODULAR_CONTROLLER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)
target_link_libraries(run_pd_stand PRIVATE
        example_controller
        standalone_sim
)
