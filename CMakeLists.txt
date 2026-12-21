cmake_minimum_required(VERSION 3.16)
project(legged_mujoco LANGUAGES CXX C)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Keep all install artifacts inside this workspace.
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/third_party/install" CACHE PATH "" FORCE)
endif()

# We do not build upstream unit tests by default.
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)

# Upstream OCS2 packages declare old CMake minimums; allow them under CMake 4.x.
if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.0)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)
endif()

set(LEGGED_MUJOCO_VENDOR_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/third_party/install")
list(PREPEND CMAKE_PREFIX_PATH "${LEGGED_MUJOCO_VENDOR_PREFIX}")
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.23)
    list(APPEND CMAKE_IGNORE_PREFIX_PATH "/opt/openrobots")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# Use DT_RPATH (inherited transitively) so binaries only ever resolve the
# vendored libraries in third_party/install, not system copies with the same SONAME.
add_link_options(-Wl,--disable-new-dtags)

set(Boost_USE_DEBUG_RUNTIME OFF CACHE BOOL "" FORCE)
set(Boost_USE_STATIC_LIBS OFF CACHE BOOL "" FORCE)
find_package(Boost CONFIG REQUIRED COMPONENTS
        system filesystem serialization thread chrono regex atomic date_time log log_setup)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED)
find_package(pinocchio REQUIRED)
find_package(urdfdom REQUIRED)
find_package(qpOASES REQUIRED)

# Generate the ocs2_robotic_assets path header (normally done by its catkin/ament CMake).
set(_assets_in "${CMAKE_CURRENT_SOURCE_DIR}/third_party/ocs2/ocs2_robotic_assets/include/ocs2_robotic_assets/package_path.h.in")
set(_assets_out "${CMAKE_CURRENT_SOURCE_DIR}/third_party/ocs2/ocs2_robotic_assets/include/ocs2_robotic_assets/package_path.h")
file(READ "${_assets_in}" _assets_content)
string(REPLACE "@PROJECT_SOURCE_DIR@"
        "${CMAKE_CURRENT_SOURCE_DIR}/third_party/ocs2/ocs2_robotic_assets"
        _assets_content "${_assets_content}")
file(WRITE "${_assets_out}" "${_assets_content}")

# ---------------------------------------------------------------------------
# OCS2 (ROS-free subset, de-ament-ed via cmake/Find*.cmake shims)
# ---------------------------------------------------------------------------
add_subdirectory(third_party/ocs2/ocs2_thirdparty)
add_subdirectory(third_party/ocs2/ocs2_core)
add_subdirectory(third_party/ocs2/ocs2_oc)
add_subdirectory(third_party/ocs2/ocs2_qp_solver)
add_subdirectory(third_party/ocs2/ocs2_mpc)
add_subdirectory(third_party/ocs2/ocs2_ddp)
add_subdirectory(third_party/ocs2/ocs2_slp)
set(LEGGED_BLASFEO_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/src/blasfeo")
set(LEGGED_HPIPM_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/src/hpipm")
set(FETCHCONTENT_SOURCE_DIR_BLASFEODOWNLOAD "${LEGGED_BLASFEO_SRC_DIR}" CACHE PATH "" FORCE)
set(FETCHCONTENT_SOURCE_DIR_HPIPMDOWNLOAD "${LEGGED_HPIPM_SRC_DIR}" CACHE PATH "" FORCE)
set(OCS2_USE_SYSTEM_BLASFEO OFF CACHE BOOL "" FORCE)
set(OCS2_USE_SYSTEM_HPIPM OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/ocs2/ocs2_sqp/blasfeo_colcon)
add_subdirectory(third_party/ocs2/ocs2_sqp/hpipm_colcon)
add_subdirectory(third_party/ocs2/ocs2_sqp/ocs2_sqp)
add_subdirectory(third_party/ocs2/ocs2_ipm)
add_subdirectory(third_party/ocs2/ocs2_robotic_tools)
add_subdirectory(third_party/ocs2/ocs2_python_interface)
add_subdirectory(third_party/ocs2/ocs2_pinocchio_interface)
add_subdirectory(third_party/ocs2/ocs2_sphere_approximation)
add_subdirectory(third_party/ocs2/ocs2_centroidal_model)
add_subdirectory(third_party/ocs2/ocs2_self_collision)
add_subdirectory(third_party/ocs2/ocs2_legged_robot)

# ---------------------------------------------------------------------------
# Extracted legged_control core (ROS-free)
# ---------------------------------------------------------------------------
add_subdirectory(src/legged_interface)
add_subdirectory(src/legged_wbc)
add_subdirectory(src/legged_estimation)
add_subdirectory(src/legged_controller)
add_subdirectory(src/legged_api)
add_subdirectory(src/example_controller)
add_subdirectory(src/sim)
add_subdirectory(apps)

add_subdirectory(examples)
