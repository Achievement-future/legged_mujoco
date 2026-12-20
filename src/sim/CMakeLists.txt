find_package(mujoco CONFIG REQUIRED)
find_package(glfw3 CONFIG QUIET)

add_library(sim
        src/MujocoSim.cpp
)

target_include_directories(sim PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(sim PUBLIC cxx_std_17)
target_link_libraries(sim PUBLIC mujoco::mujoco Eigen3::Eigen)

set(LEGGED_SIMULATE_LIB "${LEGGED_MUJOCO_VENDOR_PREFIX}/lib/libsimulate.a")
if(glfw3_FOUND AND EXISTS "${LEGGED_SIMULATE_LIB}")
    target_sources(sim PRIVATE src/MujocoViewer.cpp)
    target_include_directories(sim PRIVATE
            "${LEGGED_MUJOCO_VENDOR_PREFIX}/include/simulate"
            "${LEGGED_MUJOCO_VENDOR_PREFIX}/include")
    target_link_libraries(sim PUBLIC glfw Threads::Threads "${LEGGED_SIMULATE_LIB}")
    target_compile_definitions(sim PUBLIC LEGGED_MUJOCO_WITH_VIEWER=1)
    message(STATUS "legged_mujoco: native MuJoCo simulate viewer enabled (libsimulate.a + GLFW)")
else()
    message(STATUS "legged_mujoco: viewer disabled (need GLFW + libsimulate.a from MuJoCo build)")
endif()
