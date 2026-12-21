# Solver/tool demos for BLASFEO / Eigen / HPIPM / qpOASES.
# Build targets: demo_eigen, demo_blasfeo, demo_qpoases, demo_hpipm_dense, demo_hpipm_ocp, demo_compare

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

set(SOLVER_DEMO_INCLUDE_DIRS "${LEGGED_MUJOCO_VENDOR_PREFIX}/include")

function(add_solver_demo name source)
    add_executable(${name} solvers/${source})
    target_compile_features(${name} PRIVATE cxx_std_17)
    target_compile_definitions(${name} PRIVATE LEGGED_MUJOCO_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
    target_include_directories(${name} PRIVATE "${SOLVER_DEMO_INCLUDE_DIRS}")
endfunction()

add_solver_demo(demo_eigen demo_eigen.cpp)
target_link_libraries(demo_eigen PRIVATE Eigen3::Eigen)

add_solver_demo(demo_blasfeo demo_blasfeo.cpp)
target_link_libraries(demo_blasfeo PRIVATE Eigen3::Eigen blasfeo)
target_include_directories(demo_blasfeo PRIVATE "${CMAKE_BINARY_DIR}/third_party/ocs2/ocs2_sqp/blasfeo_colcon/build/include")

add_solver_demo(demo_qpoases demo_qpoases.cpp)
target_link_libraries(demo_qpoases PRIVATE ${qpOASES_LIBRARY})

add_solver_demo(demo_hpipm_dense demo_hpipm_dense.cpp)
target_link_libraries(demo_hpipm_dense PRIVATE hpipm_colcon)

add_solver_demo(demo_hpipm_ocp demo_hpipm_ocp.cpp)
target_link_libraries(demo_hpipm_ocp PRIVATE hpipm_colcon)

add_solver_demo(demo_compare demo_compare.cpp)
target_link_libraries(demo_compare PRIVATE Eigen3::Eigen ${qpOASES_LIBRARY} hpipm_colcon)

add_solver_demo(demo_pinocchio demo_pinocchio.cpp)
target_link_libraries(demo_pinocchio PRIVATE ocs2_centroidal_model ocs2_pinocchio_interface pinocchio::pinocchio)

add_solver_demo(demo_self_collision demo_self_collision.cpp)
target_link_libraries(demo_self_collision PRIVATE ocs2_self_collision ocs2_centroidal_model ocs2_pinocchio_interface ocs2_core pinocchio::pinocchio)
