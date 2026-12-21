add_executable(run_sim run_sim.cpp)

target_compile_features(run_sim PRIVATE cxx_std_17)
target_compile_options(run_sim PRIVATE ${OCS2_CXX_FLAGS} ${OCS2_PINOCCHIO_FLAGS})
target_compile_definitions(run_sim PRIVATE
        ${OCS2_CXX_DEFINITIONS}
        LEGGED_MUJOCO_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)

target_link_libraries(run_sim PRIVATE
        legged_controller
        sim
        ocs2_core
)

add_executable(test_hoqp test_hoqp.cpp)
target_compile_features(test_hoqp PRIVATE cxx_std_17)
target_compile_options(test_hoqp PRIVATE ${OCS2_CXX_FLAGS} ${OCS2_PINOCCHIO_FLAGS})
target_compile_definitions(test_hoqp PRIVATE ${OCS2_CXX_DEFINITIONS})
target_link_libraries(test_hoqp PRIVATE legged_wbc)

add_executable(run_pd_stand run_pd_stand.cpp)
target_compile_features(run_pd_stand PRIVATE cxx_std_17)
target_compile_definitions(run_pd_stand PRIVATE LEGGED_MUJOCO_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(run_pd_stand PRIVATE example_controller sim ocs2_core)
