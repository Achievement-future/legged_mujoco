add_library(legged_estimation
        src/StateEstimateBase.cpp
        src/LinearKalmanFilter.cpp
        src/FromGroundTruthEstimate.cpp
)

target_include_directories(legged_estimation PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(legged_estimation PUBLIC cxx_std_17)
target_compile_options(legged_estimation PUBLIC ${OCS2_CXX_FLAGS} ${OCS2_PINOCCHIO_FLAGS})
target_compile_definitions(legged_estimation PUBLIC ${OCS2_CXX_DEFINITIONS})

target_link_libraries(legged_estimation PUBLIC
        ocs2_centroidal_model
        ocs2_legged_robot
        ocs2_pinocchio_interface
        ocs2_robotic_tools
        ocs2_core
        pinocchio::pinocchio
        Boost::filesystem
)
