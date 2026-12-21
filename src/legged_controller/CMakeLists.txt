add_library(legged_controller
        src/TargetTrajectoriesCommand.cpp
        src/GaitReceiver.cpp
        src/LeggedControllerCore.cpp
)

target_include_directories(legged_controller PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(legged_controller PUBLIC cxx_std_17)
target_compile_options(legged_controller PUBLIC ${OCS2_CXX_FLAGS} ${OCS2_PINOCCHIO_FLAGS})
target_compile_definitions(legged_controller PUBLIC ${OCS2_CXX_DEFINITIONS})

target_link_libraries(legged_controller PUBLIC
        legged_api
        legged_interface
        legged_wbc
        legged_estimation
        ocs2_core
        ocs2_oc
        ocs2_mpc
        ocs2_sqp
        ocs2_centroidal_model
        ocs2_pinocchio_interface
        ocs2_legged_robot
        ocs2_robotic_tools
        pinocchio::pinocchio
        Boost::filesystem
)
