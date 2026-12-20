add_library(legged_interface
        src/constraint/EndEffectorLinearConstraint.cpp
        src/constraint/FrictionConeConstraint.cpp
        src/constraint/ZeroForceConstraint.cpp
        src/constraint/NormalVelocityConstraintCppAd.cpp
        src/constraint/ZeroVelocityConstraintCppAd.cpp
        src/constraint/SwingTrajectoryPlanner.cpp
        src/initialization/LeggedRobotInitializer.cpp
        src/SwitchedModelReferenceManager.cpp
        src/LeggedRobotPreComputation.cpp
        src/LeggedInterface.cpp
)

target_include_directories(legged_interface PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(legged_interface PUBLIC cxx_std_17)
target_compile_options(legged_interface PUBLIC ${OCS2_CXX_FLAGS} ${OCS2_PINOCCHIO_FLAGS})
target_compile_definitions(legged_interface PUBLIC ${OCS2_CXX_DEFINITIONS})

target_link_libraries(legged_interface PUBLIC
        ocs2_legged_robot
        ocs2_self_collision
        ocs2_centroidal_model
        ocs2_pinocchio_interface
        ocs2_robotic_tools
        ocs2_core
        ocs2_oc
        ocs2_mpc
        ocs2_ddp
        ocs2_ipm
        ocs2_sqp
        pinocchio::pinocchio
        Boost::filesystem
)
