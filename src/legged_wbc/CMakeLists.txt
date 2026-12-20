add_library(legged_wbc
        src/HoQp.cpp
        src/WbcBase.cpp
        src/HierarchicalWbc.cpp
        src/WeightedWbc.cpp
)

target_include_directories(legged_wbc PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(legged_wbc PUBLIC cxx_std_17)
target_compile_options(legged_wbc PUBLIC ${OCS2_CXX_FLAGS} ${OCS2_PINOCCHIO_FLAGS})
target_compile_definitions(legged_wbc PUBLIC ${OCS2_CXX_DEFINITIONS})

target_link_libraries(legged_wbc PUBLIC
        ocs2_centroidal_model
        ocs2_legged_robot
        pinocchio::pinocchio
)

target_include_directories(legged_wbc PRIVATE ${qpOASES_INCLUDE_DIR})
target_link_libraries(legged_wbc PRIVATE ${qpOASES_LIBRARY})
