add_library(example_controller
        src/JointPdStandController.cpp
)

target_include_directories(example_controller PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(example_controller PUBLIC cxx_std_17)
target_link_libraries(example_controller PUBLIC legged_api Eigen3::Eigen)
