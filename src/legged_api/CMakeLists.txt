add_library(legged_api INTERFACE)
target_include_directories(legged_api INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(legged_api INTERFACE cxx_std_17)
target_link_libraries(legged_api INTERFACE Eigen3::Eigen)
