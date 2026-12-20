if(NOT TARGET ocs2_robotic_assets)
  add_library(ocs2_robotic_assets INTERFACE)
  target_include_directories(ocs2_robotic_assets INTERFACE
      "${CMAKE_CURRENT_LIST_DIR}/../third_party/ocs2/ocs2_robotic_assets/include")
endif()
set(ocs2_robotic_assets_FOUND TRUE)
set(ocs2_robotic_assets_TARGETS ocs2_robotic_assets)
