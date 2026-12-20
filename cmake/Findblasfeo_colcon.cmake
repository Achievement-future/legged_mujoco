# BLASFEO is built from source via third_party/ocs2/ocs2_sqp/blasfeo_colcon
# (added before hpipm_colcon). The normal target 'blasfeo' is globally visible.
if(NOT TARGET blasfeo)
  message(FATAL_ERROR "blasfeo target not defined; add_subdirectory(blasfeo_colcon) first")
endif()
set(BLASFEO_PATH "${CMAKE_INSTALL_PREFIX}")
set(blasfeo_colcon_FOUND TRUE)
set(blasfeo_colcon_TARGETS blasfeo)
