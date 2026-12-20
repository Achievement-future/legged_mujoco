# Locate the vendored qpOASES built from third_party/src/qpOASES.
if(NOT DEFINED LEGGED_MUJOCO_VENDOR_PREFIX)
  set(LEGGED_MUJOCO_VENDOR_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../third_party/install")
endif()
find_path(qpOASES_INCLUDE_DIR qpOASES.hpp PATHS "${LEGGED_MUJOCO_VENDOR_PREFIX}/include" NO_DEFAULT_PATH)
find_library(qpOASES_LIBRARY NAMES qpOASES PATHS "${LEGGED_MUJOCO_VENDOR_PREFIX}/lib" NO_DEFAULT_PATH)
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(qpOASES DEFAULT_MSG qpOASES_INCLUDE_DIR qpOASES_LIBRARY)
