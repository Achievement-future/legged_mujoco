# Basic find_package(Boost ...) compatibility shim: OCS2/pinocchio/coal configs
# call find_dependency(Boost COMPONENTS ...) which defaults to module mode.
# The top-level project already loaded the vendored BoostConfig (CONFIG mode)
# and created the Boost:: imported targets at top-level scope.
if(NOT TARGET Boost::headers)
  find_package(Boost CONFIG REQUIRED)
endif()
set(Boost_FOUND TRUE)
foreach(_comp ${Boost_FIND_COMPONENTS})
  string(TOUPPER "${_comp}" _compU)
  if(TARGET Boost::${_comp})
    set(Boost_${_comp}_FOUND TRUE)
    set(Boost_${_compU}_FOUND TRUE)
  else()
    set(Boost_${_comp}_FOUND FALSE)
    set(Boost_${_compU}_FOUND FALSE)
    set(Boost_FOUND FALSE)
  endif()
endforeach()
