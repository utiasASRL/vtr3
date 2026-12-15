# casadi >= 3.7 exports the imported target casadi::casadi. Older builds,
# including the utiasASRL/casadi fork used in older VTR docker images, export
# a plain `casadi` target instead. Provide casadi::casadi for those so VTR can
# always link casadi::casadi.
#
# This file is included by vtr_path_planning's own CMakeLists and installed as
# a CONFIG_EXTRAS hook, so packages that find_package(vtr_path_planning) and
# link its exported targets get the same target.
if(NOT TARGET casadi::casadi AND NOT TARGET casadi)
  find_package(casadi REQUIRED)
endif()

if(NOT TARGET casadi::casadi AND TARGET casadi)
  add_library(casadi::casadi INTERFACE IMPORTED)
  target_link_libraries(casadi::casadi INTERFACE casadi)
endif()
