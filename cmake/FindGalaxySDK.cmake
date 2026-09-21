set(_galaxy_sdk_roots
  "$ENV{GXIAPI_ROOT}"
  "$ENV{Galaxy_ROOT}"
  "$ENV{GALAXYSDK_ROOT}"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/galaxy_sdk"
)

file(
  GLOB _galaxy_sdk_home_roots
  LIST_DIRECTORIES true
  "$ENV{HOME}/Galaxy*/Galaxy_camera"
  "$ENV{HOME}/Downloads/*Galaxy*/Galaxy_camera"
  "$ENV{HOME}/*/Galaxy*/Galaxy_camera"
)
list(APPEND _galaxy_sdk_roots ${_galaxy_sdk_home_roots})
list(APPEND _galaxy_sdk_roots "/opt/Galaxy_camera" "/usr")
list(REMOVE_DUPLICATES _galaxy_sdk_roots)

find_path(
  GalaxySDK_INCLUDE_DIR
  NAMES GxIAPI.h
  HINTS ${_galaxy_sdk_roots}
  PATH_SUFFIXES
    inc
    include
    Galaxy_camera/inc
)

find_library(
  GalaxySDK_LIBRARY
  NAMES gxiapi
  HINTS ${_galaxy_sdk_roots}
  PATH_SUFFIXES
    lib
    lib64
    lib/x86_64
    lib/armv8
    Galaxy_camera/lib
    Galaxy_camera/lib/x86_64
    Galaxy_camera/lib/armv8
)

find_library(
  GalaxySDK_LOG4CPLUS_LIBRARY
  NAMES log4cplus_gx
  HINTS ${_galaxy_sdk_roots}
  PATH_SUFFIXES
    bin
    lib
    lib64
    lib/x86_64
    lib/armv8
    Galaxy_camera/bin
    Galaxy_camera/lib
    Galaxy_camera/lib/x86_64
    Galaxy_camera/lib/armv8
)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(
  GalaxySDK
  DEFAULT_MSG
  GalaxySDK_INCLUDE_DIR
  GalaxySDK_LIBRARY
)

if(GALAXYSDK_FOUND)
  set(GalaxySDK_INCLUDE_DIRS ${GalaxySDK_INCLUDE_DIR})
  set(GalaxySDK_LIBRARIES ${GalaxySDK_LIBRARY})
  if(GalaxySDK_LOG4CPLUS_LIBRARY)
    list(APPEND GalaxySDK_LIBRARIES ${GalaxySDK_LOG4CPLUS_LIBRARY})
  endif()
endif()

mark_as_advanced(GalaxySDK_INCLUDE_DIR GalaxySDK_LIBRARY GalaxySDK_LOG4CPLUS_LIBRARY)
