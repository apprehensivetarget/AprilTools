cmake_minimum_required(VERSION 3.16)
project( AprilTools )

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package( OpenCV REQUIRED COMPONENTS core imgcodecs )
find_package( Threads REQUIRED )

set(BUILD_SHARED_LIBS OFF)
set(BUILD_EXAMPLES OFF)
set(BUILD_PYTHON_WRAPPER OFF)
add_subdirectory(apriltag)
# a new compiler's warnings about the library shouldn't break our build
set_target_properties( apriltag PROPERTIES COMPILE_WARNING_AS_ERROR OFF )

add_executable( apriltools AprilTools.cc )
target_include_directories( apriltools PRIVATE ${OpenCV_INCLUDE_DIRS} )
target_link_libraries( apriltools ${OpenCV_LIBS} apriltag Threads::Threads )
