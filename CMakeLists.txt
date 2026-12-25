cmake_minimum_required(VERSION 3.16)
project( AprilTools )

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# OpenCV 5 has split calib3d into calib and geometry
find_package( OpenCV REQUIRED COMPONENTS core imgcodecs imgproc videoio OPTIONAL_COMPONENTS calib3d calib geometry )
find_package( Threads REQUIRED )

set(BUILD_SHARED_LIBS OFF)
set(BUILD_EXAMPLES OFF)
set(BUILD_PYTHON_WRAPPER OFF)
add_subdirectory(apriltag)
# a new compiler's warnings about the library shouldn't break our build
set_target_properties( apriltag PROPERTIES COMPILE_WARNING_AS_ERROR OFF )

add_executable( apriltools AprilTools.cc solver.cc )
target_include_directories( apriltools PRIVATE ${OpenCV_INCLUDE_DIRS} )
target_link_libraries( apriltools ${OpenCV_LIBS} apriltag Threads::Threads )
if(WIN32)
  # otherwise, the Windows headers break std::min and std::max
  target_compile_definitions( apriltools PRIVATE NOMINMAX )
endif()

# makes footage with a known camera track for tests/test_tracker.py
add_executable( make_footage tests/make_footage.cc )
target_include_directories( make_footage PRIVATE ${CMAKE_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS} )
target_link_libraries( make_footage ${OpenCV_LIBS} apriltag )
