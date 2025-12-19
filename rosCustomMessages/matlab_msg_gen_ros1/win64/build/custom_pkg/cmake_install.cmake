# Install script for directory: C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/install")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/custom_pkg/msg" TYPE FILE FILES
    "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/control_signal.msg"
    "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/encoder_estimate.msg"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/custom_pkg/cmake" TYPE FILE FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/build/custom_pkg/catkin_generated/installspace/custom_pkg-msg-paths.cmake")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include" TYPE DIRECTORY FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/devel/include/custom_pkg")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  execute_process(COMMAND "C:/Users/miniy/AppData/Roaming/MathWorks/MATLAB/R2024b/ros1/win64/venv/Scripts/python.exe" -m compileall "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/devel/lib/site-packages/custom_pkg")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/site-packages" TYPE DIRECTORY FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/devel/lib/site-packages/custom_pkg")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/pkgconfig" TYPE FILE FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/build/custom_pkg/catkin_generated/installspace/custom_pkg.pc")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/custom_pkg/cmake" TYPE FILE FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/build/custom_pkg/catkin_generated/installspace/custom_pkg-msg-extras.cmake")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/custom_pkg/cmake" TYPE FILE FILES
    "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/build/custom_pkg/catkin_generated/installspace/custom_pkgConfig.cmake"
    "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/build/custom_pkg/catkin_generated/installspace/custom_pkgConfig-version.cmake"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/custom_pkg" TYPE FILE FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/package.xml")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include" TYPE DIRECTORY FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/include/")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib" TYPE STATIC_LIBRARY OPTIONAL FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/devel/lib/custom_pkg_matlab.lib")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/bin" TYPE SHARED_LIBRARY FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/devel/bin/custom_pkg_matlab.dll")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/m/" TYPE DIRECTORY FILES "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/m/" FILES_MATCHING REGEX "/[^/]*\\.m$")
endif()

