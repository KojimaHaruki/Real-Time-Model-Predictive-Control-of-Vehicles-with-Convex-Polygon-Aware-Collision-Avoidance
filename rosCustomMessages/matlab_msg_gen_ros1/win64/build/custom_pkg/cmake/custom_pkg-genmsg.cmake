# generated from genmsg/cmake/pkg-genmsg.cmake.em

message(STATUS "custom_pkg: 2 messages, 0 services")

set(MSG_I_FLAGS "-Icustom_pkg:C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg;-Istd_msgs:C:/Program Files/MATLAB/R2024b/sys/ros1/win64/ros1/share/std_msgs/cmake/../msg;-Istd_msgs:C:/Program Files/MATLAB/R2024b/sys/ros1/win64/ros1/share/std_msgs/cmake/../msg")

# Find all generators
find_package(gencpp REQUIRED)
find_package(genpy REQUIRED)

add_custom_target(custom_pkg_generate_messages ALL)

# verify that message/service dependencies have not changed since configure



get_filename_component(_filename "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/control_signal.msg" NAME_WE)
add_custom_target(_custom_pkg_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "custom_pkg" "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/control_signal.msg" "std_msgs/Header"
)

get_filename_component(_filename "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/encoder_estimate.msg" NAME_WE)
add_custom_target(_custom_pkg_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "custom_pkg" "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/encoder_estimate.msg" ""
)

#
#  langs = gencpp;genpy
#

### Section generating for lang: gencpp
### Generating Messages
_generate_msg_cpp(custom_pkg
  "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/control_signal.msg"
  "${MSG_I_FLAGS}"
  "C:/Program Files/MATLAB/R2024b/sys/ros1/win64/ros1/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/custom_pkg
)
_generate_msg_cpp(custom_pkg
  "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/encoder_estimate.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/custom_pkg
)

### Generating Services

### Generating Module File
_generate_module_cpp(custom_pkg
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/custom_pkg
  "${ALL_GEN_OUTPUT_FILES_cpp}"
)

add_custom_target(custom_pkg_generate_messages_cpp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_cpp}
)
add_dependencies(custom_pkg_generate_messages custom_pkg_generate_messages_cpp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/control_signal.msg" NAME_WE)
add_dependencies(custom_pkg_generate_messages_cpp _custom_pkg_generate_messages_check_deps_${_filename})
get_filename_component(_filename "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/encoder_estimate.msg" NAME_WE)
add_dependencies(custom_pkg_generate_messages_cpp _custom_pkg_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(custom_pkg_gencpp)
add_dependencies(custom_pkg_gencpp custom_pkg_generate_messages_cpp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS custom_pkg_generate_messages_cpp)

### Section generating for lang: genpy
### Generating Messages
_generate_msg_py(custom_pkg
  "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/control_signal.msg"
  "${MSG_I_FLAGS}"
  "C:/Program Files/MATLAB/R2024b/sys/ros1/win64/ros1/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/custom_pkg
)
_generate_msg_py(custom_pkg
  "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/encoder_estimate.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/custom_pkg
)

### Generating Services

### Generating Module File
_generate_module_py(custom_pkg
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/custom_pkg
  "${ALL_GEN_OUTPUT_FILES_py}"
)

add_custom_target(custom_pkg_generate_messages_py
  DEPENDS ${ALL_GEN_OUTPUT_FILES_py}
)
add_dependencies(custom_pkg_generate_messages custom_pkg_generate_messages_py)

# add dependencies to all check dependencies targets
get_filename_component(_filename "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/control_signal.msg" NAME_WE)
add_dependencies(custom_pkg_generate_messages_py _custom_pkg_generate_messages_check_deps_${_filename})
get_filename_component(_filename "C:/ParkingSimulation/rosCustomMessages/matlab_msg_gen_ros1/win64/src/custom_pkg/msg/encoder_estimate.msg" NAME_WE)
add_dependencies(custom_pkg_generate_messages_py _custom_pkg_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(custom_pkg_genpy)
add_dependencies(custom_pkg_genpy custom_pkg_generate_messages_py)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS custom_pkg_generate_messages_py)



if(gencpp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/custom_pkg)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/custom_pkg
    DESTINATION ${gencpp_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_cpp)
  add_dependencies(custom_pkg_generate_messages_cpp std_msgs_generate_messages_cpp)
endif()
if(TARGET std_msgs_generate_messages_cpp)
  add_dependencies(custom_pkg_generate_messages_cpp std_msgs_generate_messages_cpp)
endif()

if(genpy_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/custom_pkg)
  install(CODE "execute_process(COMMAND \"C:/Users/miniy/AppData/Roaming/MathWorks/MATLAB/R2024b/ros1/win64/venv/Scripts/python.exe\" -m compileall \"${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/custom_pkg\")")
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/custom_pkg
    DESTINATION ${genpy_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_py)
  add_dependencies(custom_pkg_generate_messages_py std_msgs_generate_messages_py)
endif()
if(TARGET std_msgs_generate_messages_py)
  add_dependencies(custom_pkg_generate_messages_py std_msgs_generate_messages_py)
endif()
