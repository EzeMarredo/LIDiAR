# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/uros/micro-ROS-Agent/micro_ros_agent")
  file(MAKE_DIRECTORY "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/uros/micro-ROS-Agent/micro_ros_agent")
endif()
file(MAKE_DIRECTORY
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/micro_ros_agent-prefix"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/micro_ros_agent-prefix/tmp"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/micro_ros_agent-prefix/src/micro_ros_agent-stamp"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/micro_ros_agent-prefix/src"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/micro_ros_agent-prefix/src/micro_ros_agent-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/micro_ros_agent-prefix/src/micro_ros_agent-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/micro_ros_agent-prefix/src/micro_ros_agent-stamp${cfgdir}") # cfgdir has leading slash
endif()
