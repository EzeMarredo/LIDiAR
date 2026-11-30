# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent")
  file(MAKE_DIRECTORY "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent")
endif()
file(MAKE_DIRECTORY
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build/uagent-prefix"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build/uagent-prefix/tmp"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build/uagent-prefix/src/uagent-stamp"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build/uagent-prefix/src"
  "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build/uagent-prefix/src/uagent-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build/uagent-prefix/src/uagent-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/eze/Desktop/Clases_ROS/micro_ros_ws/src/build/micro_ros_agent/agent/src/xrceagent-build/uagent-prefix/src/uagent-stamp${cfgdir}") # cfgdir has leading slash
endif()
