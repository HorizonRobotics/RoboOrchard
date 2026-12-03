# Project RoboOrchard
#
# Copyright (c) 2024-2026 Horizon Robotics. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
# implied. See the License for the specific language governing
# permissions and limitations under the License.

# Unitree SDK2 is supplied by the build environment, never downloaded implicitly.
set(UNITREE_SDK_ROOT "$ENV{UNITREE_SDK_ROOT}" CACHE PATH
  "Unitree SDK2 distribution root")

find_path(UnitreeSDK2_INCLUDE_DIR unitree/robot/channel/channel_factory.hpp
  HINTS "${UNITREE_SDK_ROOT}/include" "$ENV{UNITREE_SDK_ROOT}/include")
find_path(UnitreeSDK2_DDS_INCLUDE_DIR dds/dds.h
  HINTS
    "${UNITREE_SDK_ROOT}/thirdparty/include"
    "$ENV{UNITREE_SDK_ROOT}/thirdparty/include")
find_path(UnitreeSDK2_DDSCXX_INCLUDE_DIR dds/dds.hpp
  HINTS
    "${UNITREE_SDK_ROOT}/thirdparty/include/ddscxx"
    "$ENV{UNITREE_SDK_ROOT}/thirdparty/include/ddscxx")
find_library(UnitreeSDK2_LIBRARY NAMES unitree_sdk2
  HINTS
    "${UNITREE_SDK_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}"
    "${UNITREE_SDK_ROOT}/lib"
    "$ENV{UNITREE_SDK_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}"
    "$ENV{UNITREE_SDK_ROOT}/lib")
find_library(UnitreeSDK2_DDS_LIBRARY NAMES ddsc
  HINTS
    "${UNITREE_SDK_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}"
    "${UNITREE_SDK_ROOT}/thirdparty/lib"
    "$ENV{UNITREE_SDK_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}"
    "$ENV{UNITREE_SDK_ROOT}/thirdparty/lib")
find_library(UnitreeSDK2_DDSCXX_LIBRARY NAMES ddscxx
  HINTS
    "${UNITREE_SDK_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}"
    "${UNITREE_SDK_ROOT}/thirdparty/lib"
    "$ENV{UNITREE_SDK_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}"
    "$ENV{UNITREE_SDK_ROOT}/thirdparty/lib")

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(UnitreeSDK2
  REASON_FAILURE_MESSAGE
    "Set UNITREE_SDK_ROOT (cache or environment variable) to an extracted unitree_sdk2 tree."
  REQUIRED_VARS
    UnitreeSDK2_INCLUDE_DIR
    UnitreeSDK2_DDS_INCLUDE_DIR
    UnitreeSDK2_DDSCXX_INCLUDE_DIR
    UnitreeSDK2_LIBRARY
    UnitreeSDK2_DDS_LIBRARY
    UnitreeSDK2_DDSCXX_LIBRARY)

if(UnitreeSDK2_FOUND)
  get_filename_component(
    UnitreeSDK2_LIBRARY_DIR "${UnitreeSDK2_LIBRARY}" DIRECTORY)
  get_filename_component(
    UnitreeSDK2_DDS_LIBRARY_DIR "${UnitreeSDK2_DDS_LIBRARY}" DIRECTORY)

  if(NOT TARGET UnitreeSDK2::SDK)
    add_library(UnitreeSDK2::SDK INTERFACE IMPORTED)
    set_target_properties(UnitreeSDK2::SDK PROPERTIES
      INTERFACE_INCLUDE_DIRECTORIES
        "${UnitreeSDK2_INCLUDE_DIR};${UnitreeSDK2_DDS_INCLUDE_DIR};${UnitreeSDK2_DDSCXX_INCLUDE_DIR}"
      INTERFACE_LINK_LIBRARIES
        "${UnitreeSDK2_LIBRARY};${UnitreeSDK2_DDSCXX_LIBRARY};${UnitreeSDK2_DDS_LIBRARY};Threads::Threads")
  endif()
endif()
