cmake_minimum_required(VERSION 3.16)
project(ifoc_control LANGUAGES CXX)

include(GNUInstallDirs)

option(BUILD_STANDALONE "Build the standalone CLI executable" ON)
option(BUILD_ROS2 "Build the ROS 2 node when ROS 2 dependencies are available" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

file(GLOB IFOC_DSDL_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/libcanard_dronecan/dsdl/ifoc/*.cpp"
)

set(HCAN_VENDOR_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/third_party/hcan)

if(WIN32)
  if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(HCAN_WINDOWS_ARCH x64)
  else()
    set(HCAN_WINDOWS_ARCH x86)
  endif()

  add_library(hcan_vendor SHARED IMPORTED GLOBAL)
  set_target_properties(hcan_vendor PROPERTIES
    IMPORTED_IMPLIB "${HCAN_VENDOR_ROOT}/windows/${HCAN_WINDOWS_ARCH}/HCanbus.lib"
    IMPORTED_LOCATION "${HCAN_VENDOR_ROOT}/windows/${HCAN_WINDOWS_ARCH}/HCanbus.dll"
    INTERFACE_INCLUDE_DIRECTORIES "${HCAN_VENDOR_ROOT}/include/windows"
  )
elseif(UNIX AND NOT APPLE)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
    set(HCAN_LINUX_VARIANT "ubuntu22-x86_64" CACHE STRING "Bundled HCAN Linux library variant")
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(HCAN_LINUX_VARIANT "arm64" CACHE STRING "Bundled HCAN Linux library variant")
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(armv7l|armhf)$")
    set(HCAN_LINUX_VARIANT "armhf" CACHE STRING "Bundled HCAN Linux library variant")
  else()
    message(FATAL_ERROR "Unsupported Linux architecture for bundled HCAN SDK: ${CMAKE_SYSTEM_PROCESSOR}")
  endif()

  set(HCAN_LINUX_LIB_DIR "${HCAN_VENDOR_ROOT}/linux/${HCAN_LINUX_VARIANT}")
  if(EXISTS "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so")
    set(HCAN_LINUX_USB_LIBRARY "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so")
  elseif(EXISTS "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so.0")
    set(HCAN_LINUX_USB_LIBRARY "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so.0")
  elseif(EXISTS "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so.0.3.0")
    set(HCAN_LINUX_USB_LIBRARY "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so.0.3.0")
  else()
    message(FATAL_ERROR "Bundled HCAN Linux USB library not found in ${HCAN_LINUX_LIB_DIR}")
  endif()

  add_library(hcan_usb_vendor SHARED IMPORTED GLOBAL)
  set_target_properties(hcan_usb_vendor PROPERTIES
    IMPORTED_LOCATION "${HCAN_LINUX_USB_LIBRARY}"
  )

  add_library(hcan_vendor SHARED IMPORTED GLOBAL)
  set_target_properties(hcan_vendor PROPERTIES
    IMPORTED_LOCATION "${HCAN_LINUX_LIB_DIR}/libcanbus.so"
    INTERFACE_INCLUDE_DIRECTORIES "${HCAN_VENDOR_ROOT}/include/linux"
    INTERFACE_LINK_LIBRARIES "hcan_usb_vendor"
  )
else()
  message(FATAL_ERROR "HCAN backend currently supports Windows and Linux only")
endif()

set(HAVE_ROS2 FALSE)
if(BUILD_ROS2)
  find_package(ament_cmake QUIET)
  find_package(rclcpp QUIET)

  if(ament_cmake_FOUND AND rclcpp_FOUND)
    set(HAVE_ROS2 TRUE)
    message(STATUS "ROS 2 support enabled")
  else()
    message(STATUS "ROS 2 dependencies not found, building standalone targets only")
  endif()
endif()

add_library(ifoc_core
  src/core/can_types.cpp
  src/core/runtime_config_loader.cpp
  src/core/can_device_factory.cpp
  src/core/can_device_worker.cpp
  src/core/motor_controller.cpp
  src/ipc/backend_server.cpp
  src/dronecan/dronecan_master.cpp
  src/HAL/hcan_device.cpp
  src/HAL/socket_can_device.cpp
  third_party/libcanard_dronecan/canard_dronecan.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/NodeStatus.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/GetNodeInfo_request.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/GetNodeInfo_response.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/HardwareVersion.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/SoftwareVersion.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/param/Empty.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/param/GetSet_request.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/param/GetSet_response.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/param/NumericValue.cpp
  third_party/libcanard_dronecan/dsdl/uavcan/protocol/param/Value.cpp
  ${IFOC_DSDL_SOURCES}
)

target_include_directories(ifoc_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/libcanard_dronecan
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/libcanard_dronecan/dsdl
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/libcanard_dronecan/dsdl/uavcan/protocol
)

target_link_libraries(ifoc_core
  PUBLIC
    Threads::Threads
    yaml-cpp
    hcan_vendor
)

target_compile_features(ifoc_core PUBLIC cxx_std_17)
target_compile_definitions(ifoc_core
  PUBLIC
    IFOC_CONTROL_DEFAULT_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/config.yaml"
    IFOC_ROS2_CONTROL_DEFAULT_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/config.yaml"
  PRIVATE
    CANARD_ENABLE_CANFD=1
)

if(BUILD_STANDALONE)
  add_executable(ifoc_control_cli src/apps/standalone_main.cpp)
  target_link_libraries(ifoc_control_cli PRIVATE ifoc_core)
endif()

if(HAVE_ROS2)
  add_executable(ifoc_control_node src/apps/ros2_main.cpp)
  target_link_libraries(ifoc_control_node ifoc_core)
  ament_target_dependencies(ifoc_control_node rclcpp)

  install(TARGETS ifoc_control_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(BUILD_STANDALONE)
  if(WIN32)
    add_custom_command(TARGET ifoc_control_cli POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:hcan_vendor>
        $<TARGET_FILE_DIR:ifoc_control_cli>
    )
  elseif(UNIX AND NOT APPLE)
    set_target_properties(ifoc_control_cli PROPERTIES
      BUILD_RPATH "${HCAN_LINUX_LIB_DIR}"
      INSTALL_RPATH "\$ORIGIN/../lib"
    )
  endif()
endif()

if(HAVE_ROS2)
  if(WIN32)
    add_custom_command(TARGET ifoc_control_node POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:hcan_vendor>
        $<TARGET_FILE_DIR:ifoc_control_node>
    )
  elseif(UNIX AND NOT APPLE)
    set_target_properties(ifoc_control_node PROPERTIES
      BUILD_RPATH "${HCAN_LINUX_LIB_DIR}"
      INSTALL_RPATH "\$ORIGIN/.."
    )
  endif()
endif()

install(TARGETS ifoc_core
  EXPORT ifoc_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

if(BUILD_STANDALONE)
  install(TARGETS ifoc_control_cli
    DESTINATION ${CMAKE_INSTALL_BINDIR}
  )
endif()

install(DIRECTORY include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY third_party/hcan/include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/vendor/hcan
)

if(WIN32)
  install(FILES
    "${HCAN_VENDOR_ROOT}/windows/${HCAN_WINDOWS_ARCH}/HCanbus.dll"
    DESTINATION ${CMAKE_INSTALL_BINDIR}
  )
  if(HAVE_ROS2)
    install(FILES
      "${HCAN_VENDOR_ROOT}/windows/${HCAN_WINDOWS_ARCH}/HCanbus.dll"
      DESTINATION lib/${PROJECT_NAME}
    )
  endif()
elseif(UNIX AND NOT APPLE)
  set(HCAN_LINUX_INSTALL_FILES
    "${HCAN_LINUX_LIB_DIR}/libcanbus.so"
  )
  foreach(libusb_candidate
      "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so"
      "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so.0"
      "${HCAN_LINUX_LIB_DIR}/libusb-1.0.so.0.3.0")
    if(EXISTS "${libusb_candidate}")
      list(APPEND HCAN_LINUX_INSTALL_FILES "${libusb_candidate}")
    endif()
  endforeach()

  install(FILES ${HCAN_LINUX_INSTALL_FILES}
    DESTINATION ${CMAKE_INSTALL_LIBDIR}
  )
endif()

if(HAVE_ROS2)
  install(FILES package.xml
    DESTINATION share/${PROJECT_NAME}
  )

  install(FILES resource/${PROJECT_NAME}
    DESTINATION share/ament_index/resource_index/packages
  )

  ament_export_include_directories(include)
  ament_export_libraries(ifoc_core)
  ament_export_targets(ifoc_coreTargets HAS_LIBRARY_TARGET)
  ament_package()
endif()
