cmake_minimum_required(VERSION 3.10)
project(nir_camera_driver)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(OpenCV REQUIRED)

set(SDK_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Detect/select SDK library directory based on target architecture.
# We support keeping ARM libs in `linux64/lib` and another arch in `linux64/libx`.
# Strategy:
# - If both candidate dirs exist, pick based on target architecture (CMAKE_SYSTEM_PROCESSOR
#   when cross-compiling, otherwise CMAKE_HOST_SYSTEM_PROCESSOR).
# - If only one exists, pick that one.

set(ARM_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/linux64/lib)
set(X86_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/linux64/libx)

if(CMAKE_CROSSCOMPILING)
  if(DEFINED CMAKE_SYSTEM_PROCESSOR)
    set(TARGET_ARCH ${CMAKE_SYSTEM_PROCESSOR})
  else()
    set(TARGET_ARCH ${CMAKE_HOST_SYSTEM_PROCESSOR})
  endif()
else()
  set(TARGET_ARCH ${CMAKE_HOST_SYSTEM_PROCESSOR})
endif()

string(TOLOWER "${TARGET_ARCH}" TARGET_ARCH_LOWER)

if(EXISTS ${ARM_LIB_DIR} AND EXISTS ${X86_LIB_DIR})
  if(TARGET_ARCH_LOWER MATCHES "aarch64|arm|armv7l|armv7")
    set(SDK_LIB_DIR ${ARM_LIB_DIR})
  else()
    set(SDK_LIB_DIR ${X86_LIB_DIR})
  endif()
elseif(EXISTS ${ARM_LIB_DIR})
  set(SDK_LIB_DIR ${ARM_LIB_DIR})
elseif(EXISTS ${X86_LIB_DIR})
  set(SDK_LIB_DIR ${X86_LIB_DIR})
else()
  # Fallback to the original path if none of the above exist
  set(SDK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/linux64/lib)
endif()

set(SDK_LIB_DIR_COM ${SDK_LIB_DIR}/HCNetSDKCom)

include_directories(${SDK_INCLUDE_DIR})
link_directories(${SDK_LIB_DIR})

add_executable(nir_camera_capture src/main.cpp)
target_compile_definitions(nir_camera_capture PRIVATE _GLIBCXX_USE_CXX11_ABI=0)
target_link_libraries(nir_camera_capture
  ${OpenCV_LIBS}
  hcnetsdk
  HCCore
  hpr
  PlayCtrl
  ssl
  crypto
  z
)
set_target_properties(nir_camera_capture PROPERTIES
  BUILD_RPATH "${SDK_LIB_DIR};${SDK_LIB_DIR_COM}"
  INSTALL_RPATH "$ORIGIN;$ORIGIN/HCNetSDKCom"
)

ament_python_install_package(${PROJECT_NAME})

install(TARGETS nir_camera_capture
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY ${SDK_LIB_DIR}/
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

install(PROGRAMS
  scripts/nir_camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

install(FILES
  package.xml
  README.md
  DESTINATION share/${PROJECT_NAME})

install(FILES resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages)

ament_package()