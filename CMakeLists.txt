cmake_minimum_required(VERSION 3.22)
project(jolt_viewer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

if(NOT UNIX OR NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "jolt_viewer is Linux-only")
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Gate A strict flags apply only to project targets (not third-party Jolt/imgui)
set(PV_STRICT_FLAGS -Werror -Wconversion -Wsign-conversion -Wshadow -Wnon-virtual-dtor -Wold-style-cast -Woverloaded-virtual)

# ---- Dependencies ----
find_package(Vulkan REQUIRED)
find_package(Threads REQUIRED)
find_package(glfw3 QUIET)
if(NOT glfw3_FOUND)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(GLFW3 REQUIRED glfw3)
  endif()
endif()
find_package(glm CONFIG QUIET)
if(NOT glm_FOUND)
  # header-only fallback
  if(EXISTS /usr/include/glm/glm.hpp)
    add_library(glm INTERFACE)
    target_include_directories(glm INTERFACE /usr/include)
    add_library(glm::glm ALIAS glm)
  endif()
endif()

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)
set(FETCHCONTENT_UPDATES_DISCONNECTED ON)

# JoltPhysics
# NOTE: Jolt's repository has no root CMakeLists.txt (it lives in Build/), so
# FetchContent must be told to add the Build/ subdirectory. Without SOURCE_SUBDIR
# the `Jolt` target is never created, `if(TARGET Jolt)` is false, and every JPH
# symbol ends up undefined at link time.
set(JPH_USE_VK OFF CACHE BOOL "" FORCE)          # viewer uses the CPU debug renderer, not Jolt's GPU compute
set(JPH_USE_CPU_COMPUTE OFF CACHE BOOL "" FORCE)
set(ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
set(CPP_RTTI_ENABLED ON CACHE BOOL "" FORCE)     # pv::DebugRenderer subclasses JPH::DebugRenderer and needs its typeinfo
set(DISABLE_CUSTOM_ALLOCATOR ON CACHE BOOL "" FORCE) # use malloc/free instead of Jolt's custom allocator (works around intermittent heap corruption)
FetchContent_Declare(
  JoltPhysics
  GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
  GIT_TAG v5.7.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR Build
)
FetchContent_MakeAvailable(JoltPhysics)

# Dear ImGui (docking branch)
FetchContent_Declare(
  imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG docking
  GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(imgui)

# imgui static lib
add_library(imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/imgui_demo.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_vulkan.cpp
)
target_include_directories(imgui PUBLIC
  ${imgui_SOURCE_DIR}
  ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui PUBLIC glfw Vulkan::Vulkan)

# Shader compile
find_program(GLSLANG_VALIDATOR glslangValidator)
if(NOT GLSLANG_VALIDATOR)
  find_program(GLSLANG_VALIDATOR glslc)
endif()

set(SHADER_DIR ${CMAKE_BINARY_DIR}/shaders)
file(MAKE_DIRECTORY ${SHADER_DIR})

set(SHADERS solid vert wireframe vert grid vert imgui vert solid frag wireframe frag grid frag imgui frag)
# We'll handle per file
file(GLOB SHADER_FILES ${CMAKE_SOURCE_DIR}/shaders/*)
set(SHADER_SPVS)
foreach(sf ${SHADER_FILES})
  get_filename_component(name ${sf} NAME)
  set(out ${SHADER_DIR}/${name}.spv)
  add_custom_command(
    OUTPUT ${out}
    COMMAND ${GLSLANG_VALIDATOR} -V --target-env vulkan1.2 -o ${out} ${sf}
    DEPENDS ${sf}
    VERBATIM
  )
  list(APPEND SHADER_SPVS ${out})
endforeach()
add_custom_target(shaders ALL DEPENDS ${SHADER_SPVS})

# PhysicsViewer static lib
add_library(PhysicsViewer STATIC
  src/PhysicsViewer.cpp
  src/DebugRenderer.cpp
  src/VulkanRenderer.cpp
  src/ImGuiOverlay.cpp
  src/Camera.cpp
  src/Scenes.cpp
)
target_include_directories(PhysicsViewer SYSTEM PUBLIC
  ${joltphysics_SOURCE_DIR}
  ${imgui_SOURCE_DIR}
  ${imgui_SOURCE_DIR}/backends
  ${CMAKE_SOURCE_DIR}/third_party
)
target_include_directories(PhysicsViewer PUBLIC
  ${CMAKE_SOURCE_DIR}/include
)
target_compile_definitions(PhysicsViewer PUBLIC PV_HAVE_JOLT JPH_DEBUG_RENDERER)
target_compile_definitions(PhysicsViewer PRIVATE PV_SHADER_DIR="${SHADER_DIR}")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(PhysicsViewer PRIVATE ${PV_STRICT_FLAGS})
endif()
# Jolt link
if(TARGET Jolt)
  target_link_libraries(PhysicsViewer PUBLIC Jolt)
endif()
target_link_libraries(PhysicsViewer PUBLIC Vulkan::Vulkan glfw glm::glm imgui Threads::Threads)

# executable
add_executable(jolt_viewer src/main.cpp)
target_link_libraries(jolt_viewer PRIVATE PhysicsViewer dl Threads::Threads)
add_dependencies(jolt_viewer shaders)
target_compile_definitions(jolt_viewer PRIVATE PV_SHADER_DIR="${SHADER_DIR}")
target_include_directories(jolt_viewer SYSTEM PRIVATE ${CMAKE_SOURCE_DIR}/third_party)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(jolt_viewer PRIVATE ${PV_STRICT_FLAGS})
endif()
# copy spv next to exe
add_custom_command(TARGET jolt_viewer POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:jolt_viewer>/shaders
  COMMAND ${CMAKE_COMMAND} -E copy_directory ${SHADER_DIR} $<TARGET_FILE_DIR:jolt_viewer>/shaders
  VERBATIM
)

# ---- Fidelity test target (Gate D, Slice F1) ----
# Standalone Jolt-direct test binary; links Jolt and Threads only (not
# PhysicsViewer), mirroring initSystem essentials in the test binary itself.
add_executable(fidelity_tests tests/fidelity_tests.cpp)
target_include_directories(fidelity_tests SYSTEM PRIVATE ${joltphysics_SOURCE_DIR})
if(TARGET Jolt)
  target_link_libraries(fidelity_tests PRIVATE Jolt)
endif()
target_link_libraries(fidelity_tests PRIVATE Threads::Threads)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(fidelity_tests PRIVATE ${PV_STRICT_FLAGS})
endif()

# CTest registration (harness §4.4): add_test guarded so it only exists when
# the target was created.
include(CTest)
enable_testing()
if(TARGET fidelity_tests)
  add_test(NAME fidelity COMMAND fidelity_tests)
endif()
