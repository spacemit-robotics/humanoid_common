cmake_minimum_required(VERSION 3.16)
project(humanoid_common LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_INCLUDE_DIRECTORIES_PROJECT_BEFORE ON)

# mm 默认不传 CMAKE_BUILD_TYPE。StateRL runtime benchmark 会执行本包中的
# 控制与推理路径，因此必须与 Release 构建的 RL 库保持一致，不能混入 O0。
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING
        "humanoid_common build type" FORCE)
endif()
message(STATUS "humanoid_common build type: ${CMAKE_BUILD_TYPE}")

set(CMAKE_INSTALL_RPATH "\$ORIGIN/../lib:\$ORIGIN")
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)

# 自定义 Find/Fetch 模块路径（FetchThirdParty / FindCnpy 等）
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

# ============================================================================
# 平台检测
# ============================================================================

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64|AMD64")
    set(_x86 ON)
else()
    set(_x86 OFF)
endif()

# ============================================================================
# 依赖
# ============================================================================

find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Boost 1.70 REQUIRED)
find_package(nlohmann_json 3.7 REQUIRED)
# 规划器和大脑共享参考格式，关闭大脑时跟踪策略仍需使用。
add_library(humanoid_motion_reference SHARED
    src/behavior_manager/motion_planner/reference/registry.cpp
    src/behavior_manager/motion_planner/reference/latent.cpp
    src/behavior_manager/motion_planner/reference/smpl_window.cpp)
target_include_directories(humanoid_motion_reference PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager>)
target_link_libraries(humanoid_motion_reference PUBLIC nlohmann_json::nlohmann_json)
install(TARGETS humanoid_motion_reference LIBRARY DESTINATION lib)

option(HUMANOID_ENABLE_PERCEPTION "Build ZMQ perceptive locomotion" ON)
option(HUMANOID_ENABLE_VISUAL_GRASP "Build the MuJoCo head RGB-D pick and place task (x86 only)" OFF)
option(HUMANOID_ENABLE_BRAIN "Build brain sessions and motion planner" ${HUMANOID_ENABLE_PERCEPTION})
if(HUMANOID_ENABLE_BRAIN OR HUMANOID_ENABLE_PERCEPTION)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(ZMQ REQUIRED IMPORTED_TARGET libzmq)
endif()
if(HUMANOID_ENABLE_PERCEPTION)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc photo)
    add_library(humanoid_depth SHARED src/perception/frame_stream.cpp
        src/perception/depth/depth_frame.cpp src/perception/depth/sim_depth.cpp
        src/perception/height_map/height_map.cpp src/perception/rgb/camera_stream.cpp)
    target_include_directories(humanoid_depth PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/perception>)
    target_link_libraries(humanoid_depth PUBLIC nlohmann_json::nlohmann_json Threads::Threads
        PRIVATE PkgConfig::ZMQ)
    add_library(perception_input STATIC src/perception/observation_input.cpp src/perception/depth/depth_input.cpp)
    target_include_directories(perception_input PUBLIC src/perception)
    target_link_libraries(perception_input PUBLIC humanoid_depth robot_base PRIVATE ${OpenCV_LIBS})
    if(OpenCV_VERSION VERSION_LESS 4.10)
        include(cmake/DepthInpaintCompat.cmake)
    endif()
    install(TARGETS humanoid_depth LIBRARY DESTINATION lib)
    install(FILES src/perception/rgb/camera_stream.h DESTINATION include/perception/rgb)
endif()

if(HUMANOID_ENABLE_BRAIN)
    # 机器人状态和动作段的消息格式与收发通道，control 和大脑进程共用。
    add_library(humanoid_brain_link SHARED
        src/brain_service/link/brain_link.cpp
        src/brain_service/link/zmq_channel.cpp)
    target_include_directories(humanoid_brain_link PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/brain_service/link>)
    target_link_libraries(humanoid_brain_link PUBLIC humanoid_motion_reference
        PRIVATE nlohmann_json::nlohmann_json PkgConfig::ZMQ)
    install(TARGETS humanoid_brain_link LIBRARY DESTINATION lib)
endif()


set(HUMANOID_COMMON_GIT_COMMIT "unknown")
set(HUMANOID_COMMON_GIT_DIRTY 0)
find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE HUMANOID_COMMON_GIT_COMMIT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    execute_process(
        COMMAND ${GIT_EXECUTABLE} status --porcelain
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE HUMANOID_COMMON_GIT_STATUS
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    if(NOT HUMANOID_COMMON_GIT_COMMIT)
        set(HUMANOID_COMMON_GIT_COMMIT "unknown")
    endif()
    if(HUMANOID_COMMON_GIT_STATUS)
        set(HUMANOID_COMMON_GIT_DIRTY 1)
    endif()
endif()

# rl 可选（找到则启用 RL 相关 target；否则跳过 behavior_manager / control_runtime / control_sim2sim_runtime / test_behavior）
find_library(RL_LIB NAMES rl
    PATHS ${CMAKE_INSTALL_PREFIX}/lib NO_DEFAULT_PATH)
find_path(RL_INCLUDE_DIR NAMES rl_service.h
    PATHS ${CMAKE_INSTALL_PREFIX}/include NO_DEFAULT_PATH)
if(RL_LIB AND RL_INCLUDE_DIR)
    set(BUILD_RL ON)
    message(STATUS "rl: ${RL_LIB}")
    # Staging installs preserve source timestamps. A changed RL header may therefore
    # be older than cached objects, leaving incompatible C++ struct layouts linked
    # together. SDK builds configure each package: hash the API into compiler flags
    # so every consumer is rebuilt when its contents change, regardless of mtime.
    file(SHA256 "${RL_INCLUDE_DIR}/rl_service.h" HUMANOID_RL_API_SHA256)
    add_compile_definitions(HUMANOID_RL_API_SHA256="${HUMANOID_RL_API_SHA256}")
else()
    set(BUILD_RL OFF)
    message(STATUS "rl not found in ${CMAKE_INSTALL_PREFIX}, skipping RL-dependent targets (behavior_manager, control_runtime, control_sim2sim_runtime)")
endif()

# mujoco_sim 可选（x86_64 + riscv64/K3 上查找）
# riscv64 上 mujoco_sim 经 gl4es 走 PowerVR 硬件 GLES 渲染（见 components/simulation/mujoco）
set(BUILD_MUJOCO_BACKEND OFF)
if(_x86 OR CMAKE_SYSTEM_PROCESSOR MATCHES "riscv64|riscv")
    find_library(MUJOCO_SIM_LIB NAMES mujoco_sim
        PATHS ${CMAKE_INSTALL_PREFIX}/lib NO_DEFAULT_PATH)
    find_path(MUJOCO_SIM_INCLUDE_DIR NAMES mujoco_sim.h
        PATHS ${CMAKE_INSTALL_PREFIX}/include NO_DEFAULT_PATH)
    if(MUJOCO_SIM_LIB AND MUJOCO_SIM_INCLUDE_DIR)
        set(BUILD_MUJOCO_BACKEND ON)
        message(STATUS "mujoco_sim: ${MUJOCO_SIM_LIB}")
    else()
        message(STATUS "mujoco_sim not found in ${CMAKE_INSTALL_PREFIX}")
    endif()
endif()

# whole_body 可选（找到则编入实机整机驱动 backend）
set(BUILD_WHOLE_BODY_BACKEND OFF)
set(DRIVER_RUNTIME_DEFINITIONS)
find_library(WHOLE_BODY_LIB NAMES whole_body
    PATHS ${CMAKE_INSTALL_PREFIX}/lib NO_DEFAULT_PATH)
find_path(WHOLE_BODY_INCLUDE_DIR NAMES whole_body.h
    PATHS ${CMAKE_INSTALL_PREFIX}/include NO_DEFAULT_PATH)
if(WHOLE_BODY_LIB AND WHOLE_BODY_INCLUDE_DIR)
    set(BUILD_WHOLE_BODY_BACKEND ON)
    message(STATUS "whole_body: ${WHOLE_BODY_LIB}")
else()
    message(STATUS "whole_body not found in ${CMAKE_INSTALL_PREFIX}")
endif()

# ============================================================================
# 库：robot_base
# ============================================================================

add_library(robot_base SHARED
    src/logging/runtime_logger.cpp
    src/logging/log_storage.cpp
    src/robot_base/robot_base.cpp
    src/robot_base/thread_utils.cpp
)

target_include_directories(robot_base
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/logging>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/robot_base
        ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common
)

target_link_libraries(robot_base
    PUBLIC  Threads::Threads yaml-cpp
)
target_compile_definitions(robot_base PRIVATE
    HUMANOID_COMMON_GIT_COMMIT="${HUMANOID_COMMON_GIT_COMMIT}"
    HUMANOID_COMMON_GIT_DIRTY=${HUMANOID_COMMON_GIT_DIRTY}
)

# ============================================================================
# 库：transport_executor（含 udp/shm 实现）、transport_dds（运行时加载的 dds 实现）
# ============================================================================

add_library(transport_executor SHARED
    src/transport/transport_executor/transport_executor.cpp
    src/transport/transport_executor/transport_packet_impl.cpp
    src/transport/transport_executor/transport_udp_impl.cpp
    src/transport/transport_executor/transport_shm_impl.cpp
    src/transport/udp/udp_transport.cpp
    src/transport/shm/shm_transport.cpp
)

target_include_directories(transport_executor
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/transport/transport_executor
        ${CMAKE_CURRENT_SOURCE_DIR}/src/transport/udp
        ${CMAKE_CURRENT_SOURCE_DIR}/src/transport/shm
)

target_compile_definitions(transport_executor PRIVATE HAS_UDP HAS_SHM)

target_link_libraries(transport_executor
    PUBLIC  robot_base
    PRIVATE rt  # shm_open / mmap
)

# K3 ships both backends; on development hosts use installed backends without
# making an unrelated SHM/UDP build depend on a ROS installation.
set(_dds_default AUTO)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "riscv")
    set(_dds_default ON)
endif()
foreach(_backend IN ITEMS CycloneDDS FastDDS)
    string(TOUPPER "${_backend}" _upper)
    set(_flag HUMANOID_ENABLE_${_upper})
    set(${_flag} "${_dds_default}" CACHE STRING "Build ${_backend}: AUTO, ON or OFF")
    set_property(CACHE ${_flag} PROPERTY STRINGS AUTO ON OFF)
    set(_dds_status_${_backend} "disabled")
    if(${_flag} STREQUAL "AUTO")
        set(_dds_status_${_backend} "not found (AUTO)")
        list(APPEND _dds_optional ${_backend})
    elseif(${_flag})
        list(APPEND _dds_required ${_backend})
    endif()
endforeach()
if(_dds_required)
    find_package(DdsPrebuilt REQUIRED COMPONENTS ${_dds_required} OPTIONAL_COMPONENTS ${_dds_optional})
elseif(_dds_optional)
    find_package(DdsPrebuilt QUIET OPTIONAL_COMPONENTS ${_dds_optional})
endif()
if(DdsPrebuilt_FOUND)
    set(DDS_TRANSPORT_SOURCES src/transport/dds/dds_transport.cpp)
    set(DDS_TRANSPORT_DEFINITIONS)
    set(DDS_TRANSPORT_LIBRARIES)
    if(DdsPrebuilt_CycloneDDS_FOUND)
        set(_dds_status_CycloneDDS "enabled")
        list(APPEND DDS_TRANSPORT_SOURCES src/transport/dds/cyclonedds_transport.cpp)
        list(APPEND DDS_TRANSPORT_DEFINITIONS HAS_CYCLONEDDS)
        list(APPEND DDS_TRANSPORT_LIBRARIES ${DdsPrebuilt_CycloneDDS_TARGET})
    endif()
    if(DdsPrebuilt_FastDDS_FOUND)
        set(_dds_status_FastDDS "enabled")
        list(APPEND DDS_TRANSPORT_SOURCES src/transport/dds/fastdds_transport.cpp)
        list(APPEND DDS_TRANSPORT_DEFINITIONS HAS_FASTDDS)
        list(APPEND DDS_TRANSPORT_LIBRARIES ${DdsPrebuilt_FastDDS_TARGET})
    endif()
    # transport.type 为 dds 时由 transport_executor 加载，其他类型不加载 DDS 库。
    add_library(transport_dds MODULE
        src/transport/transport_executor/transport_dds_impl.cpp ${DDS_TRANSPORT_SOURCES})
    target_include_directories(transport_dds PRIVATE
        src/transport/transport_executor src/transport/dds)
    target_compile_definitions(transport_dds PRIVATE ${DDS_TRANSPORT_DEFINITIONS})
    target_link_libraries(transport_dds PRIVATE transport_executor ${DDS_TRANSPORT_LIBRARIES})
    target_compile_definitions(transport_executor PRIVATE HAS_DDS)
    target_link_libraries(transport_executor PRIVATE ${CMAKE_DL_LIBS})

    # DDS 库放在单独目录，避免经 LD_LIBRARY_PATH 覆盖 ROS 2 自带的同名库。
    # DT_RPATH 优先于 LD_LIBRARY_PATH；自身没有 RUNPATH 的 DDS 库也用它查找依赖。
    set_target_properties(transport_dds PROPERTIES INSTALL_RPATH_USE_LINK_PATH ON)
    target_link_options(transport_dds PRIVATE "-Wl,--disable-new-dtags")
    install(TARGETS transport_dds LIBRARY DESTINATION lib)
    if(DdsPrebuilt_RUNTIME_LIBRARIES)
        set_target_properties(transport_dds PROPERTIES
            INSTALL_RPATH "\$ORIGIN/humanoid_dds;\$ORIGIN" INSTALL_RPATH_USE_LINK_PATH OFF)
        install(FILES ${DdsPrebuilt_RUNTIME_LIBRARIES} DESTINATION lib/humanoid_dds)
    endif()
endif()
message(STATUS "DDS backends: CycloneDDS=${_dds_status_CycloneDDS}, FastDDS=${_dds_status_FastDDS}")

# ============================================================================
# 库：behavior_manager（依赖 rl，可选）
# ============================================================================

if(BUILD_RL)
    # cnpy：MJLab policy adapter 读取外置 .npz 参考动作。
    find_package(Cnpy REQUIRED)

    add_library(behavior_manager SHARED
        src/behavior_manager/behavior_fsm.cpp
        src/behavior_manager/behavior_manager.cpp
        src/behavior_manager/rl_state_config.cpp
        src/behavior_manager/joint_trajectory.cpp
        src/behavior_manager/motion_planner/motion_planner.cpp
        src/behavior_manager/motion_planner/planner_host.cpp
        src/behavior_manager/motion_planner/planner_binding.cpp
        src/behavior_manager/policy_adapter/policy_adapter.cpp
        src/behavior_manager/policy_adapter/registry.cpp
        src/behavior_manager/policy_adapter/sonic_planner.cpp
        src/behavior_manager/policy_adapter/sonic_motion_planner.cpp
        src/behavior_manager/policy_adapter/BT_action_planner.cpp
        src/behavior_manager/policy_adapter/BT_motion_planner.cpp
        src/behavior_manager/policy_adapter/gait_motion_planner.cpp
        src/behavior_manager/policy_adapter/joint_trajectory_policy_adapter.cpp
        src/behavior_manager/policy_adapter/stance_motion_policy_adapter.cpp
        src/behavior_manager/policy_adapter/history_actor_policy_adapter.cpp
        src/behavior_manager/policy_adapter/bfm_zero_policy_adapter.cpp
        src/behavior_manager/policy_adapter/bfm_reference_encoder.cpp
        src/behavior_manager/states/state_power_off.cpp
        src/behavior_manager/states/state_damp.cpp
        src/behavior_manager/states/state_home.cpp
        src/behavior_manager/states/state_seat.cpp
        src/behavior_manager/states/state_zero.cpp
        src/behavior_manager/states/state_rl.cpp
        src/behavior_manager/states/state_trajectory.cpp
        src/behavior_manager/states/state_safety.cpp
    )

    if(HUMANOID_ENABLE_PERCEPTION)
        target_sources(behavior_manager PRIVATE src/behavior_manager/policy_adapter/perceptive_policy_adapter.cpp
            src/behavior_manager/policy_adapter/instinctmj_policy_adapter.cpp)
        target_link_libraries(behavior_manager PRIVATE perception_input OpenSSL::Crypto)
        target_compile_definitions(behavior_manager PRIVATE HAS_PERCEPTIVE_POLICY)
    endif()
    if(HUMANOID_ENABLE_BRAIN)
        # 规划器类型 brain：与大脑进程交换机器人状态和动作段
        target_sources(behavior_manager PRIVATE src/behavior_manager/motion_planner/brain_planner.cpp)
        target_link_libraries(behavior_manager PRIVATE humanoid_brain_link)
    else()
        # 只登记类型名：列出大脑规划器的配置照常加载，启动它时报告原因
        target_sources(behavior_manager PRIVATE src/behavior_manager/motion_planner/brain_planner_unavailable.cpp)
    endif()
    target_include_directories(behavior_manager
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>
        PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager/policy_adapter
            ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common
            ${RL_INCLUDE_DIR}
    )

    target_link_libraries(behavior_manager
        PUBLIC  robot_base humanoid_motion_reference
        PRIVATE Eigen3::Eigen ${RL_LIB} cnpy
    )
endif()

# ============================================================================
# 安装：基础库 + 公开头文件
# ============================================================================

install(TARGETS robot_base transport_executor
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
)

install(FILES
    include/robot_base.h
    include/transport_executor.h
    DESTINATION include
)

if(BUILD_RL)
    install(TARGETS behavior_manager
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
    )
    install(FILES include/behavior_manager.h DESTINATION include)
endif()

# ============================================================================
# 可执行文件
# ============================================================================

# control_runtime（实机控制：behavior FSM + transport，依赖 rl）
if(BUILD_RL)
    add_executable(control_runtime src/runtime/control/control_runtime.cpp)
    target_include_directories(control_runtime PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common
    )
    target_link_libraries(control_runtime PRIVATE behavior_manager transport_executor robot_base)
    install(TARGETS control_runtime RUNTIME DESTINATION bin)

    # control_sim2sim_runtime（sim2sim：直接调 RL，无 FSM）
    add_executable(control_sim2sim_runtime
        src/runtime/control/control_sim2sim_runtime.cpp)
    target_include_directories(control_sim2sim_runtime PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${RL_INCLUDE_DIR}
    )
    target_link_libraries(control_sim2sim_runtime PRIVATE
        Eigen3::Eigen ${RL_LIB} transport_executor robot_base)
    install(TARGETS control_sim2sim_runtime RUNTIME DESTINATION bin)
endif()

# Operator protocol and client SDK have no robot, RL or hardware dependencies.
add_library(operator_protocol STATIC src/operator_service/protocol/protocol.cpp)
target_include_directories(operator_protocol PUBLIC include src/operator_service/protocol)
target_link_libraries(operator_protocol PUBLIC nlohmann_json::nlohmann_json)
add_library(operator_client SHARED src/operator_service/client_sdk/client.cpp)
target_link_libraries(operator_client PRIVATE operator_protocol Boost::headers Threads::Threads)
target_include_directories(operator_client PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_definitions(operator_client PRIVATE BOOST_ERROR_CODE_HEADER_ONLY)
find_package(Qrcodegen REQUIRED)
find_package(Lucide REQUIRED)
add_library(operator_qr STATIC "${QRCODEGEN_SOURCE_DIR}/qrcodegen.cpp")
target_include_directories(operator_qr PUBLIC "${QRCODEGEN_SOURCE_DIR}")

# Assemble a complete local web root without writing generated assets into source.
set(OPERATOR_WEB_BUILD_DIR "${CMAKE_CURRENT_BINARY_DIR}/operator_web")
file(GLOB_RECURSE _operator_web_files CONFIGURE_DEPENDS
    RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/clients/web"
    "${CMAKE_CURRENT_SOURCE_DIR}/clients/web/*")
list(FILTER _operator_web_files EXCLUDE REGEX "(^|/)__pycache__/|[.]pyc$")
foreach(_operator_web_file IN LISTS _operator_web_files)
    configure_file("${CMAKE_CURRENT_SOURCE_DIR}/clients/web/${_operator_web_file}"
        "${OPERATOR_WEB_BUILD_DIR}/${_operator_web_file}" COPYONLY)
endforeach()
configure_file("${LUCIDE_JS}" "${OPERATOR_WEB_BUILD_DIR}/vendor/lucide.min.js" COPYONLY)
configure_file("${LUCIDE_LICENSE}" "${OPERATOR_WEB_BUILD_DIR}/vendor/LICENSE.lucide" COPYONLY)
add_library(operator_service STATIC
    src/operator_service/service/service.cpp
    src/operator_service/service/server.cpp)
target_include_directories(operator_service PUBLIC src/operator_service/service)
target_include_directories(operator_service PRIVATE src/runtime/common)
target_link_libraries(operator_service PUBLIC operator_protocol robot_base
    PRIVATE operator_qr Boost::headers transport_executor OpenSSL::Crypto)
target_compile_definitions(operator_service PRIVATE BOOST_ERROR_CODE_HEADER_ONLY
    OPERATOR_WEB_ROOT="${OPERATOR_WEB_BUILD_DIR}")
add_executable(hmi_runtime src/runtime/hmi/hmi_runtime.cpp)
target_link_libraries(hmi_runtime PRIVATE operator_service)
add_executable(hmi_tui clients/terminal/hmi_tui.cpp clients/terminal/terminal_ui.cpp)
target_link_libraries(hmi_tui PRIVATE operator_client)
install(TARGETS hmi_runtime hmi_tui RUNTIME DESTINATION bin)

add_executable(humanoid_operator_mcp
    clients/mcp/main.cpp
    clients/mcp/mcp_stdio_server.cpp
    clients/mcp/operator_tools.cpp)
target_include_directories(humanoid_operator_mcp PRIVATE clients/mcp)
target_link_libraries(humanoid_operator_mcp PRIVATE
    operator_client nlohmann_json::nlohmann_json Threads::Threads)
install(TARGETS humanoid_operator_mcp RUNTIME DESTINATION bin)

add_executable(operator_audio src/operator_service/audio/operator_audio.cpp)
target_link_libraries(operator_audio PRIVATE operator_client yaml-cpp Threads::Threads)
add_executable(hmi_gamepad clients/gamepad/hmi_gamepad.cpp)
target_link_libraries(hmi_gamepad PRIVATE operator_client yaml-cpp Threads::Threads)
install(TARGETS hmi_gamepad operator_audio RUNTIME DESTINATION bin)
install(TARGETS operator_client LIBRARY DESTINATION lib)
install(FILES include/operator_client.h include/operator_types.h DESTINATION include)
install(DIRECTORY clients/web/ DESTINATION share/humanoid_common/operator_web
    PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(FILES "${LUCIDE_JS}" DESTINATION share/humanoid_common/operator_web/vendor)
install(FILES "${LUCIDE_LICENSE}" DESTINATION share/humanoid_common/operator_web/vendor
    RENAME LICENSE.lucide)
install(FILES thirdparty/LICENSE.qrcodegen
    DESTINATION share/humanoid_common/thirdparty/qrcodegen RENAME LICENSE)
install(FILES clients/android/app/build/outputs/apk/debug/app-debug.apk
    DESTINATION share/humanoid_common/operator_web/downloads
    RENAME SpacemiT-Operator.apk OPTIONAL)
install(FILES clients/android/app/build/outputs/operator/SpacemiT-Operator.meta
    DESTINATION share/humanoid_common/operator_web/downloads OPTIONAL)
install(SCRIPT clients/android/tools/attach_update.cmake)

# 放在后端判断之外，没有找到任何后端时也要报错
if(HUMANOID_ENABLE_VISUAL_GRASP AND NOT (HUMANOID_ENABLE_PERCEPTION AND BUILD_MUJOCO_BACKEND AND _x86))
    message(FATAL_ERROR
        "HUMANOID_ENABLE_VISUAL_GRASP needs HUMANOID_ENABLE_PERCEPTION, the MuJoCo backend and an x86 host")
endif()

# driver_runtime（按 YAML 选择已编译的 MuJoCo / whole_body backend）
if(BUILD_MUJOCO_BACKEND OR BUILD_WHOLE_BODY_BACKEND)
    set(DRIVER_RUNTIME_SOURCES
        src/runtime/driver/driver_runtime.cpp
        src/runtime/driver/driver_backend_factory.cpp
    )
    set(DRIVER_RUNTIME_INCLUDE_DIRS
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common
        ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/driver
    )
    set(DRIVER_RUNTIME_LIBRARIES transport_executor robot_base)
    if(BUILD_MUJOCO_BACKEND)
        list(APPEND DRIVER_RUNTIME_SOURCES
            src/runtime/driver/backends/mujoco_backend.cpp)
        list(APPEND DRIVER_RUNTIME_INCLUDE_DIRS ${MUJOCO_SIM_INCLUDE_DIR})
        list(APPEND DRIVER_RUNTIME_LIBRARIES ${MUJOCO_SIM_LIB})
        list(APPEND DRIVER_RUNTIME_DEFINITIONS HAS_MUJOCO_BACKEND)
    endif()
    if(BUILD_WHOLE_BODY_BACKEND)
        list(APPEND DRIVER_RUNTIME_SOURCES
            src/runtime/driver/backends/whole_body_adapter.cpp
            src/runtime/driver/backends/whole_body_diagnostics.cpp
            src/runtime/driver/backends/whole_body_backend.cpp
        )
        list(APPEND DRIVER_RUNTIME_INCLUDE_DIRS ${WHOLE_BODY_INCLUDE_DIR})
        list(APPEND DRIVER_RUNTIME_LIBRARIES ${WHOLE_BODY_LIB})
        list(APPEND DRIVER_RUNTIME_DEFINITIONS HAS_WHOLE_BODY_BACKEND)
    endif()

    add_executable(driver_runtime ${DRIVER_RUNTIME_SOURCES})
    if(HUMANOID_ENABLE_PERCEPTION AND BUILD_WHOLE_BODY_BACKEND)
        target_sources(driver_runtime PRIVATE src/perception/clock_anchor_server.cpp)
        target_include_directories(driver_runtime PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/perception)
        target_link_libraries(driver_runtime PRIVATE PkgConfig::ZMQ)
        target_compile_definitions(driver_runtime PRIVATE HAS_ROBOT_CLOCK)
    endif()
    if(HUMANOID_ENABLE_PERCEPTION AND BUILD_MUJOCO_BACKEND)
        include(${CMAKE_CURRENT_SOURCE_DIR}/../../../components/simulation/mujoco/cmake/FindMuJoCo.cmake)
        target_sources(driver_runtime PRIVATE src/perception/height_map/mujoco_height_map.cpp)
        target_include_directories(driver_runtime PRIVATE ${MUJOCO_INCLUDE_DIR})
        target_link_libraries(driver_runtime PRIVATE humanoid_depth PkgConfig::ZMQ ${MUJOCO_LIB})
        target_compile_definitions(driver_runtime PRIVATE HAS_SIM_TERRAIN)
    endif()
    if(HUMANOID_ENABLE_PERCEPTION AND BUILD_MUJOCO_BACKEND AND _x86)
        pkg_check_modules(EGL REQUIRED IMPORTED_TARGET egl)
        target_sources(driver_runtime PRIVATE src/perception/depth/mujoco_depth_publisher.cpp
            src/perception/rgb/mujoco_camera_publisher.cpp src/perception/mujoco_scene_task.cpp)
        target_link_libraries(driver_runtime PRIVATE PkgConfig::EGL)
        target_compile_definitions(driver_runtime PRIVATE HAS_SIM_DEPTH)
    endif()
    if(HUMANOID_ENABLE_VISUAL_GRASP)
        pkg_check_modules(OMPL REQUIRED IMPORTED_TARGET ompl)
        # ompl.pc may export an older -std flag than this project uses.
        get_target_property(_ompl_options PkgConfig::OMPL INTERFACE_COMPILE_OPTIONS)
        if(_ompl_options)
            list(FILTER _ompl_options EXCLUDE REGEX "^-std=")
            set_property(TARGET PkgConfig::OMPL PROPERTY INTERFACE_COMPILE_OPTIONS "${_ompl_options}")
        endif()
        find_path(GRASP_PROXSUITE_INCLUDE_DIR proxsuite/proxqp/dense/dense.hpp)
        if(NOT GRASP_PROXSUITE_INCLUDE_DIR)
            message(FATAL_ERROR "ProxSuite headers not found, set GRASP_PROXSUITE_INCLUDE_DIR")
        endif()
        add_library(visual_grasp STATIC
            src/runtime/driver/grasp/arm_tracking_qp.cpp
            src/runtime/driver/grasp/grasp_policy.cpp
            src/runtime/driver/grasp/head_rgbd.cpp
            src/runtime/driver/grasp/mujoco_grasp_kinematics.cpp
            src/runtime/driver/grasp/mujoco_visual_grasp.cpp
            src/runtime/driver/grasp/ompl_arm_planner.cpp
            src/runtime/driver/grasp/ompl_grasp_worker.cpp
            src/runtime/driver/grasp/sorting_task.cpp
            src/runtime/driver/grasp/visual_grasp_core.cpp)
        target_include_directories(visual_grasp PUBLIC
            src/runtime/driver/grasp src/perception/rgb ${MUJOCO_SIM_INCLUDE_DIR} ${MUJOCO_INCLUDE_DIR})
        target_include_directories(visual_grasp SYSTEM PRIVATE ${GRASP_PROXSUITE_INCLUDE_DIR})
        target_link_libraries(visual_grasp PUBLIC robot_base Eigen3::Eigen PkgConfig::OMPL Threads::Threads
            ${MUJOCO_SIM_LIB} ${MUJOCO_LIB})
        target_link_libraries(driver_runtime PRIVATE visual_grasp)
        target_compile_definitions(driver_runtime PRIVATE HAS_VISUAL_GRASP)
    endif()

    target_include_directories(driver_runtime PRIVATE
        ${DRIVER_RUNTIME_INCLUDE_DIRS}
    )
    target_compile_definitions(driver_runtime PRIVATE ${DRIVER_RUNTIME_DEFINITIONS})
    target_link_libraries(driver_runtime PRIVATE ${DRIVER_RUNTIME_LIBRARIES})
    target_link_directories(driver_runtime PRIVATE ${CMAKE_INSTALL_PREFIX}/lib)
    install(TARGETS driver_runtime RUNTIME DESTINATION bin)
else()
    message(STATUS "No driver backend found, skipping driver_runtime")
endif()

if(HUMANOID_ENABLE_BRAIN)
    add_library(brain_session STATIC src/brain_service/session.cpp)
    target_include_directories(brain_session PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
    target_link_libraries(brain_session PUBLIC humanoid_brain_link robot_base)
    add_library(brain_main OBJECT src/runtime/brain/brain_runtime.cpp)
    target_link_libraries(brain_main PUBLIC brain_session)
endif()

# Whole-body teleoperation from a PICO headset. The vendor SDK is loaded at run time.
if(HUMANOID_ENABLE_BRAIN)
    # Include the registration TU in the executable even when no factory symbol is referenced.
    add_library(pico_bridge OBJECT
        src/brain_service/pico/body_tracker.cpp
        src/brain_service/pico/pico_bridge.cpp
        src/brain_service/pico/pico_input.cpp
        src/brain_service/pico/pico_sdk.cpp
        src/brain_service/pico/pico_tcp.cpp
        src/brain_service/pico/pico_trace.cpp
        src/brain_service/pico/smpl_skeleton.cpp
        src/brain_service/pico/stride_assist.cpp)
    target_include_directories(pico_bridge PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/brain_service/pico)
    target_link_libraries(pico_bridge PUBLIC brain_session robot_base humanoid_brain_link
        Eigen3::Eigen nlohmann_json::nlohmann_json Threads::Threads ${CMAKE_DL_LIBS})
    add_executable(pico_runtime)
    target_link_libraries(pico_runtime PRIVATE brain_main pico_bridge)
    install(TARGETS pico_runtime RUNTIME DESTINATION bin)
endif()

# VLA adds RGB and action replay to the generic entry point.
if(HUMANOID_ENABLE_BRAIN AND HUMANOID_ENABLE_PERCEPTION)
    find_package(Cnpy REQUIRED)
    # Include each registration TU in the executable even when no factory symbol is referenced.
    add_library(vla_bridge OBJECT
        src/brain_service/vla/latent_output.cpp
        src/brain_service/vla/vla_bridge.cpp
        src/brain_service/vla/action_models.cpp)
    target_include_directories(vla_bridge PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/brain_service/vla)
    target_link_libraries(vla_bridge PUBLIC brain_session robot_base humanoid_brain_link humanoid_depth PRIVATE cnpy)
    find_library(VLA_LIB NAMES vla PATHS ${CMAKE_INSTALL_PREFIX}/lib NO_DEFAULT_PATH)
    find_path(VLA_INCLUDE_DIR NAMES vla_service.h PATHS ${CMAKE_INSTALL_PREFIX}/include NO_DEFAULT_PATH)
    if(VLA_LIB AND VLA_INCLUDE_DIR)
        message(STATUS "vla: ${VLA_LIB}")
        target_include_directories(vla_bridge PRIVATE ${VLA_INCLUDE_DIR})
        target_link_libraries(vla_bridge PRIVATE ${VLA_LIB})
        target_compile_definitions(vla_bridge PRIVATE HAS_LIBVLA)
    else()
        message(STATUS "vla not found in ${CMAKE_INSTALL_PREFIX}, vla_runtime only replays action chunks")
    endif()
    add_executable(vla_runtime)
    target_link_libraries(vla_runtime PRIVATE brain_main vla_bridge)
    install(TARGETS vla_runtime RUNTIME DESTINATION bin)
endif()

# ============================================================================
# 示例 / 单模块测试
# ============================================================================

add_executable(test_robot_base example/robot_base/test_robot_base.cpp)
target_include_directories(test_robot_base PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(test_robot_base PRIVATE robot_base)
install(TARGETS test_robot_base RUNTIME DESTINATION bin)

add_executable(test_policy_command_limits
    example/runtime/test_policy_command_limits.cpp)
target_include_directories(test_policy_command_limits PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common)
target_compile_definitions(test_policy_command_limits PRIVATE
    "POLICY_COMMAND_LIMITS_TEST_CONFIG=\"${CMAKE_CURRENT_SOURCE_DIR}/example/runtime/policy_command_limits.yaml\"")
target_link_libraries(test_policy_command_limits PRIVATE robot_base)
enable_testing()
install(PROGRAMS scripts/humanoid_logs.py DESTINATION bin)
install(PROGRAMS scripts/sim_rgbd_frames.py DESTINATION bin)
add_executable(test_runtime_logging example/runtime/test_runtime_logging.cpp)
target_include_directories(test_runtime_logging PRIVATE src/logging)
target_link_libraries(test_runtime_logging PRIVATE robot_base)
add_test(NAME runtime_logging COMMAND test_runtime_logging)
set_tests_properties(runtime_logging PROPERTIES TIMEOUT 30)
add_executable(test_gamepad_input example/operator_service/test_gamepad_input.cpp)
target_include_directories(test_gamepad_input PRIVATE include clients/gamepad)
target_compile_options(test_gamepad_input PRIVATE -UNDEBUG)
add_test(NAME gamepad_input COMMAND test_gamepad_input)
add_executable(test_gamepad_config example/operator_service/test_gamepad_config.cpp)
target_include_directories(test_gamepad_config PRIVATE include clients/gamepad)
target_compile_options(test_gamepad_config PRIVATE -UNDEBUG)
target_link_libraries(test_gamepad_config PRIVATE yaml-cpp)
add_test(NAME gamepad_config COMMAND test_gamepad_config)
add_executable(test_gamepad_feedback example/operator_service/test_gamepad_feedback.cpp)
target_include_directories(test_gamepad_feedback PRIVATE include clients/gamepad)
target_compile_options(test_gamepad_feedback PRIVATE -UNDEBUG)
target_link_libraries(test_gamepad_feedback PRIVATE Threads::Threads)
add_test(NAME gamepad_feedback COMMAND test_gamepad_feedback)

add_executable(test_prompt_events example/operator_service/test_prompt_events.cpp)
target_include_directories(test_prompt_events PRIVATE include src/operator_service/audio)
target_compile_options(test_prompt_events PRIVATE -UNDEBUG)
add_test(NAME prompt_events COMMAND test_prompt_events)
add_executable(test_audio_player example/operator_service/test_audio_player.cpp)
target_include_directories(test_audio_player PRIVATE include src/operator_service/audio)
target_compile_options(test_audio_player PRIVATE -UNDEBUG)
target_link_libraries(test_audio_player PRIVATE Threads::Threads)
add_test(NAME audio_player COMMAND test_audio_player)
find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME thirdparty_fetch COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/example/runtime/test_fetch_thirdparty.py)
    if(CNPY_FOUND)
        add_test(NAME cnpy_nested_build COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/example/runtime/test_cnpy_patch.py
            "${_cnpy_src_dir}" "${CMAKE_COMMAND}")
    endif()
    add_test(NAME log_tools COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/example/runtime/test_log_tools.py)
    add_test(NAME audio_process COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/test_audio_process.py $<TARGET_FILE:operator_audio>)
    set_tests_properties(audio_process PROPERTIES TIMEOUT 20)
endif()
add_test(NAME policy_command_limits COMMAND test_policy_command_limits)

add_executable(test_runtime_timing example/runtime/test_runtime_timing.cpp)
target_include_directories(test_runtime_timing PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common)
target_link_libraries(test_runtime_timing PRIVATE robot_base)
add_test(NAME runtime_timing COMMAND test_runtime_timing)
install(TARGETS test_runtime_timing RUNTIME DESTINATION bin)

add_executable(test_thread_scheduling example/runtime/test_thread_scheduling.cpp)
target_link_libraries(test_thread_scheduling PRIVATE robot_base)
add_test(NAME thread_scheduling COMMAND test_thread_scheduling
    ${CMAKE_CURRENT_SOURCE_DIR}/example/robot_base/config_example.yaml)
set_tests_properties(thread_scheduling PROPERTIES TIMEOUT 10)

add_executable(test_transport_executor example/transport_executor/test_transport_executor.cpp)
target_include_directories(test_transport_executor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src/transport/transport_executor
    ${CMAKE_CURRENT_SOURCE_DIR}/src/transport/shm
)
target_link_libraries(test_transport_executor PRIVATE transport_executor robot_base)
install(TARGETS test_transport_executor RUNTIME DESTINATION bin)

if(TARGET transport_dds)
    add_executable(test_dds_transport
        example/transport_executor/test_dds_transport.cpp ${DDS_TRANSPORT_SOURCES})
    target_include_directories(test_dds_transport PRIVATE src/transport/dds)
    target_compile_definitions(test_dds_transport PRIVATE ${DDS_TRANSPORT_DEFINITIONS})
    target_compile_options(test_dds_transport PRIVATE -UNDEBUG)
    target_link_libraries(test_dds_transport PRIVATE ${DDS_TRANSPORT_LIBRARIES} Threads::Threads)
    target_link_options(test_dds_transport PRIVATE "-Wl,--disable-new-dtags")
    add_test(NAME dds_transport COMMAND test_dds_transport)
    set_tests_properties(dds_transport PROPERTIES TIMEOUT 60)
    # Also cross the public factory/plugin boundary with no vendor or prefix override.
    add_dependencies(test_transport_executor transport_dds)
    file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/test_dds_executor.yaml"
        CONTENT "robot_base:\n  name: sdk_dds_test\n  num_dof: 6\ntransport:\n  type: dds\n")
    add_test(NAME dds_executor COMMAND test_transport_executor "${CMAKE_CURRENT_BINARY_DIR}/test_dds_executor.yaml")
endif()

set(DRIVER_RUNTIME_EXAMPLE_CONFIG
    ${CMAKE_CURRENT_SOURCE_DIR}/example/driver_runtime/config_example.yaml)
add_executable(test_driver_runtime
    example/driver_runtime/test_driver_runtime.cpp
    src/runtime/driver/driver_backend_factory.cpp
)
target_include_directories(test_driver_runtime PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common
    ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/driver
)
if(BUILD_WHOLE_BODY_BACKEND)
    target_sources(test_driver_runtime PRIVATE
        src/runtime/driver/backends/whole_body_adapter.cpp
    )
    target_include_directories(test_driver_runtime PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/driver/backends
        ${WHOLE_BODY_INCLUDE_DIR}
    )
endif()
target_compile_definitions(test_driver_runtime PRIVATE
    ${DRIVER_RUNTIME_DEFINITIONS}
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_driver_runtime PRIVATE -UNDEBUG)
endif()
target_link_libraries(test_driver_runtime PRIVATE robot_base)
install(TARGETS test_driver_runtime RUNTIME DESTINATION bin)

option(BUILD_TESTS "Build humanoid_common offline tests" ON)
if(BUILD_TESTS)
    if(HUMANOID_ENABLE_PERCEPTION)
        add_executable(test_perception_stream example/runtime/test_perception_stream.cpp)
        target_link_libraries(test_perception_stream PRIVATE perception_input PkgConfig::ZMQ)
        target_compile_options(test_perception_stream PRIVATE -UNDEBUG)
        add_test(NAME perception_stream COMMAND test_perception_stream)
        add_executable(test_depth_preprocess example/runtime/test_depth_preprocess.cpp)
        target_link_libraries(test_depth_preprocess PRIVATE perception_input)
        target_compile_options(test_depth_preprocess PRIVATE -UNDEBUG)
        add_test(NAME depth_preprocess COMMAND test_depth_preprocess)
        add_executable(test_sim_depth example/runtime/test_sim_depth.cpp)
        target_link_libraries(test_sim_depth PRIVATE perception_input)
        target_compile_options(test_sim_depth PRIVATE -UNDEBUG)
        add_test(NAME sim_depth COMMAND test_sim_depth)
        if(HUMANOID_ENABLE_BRAIN)
            add_executable(test_brain_link example/runtime/test_brain_link.cpp)
            target_link_libraries(test_brain_link PRIVATE humanoid_brain_link humanoid_depth)
            target_compile_options(test_brain_link PRIVATE -UNDEBUG)
            add_test(NAME brain_link COMMAND test_brain_link)
            add_executable(test_vla_bridge example/runtime/test_vla_bridge.cpp)
            target_link_libraries(test_vla_bridge PRIVATE vla_bridge cnpy)
            add_test(NAME vla_bridge COMMAND test_vla_bridge)
            set_tests_properties(vla_bridge PROPERTIES TIMEOUT 120)
        endif()
        if(BUILD_MUJOCO_BACKEND AND _x86)
            add_executable(test_sim_camera example/runtime/test_sim_camera.cpp
                src/perception/rgb/mujoco_camera_publisher.cpp)
            target_include_directories(test_sim_camera PRIVATE ${MUJOCO_INCLUDE_DIR})
            target_link_libraries(test_sim_camera PRIVATE
                humanoid_depth robot_base PkgConfig::EGL PkgConfig::ZMQ ${MUJOCO_LIB})
            target_compile_options(test_sim_camera PRIVATE -UNDEBUG)
            add_test(NAME sim_camera COMMAND test_sim_camera)
            set_tests_properties(sim_camera PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 120)
            add_executable(test_scene_task example/runtime/test_scene_task.cpp
                src/perception/mujoco_scene_task.cpp)
            target_include_directories(test_scene_task PRIVATE src/perception ${MUJOCO_INCLUDE_DIR})
            target_link_libraries(test_scene_task PRIVATE robot_base ${MUJOCO_LIB})
            target_compile_options(test_scene_task PRIVATE -UNDEBUG)
            add_test(NAME scene_task COMMAND test_scene_task)
            set_tests_properties(scene_task PROPERTIES TIMEOUT 30)
        endif()
        add_executable(test_clock_anchor_server example/runtime/test_clock_anchor_server.cpp
            src/perception/clock_anchor_server.cpp)
        target_include_directories(test_clock_anchor_server PRIVATE src/perception)
        target_link_libraries(test_clock_anchor_server PRIVATE robot_base PkgConfig::ZMQ nlohmann_json::nlohmann_json)
        target_compile_options(test_clock_anchor_server PRIVATE -UNDEBUG)
        add_test(NAME clock_anchor_server COMMAND test_clock_anchor_server)
        set_tests_properties(clock_anchor_server PROPERTIES TIMEOUT 5)
    endif()
    if(HUMANOID_ENABLE_BRAIN)
        add_library(fake_pxrea_sdk MODULE example/runtime/fake_pxrea_sdk.cpp)
        target_include_directories(fake_pxrea_sdk PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/brain_service/pico)
        add_executable(test_pico_input example/runtime/test_pico_input.cpp)
        target_link_libraries(test_pico_input PRIVATE pico_bridge)
        target_compile_definitions(test_pico_input PRIVATE FAKE_PXREA_SDK="$<TARGET_FILE:fake_pxrea_sdk>")
        add_dependencies(test_pico_input fake_pxrea_sdk)
        add_test(NAME pico_input COMMAND test_pico_input)
    endif()
    find_program(OPERATOR_NODE_EXECUTABLE node)
    if(OPERATOR_NODE_EXECUTABLE)
        add_test(NAME operator_web COMMAND ${OPERATOR_NODE_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/test_web.js)
        add_test(NAME operator_web_booth COMMAND ${OPERATOR_NODE_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/test_web_booth.js)
        add_test(NAME operator_web_connection COMMAND ${OPERATOR_NODE_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/test_web_connection.js)
    endif()
    enable_testing()
    add_executable(test_status_reporting example/transport_executor/test_status_reporting.cpp)
    target_include_directories(test_status_reporting PRIVATE
        src/runtime/control src/transport/transport_executor)
    target_link_libraries(test_status_reporting PRIVATE transport_executor robot_base)
    target_compile_options(test_status_reporting PRIVATE -UNDEBUG)
    add_test(NAME status_reporting COMMAND test_status_reporting)
    add_executable(test_operator_service example/operator_service/test_operator_service.cpp)
    target_link_libraries(test_operator_service PRIVATE operator_service)
    target_compile_options(test_operator_service PRIVATE -UNDEBUG)
    add_executable(test_operator_network example/operator_service/test_operator_network.cpp)
    target_link_libraries(test_operator_network PRIVATE
        operator_service operator_client transport_executor)
    target_compile_options(test_operator_network PRIVATE -UNDEBUG)
    add_test(NAME operator_service COMMAND test_operator_service
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml)
    add_test(NAME operator_network COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --real)
    add_test(NAME operator_network_shm COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --real --shm)
    add_test(NAME operator_simulation COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --sim)
    add_test(NAME operator_trajectory COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --trajectory)
    add_test(NAME operator_trajectory_simulation COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --trajectory --sim)
    add_test(NAME operator_administrator COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --trajectory --admin)
    set_tests_properties(operator_network operator_network_shm operator_simulation operator_trajectory
        operator_trajectory_simulation operator_administrator PROPERTIES RUN_SERIAL TRUE TIMEOUT 20)

    add_executable(test_operator_mcp_protocol
        example/operator_service/test_operator_mcp_protocol.cpp
        clients/mcp/mcp_stdio_server.cpp)
    target_include_directories(test_operator_mcp_protocol PRIVATE clients/mcp)
    target_link_libraries(test_operator_mcp_protocol PRIVATE nlohmann_json::nlohmann_json)
    target_compile_options(test_operator_mcp_protocol PRIVATE -UNDEBUG)
    add_test(NAME operator_mcp_protocol COMMAND test_operator_mcp_protocol)
    set_tests_properties(operator_mcp_protocol PROPERTIES TIMEOUT 20)

    add_executable(test_operator_mcp example/operator_service/test_operator_mcp.cpp)
    target_link_libraries(test_operator_mcp PRIVATE operator_client transport_executor
        nlohmann_json::nlohmann_json Threads::Threads)
    target_compile_options(test_operator_mcp PRIVATE -UNDEBUG)
    add_dependencies(test_operator_mcp hmi_runtime humanoid_operator_mcp)
    add_test(NAME operator_mcp COMMAND test_operator_mcp
        $<TARGET_FILE:hmi_runtime> $<TARGET_FILE:humanoid_operator_mcp>)
    set_tests_properties(operator_mcp PROPERTIES RUN_SERIAL TRUE TIMEOUT 60)
    install(TARGETS test_operator_mcp_protocol test_operator_mcp RUNTIME DESTINATION bin)

    find_package(Python3 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        foreach(_test IN ITEMS audio_control cloud_tts forum_audio)
            add_test(NAME operator_${_test} COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/test_${_test}.py)
        endforeach()
        add_test(NAME operator_voice_web COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/test_voice_web.py)
        set_tests_properties(operator_voice_web PROPERTIES RUN_SERIAL TRUE TIMEOUT 120)
    endif()

    add_test(NAME operator_real_terminal_only COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --terminal-only)
    add_test(NAME operator_paired_actions COMMAND test_operator_network $<TARGET_FILE:hmi_runtime>
        ${CMAKE_CURRENT_SOURCE_DIR}/example/operator_service/network.yaml --paired)
    set_tests_properties(operator_simulation operator_real_terminal_only operator_network
        operator_paired_actions
        PROPERTIES RUN_SERIAL TRUE TIMEOUT 20)
    add_executable(test_hmi_policy_switch example/runtime/test_hmi_policy_switch.cpp)
    target_link_libraries(test_hmi_policy_switch PRIVATE transport_executor robot_base util)
    add_test(NAME hmi_policy_switch
        COMMAND test_hmi_policy_switch $<TARGET_FILE:hmi_runtime> $<TARGET_FILE:hmi_tui>)
    set_tests_properties(hmi_policy_switch PROPERTIES RUN_SERIAL TRUE TIMEOUT 25)
    add_test(NAME driver_runtime_backend_selection
        COMMAND test_driver_runtime ${DRIVER_RUNTIME_EXAMPLE_CONFIG})
    if(BUILD_WHOLE_BODY_BACKEND)
        add_executable(test_bus_telemetry example/runtime/test_bus_telemetry.cpp)
        target_include_directories(test_bus_telemetry PRIVATE
            src/runtime/driver src/runtime/common ${WHOLE_BODY_INCLUDE_DIR})
        target_link_libraries(test_bus_telemetry PRIVATE robot_base)
        add_test(NAME bus_telemetry COMMAND test_bus_telemetry)
        set_tests_properties(bus_telemetry PROPERTIES TIMEOUT 10)
        install(TARGETS test_bus_telemetry RUNTIME DESTINATION bin)
        add_executable(test_hardware_recovery
            example/driver_runtime/test_hardware_recovery.cpp
            src/runtime/driver/backends/whole_body_backend.cpp
            src/runtime/driver/backends/whole_body_adapter.cpp)
        target_include_directories(test_hardware_recovery PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/driver
            ${CMAKE_CURRENT_SOURCE_DIR}/src/runtime/common
            ${WHOLE_BODY_INCLUDE_DIR})
        target_link_libraries(test_hardware_recovery PRIVATE robot_base)
        target_compile_options(test_hardware_recovery PRIVATE -UNDEBUG)
        add_test(NAME hardware_recovery COMMAND test_hardware_recovery
            ${CMAKE_CURRENT_SOURCE_DIR}/example/behavior_manager/config_example.yaml)
        set_tests_properties(hardware_recovery PROPERTIES TIMEOUT 15)
    endif()
    if(TARGET visual_grasp)
        foreach(_grasp_test visual_grasp_core sorting_task head_rgbd grasp_policy arm_path)
            add_executable(test_${_grasp_test} example/driver_runtime/test_${_grasp_test}.cpp)
            target_link_libraries(test_${_grasp_test} PRIVATE visual_grasp)
            add_test(NAME ${_grasp_test} COMMAND test_${_grasp_test})
            set_tests_properties(${_grasp_test} PROPERTIES TIMEOUT 30)
        endforeach()
        # These load the robot scene and are skipped when humanoid_linglong is absent.
        foreach(_grasp_test arm_tracking_qp grasp_planner visual_grasp)
            add_executable(test_${_grasp_test} example/driver_runtime/test_${_grasp_test}.cpp)
            target_link_libraries(test_${_grasp_test} PRIVATE visual_grasp ${CMAKE_DL_LIBS})
            add_test(NAME ${_grasp_test} COMMAND test_${_grasp_test}
                ${CMAKE_CURRENT_SOURCE_DIR}/../humanoid_linglong)
            set_tests_properties(${_grasp_test} PROPERTIES TIMEOUT 600 SKIP_RETURN_CODE 77)
        endforeach()
    endif()
    if(TARGET driver_runtime)
        add_test(NAME driver_cli_help COMMAND driver_runtime --help)
        add_test(NAME driver_cli_missing_backend
            COMMAND driver_runtime unused.yaml --backend)
        add_test(NAME driver_cli_duplicate_backend
            COMMAND driver_runtime unused.yaml --backend mujoco --backend whole_body)
        add_test(NAME driver_cli_invalid_backend
            COMMAND driver_runtime unused.yaml --backend invalid)
        add_test(NAME driver_cli_unknown_option
            COMMAND driver_runtime unused.yaml --sim)
        set_tests_properties(driver_cli_missing_backend driver_cli_duplicate_backend
            driver_cli_invalid_backend driver_cli_unknown_option
            PROPERTIES WILL_FAIL TRUE TIMEOUT 5)
    endif()
endif()

if(BUILD_RL)
    add_executable(test_behavior example/behavior_manager/test_behavior.cpp)
    target_include_directories(test_behavior PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${RL_INCLUDE_DIR}
    )
    target_link_libraries(test_behavior PRIVATE behavior_manager transport_executor robot_base)
    install(TARGETS test_behavior RUNTIME DESTINATION bin)

    add_executable(test_policy_adapter
        example/behavior_manager/test_policy_adapter.cpp)
    target_include_directories(test_policy_adapter PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager
        ${CMAKE_CURRENT_SOURCE_DIR}/src/transport/transport_executor
        ${RL_INCLUDE_DIR}
    )
    target_link_libraries(test_policy_adapter PRIVATE
        behavior_manager robot_base Eigen3::Eigen ${RL_LIB} cnpy)
    install(TARGETS test_policy_adapter RUNTIME DESTINATION bin)

    if(BUILD_TESTS)
        add_test(NAME policy_adapter COMMAND test_policy_adapter)
        add_executable(test_sonic_takeover example/behavior_manager/test_sonic_takeover.cpp)
        target_include_directories(test_sonic_takeover PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager)
        target_link_libraries(test_sonic_takeover PRIVATE behavior_manager robot_base)
        add_test(NAME sonic_takeover COMMAND test_sonic_takeover)
        add_executable(test_motion_planner example/behavior_manager/test_motion_planner.cpp)
        target_include_directories(test_motion_planner PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager)
        target_link_libraries(test_motion_planner PRIVATE behavior_manager robot_base Threads::Threads)
        add_test(NAME motion_planner COMMAND test_motion_planner)
        set_tests_properties(motion_planner PROPERTIES TIMEOUT 60)
        if(HUMANOID_ENABLE_BRAIN)
            target_compile_definitions(test_motion_planner PRIVATE HAS_BRAIN_PLANNER)
            add_executable(test_brain_planner example/behavior_manager/test_brain_planner.cpp)
            target_include_directories(test_brain_planner PRIVATE
                ${CMAKE_CURRENT_SOURCE_DIR}/include
                ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager)
            target_link_libraries(test_brain_planner PRIVATE
                behavior_manager robot_base humanoid_brain_link Threads::Threads)
            add_test(NAME latent_stream COMMAND test_brain_planner)
            set_tests_properties(latent_stream PROPERTIES TIMEOUT 120)
            add_executable(test_reference_extension example/runtime/test_reference_extension.cpp)
            target_include_directories(test_reference_extension PRIVATE
                ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager ${RL_INCLUDE_DIR})
            target_link_libraries(test_reference_extension PRIVATE
                behavior_manager brain_session robot_base Eigen3::Eigen ${RL_LIB} Threads::Threads)
            add_test(NAME reference_extension COMMAND test_reference_extension)
            set_tests_properties(reference_extension PROPERTIES TIMEOUT 30)
            add_executable(test_pico_bridge example/runtime/test_pico_bridge.cpp)
            target_include_directories(test_pico_bridge PRIVATE
                ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager ${RL_INCLUDE_DIR})
            target_link_libraries(test_pico_bridge PRIVATE behavior_manager pico_bridge ${RL_LIB})
            target_compile_definitions(test_pico_bridge PRIVATE FAKE_PXREA_SDK="$<TARGET_FILE:fake_pxrea_sdk>")
            add_dependencies(test_pico_bridge fake_pxrea_sdk)
            add_test(NAME pico_bridge COMMAND test_pico_bridge)
            set_tests_properties(pico_bridge PROPERTIES TIMEOUT 60)
        endif()
        add_executable(test_supermimic example/behavior_manager/test_supermimic.cpp)
        target_include_directories(test_supermimic PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager ${RL_INCLUDE_DIR})
        target_link_libraries(test_supermimic PRIVATE
            behavior_manager robot_base Eigen3::Eigen ${RL_LIB} cnpy)
        add_test(NAME supermimic COMMAND test_supermimic)
        set_tests_properties(supermimic PROPERTIES TIMEOUT 30)
        add_executable(test_home_limits example/behavior_manager/test_home_limits.cpp)
        target_include_directories(test_home_limits PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager ${RL_INCLUDE_DIR})
        target_link_libraries(test_home_limits PRIVATE behavior_manager robot_base Eigen3::Eigen)
        add_test(NAME home_limits COMMAND test_home_limits)
        add_executable(test_trajectory example/behavior_manager/test_trajectory.cpp)
        target_include_directories(test_trajectory PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager)
        target_link_libraries(test_trajectory PRIVATE behavior_manager cnpy)
        add_test(NAME trajectory COMMAND test_trajectory)
        install(TARGETS test_trajectory RUNTIME DESTINATION bin)
        add_executable(test_stance_motion example/behavior_manager/test_stance_motion.cpp)
        target_include_directories(test_stance_motion PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager ${RL_INCLUDE_DIR})
        target_link_libraries(test_stance_motion PRIVATE
            behavior_manager robot_base Eigen3::Eigen ${RL_LIB} cnpy)
        add_test(NAME stance_motion COMMAND test_stance_motion)

        add_executable(test_policy_switch
            example/behavior_manager/test_policy_switch.cpp)
        target_include_directories(test_policy_switch PRIVATE
            src/transport/transport_executor src/behavior_manager)
        target_link_libraries(test_policy_switch PRIVATE behavior_manager robot_base)
        add_test(NAME policy_switch COMMAND test_policy_switch)
        set_tests_properties(policy_switch PROPERTIES TIMEOUT 30)

        add_executable(test_rl_target_limits
            example/behavior_manager/test_rl_target_limits.cpp)
        target_include_directories(test_rl_target_limits PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager
            ${RL_INCLUDE_DIR})
        target_link_libraries(test_rl_target_limits PRIVATE
            behavior_manager robot_base Eigen3::Eigen)
        add_test(NAME rl_target_limits COMMAND test_rl_target_limits)

        add_executable(test_rl_inference_logging
            example/behavior_manager/test_rl_inference_logging.cpp)
        target_include_directories(test_rl_inference_logging PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager
            ${RL_INCLUDE_DIR})
        target_link_libraries(test_rl_inference_logging PRIVATE
            behavior_manager robot_base Eigen3::Eigen)
        add_test(NAME rl_inference_logging COMMAND test_rl_inference_logging)
    endif()

    # StateRL 异步运行时：复用生产 FSM/StateRL/ThreadLoop，以 synthetic
    # 传感器驱动；不包含 transport、关节总线或执行器闭环。
    add_executable(benchmark_humanoid_policy
        example/behavior_manager/benchmark_humanoid_policy.cpp)
    target_include_directories(benchmark_humanoid_policy PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src/behavior_manager
        ${CMAKE_CURRENT_BINARY_DIR}/generated
        ${RL_INCLUDE_DIR}
    )
    target_link_libraries(benchmark_humanoid_policy PRIVATE
        behavior_manager robot_base Eigen3::Eigen ${RL_LIB} cnpy)
    set_target_properties(benchmark_humanoid_policy PROPERTIES
        BUILD_RPATH_USE_ORIGIN ON
    )

    string(TOUPPER "${CMAKE_BUILD_TYPE}" _common_build_type_upper)
    get_directory_property(_common_compile_options COMPILE_OPTIONS)
    string(JOIN " " _common_directory_flags ${_common_compile_options})
    set(_common_benchmark_flags
        "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${_common_build_type_upper}} ${_common_directory_flags}")
    string(STRIP "${_common_benchmark_flags}" _common_benchmark_flags)

    # Build metadata may contain quotes, backslashes, semicolons or newlines.
    # Generate a header instead of passing arbitrary text through -D, where it
    # could be re-tokenized by CMake, the build tool or the compiler driver.
    set(_common_benchmark_build_type "${CMAKE_BUILD_TYPE}")
    foreach(_metadata_var
            _common_benchmark_build_type
            _common_benchmark_flags)
        string(REPLACE "\\" "\\\\" ${_metadata_var} "${${_metadata_var}}")
        string(REPLACE "\"" "\\\"" ${_metadata_var} "${${_metadata_var}}")
        string(REPLACE "\n" "\\n" ${_metadata_var} "${${_metadata_var}}")
        string(REPLACE "\r" "\\r" ${_metadata_var} "${${_metadata_var}}")
        string(REPLACE "\t" "\\t" ${_metadata_var} "${${_metadata_var}}")
    endforeach()
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated")
    configure_file(
        cmake/benchmark_build_metadata.h.in
        generated/benchmark_build_metadata.h
        @ONLY
    )
    install(TARGETS benchmark_humanoid_policy RUNTIME DESTINATION bin)
    install(PROGRAMS scripts/run_benchmark_humanoid_policy.sh
        DESTINATION bin)
endif()
