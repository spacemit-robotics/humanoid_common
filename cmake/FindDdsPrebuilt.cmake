# FindDdsPrebuilt.cmake - 查找 CycloneDDS / Fast DDS 预编译库，不从源码编译
#
# 用法：find_package(DdsPrebuilt REQUIRED COMPONENTS CycloneDDS FastDDS)
#
# 来源按架构区分：
#   riscv64 → SpaceMIT bianbu26 prebuilt_libs，自动下载到 ~/.cache/thirdparty，
#             运行库装入 lib/humanoid_dds
#   其他    → 系统已安装的包（ROS 2 的 ros-<distro>-cyclonedds / ros-<distro>-fastrtps），
#             其他安装位置用 -DCMAKE_PREFIX_PATH 指定
# 对应的系统包由 package.xml 列出。
#
# 提供：
#   DdsPrebuilt_CycloneDDS_TARGET / DdsPrebuilt_FastDDS_TARGET  链接目标
#   DdsPrebuilt_RUNTIME_LIBRARIES                               需要随包安装的运行库

set(_dds_url "https://archive.spacemit.com/ros2/prebuilt_libs/bianbu26/opt/ext")
set(DdsPrebuilt_RUNTIME_LIBRARIES "")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "riscv64|riscv")
    include("${CMAKE_CURRENT_LIST_DIR}/FetchThirdParty.cmake")
    if("CycloneDDS" IN_LIST DdsPrebuilt_FIND_COMPONENTS)
        fetch_thirdparty(
            NAME cyclonedds-prebuilt
            ARCHIVE_URL "${_dds_url}/cyclonedds/cyclonedds-0.10.5.tar.gz"
            ARCHIVE_SHA256 eb0284c8f577f2ed3a2b986fa8e5c8f90b9bc766d6960ddf393cc3b5b27bf3b3
            ARCHIVE_SUBDIR cyclonedds-0.10.5
            OUT_SOURCE_DIR _dds_root)
        find_package(CycloneDDS QUIET CONFIG
            PATHS "${_dds_root}" NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
        file(GLOB _dds_libs "${_dds_root}/lib/libddsc.so*")
        list(APPEND DdsPrebuilt_RUNTIME_LIBRARIES ${_dds_libs})
    endif()
    if("FastDDS" IN_LIST DdsPrebuilt_FIND_COMPONENTS)
        # 预编译的 libfastdds 依赖 TinyXML2 11，由系统软件包提供
        find_library(DdsPrebuilt_TINYXML2_LIBRARY NAMES libtinyxml2.so.11)
        mark_as_advanced(DdsPrebuilt_TINYXML2_LIBRARY)
        if(NOT DdsPrebuilt_TINYXML2_LIBRARY AND DdsPrebuilt_FIND_REQUIRED_FastDDS)
            message(FATAL_ERROR "Fast DDS 预编译库需要 libtinyxml2.so.11: sudo apt install libtinyxml2-11")
        endif()
    endif()
    if("FastDDS" IN_LIST DdsPrebuilt_FIND_COMPONENTS AND DdsPrebuilt_TINYXML2_LIBRARY)
        fetch_thirdparty(
            NAME fastdds-prebuilt
            ARCHIVE_URL "${_dds_url}/fastdds/fastdds-3.4.x.tar.gz"
            ARCHIVE_SHA256 bf78b1299ef5a7fe40e1bceada97d3d08dccbf302c265f99e5f1bcbcf0176c35
            ARCHIVE_SUBDIR fastdds-3.4.x
            OUT_SOURCE_DIR _dds_root)
        foreach(_dds_package IN ITEMS fastcdr foonathan_memory fastdds)
            find_package(${_dds_package} QUIET CONFIG
                PATHS "${_dds_root}" NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
        endforeach()
        file(GLOB _dds_libs "${_dds_root}/lib/libfastdds.so*" "${_dds_root}/lib/libfastcdr.so*"
            "${_dds_root}/lib/libfoonathan_memory*.so*")
        list(APPEND DdsPrebuilt_RUNTIME_LIBRARIES ${_dds_libs})
    endif()
else()
    # 未 source ROS 2 环境时也能找到。只在本模块内追加，不影响其他依赖的查找。
    set(_dds_prefix_path "${CMAKE_PREFIX_PATH}")
    file(GLOB _dds_ros_prefixes "/opt/ros/*")
    list(APPEND CMAKE_PREFIX_PATH ${_dds_ros_prefixes})
    if("CycloneDDS" IN_LIST DdsPrebuilt_FIND_COMPONENTS)
        find_package(CycloneDDS QUIET CONFIG)
        # ROS 2 的 libddsc 依赖 iceoryx，但它的 CMake 配置不会查找
        find_package(iceoryx_binding_c QUIET CONFIG)
    endif()
    if("FastDDS" IN_LIST DdsPrebuilt_FIND_COMPONENTS)
        find_package(fastdds QUIET CONFIG)
        if(NOT fastdds_FOUND)
            find_package(fastrtps QUIET CONFIG)
        endif()
    endif()
    set(CMAKE_PREFIX_PATH "${_dds_prefix_path}")
endif()

set(_dds_found "")
if(TARGET CycloneDDS::ddsc)
    set(DdsPrebuilt_CycloneDDS_TARGET CycloneDDS::ddsc)
    if(TARGET iceoryx_binding_c::iceoryx_binding_c)
        # ROS 2 的 libddsc 自带的 RUNPATH 指不到 iceoryx。直接依赖它，运行时经使用方的 RPATH 查找。
        list(APPEND DdsPrebuilt_CycloneDDS_TARGET -Wl,--push-state,--no-as-needed
            iceoryx_binding_c::iceoryx_binding_c -Wl,--pop-state)
    endif()
    set(DdsPrebuilt_CycloneDDS_FOUND TRUE)
    list(APPEND _dds_found "CycloneDDS ${CycloneDDS_VERSION} (${CycloneDDS_DIR})")
endif()
foreach(_dds_target IN ITEMS fastrtps fastdds)
    if(TARGET ${_dds_target})
        set(DdsPrebuilt_FastDDS_TARGET ${_dds_target})
        set(DdsPrebuilt_FastDDS_FOUND TRUE)
        list(APPEND _dds_found "Fast DDS ${${_dds_target}_VERSION} (${${_dds_target}_DIR})")
    endif()
endforeach()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(DdsPrebuilt
    REQUIRED_VARS _dds_found
    HANDLE_COMPONENTS
    REASON_FAILURE_MESSAGE
        "x86_64 可安装 ros-humble-cyclonedds / ros-humble-fastrtps，或用 -DCMAKE_PREFIX_PATH 指定安装位置")
