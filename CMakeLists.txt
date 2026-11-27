#
# Set CMAKE version
#
if(UNIX)
  # The Linux builder is using a locally installed (old) CMake version instead of the one archived in $devtools :(
  cmake_minimum_required(VERSION 3.10)
else()
  cmake_minimum_required(VERSION 3.16)
endif()


#
# Project information
#
set(VERSION 60.2.1)
project(motion_lib_jobs
        VERSION ${VERSION}
        DESCRIPTION "Motion Jobs library"
        LANGUAGES CXX
)

#
# Set CMAKE Variables (UserSettings)
# Set CELIX_DEPENDENCY_DIR variable to the celix dependency directory, necessary to find the libraries
# Set CONTROLX_DEPENDENCY_DIR variable to the sysControlX dependency directory
# e.g. set(CELIX_DEPENDENCY_DIR ${CMAKE_SOURCE_DIR}/private/dependencies/libCelix)
set(DEPENDENCIES_ROOT ${CMAKE_SOURCE_DIR}/private/dependencies)
set(LIBBASE_DEPENDENCY_DIR               ${DEPENDENCIES_ROOT}/libbase)
set(UBUNTU_PACKAGES_DEPENDENCY_DIR       ${DEPENDENCIES_ROOT}/oss.ubuntu.packages)
set(TESTBUDDY_DEPENDENCY_DIR             ${DEPENDENCIES_ROOT}/apptestbuddy)
set(MOTION_CORE_DEPENDENCY_DIR           ${DEPENDENCIES_ROOT}/bundle/motion.core)
set(MOTION_LIB_KINEMATICS_DEPENDENCY_DIR ${DEPENDENCIES_ROOT}/motion.lib.kinematics)
set(MOTION_LIB_MATH_DEPENDENCY_DIR       ${DEPENDENCIES_ROOT}/motion.lib.math)
set(MOTION_LIB_COMMON_DEPENDENCY_DIR     ${DEPENDENCIES_ROOT}/motion.lib.common)
set(MOTION_LIB_BASE_DEPENDENCY_DIR       ${DEPENDENCIES_ROOT}/motion.lib.base)
set(MOTION_LIB_TEST_DEPENDENCY_DIR       ${DEPENDENCIES_ROOT}/motion.lib.test)
set(EIGEN_DEPENDENCY_DIR                 ${DEPENDENCIES_ROOT}/oss.eigen)
set(DIAGNOSIS_DEPENDENCY_DIR             ${DEPENDENCIES_ROOT}/bundle/common.log.diagnosis)
set(AOX_DEPENDENCY_DIR                   ${DEPENDENCIES_ROOT}/common.aox)
set(AXISPROFILE_DEPENDENCY_DIR           ${DEPENDENCIES_ROOT}/bundle/comm.axisprofile)

#
# Providing content of ubuntu package pool
#
if( UNIX )
  set(CDF_FOLDER "${UBUNTU_PACKAGES_DEPENDENCY_DIR}/public/cdf/motion/core")
  message(STATUS "CDF_FOLDER: ${CDF_FOLDER}")

  find_package(Python REQUIRED)
  execute_process(
    COMMAND ${Python_EXECUTABLE} ${UBUNTU_PACKAGES_DEPENDENCY_DIR}/public/helper/debhelper.py --folder "${CDF_FOLDER}"
    RESULT_VARIABLE PYTHON_RESULT
    OUTPUT_VARIABLE PYTHON_OUTPUT
    ERROR_VARIABLE PYTHON_ERROR
  )

  if (${PYTHON_RESULT})
    message(FATAL_ERROR ${PYTHON_ERROR})
  endif()
  # message(STATUS ${PYTHON_ERROR})
endif()

#[[
See https://inside-docupedia.bosch.com/confluence/display/IAX/CX-ARC%3A+CORE+Platform #187
- # Enable all C++ Warnings
Once the warnings in dependent bundles are solved, /WX and -Werror should be enabled...
#]]
if(MSVC)
  add_compile_options(/W4 /MP) # /WX)
else()
  add_compile_options(-Wall -Wextra) #-Wpedantic -Werror)
endif()

#
# only needed for systemd logger
#
# set libraries dirs and includes
#
if( ${CMAKE_SYSTEM_PROCESSOR} MATCHES "x64")
  set( LIBRARY_DEP_DIR ${UBUNTU_PACKAGES_DEPENDENCY_DIR}/public/composition/amd64/usr/lib/x86_64-linux-gnu/ )
  set( LIBRARY_INCLUDES ${UBUNTU_PACKAGES_DEPENDENCY_DIR}/public/composition/amd64/usr/include/ )
elseif( ${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
  set( LIBRARY_DEP_DIR ${UBUNTU_PACKAGES_DEPENDENCY_DIR}/public/composition/arm64/usr/lib/aarch64-linux-gnu/ )
  set( LIBRARY_INCLUDES ${UBUNTU_PACKAGES_DEPENDENCY_DIR}/public/composition/arm64/usr/include/ )
else()
  message( FATAL_ERROR "Unknown CPU System!")
endif()

#
# set libraries dirs and includes
#
set( MOTION_CORE_LIBRARY_DIR             ${MOTION_CORE_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE})
set( MOTION_LIB_KINEMATICS_LIBRARY_DIR   ${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE})
set( MOTION_LIB_MATH_LIBRARY_DIR         ${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE})
set( MOTION_LIB_COMMON_LIBRARY_DIR       ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE})
set( MOTION_LIB_BASE_LIBRARY_DIR         ${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE})
set( MOTION_LIB_TEST_LIBRARY_DIR         ${MOTION_LIB_TEST_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE})
set( AOX_LIBRARY_DIR                     ${AOX_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE})


link_directories(
  ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
  ${CMAKE_SOURCE_DIR}/public/lib/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
  ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
  ${MOTION_CORE_LIBRARY_DIR}
  ${MOTION_LIB_KINEMATICS_LIBRARY_DIR}
  ${MOTION_LIB_MATH_LIBRARY_DIR}
  ${MOTION_LIB_COMMON_LIBRARY_DIR}
  ${MOTION_LIB_BASE_LIBRARY_DIR}
  ${MOTION_LIB_TEST_LIBRARY_DIR}
  ${LIBRARY_DEP_DIR}
  ${AOX_LIBRARY_DIR}
)

#
#
#
message( STATUS "============================================" )
message( STATUS "START of project ${PROJECT_NAME}" )
message( STATUS "============================================" )


#
# Check if buildinfo.properties exists
#
if(EXISTS "${CMAKE_SOURCE_DIR}/buildinfo.properties")
  file(READ ${CMAKE_SOURCE_DIR}/buildinfo.properties TMPTXT)
  string(FIND "${TMPTXT}" "BUILDINFO_VERSION" MATCHRESULT)
  if(${MATCHRESULT} EQUAL -1)
    message( STATUS "Buildinfo version not found in buildinfo.properties" )
    file(APPEND ${CMAKE_SOURCE_DIR}/buildinfo.properties "BUILDINFO_VERSION = ${VERSION}")
  endif()
else()
  file(WRITE ${CMAKE_SOURCE_DIR}/buildinfo.properties "BUILDINFO_NAME =
BUILDINFO_ORG =
BUILDINFO_DATE =
BUILDINFO_TIME =
BUILDINFO_USERNAME =
BUILDINFO_BUILD_URL =
BUILDINFO_MACHINENAME = localbuild
BUILDINFO_GIT_COMMIT =
BUILDINFO_GIT_COMMITTER_NAME =
BUILDINFO_GIT_URL =
BUILDINFO_GIT_BRANCH =
BUILDINFO_VERSION = ${VERSION}
BUILDINFO_DOCKER_IMAGE =
")
endif()



#
# Loop over all projects within subfolders
#
file ( GLOB_RECURSE PROJECTS ${CMAKE_SOURCE_DIR}/*/CMakeLists.txt )
list (FILTER PROJECTS EXCLUDE REGEX "oss.ubuntu.packages")
foreach ( PRJ ${PROJECTS} )
  message( STATUS "" )
  message( STATUS "============================================" )
  message( STATUS "Creating project for ${PRJ}" )
  message( STATUS "============================================" )

  get_filename_component( PRJ_PATH ${PRJ} DIRECTORY )
  message( STATUS " adding project " ${PRJ_PATH} )
  add_subdirectory( ${PRJ_PATH} )
endforeach()

#
#
#
message( STATUS "============================================" )
message( STATUS "END of project ${PROJECT_NAME}" )
message( STATUS "============================================" )
