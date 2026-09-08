#
# Set up source files and header
#
if(MSVC)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()


# --- motion_lib_jobs_helper shared library ---
set( TARGET_PROJECT_NAME_SHARED motion_lib_jobs_helper )


find_package (Threads)

file( GLOB_RECURSE MOTIONJOBSHELPER_SRC_FILES ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp )

if(MSVC)
  set( INCLUDE_FILES
   ../test/stdafx.h
  )
endif(MSVC)


add_library(${TARGET_PROJECT_NAME_SHARED} SHARED
                  ${INCLUDE_FILES}
                  ${MOTIONJOBSHELPER_SRC_FILES}
                  ${TEST_FILES_ADDITIONAL})

add_dependencies( ${TARGET_PROJECT_NAME_SHARED}  motion_lib_jobs )

target_include_directories( ${TARGET_PROJECT_NAME_SHARED}

  PRIVATE ${LIBRARY_INCLUDES}
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
  PRIVATE ${CMAKE_SOURCE_DIR}/private/src/test
  PRIVATE ${CMAKE_SOURCE_DIR}/private/src/impl
  PRIVATE ${CMAKE_SOURCE_DIR}/public/include
  PRIVATE ${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/include
  PRIVATE ${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/include
  PRIVATE ${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/include 
  PRIVATE ${MOTION_LIB_TEST_DEPENDENCY_DIR}/public/include
  PRIVATE ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/include
  PRIVATE ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/src
  PRIVATE ${MOTION_CORE_DEPENDENCY_DIR}/public/include
  ${EIGEN_DEPENDENCY_DIR}/public/include
  ${LIBBASE_DEPENDENCY_DIR}/public/include
  ${TESTBUDDY_DEPENDENCY_DIR}/public/include
  ${TESTBUDDY_DEPENDENCY_DIR}/public/src/utility
)

# This is the list of include definitions which is private to and not needed to use this lib.
set( PRIVATE_COMPILE_DEFS
  _CRT_SECURE_NO_WARNINGS
  UNICODE
)

target_compile_definitions ( ${TARGET_PROJECT_NAME_SHARED}
  PUBLIC  ${PUBLIC_COMPILE_DEFS}
  PRIVATE ${PRIVATE_COMPILE_DEFS}
)

if( UNIX )
  target_compile_options ( ${TARGET_PROJECT_NAME_SHARED}
    PRIVATE -fcheck-new
  )

  SET(CMAKE_SHARED_LINKER_FLAGS  "${CMAKE_SHARED_LINKER_FLAGS} -Wl,-R -Wl,.")

  if (CMAKE_BUILD_TYPE STREQUAL "debug")
    target_compile_options ( ${TARGET_PROJECT_NAME_SHARED}
      PRIVATE --coverage
    )
    target_link_libraries(
      ${TARGET_PROJECT_NAME_SHARED}
      -rdynamic -g
      ${CMAKE_THREAD_LIBS_INIT}
      motion_lib_jobs
      gcov
    )
  else()
    target_compile_options ( ${TARGET_PROJECT_NAME_SHARED}
      PRIVATE -O3
    )
    target_link_libraries(
      ${TARGET_PROJECT_NAME_SHARED}
      ${CMAKE_THREAD_LIBS_INIT}
      motion_lib_jobs
    )

    include(MSCReleaseWithDebug)
    msc_release_with_debug(${TARGET_PROJECT_NAME_SHARED})

  endif()
else()
    target_link_libraries(
      ${TARGET_PROJECT_NAME_SHARED}
      motion_lib_jobs
    )
endif()


#
# Install target dep. generator type
#
if(MSVC)
  # Remove MSVC devtools prefix because we use Debug / Release folder
  set( CMAKE_DEBUG_POSTFIX "" )

  # multi-configuration generator (Visual Studio)
  install( TARGETS ${TARGET_PROJECT_NAME_SHARED} 
    CONFIGURATIONS ${CMAKE_BUILD_TYPE}
    RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    COMPONENT ${BUNDLE_PROJECT_NAME}
  )

  install( TARGETS ${TARGET_PROJECT_NAME_SHARED} 
    CONFIGURATIONS ${CMAKE_BUILD_TYPE}
    RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    COMPONENT ${BUNDLE_PROJECT_NAME}
  )

  # copy pdb file to public (needed for debugging within a dll)
  if ((${CMAKE_BUILD_TYPE} MATCHES "debug") OR (${CMAKE_BUILD_TYPE} MATCHES "Debug"))
    if(${CMAKE_GENERATOR} MATCHES "Visual Studio")
      # "Visual Studio 15 2017 Win64" jenkins build
      install(
        FILES  ${CMAKE_CURRENT_BINARY_DIR}/Debug/${TARGET_PROJECT_NAME_SHARED}.pdb
        DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/debug
      )
    elseif(${CMAKE_GENERATOR} MATCHES "Ninja")
      # "Ninja" build
      install(
        FILES $<TARGET_PDB_FILE:${TARGET_PROJECT_NAME_SHARED}>
        DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/debug
      )
    else()
      message(SEND_ERROR "Unknown CMake generator '${CMAKE_GENERATOR}' @ ${CMAKE_CURRENT_LIST_LINE}:${CMAKE_CURRENT_LIST_FILE}.")
    endif()
  endif()
else()
  # single-configuration generator (Unix Makefile)
  install( TARGETS ${TARGET_PROJECT_NAME_SHARED}
    RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    COMPONENT ${BUNDLE_PROJECT_NAME}
  )

  install( TARGETS ${TARGET_PROJECT_NAME_SHARED}
    RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    COMPONENT ${BUNDLE_PROJECT_NAME}
  )

  if( (CMAKE_BUILD_TYPE STREQUAL "release") AND (DEFINED ENV{JENKINS_HOME}) )
    string(TOLOWER "$ENV{BUILDINFO_GIT_BRANCH}" BRANCH_NAME)
    string(FIND "${BRANCH_NAME}" "master" MASTERRESULT)
    string(FIND "${BRANCH_NAME}" "hotfix" HOTFIXRESULT)
    if( (${MASTERRESULT} EQUAL -1) AND (${HOTFIXRESULT} EQUAL -1) )
      message("Git branch name: $ENV{BUILDINFO_GIT_BRANCH} , no master or hotfix branch")
    else()
      install( FILES
      ${CMAKE_SOURCE_DIR}/private/generated/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/private/src/helper/libmotion_lib_jobs_helper.so.dbg
      DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
      )
    endif()
  endif()

endif(MSVC)
