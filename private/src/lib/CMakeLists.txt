#
# Set up source files and header
#
if(MSVC)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()


# --- jobs shared library ---
set( TARGET_PROJECT_NAME_SHARED motion_lib_jobs )
set( TARGET_PROJECT_NAME_SHARED_GCOV ${TARGET_PROJECT_NAME_SHARED}_gcov )

#
# eigen library pre-processor defines
#
add_definitions( -DEIGEN_MPL2_ONLY )

find_package (Threads)

file( GLOB_RECURSE SOURCE_FILES
      ${CMAKE_SOURCE_DIR}/private/src/impl/*.cpp
      ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/src/motion/common/diagnosis/*.cpp
)

set(PRIVATE_INCLUDE_DIRS
  ${LIBRARY_INCLUDES}
  ./../impl
  ./../impl/${MSC_TARGET_OS}
  ${CMAKE_SOURCE_DIR}/public/include
  ${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/src        # for diagnosis defines
  ${MOTION_CORE_DEPENDENCY_DIR}/public/include
  ${EIGEN_DEPENDENCY_DIR}/public/include
  ${DIAGNOSIS_DEPENDENCY_DIR}/public/include
  ${AXISPROFILE_DEPENDENCY_DIR}/public/include
)

add_library(${TARGET_PROJECT_NAME_SHARED} SHARED ${SOURCE_FILES})

target_include_directories(${TARGET_PROJECT_NAME_SHARED} PRIVATE ${PRIVATE_INCLUDE_DIRS})

  # don't set RPATH in shared library of activator because possibility wrong build paths in *.so
  set_target_properties(${TARGET_PROJECT_NAME_SHARED} PROPERTIES SKIP_BUILD_RPATH true)

if(MSVC)
  #
  # standard debug / release target windows
  #

  target_link_libraries( ${TARGET_PROJECT_NAME_SHARED}
    ${CMAKE_THREAD_LIBS_INIT}
    motion_lib_kinematics
    motion_lib_math
    motion_lib_common
    motion_lib_base
  )
else()
  #
  # standard debug / release target linux
  #
  target_compile_options ( ${TARGET_PROJECT_NAME_SHARED}
    PRIVATE -fcheck-new -fno-math-errno
  )
   
  target_link_libraries( ${TARGET_PROJECT_NAME_SHARED}
    ${CMAKE_THREAD_LIBS_INIT}
    systemd
    motion_lib_kinematics
    motion_lib_math
    motion_lib_common
    motion_lib_base
  )

  if(CMAKE_BUILD_TYPE STREQUAL "release")
    message("Build release version with debug info")
    include(MSCReleaseWithDebug)
    msc_release_with_debug(${TARGET_PROJECT_NAME_SHARED})
  endif()


  if(CMAKE_BUILD_TYPE STREQUAL "debug")
    #
    # additional gcov debug target linux
    #
    add_library(${TARGET_PROJECT_NAME_SHARED_GCOV} SHARED ${SOURCE_FILES})

    target_include_directories(${TARGET_PROJECT_NAME_SHARED_GCOV} PRIVATE ${PRIVATE_INCLUDE_DIRS})

    target_compile_options(${TARGET_PROJECT_NAME_SHARED_GCOV} PRIVATE --coverage -fno-math-errno)

    target_link_libraries(${TARGET_PROJECT_NAME_SHARED_GCOV}
      -rdynamic -g
      ${CMAKE_THREAD_LIBS_INIT}
      systemd
      motion_lib_kinematics
      motion_lib_math
      motion_lib_common
      motion_lib_base
      gcov      
    )
  endif()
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

  # copy pdb file to public (needed for debugging within a dll)
  install(
    FILES $<TARGET_PDB_FILE:${TARGET_PROJECT_NAME_SHARED}>
    DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/debug
    OPTIONAL
  )

else()
  # single-configuration generator (Unix Makefile)
  install( TARGETS ${TARGET_PROJECT_NAME_SHARED}
    RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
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
      ${CMAKE_SOURCE_DIR}/private/generated/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/private/src/lib/libmotion_lib_jobs.so.dbg
      DESTINATION ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
      )
    endif()
  endif()

  if(CMAKE_BUILD_TYPE STREQUAL "debug")
    #
    # additional gcov debug target linux
    #
    install(TARGETS ${TARGET_PROJECT_NAME_SHARED_GCOV}
        RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
        LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
        ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
        COMPONENT ${BUNDLE_PROJECT_NAME}
    )
  endif()
endif(MSVC)
