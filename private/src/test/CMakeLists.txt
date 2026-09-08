#
# Project information
#
set(TARGET_PROJECT_NAME motion_lib_jobs_test)
set(TARGET_PROJECT_NAME_GCOV ${TARGET_PROJECT_NAME}_gcov)


#
# pre-processor defines
#

#
# The list of tests is automatically build.
#

# add recursive all cpp files from private/src/test/unittest
file( GLOB_RECURSE UNITTEST_SRC_FILES ${CMAKE_SOURCE_DIR}/private/src/test/unittest/*.cpp )

# add recursive all cpp files from private/src/test/functiontest
file( GLOB_RECURSE FUNCTIONTEST_SRC_FILES ${CMAKE_SOURCE_DIR}/private/src/test/functiontest/*.cpp )

# add recursive all cpp files from private/src/test/helper
file( GLOB_RECURSE HELPER_SRC_FILES ${CMAKE_SOURCE_DIR}/private/src/test/helper/*.cpp )

# add recursive all cpp files from private/dependencies/bundle/comm.axisprofile/public/include/axisprofile/mockup
file( GLOB_RECURSE AXISPROFILE_MOCK_SRC_FILES ${AXISPROFILE_DEPENDENCY_DIR}/public/include/comm/axisprofile/mockup/*.cpp )

if(MSVC)
  set( INCLUDE_FILES
   stdafx.h
  )

  set( TEST_COMPONENT
	  #some windows specific files
    ${CMAKE_CURRENT_LIST_DIR}/motion.lib.jobs.cpp
    ${CMAKE_CURRENT_LIST_DIR}/stdafx.cpp
  )
endif(MSVC)

# additional source files (e.g. from TestBuddy/utility)
set( TEST_FILES_ADDITIONAL
  ${TESTBUDDY_DEPENDENCY_DIR}/public/src/utility/VectorHelper.cpp
)


set( SOURCE_FILES
  ${TEST_COMPONENT}
  ${UNITTEST_SRC_FILES}
  ${FUNCTIONTEST_SRC_FILES}
  ${HELPER_SRC_FILES}
  ${TEST_FILES_ADDITIONAL}
  ${AXISPROFILE_MOCK_SRC_FILES}
)


# This is the list of include dirs which gets exported, because it is also a dependency to the project using this lib.
set( PUBLIC_INCLUDE_DIRS
)

# This is the list of include dirs which is private to and not needed to use this lib.
set( PRIVATE_INCLUDE_DIRS
  ${CMAKE_SOURCE_DIR}/public/include
  ${CMAKE_SOURCE_DIR}/private/dependencies/apptestbuddy/public/include
  ${CMAKE_SOURCE_DIR}/private/dependencies/apptestbuddy/public/src/utility
  ${CMAKE_SOURCE_DIR}/private/dependencies/apptestbuddy/public/third-party        # for integrationtest
  ${CMAKE_SOURCE_DIR}/private/dependencies/libbase/public/include
  ${CMAKE_CURRENT_LIST_DIR}/unittest
  ${CMAKE_CURRENT_LIST_DIR}/functiontest
  ${CMAKE_CURRENT_LIST_DIR}/helper
  ${CMAKE_CURRENT_LIST_DIR}/helper/test
  ${CMAKE_CURRENT_LIST_DIR}
  ${CMAKE_CURRENT_LIST_DIR}/${MSC_TARGET_OS}
  ${CMAKE_CURRENT_LIST_DIR}/${MSC_TARGET_OS}/naming
  ${TESTBUDDY_DEPENDENCY_DIR}/public/src
  ${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/src
  ${MOTION_LIB_COMMON_DEPENDENCY_DIR}
  ${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/include
  ${MOTION_LIB_TEST_DEPENDENCY_DIR}/public/include
  ${MOTION_CORE_DEPENDENCY_DIR}/public/include
  ${EIGEN_DEPENDENCY_DIR}/public/include
  ${DIAGNOSIS_DEPENDENCY_DIR}/public/include
  ${AXISPROFILE_DEPENDENCY_DIR}/public/include
 )

# This is the list of include definitions which gets exported, because it is also a dependency to the project using this lib.
set( PUBLIC_COMPILE_DEFS

)

# This is the list of include definitions which is private to and not needed to use this lib.
set( PRIVATE_COMPILE_DEFS
  _CRT_SECURE_NO_WARNINGS
  UNICODE
)

find_package (Threads)

#
# Generate shared library project
#
if(MSVC)
  add_library( ${TARGET_PROJECT_NAME}
	  SHARED
	  ${INCLUDE_FILES}
	  ${SOURCE_FILES}
	  ${IDL_FILES}
    )
else()

  add_executable( ${TARGET_PROJECT_NAME}
	  ${INCLUDE_FILES}
	  ${SOURCE_FILES}
  )
endif(MSVC)

add_dependencies( ${TARGET_PROJECT_NAME}  motion_lib_jobs motion_lib_jobs_helper)

target_include_directories ( ${TARGET_PROJECT_NAME}
  PRIVATE ${LIBRARY_INCLUDES}
  PUBLIC ${PUBLIC_INCLUDE_DIRS}
  PRIVATE ${PRIVATE_INCLUDE_DIRS}
  PRIVATE ${CMAKE_SOURCE_DIR}/private/src/impl/
  PRIVATE ${CMAKE_SOURCE_DIR}/private/src/impl/${MSC_TARGET_OS}
)

target_compile_definitions ( ${TARGET_PROJECT_NAME}
  PUBLIC  ${PUBLIC_COMPILE_DEFS}
  PRIVATE ${PRIVATE_COMPILE_DEFS}
)

if( UNIX )
  target_compile_options ( ${TARGET_PROJECT_NAME}
    PRIVATE -fcheck-new
  )
endif()

if(MSVC)
  target_link_libraries ( ${TARGET_PROJECT_NAME}
  general
  motion_lib_jobs
  motion_lib_jobs_helper
  motion_lib_common
  motion_lib_test
  )
else()
  target_link_libraries ( ${TARGET_PROJECT_NAME}
    -rdynamic -g
    general
    pthread
    motion_lib_jobs
    motion_lib_jobs_helper
    motion_lib_common
    motion_lib_test
    systemd
    dl
    ${TESTBUDDY_DEPENDENCY_DIR}/public/lib/${MSC_TARGET_NAME}/debug/libapp_testbuddy_static.a
  )

  add_definitions( -DUSE_VALGRIND=on )

  if(CMAKE_BUILD_TYPE STREQUAL "debug")
    #
    # additional gcov debug target linux
    #
    add_executable(${TARGET_PROJECT_NAME_GCOV}
      ${INCLUDE_FILES}
      ${SOURCE_FILES}
    )

    add_dependencies(${TARGET_PROJECT_NAME_GCOV} motion_lib_jobs_gcov)

    target_include_directories ( ${TARGET_PROJECT_NAME_GCOV}
      PRIVATE ${LIBRARY_INCLUDES}
      PUBLIC ${PUBLIC_INCLUDE_DIRS}
      PRIVATE ${PRIVATE_INCLUDE_DIRS}
      PRIVATE ${CMAKE_SOURCE_DIR}/private/src/impl/
      PRIVATE ${CMAKE_SOURCE_DIR}/private/src/impl/${MSC_TARGET_OS}
    )

    target_compile_definitions ( ${TARGET_PROJECT_NAME_GCOV}
      PUBLIC  ${PUBLIC_COMPILE_DEFS}
      PRIVATE ${PRIVATE_COMPILE_DEFS}
    )

    target_compile_options( ${TARGET_PROJECT_NAME_GCOV} PRIVATE --coverage )

    target_link_libraries( ${TARGET_PROJECT_NAME_GCOV}
      -rdynamic -g
      general
      pthread
      motion_lib_jobs_gcov
      motion_lib_jobs_helper
      motion_lib_common
      motion_lib_test
      dl
      systemd
      gcov
      ${TESTBUDDY_DEPENDENCY_DIR}/public/lib/${MSC_TARGET_NAME}/debug/libapp_testbuddy_static.a
    )
    endif()
endif(MSVC)

#
# Install target dep. generator type
#
if(MSVC)

  # Remove MSVC devtools prefix because we use Debug / Release folder
  set( CMAKE_DEBUG_POSTFIX "" )

  # multi-configuration generator (Visual Studio)
  install( TARGETS ${TARGET_PROJECT_NAME} CONFIGURATIONS ${CMAKE_BUILD_TYPE}
    RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    COMPONENT ${BUNDLE_PROJECT_NAME}
  )

  install( FILES
    ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/motion_lib_jobs.dll
    ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/motion_lib_jobs_helper.dll
    ${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/motion_lib_kinematics.dll
    ${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/motion_lib_math.dll
    ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/motion_lib_common.dll
    ${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/motion_lib_base.dll
    ${MOTION_LIB_TEST_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/motion_lib_test.dll
    ${AOX_LIBRARY_DIR}/common_aox.dll
    DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
  )
    if(CMAKE_BUILD_TYPE STREQUAL "debug")
		install( FILES
			${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/debug/motion_lib_jobs.pdb
			${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/debug/motion_lib_jobs_helper.pdb
      ${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/debug/motion_lib_kinematics.pdb
			${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/debug/motion_lib_math.pdb
			${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/debug/motion_lib_common.pdb
			${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/debug/motion_lib_base.pdb
			${MOTION_LIB_TEST_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/debug/motion_lib_test.pdb
			DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
	    )
   endif()

else()
  # single-configuration generator (Unix Makefile)
  install( TARGETS ${TARGET_PROJECT_NAME}
    RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
    COMPONENT ${BUNDLE_PROJECT_NAME}
  )

  install(
    FILES
    DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
  )

  install( FILES
    ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/libmotion_lib_jobs.so
    ${CMAKE_SOURCE_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/libmotion_lib_jobs_helper.so
    ${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/libmotion_lib_kinematics.so
    ${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/libmotion_lib_math.so
    ${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/libmotion_lib_common.so
    ${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/libmotion_lib_base.so
    ${MOTION_LIB_TEST_DEPENDENCY_DIR}/public/bin/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}/libmotion_lib_test.so
    DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
  )

  install( DIRECTORY
    ${AOX_LIBRARY_DIR}
    DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}
  )

  if(CMAKE_BUILD_TYPE STREQUAL "debug")
    #
    # additional gcov debug target linux
    #
    install(TARGETS ${TARGET_PROJECT_NAME_GCOV}
      RUNTIME DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
      LIBRARY DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
      ARCHIVE DESTINATION ${CMAKE_SOURCE_DIR}/private/generated/test/${MSC_TARGET_NAME}/${CMAKE_BUILD_TYPE}
      COMPONENT ${BUNDLE_PROJECT_NAME}
    )
  endif()

endif(MSVC)
