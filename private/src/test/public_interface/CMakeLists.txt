#[[
# Build a test library that tests if the interface files are fully contained.
# A header file should include the definitions for all used types. Either by:
# * including the dependent header files or
# * forward declare the required types.
#
# The build will fail, if an interface file is not fully contained.
#
# Note: it does not check if all virtual methods are implemented, it is okay
#       to deploy an class as an interface or as a pure abstract base class.
#]]
if(UNIX)
  return()  # No need to check on all builds
endif()

# List all public header files
file(GLOB_RECURSE _interface_files
     LIST_DIRECTORIES false
     ${CMAKE_SOURCE_DIR}/public/include/*.h)

# For every header file, generate a source file including the header file.
set(_gen_source_files "")
foreach(header_file ${_interface_files})
  get_filename_component(_name ${header_file} NAME_WLE)
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/src/${_name}.cpp"
       "#include \"${header_file}\"")
  list(APPEND _gen_source_files "${CMAKE_CURRENT_BINARY_DIR}/src/${_name}.cpp")
endforeach()

# Build the library.
add_library(test_interface MODULE ${_gen_source_files} ${_interface_files})

# Add external dependent projects, which are implicitly needed on the external
# interface.
target_include_directories(test_interface
                           PRIVATE "${CMAKE_SOURCE_DIR}/public/include"
                                   "${EIGEN_DEPENDENCY_DIR}/public/include"
                                   "${MOTION_CORE_DEPENDENCY_DIR}/public/include"
                                   "${MOTION_LIB_BASE_DEPENDENCY_DIR}/public/include"
                                   "${MOTION_LIB_COMMON_DEPENDENCY_DIR}/public/include"
                                   "${MOTION_LIB_JOBS_DEPENDENCY_DIR}/public/include"
                                   "${MOTION_LIB_KINEMATICS_DEPENDENCY_DIR}/public/include"
                                   "${MOTION_LIB_MATH_DEPENDENCY_DIR}/public/include")
