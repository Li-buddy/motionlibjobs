#
# Generate Doxygen documentation
#
# TODO: Upgrade doxygen (to at least 1.9.1); this will solve ~80 false positive warnings...
project(
  ${CMAKE_PROJECT_NAME}_doxygen
  DESCRIPTION "Generate documentation for the project '${CMAKE_PROJECT_DESCRIPTION}'"
  LANGUAGES CXX)

if(MSVC)
  # Doxygen and Graphviz 'dot' tool are part of DEVTOOLS
  set(CMAKE_PROGRAM_PATH "$ENV{DEVTOOLS}/tool_doxygen/doxygen_1.9.1/win32"
                         "$ENV{DEVTOOLS}/tool_doxygen/doxygen_win32"  # fall-back to the 'old' version
                         "$ENV{DEVTOOLS}/tool_graphviz/win32/bin")
  set(DOXYGEN_WARN_FORMAT "$file($line): $text")
else()
  # Don't generate docs on Linux!
  # The default doxygen on Linux generates a lot of false positives.
  # This can be solved by upgrading doxygen for linux...
  #   Merge branch https://sourcecode05.dev.bosch.com/projects/MSC/repos/devtools/compare/commits?sourceBranch=refs%2Fheads%2Ffeature%2Fdoxygen_4l
  return()

  set(CMAKE_PROGRAM_PATH "/var/lib/devtools/tool_doxygen/doxygen_1.9.1/linux_x64")
  set(DOXYGEN_WARN_FORMAT "$file:$line:0: $text")
endif()

find_package(Doxygen REQUIRED dot OPTIONAL_COMPONENTS mscgen dia)

if(DOXYGEN_FOUND)
  message(STATUS "Doxygen version: ${DOXYGEN_VERSION}")

  set(DOXYGEN_PROJECT_NAME "${CMAKE_PROJECT_DESCRIPTION}")
  set(DOXYGEN_PROJECT_NUMBER "${CMAKE_PROJECT_VERSION}")
  set(DOXYGEN_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/public/doc/${CMAKE_PROJECT_NAME}")
  set(DOXYGEN_IMAGE_PATH "${CMAKE_SOURCE_DIR}/private/doc/images")
  set(DOXYGEN_PROJECT_LOGO "${CMAKE_SOURCE_DIR}/private/doc/images/logoProject.png")
  set(DOXYGEN_PROJECT_BRIEF "")
  set(DOXYGEN_USE_MDFILE_AS_MAINPAGE "${CMAKE_SOURCE_DIR}/readme.md")
  set(DOXYGEN_WARN_LOGFILE "${CMAKE_SOURCE_DIR}/private/generated/doxygen_warnings.log")
  set(DOXYGEN_BRIEF_MEMBER_DESC NO)
  set(DOXYGEN_HAVE_DOT YES)
  set(DOXYGEN_TAB_SIZE 2)
  set(DOXYGEN_EXTRACT_STATIC YES)
  set(DOXYGEN_CASE_SENSE_NAMES YES)
  set(DOXYGEN_WARN_IF_UNDOCUMENTED NO)  # Good code will explain itself
  set(DOXYGEN_WARN_IF_DOC_ERROR YES)
  set(DOXYGEN_WARN_NO_PARAMDOC NO)  # Well-chosen parameter names explain themselves 
  set(DOXYGEN_WARN_AS_ERROR NO)  # The doc results will be post-processed
  set(DOXYGEN_FILE_PATTERNS "*.h")
  set(DOXYGEN_RECURSIVE YES)
  set(DOXYGEN_SOURCE_BROWSER YES)
  set(DOXYGEN_REFERENCED_BY_RELATION YES)
  set(DOXYGEN_REFERENCES_RELATION YES)
  set(DOXYGEN_GENERATE_LATEX NO)
  set(DOXYGEN_UML_LOOK YES)
  set(DOXYGEN_TEMPLATE_RELATIONS YES)
  set(DOXYGEN_DOT_IMAGE_FORMAT "svg")
  set(DOXYGEN_INTERACTIVE_SVG YES)
  set(DOXYGEN_HIDE_UNDOC_RELATIONS NO)
  set(DOXYGEN_CLASS_DIAGRAMS YES) # =default
  set(DOXYGEN_CLASS_GRAPH YES) # =default
  set(DOXYGEN_COLLABORATION_GRAPH YES) # =default
  set(DOXYGEN_BUILTIN_STL_SUPPORT YES)
  set(DOXYGEN_UML_LIMIT_NUM_FIELDS 30)
  set(DOXYGEN_MACRO_EXPANSION YES)
  set(DOXYGEN_PREDEFINED "${CMAKE_PROJECT_NAME}_EXPORTS")

  doxygen_add_docs(${PROJECT_NAME}
                   "${DOXYGEN_USE_MDFILE_AS_MAINPAGE}"
                   "${CMAKE_SOURCE_DIR}/public/include"
                   "${CMAKE_SOURCE_DIR}/private/src/impl"
                   "${CMAKE_SOURCE_DIR}/private/src/test"
                   # The following external classes are included, because they contain interface descriptions for derived classes
                   # Also doxygen gets confused handling the namespace nesting sometimes for function arguments in derived classes
                   "${DEPENDENCIES_ROOT}/motion.lib.base/public/include/motion/base/interface/i_am_creatable.h"
                   "${DEPENDENCIES_ROOT}/motion.lib.common/public/include/motion/common/interface/i_dia.h"
                   "${DEPENDENCIES_ROOT}/bundle/motion.core/public/include/motion/core/internal/i_system.h"
                   "${DEPENDENCIES_ROOT}/bundle/motion.core/public/include/motion/core/internal/i_prepare.h"
                   "${DEPENDENCIES_ROOT}/bundle/motion.core/public/include/motion/core/internal/i_callback.h"
#                   ALL # Not supported by old cmake < 3.11; we need the add_custom_target :(
                   COMMENT "*** Generating '${CMAKE_PROJECT_NAME}' API documentation ***"
  )

  # Remove this legacy trick and use ALL in doxygen_add_docs(), when we upgrade CMake on Linux
  add_custom_target(docs ALL DEPENDS ${PROJECT_NAME})

else()
  message(FATAL_ERROR "Could not find doxygen (or dot)...")
endif()
