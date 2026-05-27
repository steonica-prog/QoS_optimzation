
# Explicit target for master simulation to ensure all sources are linked
add_executable(master-simulation
  master-simulation.cc
  qos-core.cc
  qos-utils.cc
  qos-apps.cc
  classful-tbf-queue-disc.cc
  rsvp-like-controller.cc
  adaptive-reservation-controller.cc
)
target_include_directories(master-simulation PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/scratch)
target_link_libraries(master-simulation ${ns3-libs})
set(target_prefix scratch_)

function(create_scratch source_files)
  # Return early if no sources in the subdirectory
  list(LENGTH source_files number_sources)
  if(number_sources EQUAL 0)
    return()
  endif()

  # If the scratch has more than a source file, we need to find the source with
  # the main function
  set(scratch_src)
  foreach(source_file ${source_files})
    file(READ ${source_file} source_file_contents)
    string(REGEX MATCHALL "int main\\(" main_position "${source_file_contents}")
    if(CMAKE_MATCH_0)
      list(APPEND scratch_src ${source_file})
    endif()
  endforeach()

  list(LENGTH scratch_src scratch_src_len)

  # If there is no main function, raise an error
  if(${scratch_src_len} EQUAL 0)
    message(FATAL_ERROR "The following scratch source files do not contain a main function: ${source_files}")
  endif()

  # If there are multiple main functions, raise an error
  if(${scratch_src_len} GREATER 1)
    message(FATAL_ERROR "The following scratch source files contain ${scratch_src_len} files with a main function: ${scratch_src}")
  endif()

  # If there is a single main function, continue normally

  # Get parent directory name
  get_filename_component(scratch_dirname ${scratch_src} DIRECTORY)
  string(REPLACE "${CMAKE_CURRENT_SOURCE_DIR}" "" scratch_dirname
                 "${scratch_dirname}"
  )
  string(REPLACE "/" "_" scratch_dirname "${scratch_dirname}")

  # Get source name
  get_filename_component(scratch_name ${scratch_src} NAME_WLE)

  set(target_prefix scratch_)
  if(scratch_dirname)
    # Join the names together if dirname is not the scratch folder
    set(target_prefix scratch${scratch_dirname}_)
  endif()

  # Get source absolute path and transform into relative path
  get_filename_component(scratch_src ${scratch_src} ABSOLUTE)
  get_filename_component(scratch_absolute_directory ${scratch_src} DIRECTORY)
  string(REPLACE "${PROJECT_SOURCE_DIR}" "${CMAKE_OUTPUT_DIRECTORY}"
                 scratch_directory ${scratch_absolute_directory}
  )
    build_exec(
      EXECNAME ${scratch_name}
      EXECNAME_PREFIX ${target_prefix}
      SOURCE_FILES "${source_files}"
      LIBRARIES_TO_LINK "${ns3-libs}" "${ns3-contrib-libs}"
      EXECUTABLE_DIRECTORY_PATH ${scratch_directory}/
      INCLUDE_DIRECTORIES ${PROJECT_SOURCE_DIR}/build/include ${PROJECT_SOURCE_DIR}/scratch ${PROJECT_SOURCE_DIR}/include
    )
endfunction()

# Scan *.cc files in ns-3-dev/scratch and build a target for each
# Exclude scratch-simulator.cc and utils.cc from build to avoid multiple main() definitions and duplicate symbols
file(GLOB single_source_file_scratches CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/[^.]*.cc)
list(REMOVE_ITEM single_source_file_scratches ${CMAKE_CURRENT_SOURCE_DIR}/scratch-simulator.cc)
list(REMOVE_ITEM single_source_file_scratches ${CMAKE_CURRENT_SOURCE_DIR}/utils.cc)
# Check if we have multiple .cc files - if so, compile them together
list(LENGTH single_source_file_scratches num_scratches)
if(num_scratches GREATER 1)
  create_scratch("${single_source_file_scratches}")
else()
  foreach(scratch_src ${single_source_file_scratches})
    # For master-simulation, always link with all required sources
    if(scratch_src MATCHES "master-simulation.cc")
      set(extra_sources "${CMAKE_CURRENT_SOURCE_DIR}/qos-core.cc;${CMAKE_CURRENT_SOURCE_DIR}/qos-utils.cc;${CMAKE_CURRENT_SOURCE_DIR}/qos-apps.cc;${CMAKE_CURRENT_SOURCE_DIR}/rsvp-like-controller.cc")
      create_scratch("${scratch_src};${extra_sources}")
    elseif(NOT scratch_src MATCHES "qos-apps.cc|qos-core.cc|qos-utils.cc|rsvp-like-controller.cc")
      set(extra_sources "${CMAKE_CURRENT_SOURCE_DIR}/qos-apps.cc")
      create_scratch("${scratch_src};${extra_sources}")
    endif()
  endforeach()
endif()

# Scan ns-3-dev/scratch subdirectories
file(
  GLOB scratch_subdirectories
  CONFIGURE_DEPENDS
  LIST_DIRECTORIES true
  ${CMAKE_CURRENT_SOURCE_DIR}/**
)
# Filter out files
foreach(entry ${scratch_subdirectories})
  if(NOT (IS_DIRECTORY ${entry}))
    list(REMOVE_ITEM scratch_subdirectories ${entry})
  endif()
endforeach()

# Build scratches per directory or following CMakeLists.txt instructions
foreach(subdir ${scratch_subdirectories})
  if(EXISTS ${subdir}/CMakeLists.txt)
    # If the subdirectory contains a CMakeLists.txt file
    # we let the CMake file manage the source files
    #
    # Use this if you want to link to external libraries
    # without creating a module
    add_subdirectory(${subdir})
  else()
    # Otherwise we pick all the files in the subdirectory
    # and create a scratch for them automatically
    file(GLOB scratch_sources CONFIGURE_DEPENDS ${subdir}/[^.]*.cc)
    create_scratch("${scratch_sources}")
  endif()
endforeach()

# Custom target to force clean rebuild of scratch programs
add_custom_target(scratch_clean
  COMMAND ${CMAKE_COMMAND} -E remove_directory ${CMAKE_BINARY_DIR}/scratch
  COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/scratch
  COMMENT "Cleaning scratch build directory"
)
