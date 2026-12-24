# Stand-in source directory for FetchContent(or-tools): it imports the official
# OR-Tools binary release instead of building OR-Tools and its dependencies from
# source. Used with -DFETCHCONTENT_SOURCE_DIR_OR-TOOLS=<this directory>, so the
# upstream CMakeLists.txt is not changed.
cmake_minimum_required(VERSION 3.21)
project(ortools_shim LANGUAGES CXX)

find_package(ortools CONFIG REQUIRED)

# Imported targets are local to this directory by default.
get_property(ortools_targets DIRECTORY PROPERTY IMPORTED_TARGETS)
foreach(target IN LISTS ortools_targets)
  set_target_properties(${target} PROPERTIES IMPORTED_GLOBAL TRUE)
endforeach()
