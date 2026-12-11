cmake_minimum_required(VERSION 3.8)
project(kinematics) # Name of the package

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The project files require the following packages.
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

# I want to create a library out of the source code in src/kinematics.cpp.
add_library(
  kinematics SHARED src/kinematics.cpp
)
# I can have several files within the src/ directory, and I can create different libraries out of them.
# 'kinematics' here is like a variable name so I can refer to this particular library later on
# inside this CMake file.
# It is also a name I can use to refer to this library from other packages;
#   - had I named this package at the top of this file as my_project (i.e. project(my_project)),
#     then I can refer to this library by my_project::kinematics.
#   - in this case, I've called the package also kinematics, so kinematics::kinematics.
# Find out what SHARED means.

# Look here to find the header files I'm including in the source code of the library that I'm calling
# 'kinematics';
target_include_directories(
  kinematics PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    # look here when building the package,

    $<INSTALL_INTERFACE:include>
    # and look here within the workspace's install/<package_name>/ directory, if some other package is
    # trying to include this library.
)
# These are for header files that I have written inside this package.

# I will also include the following external libraries/headers (defined elsewhere, in other packages,
# etc.), that have not been written in this package (as opposed to the header files described above), in
# the library I'm calling 'kinematics'.
target_link_libraries(
  kinematics PUBLIC Eigen3::Eigen
)
# Eigen3::Eigen - include the library that they called 'Eigen', that was exported from a package called
#                 'Eigen3'.
# 
# PUBLIC        - header files that I wrote have the Eigen library included too (e.g., methods I wrote
#                 require arguments that are of types defined in Eigen etc.)
# PRIVATE       - I only include the Eigen in my .cpp files and things from Eigen are only used
#                 internally
# 
# This is going to include .so files; the Eigen library would have been compiled when building the
# relevant package; so the machine code of the functions/methods implemented there is already there.
# Header files used in the Eigen3 package will already be there in the install/ directory, so when I'm
# building this package, the functions etc. can directly be imported from there; but when linking, the
# machine code for those can be taken directly from the .so files.
# Where to find those .so files? That is specified below within install().
#
# [ So this is not exactly true about Eigen, because it's not a ROS2 package, and is instead a C++
#   library, but if I wanted to include a ROS2 package, I would still do it here, and it would work as
#   described here. C++ libraries are apparently also exported in a similar way by CMake files
#   associated with those libraries? ]

# We had
#   target_include_directories
# above with
#   $<INSTALL_INTERFACE:include>
# Here, we actually move the header files to that location so they will be found when a different 
# package tries to include this library.
install(
  DIRECTORY include/
  # Copy the contents of the include/ directory in this package..
  # (slash at the end means the contents within the folder, rather than the folder itself)

  DESTINATION include
  # ..to this destination inside the workspace's install/<package_name>/ directory.
)

install(
  TARGETS kinematics
  # This is regarding the library I'm calling 'kinematics';

  EXPORT export_${PROJECT_NAME}
  # Create a .cmake file exporting metadata about this library

  LIBRARY DESTINATION lib
  # Move the .so file created into above destination within the workspace's
  # install/<package_name> directory.

  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  # Similar commands to move .a and .dll files created to the respective destinations in the same
  # directory above.
)

# Actually export the library, using the .cmake file creating in EXPORT above.
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
# This makes it possible for other packages to use find_package(<package_name>) and use
# <package_name>::kinematics in target_link_libraries etc.
# HAS_LIBRARY_TARGET tells that we are exporting a library, not an executable.

# The library I'm exporting uses Eigen3 (or whatever other package) as a dependency, so any other
# package that will include this library will have Eigen3 as a dependency as well.
# I must export such dependencies here, so the other packages do not have to declare them as
# dependencies again.
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
