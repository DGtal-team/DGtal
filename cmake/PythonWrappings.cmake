option(DGTAL_WRAP_PYTHON "Compile python wrappings" OFF)
if(DGTAL_WRAP_PYTHON)
  # Find Python before pybind11. Otherwise, if a dependency (e.g. VTK through
  # ITK) has already found a Python3, pybind11 builds the module for that one,
  # which may not be the interpreter running the tests (Python_EXECUTABLE).
  if(NOT DEFINED Python_ROOT_DIR AND DEFINED ENV{pythonLocation})
    set(Python_ROOT_DIR "$ENV{pythonLocation}") # GitHub Actions
  endif()
  find_package(Python 3.9 REQUIRED
    COMPONENTS Interpreter Development.Module
    OPTIONAL_COMPONENTS Development.Embed)

  # Fetch pybind11
  include(FetchContent)
  FetchContent_Declare(
    pybind11
    GIT_REPOSITORY https://github.com/pybind/pybind11
    GIT_TAG v3.1.0
  )
  FetchContent_GetProperties(pybind11)
  if(NOT pybind11_POPULATED)
    FetchContent_Populate(pybind11)
    add_subdirectory(${pybind11_SOURCE_DIR} ${pybind11_BINARY_DIR})
  endif()

  option(DGTAL_BUILD_TESTS_PYTHON "Enable python testing" ON)
  if(NOT DGTAL_BUILD_TESTS AND DGTAL_BUILD_TESTS_PYTHON)
    enable_testing()
    include(CTest)
    message(STATUS "Tests for Python-only ENABLED")
  endif()

  add_subdirectory(wrap)
endif()
