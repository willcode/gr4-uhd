# Copyright 2026 Jeff Long
# SPDX-License-Identifier: MIT
#
# The checker of the radio descriptions, in a file of its own: a family whose blocks describe
# themselves includes it after common/cmake/capture.cmake, and a package of a family that
# describes nothing carries neither the checker nor the shared table of labels. Each directory
# that calls capture_radio_check() includes the file itself: the interpreter it finds is a
# variable of that directory.

# capture_radio_check(<family> <case> <file>...)
#
# The radio descriptions <case> writes, each <file> under the build directory's radio/,
# read by common/radio/check.py against the shared table of labels. The checker is a ctest
# entry of its own that runs after the case. A machine without Python 3 and its yaml module
# loses the checker and keeps the case.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml" RESULT_VARIABLE CAPTURE_PYTHON_YAML OUTPUT_QUIET ERROR_QUIET)
endif()
function(capture_radio_check family case)
  if(NOT Python3_Interpreter_FOUND OR NOT CAPTURE_PYTHON_YAML EQUAL 0)
    message(STATUS "capture: the ${family} description checker is SKIPPED (no Python 3 with yaml)")
    return()
  endif()
  set(out ${PROJECT_BINARY_DIR}/radio)
  file(MAKE_DIRECTORY ${out})
  set_property(TEST ${case} APPEND PROPERTY ENVIRONMENT_MODIFICATION "CAPTURE_RADIO_OUT=set:${out}")
  set_property(TEST ${case} APPEND PROPERTY FIXTURES_SETUP radio-${family})
  set(files)
  foreach(f ${ARGN})
    list(APPEND files ${out}/${f})
  endforeach()
  add_test(NAME radio.${family}-documents-keep-the-format COMMAND ${Python3_EXECUTABLE} ${CAPTURE_ROOT}/common/radio/check.py ${CAPTURE_ROOT}/common/radio/labels.yaml ${files})
  set_tests_properties(radio.${family}-documents-keep-the-format PROPERTIES TIMEOUT 15 LABELS ${CAPTURE_TEST_LABEL} FIXTURES_REQUIRED radio-${family})
endfunction()
