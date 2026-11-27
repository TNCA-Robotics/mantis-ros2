# 配置阶段和执行阶段共用 Python 环境，保留 ROS overlay 的模块路径。
function(mantis_add_pytest name path)
  cmake_parse_arguments(ARG "" "TIMEOUT" "ENV" ${ARGN})
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(test_env "PYTHONNOUSERSITE=1" "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1"
    "PYTEST_ADDOPTS=" "PYTEST_PLUGINS=" "PYTHONDONTWRITEBYTECODE=1"
    "PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python")
  execute_process(COMMAND ${CMAKE_COMMAND} -E env ${test_env}
    ${Python3_EXECUTABLE} -s -c "import pytest, yaml"
    RESULT_VARIABLE status ERROR_VARIABLE error)
  if(NOT status EQUAL 0)
    message(FATAL_ERROR "Mantis tests require pytest and PyYAML for the selected Python interpreter: ${error}")
  endif()
  if(NOT ARG_TIMEOUT)
    set(ARG_TIMEOUT 60)
  endif()
  set(result "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${name}.xunit.xml")
  ament_add_test(${name}
    COMMAND ${Python3_EXECUTABLE} -s -m pytest -p no:cacheprovider
      "${CMAKE_CURRENT_SOURCE_DIR}/${path}" "--junit-xml=${result}" "--junit-prefix=${PROJECT_NAME}"
    ENV ${test_env} ${ARG_ENV} TIMEOUT ${ARG_TIMEOUT}
    RESULT_FILE "${result}" OUTPUT_FILE "${CMAKE_CURRENT_BINARY_DIR}/${name}.txt")
endfunction()
