cmake_minimum_required(VERSION 3.5)
project(svs_loop_coverage_gate_tests LANGUAGES CXX)

add_executable(loop_coverage_gate_test loop_coverage_gate_test.cc)
set_target_properties(loop_coverage_gate_test PROPERTIES
    CXX_STANDARD 11 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
enable_testing()
add_test(NAME loop_coverage_gate COMMAND loop_coverage_gate_test)
