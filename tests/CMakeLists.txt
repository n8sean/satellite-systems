add_executable(test_orbit test_orbit.cpp)
target_link_libraries(test_orbit PRIVATE satutil_lib)
target_compile_options(test_orbit PRIVATE -Wall -Wextra)

add_executable(test_attitude test_attitude.cpp)
target_link_libraries(test_attitude PRIVATE satutil_lib)
target_compile_options(test_attitude PRIVATE -Wall -Wextra)

add_executable(test_cli test_cli.cpp)
target_include_directories(test_cli PRIVATE ${CMAKE_SOURCE_DIR}/third_party)
target_compile_options(test_cli PRIVATE -Wall -Wextra)

add_test(NAME orbit_unit COMMAND test_orbit)
add_test(NAME attitude_unit COMMAND test_attitude)
add_test(NAME cli_fixes COMMAND test_cli $<TARGET_FILE:satutil>)
set_tests_properties(cli_fixes PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})

add_test(NAME cli_help COMMAND satutil)
set_tests_properties(cli_help PROPERTIES WILL_FAIL TRUE)

add_test(NAME cli_orbit_earth COMMAND satutil orbit --body earth --alt 550000)
add_test(NAME cli_orbit_json COMMAND satutil orbit --body mars --alt 400000 --json)
add_test(NAME cli_orbit_hohmann COMMAND satutil orbit --body earth --alt 400000 --hohmann --r1 6778000 --r2 13216400)
add_test(NAME cli_attitude_omega COMMAND satutil attitude --omega 0.001 0.0 -0.0005 --dt 0.1)
add_test(NAME cli_attitude_error COMMAND satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071)
add_test(NAME cli_attitude_json COMMAND satutil attitude --q 0.7071 0.0 0.0 0.7071 --json)
add_test(NAME cli_orbit_missing_alt COMMAND satutil orbit --body earth)
set_tests_properties(cli_orbit_missing_alt PROPERTIES WILL_FAIL TRUE)
