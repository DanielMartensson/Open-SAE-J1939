# Offline regression: cmake -S tests -B build-tests
#                     cmake --build build-tests
#                     ctest --test-dir build-tests --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(OpenSAEJ1939Tests C)

set(OPENSAE_J1939_TARGET_PLATFORM INTERNAL_CALLBACK)
add_subdirectory(.. opensaej1939)

enable_testing()
add_executable(transport_eom transport_eom.c)
target_link_libraries(transport_eom PRIVATE opensaej1939)
add_test(NAME transport_eom COMMAND transport_eom)

add_executable(transport_reconnect transport_reconnect.c)
target_link_libraries(transport_reconnect PRIVATE opensaej1939)
add_test(NAME transport_reconnect COMMAND transport_reconnect)

add_executable(dm_active_count dm_active_count.c)
target_link_libraries(dm_active_count PRIVATE opensaej1939)
add_test(NAME dm_active_count COMMAND dm_active_count)

add_executable(component_identification component_identification.c)
target_link_libraries(component_identification PRIVATE opensaej1939)
add_test(NAME component_identification COMMAND component_identification)

add_executable(receive_bounds receive_bounds.c)
target_link_libraries(receive_bounds PRIVATE opensaej1939)
add_test(NAME receive_bounds COMMAND receive_bounds)

add_executable(software_identification software_identification.c)
target_link_libraries(software_identification PRIVATE opensaej1939)
add_test(NAME software_identification COMMAND software_identification)
