# Target binaries on costar: cores, buses, peripherals and boards.  Needs no
# firmware image built for the host.
add_executable(costar_target_tests ../main.cpp
  bus_test.cpp
  elf_test.cpp
  system_test.cpp)
target_link_libraries(costar_target_tests PRIVATE costar doctest::doctest)
costar_instrument(costar_target_tests)
add_test(NAME costar_target_tests COMMAND costar_target_tests)
set_tests_properties(costar_target_tests PROPERTIES TIMEOUT 300)
