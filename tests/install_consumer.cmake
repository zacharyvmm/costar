# Install costar into a scratch prefix, then build and test
# examples/consumer against it.
#   cmake -DBUILD=<costar build> -DSOURCE=<examples/consumer> -DDIR=<scratch> -DGENERATOR=<...>
#         [-DPREFIX_PATH=<more prefixes, separated by |>]
#         [-DCONSUMER_ARGS=<cache settings for the consumer, separated by |>]
#         [-DCONFIG=<configuration, for multi-config generators>] [-DGRPC=<costar built with gRPC>]
#         [-DQEMU_PLUGIN=<costar built with it> -DC_COMPILER=<...>]
#         -P install_consumer.cmake
# Runs a target binary on an installed board.
# Builds an image with each of the other image functions, then checks the
# grpc component: found if costar has gRPC, an error if not;
# and as an optional component, found if costar and gRPC both are, and else
# not, with costar still found.
file(REMOVE_RECURSE ${DIR})
function(run)
  execute_process(COMMAND ${ARGN} RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE out)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "${ARGN} failed:\n${out}")
  endif()
endfunction()
set(config)
set(test_config)
if(CONFIG)
  set(config --config ${CONFIG})
  set(test_config -C ${CONFIG})
  list(APPEND CONSUMER_ARGS_LIST -DCMAKE_BUILD_TYPE=${CONFIG})  # single-config generators
endif()
run(${CMAKE_COMMAND} --install ${BUILD} --prefix ${DIR}/prefix ${config})
foreach(name LICENSE THIRD_PARTY_LICENSES.md)
  file(GLOB installed ${DIR}/prefix/share/doc/*/${name})
  if(NOT installed)
    message(FATAL_ERROR "${name} is not installed")
  endif()
endforeach()
# The QEMU plugin is under the GPL: its licence and the source that makes it
# come with it, and nothing of it without it.
set(data ${DIR}/prefix/share/costar)
file(GLOB plugin ${DIR}/prefix/lib*/costar/costar-qemu-clock.so ${DIR}/prefix/lib*/*/costar/costar-qemu-clock.so)
file(GLOB_RECURSE plugin_source ${data}/src/costar/qemu/* ${data}/LICENSES/*)
if(QEMU_PLUGIN)
  if(NOT plugin OR NOT EXISTS ${data}/LICENSES/GPL-2.0-or-later.txt)
    message(FATAL_ERROR "the QEMU plugin or its licence is not installed")
  endif()
  run(${C_COMPILER} -O2 -shared -fPIC -o ${DIR}/costar-qemu-clock.so ${data}/src/costar/qemu/plugin/costar_qemu_clock.c)
elseif(plugin OR plugin_source)
  message(FATAL_ERROR "costar was built without the QEMU plugin, but installs some of it: ${plugin} ${plugin_source}")
endif()
# Through the environment: a list can't be one execute_process() argument.
string(REPLACE "|" ":" prefix_path "${DIR}/prefix|${PREFIX_PATH}")
string(REPLACE "|" ";" consumer_args "${CONSUMER_ARGS}")
list(APPEND consumer_args ${CONSUMER_ARGS_LIST})
run(${CMAKE_COMMAND} -E env CMAKE_PREFIX_PATH=${prefix_path}
    ${CMAKE_COMMAND} -S ${SOURCE} -B ${DIR}/build -G ${GENERATOR} ${consumer_args})
run(${CMAKE_COMMAND} --build ${DIR}/build ${config})
run(${CMAKE_CTEST_COMMAND} --test-dir ${DIR}/build --output-on-failure ${test_config})

# Scenario tests with a program of the project's own find the boards and parts
# installed with costar, though it is somewhere else.  These two are only there,
# not in the source tree, which the library would look in too.
file(COPY_FILE ${DIR}/prefix/share/costar/boards/nucleo_f401re.toml ${DIR}/prefix/share/costar/boards/installed_only.toml)
file(COPY_FILE ${DIR}/prefix/share/costar/parts/tmp112.toml ${DIR}/prefix/share/costar/parts/installed_part.toml)
file(MAKE_DIRECTORY ${DIR}/own/scenarios)
file(WRITE ${DIR}/own/scenarios/shipped.toml [=[
duration_ms = 5
[[machine]]
name = "mcu"
image = "stm32_boots.elf"
board = "installed_only"
[[machine]]
name = "bench"
devices = [{ name = "bus", kind = "channel" }, { name = "climate", kind = "registers" }]
[[wire]]
endpoints = ["mcu.i2c1", "bench.bus"]
protocol = "i2c"
[[model]]
type = "part"
part = "installed_part"
bus = "bench.bus"
device = "bench.climate"
[[expect.event]]
machine = "mcu"
label = "tx"
]=])
file(WRITE ${DIR}/own/CMakeLists.txt [=[
cmake_minimum_required(VERSION 3.28)
project(costar_own LANGUAGES C CXX)
find_package(costar 0.2 REQUIRED)
add_executable(own_costar ${CONSUMER}/main.cpp)
target_link_libraries(own_costar PRIVATE costar::costar)
enable_testing()
costar_add_scenario_tests(own SCENARIOS scenarios IMAGES ${CONSUMER}/../../tests/target/arm/data COMMAND own_costar)
]=])
run(${CMAKE_COMMAND} -E env CMAKE_PREFIX_PATH=${prefix_path}
    ${CMAKE_COMMAND} -S ${DIR}/own -B ${DIR}/own/build -G ${GENERATOR} -DCONSUMER=${SOURCE} ${consumer_args})
run(${CMAKE_COMMAND} --build ${DIR}/own/build ${config})
run(${CMAKE_CTEST_COMMAND} --test-dir ${DIR}/own/build --output-on-failure --no-tests=error ${test_config})

# So does the installed command.
file(WRITE ${DIR}/board.toml "duration_ms = 1\n[[machine]]\nname = \"mcu\"\nimage = \"stm32_boots.elf\"\nboard = \"installed_only\"\n")
run(${DIR}/prefix/bin/costar run ${DIR}/board.toml --images ${SOURCE}/../../tests/target/arm/data)

# The other image functions, from the installed ports and kernels.
file(WRITE ${DIR}/images/CMakeLists.txt [=[
cmake_minimum_required(VERSION 3.28)
project(costar_images LANGUAGES C CXX)
find_package(costar 0.2 REQUIRED)
costar_add_threadx_image(threadx SOURCES ${FIRMWARE}/threadx_kernel_probe/main.c)
costar_add_bare_image(bare SOURCES ${FIRMWARE}/bare_superloop/main.c)
]=])
run(${CMAKE_COMMAND} -E env CMAKE_PREFIX_PATH=${prefix_path}
    ${CMAKE_COMMAND} -S ${DIR}/images -B ${DIR}/images/build -G ${GENERATOR}
    -DFIRMWARE=${SOURCE}/../../firmware ${consumer_args})
run(${CMAKE_COMMAND} --build ${DIR}/images/build ${config})

# find_package(costar COMPONENTS grpc).
file(WRITE ${DIR}/grpc/CMakeLists.txt [=[
cmake_minimum_required(VERSION 3.28)
project(costar_grpc_component LANGUAGES C CXX)
find_package(costar 0.2 REQUIRED COMPONENTS grpc)
if(NOT TARGET costar::costar_grpc OR NOT TARGET costar::costar-grpc)
  message(FATAL_ERROR "the grpc component has no targets")
endif()
]=])
execute_process(COMMAND ${CMAKE_COMMAND} -E env CMAKE_PREFIX_PATH=${prefix_path}
                ${CMAKE_COMMAND} -S ${DIR}/grpc -B ${DIR}/grpc/build -G ${GENERATOR} ${consumer_args}
                RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE out)
if(GRPC AND NOT result EQUAL 0)
  message(FATAL_ERROR "find_package(costar COMPONENTS grpc) failed:\n${out}")
elseif(NOT GRPC AND (result EQUAL 0 OR NOT out MATCHES "built without gRPC"))
  message(FATAL_ERROR "find_package(costar COMPONENTS grpc) should fail without gRPC:\n${out}")
endif()

# find_package(costar REQUIRED OPTIONAL_COMPONENTS grpc), with gRPC there
# (if costar has it) and with it missing.
file(WRITE ${DIR}/optional/CMakeLists.txt [=[
cmake_minimum_required(VERSION 3.28)
project(costar_optional_grpc LANGUAGES C CXX)
find_package(costar 0.2 REQUIRED OPTIONAL_COMPONENTS grpc)
if(costar_grpc_FOUND AND NOT TARGET costar::costar_grpc)
  message(FATAL_ERROR "the grpc component has no targets")
endif()
message(STATUS "costar_grpc_FOUND: ${costar_grpc_FOUND}")
]=])
foreach(grpc_missing IN ITEMS OFF ON)
  file(REMOVE_RECURSE ${DIR}/optional/build)
  execute_process(COMMAND ${CMAKE_COMMAND} -E env CMAKE_PREFIX_PATH=${prefix_path}
                  ${CMAKE_COMMAND} -S ${DIR}/optional -B ${DIR}/optional/build -G ${GENERATOR} ${consumer_args}
                  -DCMAKE_DISABLE_FIND_PACKAGE_gRPC=${grpc_missing}
                  RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE out)
  if(GRPC AND NOT grpc_missing)
    set(expected TRUE)
  else()
    set(expected FALSE)
  endif()
  if(NOT result EQUAL 0 OR NOT out MATCHES "costar_grpc_FOUND: ${expected}\n")
    message(FATAL_ERROR "find_package(costar OPTIONAL_COMPONENTS grpc) with gRPC missing ${grpc_missing}: "
                        "expected costar found, costar_grpc_FOUND ${expected}:\n${out}")
  endif()
endforeach()
