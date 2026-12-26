# `costar test` runs each scenario in a process of its own: firmware that
# crashes, aborts, hangs or exits fails its scenario only, and what it left
# in the host's libc is gone.  The output, JUnit, goldens and artifacts are
# the same, in the same order, whatever -j is.
#   cmake -DCOSTAR=<costar-cli> -DIMAGES=<dir> -DDIR=<scratch dir> [-DGDB=<gdb>] -P isolation.cmake
file(REMOVE_RECURSE ${DIR})
file(MAKE_DIRECTORY ${DIR}/suite ${DIR}/goldens)

# A scenario that runs one of firmware/bare_probe's probes.
function(probe file name value expect)
  file(WRITE ${DIR}/${file}.toml "name = \"${name}\"
[[machine]]
name = \"node\"
image = \"bare_probe.so\"
devices = [{ name = \"probe\", kind = \"registers\" }]
[[input]]
target = \"node.probe\"
register = 0
value = ${value}
${expect}
")
endfunction()

function(expect_match what text regex)
  if(NOT text MATCHES "${regex}")
    message(FATAL_ERROR "${what}: expected '${regex}', got:\n${text}")
  endif()
endfunction()

set(finishes "[[expect.event]]\nlabel = \"stop\"")
probe(suite/1_libc libc 3 "${finishes}")
probe(suite/2_crash crash 4 "${finishes}")
probe(suite/3_abort abort 5 "${finishes}")
probe(suite/4_hang hang 6 "${finishes}")
probe(suite/5_print print 9 "${finishes}")
probe(suite/6_bad_irq bad-irq 7 "${finishes}")
file(WRITE ${DIR}/suite/7_unloadable.toml "name = 1\n")
probe(suite/8_skipped skipped 3 "")
probe(suite/9_sweep sweep 3 "[[sweep]]\nkey = \"input.1.value\"\nvalues = [4, 9]\n${finishes}")

if(ASAN)
  set(crashed "its process exited with status 1")
else()
  set(crashed "crashed with SIGSEGV \\([^\n]+\\)")
endif()
set(aborted "crashed with SIGABRT \\([^\n]+\\)")
if(CMAKE_HOST_WIN32)
  set(crashed "crashed with an access violation \\(0xc0000005\\)")
  set(aborted "crashed with abort\\(\\)")
  set(first_rand 17767)  # 15 bits of the others'
  set(second_rand 6249)
else()
  set(first_rand 1804289383)
  set(second_rand 1681692777)
endif()
string(CONCAT expected
  "^PASS libc\n"
  "FAIL crash\n  ${crashed}\n  artifacts: [^\n]+\n"
  "FAIL abort\n  ${aborted}\n  artifacts: [^\n]+\n"
  "FAIL hang\n  timed out after 1 s of wall-clock time[^\n]+\n  artifacts: [^\n]+\n"
  "printed by firmware\nPASS print\n"
  "FAIL bad-irq\n  ${aborted}\n  artifacts: [^\n]+\n"
  "FAIL [^\n]*7_unloadable.toml\n  [^\n]*7_unloadable.toml[^\n]*name[^\n]*\n"
  "SKIP skipped \\(nothing in \\[expect\\]\\)\n"
  "PASS sweep\n"
  "FAIL sweep \\[input.1.value=4\\]\n  ${crashed}\n  reproduce: [^\n]+ --set input.1.value=4\n  artifacts: [^\n]+\n"
  "printed by firmware\nPASS sweep \\[input.1.value=9\\]\n$")
foreach(jobs 1 4)
  execute_process(COMMAND ${COSTAR} test ${DIR}/suite --images ${IMAGES} -j ${jobs} --timeout-s 1
                          --artifacts ${DIR}/artifacts --junit ${DIR}/junit-${jobs}.xml
                  RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE err)
  if(NOT result EQUAL 1)
    message(FATAL_ERROR "-j ${jobs}: costar test exited ${result}:\n${out}${err}")
  endif()
  expect_match("-j ${jobs}" "${out}" "${expected}")
  expect_match("-j ${jobs}" "${err}" "warned by firmware\n.*firmware used IRQ line 256; there are 256\n.*warned by firmware\n")
  # Only the times differ.
  file(READ ${DIR}/junit-${jobs}.xml junit)
  string(REGEX REPLACE " time=\"[0-9.]+\"" "" junit "${junit}")
  if(jobs EQUAL 1)
    set(first_out "${out}")
    set(first_junit "${junit}")
    expect_match(JUnit "${junit}" "<testsuite name=\"costar test\" tests=\"11\" failures=\"6\" errors=\"0\" skipped=\"1\">")
    expect_match(JUnit "${junit}" "name=\"crash\"[^>]*>\n      <failure message=\"${crashed}\">")
  elseif(NOT out STREQUAL first_out OR NOT junit STREQUAL first_junit)
    message(FATAL_ERROR "-j ${jobs} differs from -j 1:\n${out}\n${junit}\nnot:\n${first_out}\n${first_junit}")
  endif()
  # A crash leaves the trace so far, and why it ended.
  file(GLOB crash ${DIR}/artifacts/crash-*)
  file(READ ${crash}/trace.txt trace)
  expect_match("the crash's trace" "${trace}" "^0 m0 set probe\\[0\\]=4\n0 m0 log about to crash\n1000000 m0 crashing 1\n$")
  file(READ ${crash}/summary.txt summary)
  expect_match("the crash's summary" "${summary}" "^scenario: crash\nfile: [^\n]+\nresult: CRASH\n- crashed[^\n]+\nrecords so far: 3 ")
endforeach()

# Goldens written side by side.  libc's hidden state doesn't pass from one
# scenario to the next: both draw the same numbers.
foreach(n 1 2 3 4)
  probe(goldens/${n} golden-${n} 3 "[expect]\ntrace = \"${n}.trace\"")
endforeach()
foreach(mode "--update" "")
  execute_process(COMMAND ${COSTAR} test ${DIR}/goldens --images ${IMAGES} -j3 ${mode}
                  RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE err)
  if(mode)
    set(verb UPDATED)
  else()
    set(verb PASS)
  endif()
  if(NOT result EQUAL 0 OR NOT out STREQUAL "${verb} golden-1\n${verb} golden-2\n${verb} golden-3\n${verb} golden-4\n")
    message(FATAL_ERROR "costar test ${mode} exited ${result}:\n${out}${err}")
  endif()
endforeach()
file(READ ${DIR}/goldens/1.trace golden)
expect_match("a golden" "${golden}" "\n0 m0 rand ${first_rand}\n.*\n1000000 m0 rand ${second_rand}\n")
foreach(n 2 3 4)
  file(READ ${DIR}/goldens/${n}.trace other)
  if(NOT other STREQUAL golden)
    message(FATAL_ERROR "scenario ${n} drew other numbers:\n${other}\nnot:\n${golden}")
  endif()
endforeach()

# With room for fewer processes than -j asks for, there are fewer at once.
# (Not with sanitizers: they need pipes for themselves, and fail without.)
if(NOT CMAKE_HOST_WIN32 AND NOT ASAN)
  probe(crowd crowd 3 "[[sweep]]\nkey = \"input.1.register\"\nrange = [0, 39, 1]\n${finishes}")
  execute_process(COMMAND sh -c "ulimit -n 64; exec \"$@\"" sh ${COSTAR} test ${DIR}/crowd.toml --images ${IMAGES} -j 40
                  RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE err)
  string(REGEX MATCHALL "crowd" ran "${out}")
  list(LENGTH ran count)
  if(NOT count EQUAL 41)  # every value, and the scenario as it is
    message(FATAL_ERROR "-j 40 with 64 files reported ${count} scenarios:\n${out}${err}")
  endif()
endif()

# Under a debugger, scenarios run in the process it is attached to.
if(GDB)
  execute_process(COMMAND ${CMAKE_COMMAND} -E env DEBUGINFOD_URLS= ASAN_OPTIONS=detect_leaks=0
                          ${GDB} --batch -nx -ex run --args ${COSTAR} test ${DIR}/suite/2_crash.toml --images ${IMAGES}
                  OUTPUT_VARIABLE out ERROR_VARIABLE err)
  expect_match("under GDB" "${out}" "received signal SIGSEGV")
endif()

file(REMOVE_RECURSE ${DIR})
