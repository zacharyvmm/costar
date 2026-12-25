# Where ThreadX's source comes from: COSTAR_THREADX_DIR, or the pinned release
# below, downloaded the first time an image needs it.

set(COSTAR_THREADX_DIR "" CACHE PATH "ThreadX source tree (common/inc, common/src); empty: a pinned release is fetched")

function(_costar_threadx_source out)
  set(installed ${COSTAR_ROOT}/third_party/threadx)  # an installed costar has the one it was built with
  if(COSTAR_THREADX_DIR)
    set(source ${COSTAR_THREADX_DIR})
  elseif(EXISTS ${installed}/common/inc/tx_api.h)
    set(source ${installed})
  else()
    include(FetchContent)
    # SOURCE_SUBDIR has no CMakeLists.txt, so ThreadX's own build stays out.
    FetchContent_Declare(threadx
      URL https://github.com/eclipse-threadx/threadx/archive/refs/tags/v6.5.2.202603b_rel.tar.gz
      URL_HASH SHA256=a85e03dc0b3382cc7c261f8b9697fc4fc48dca7cf39597dae059bc634813c00f
      DOWNLOAD_EXTRACT_TIMESTAMP ON
      SOURCE_SUBDIR common/src)
    FetchContent_MakeAvailable(threadx)
    set(source ${threadx_SOURCE_DIR})
  endif()
  if(NOT EXISTS ${source}/common/inc/tx_api.h)
    message(FATAL_ERROR "no ThreadX source in ${source} (COSTAR_THREADX_DIR): it has no common/inc/tx_api.h")
  endif()
  set(${out} ${source} PARENT_SCOPE)
endfunction()
