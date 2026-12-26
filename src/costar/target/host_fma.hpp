#pragma once

namespace costar::target {

// Whether the host's fma() is IEEE 754's, so that the cores may use it instead
// of their own integers.  MinGW-w64's isn't: with GCC it is often wrong by a last
// place, and with others in the flags and in the modes other than to nearest.
#ifdef _WIN32
inline constexpr bool kHostFma = false;
#else
inline constexpr bool kHostFma = true;
#endif

}  // namespace costar::target
