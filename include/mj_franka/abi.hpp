// The standard library ABI check (docs/cpp.md). The library's interface passes std::string and
// std::vector, so a program must compile with the standard library ABI the library was built
// with: under libstdc++, the same _GLIBCXX_USE_CXX11_ABI (PyTorch extensions set it from torch).
// A mismatch would otherwise surface as undefined std::string symbols at link time, or worse.
// Checked only when the build's mj_franka/build_config.hpp is present (an installed package or
// a CMake build); a source tree compiled directly has none.
#pragma once

#if __has_include("mj_franka/build_config.hpp")
#include "mj_franka/build_config.hpp"

#include <cstddef>  // defines __GLIBCXX__ and _GLIBCXX_USE_CXX11_ABI under libstdc++

#if defined(__GLIBCXX__)
#if MJF_BUILD_GLIBCXX_USE_CXX11_ABI < 0
#error "mj_franka was built against another C++ standard library than libstdc++ (docs/cpp.md)"
#elif _GLIBCXX_USE_CXX11_ABI != MJF_BUILD_GLIBCXX_USE_CXX11_ABI
#if MJF_BUILD_GLIBCXX_USE_CXX11_ABI == 1
#error "mj_franka was built with _GLIBCXX_USE_CXX11_ABI=1: compile with -D_GLIBCXX_USE_CXX11_ABI=1 (docs/cpp.md)"
#else
#error "mj_franka was built with _GLIBCXX_USE_CXX11_ABI=0: compile with -D_GLIBCXX_USE_CXX11_ABI=0 (docs/cpp.md)"
#endif
#endif
#elif MJF_BUILD_GLIBCXX_USE_CXX11_ABI >= 0
#error "mj_franka was built against libstdc++; this translation unit uses another C++ standard library (docs/cpp.md)"
#endif
#endif
