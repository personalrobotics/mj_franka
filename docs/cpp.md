# C++ from the wheel

`pip install mj-franka` installs the C++ package next to the Python one. Use it to build a native
program, or an extension that runs in the same process as `import mj_franka`. You need no
checkout, submodule or separate install. The wheel carries:

```
mj_franka/cpp/include/mj_franka/*.hpp     the public headers, and build_config.hpp (how the library was built)
mj_franka/cpp/lib/libmj_franka.a          the library: the objects the Python extension is built from
mj_franka/cpp/lib/cmake/mj_franka/        a relocatable CMake package
mj_franka/models/{panda,fr3}/             the packaged arms
```

Three functions find them:

| Function | Returns |
|---|---|
| `mj_franka.get_include()` | the directory that contains `mj_franka/` |
| `mj_franka.get_library()` | the path of `libmj_franka.a` |
| `mj_franka.get_cmake_dir()` | the directory that contains `mj_franka-config.cmake` |

Each raises `FileNotFoundError` when the install has no C++ package. An editable install or a
source build without a wheel has none; build the standalone package with CMake instead
([guide.md](guide.md#the-same-in-c)).

The library is static and position-independent. Each program or extension that links it gets
its own copy of the controller code, and its own controller instances. MuJoCo is not inside it.
The library links the `mujoco==3.14.0` wheel's `libmujoco`, the one `import mujoco` loads. A
process therefore runs one MuJoCo, whichever of Python, the extension or a program calls it.

## With CMake

```sh
cmake -S . -B build -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
```

```cmake
find_package(mj_franka 0.5 CONFIG REQUIRED)
add_executable(press press.cpp)
target_link_libraries(press PRIVATE mj_franka::mj_franka)
mjf_link_mujoco(press)  # the rpath to the mujoco wheel's libmujoco
```

The config finds MuJoCo in the mujoco wheel of the same environment, with no Python at configure
time. It refuses another MuJoCo version, and a `MUJOCO_LIBRARY`, `MUJOCO_INCLUDE_DIR` or existing
`mujoco::mujoco` target that names a different file. `mj_franka_PANDA_XML` and
`mj_franka_FR3_XML` are the packaged models' paths, and `mj_franka_MODELS_DIR` the directory of
every variant ([api.md](api.md#models)).
[examples/downstream/](../examples/downstream/) is a complete project.

## Without CMake

The same program with only a compiler. Here `$MJ` is the mujoco wheel's package directory,
`python -c 'import mujoco, os; print(os.path.dirname(mujoco.__file__))'`:

```sh
c++ -std=c++20 -O2 -ffp-contract=off -fno-fast-math \
  -I"$(python -c 'import mj_franka; print(mj_franka.get_include())')" -I"$MJ/include" \
  press.cpp "$(python -c 'import mj_franka; print(mj_franka.get_library())')" \
  "$MJ"/libmujoco.so.3.14.0 -Wl,-rpath,"$MJ" -pthread -ldl -o press      # Linux
```

On macOS the library is `"$MJ"/libmujoco.3.14.0.dylib`, without `-ldl`. That file names itself
`@rpath/mujoco.framework/Versions/A/libmujoco.3.14.0.dylib`, so point the program at the file
beside its rpath after linking:

```sh
install_name_tool -change @rpath/mujoco.framework/Versions/A/libmujoco.3.14.0.dylib \
  @rpath/libmujoco.3.14.0.dylib press
```

Use `-ffp-contract=off -fno-fast-math`, as the library does. The headers' inline code then
rounds as the library's does, and your results stay bitwise equal to the Python package's.

## In a Python extension

Import `mj_franka` (or `mujoco`) before loading the extension. Link it as above: it then uses the
same `libmujoco` file as `mj_franka`'s own extension, and the process maps it once.

A build cache for the extension should be keyed on the installed package: hash
`get_library()` and the files under `get_include()`. Those change with every mj-franka release
and with nothing else.

## Compilers and the C++ ABI

| Platform | Library built with | Consumers checked in CI |
|---|---|---|
| Linux x86-64 | manylinux_2_28's GCC 14.2.1 (gcc-toolset-14), libstdc++, `_GLIBCXX_USE_CXX11_ABI=1` | Ubuntu 24.04, GCC 13.3, C++20 |
| macOS arm64 | Apple clang, libc++, deployment target 11.0 | macOS 15, Apple clang, C++20 |

A consumer must use the same standard library as the library, and on Linux the same
`_GLIBCXX_USE_CXX11_ABI`. Each public header includes `mj_franka/abi.hpp`, which stops a
mismatched compile with an `#error` that names the define to use. Without it, the mismatch
would surface as missing `std::string` symbols at link time. A PyTorch extension takes its
value from `torch._C._GLIBCXX_USE_CXX11_ABI`. `build_config.hpp` records the compiler, build
type, flags and ABI of the library you have.

Use C++20. The library is built Release (`-O3 -DNDEBUG`); there is no debug variant.

## What is checked

[examples/wheel_consumer/check.py](../examples/wheel_consumer/check.py) runs from a fresh
environment with only the wheel installed. The examples workflow runs it on each runner, and
the release workflow on each of the ten release wheels:

- `examples/downstream`'s `press`, built through `get_cmake_dir()`, prints exactly what the
  standalone CMake install's build prints, for the Panda and the FR3.
- The same program built with only the compiler line above prints the same.
- [consumer.cpp](../examples/wheel_consumer/consumer.cpp) is loaded through ctypes into the
  Python process.
  - The process maps one `libmujoco`; the extension, `mj_franka`'s own and the mujoco wheel
    use that file.
  - A press into a table, through contact to the reflex stop, equals the same press through
    the Python API bitwise, tick by tick, for both arms, as does the controller's saved
    state.
- The headers compile with the library's ABI. On Linux, the other `_GLIBCXX_USE_CXX11_ABI`
  stops the compile with the guard's message.

**Speed.** The wheel's library runs as fast as a source build, and computes the same results.
`bench/siddh-wheel-job.sh` (removed with the frozen reference's benches; last in 3c17027) timed
`core_bench` linked against the release workflow's cp312 Linux wheel against the source build at
the same commit (9da8a50). Both were compiled by siddh's GCC 13.3 and linked to the same `libmujoco`. The run used docs/benchmark.md's gate: 30 pairs on CPUs
0-17; it passes when every upper bound is at most 1.05 and the outputs are equal.

All six primary cases passed with equal outputs. Median ratios were 0.997 to 1.002; the highest
upper bound was 1.0060 (`edge-free/w1`). Results: `results/wheel_gate_siddh.json`. Host load
reached 6.8 during the run; the gate is paired, so both builds ran under it.
