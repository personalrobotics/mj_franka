"""The C++ package that ships in every mj-franka wheel (docs/cpp.md).

The wheel carries the headers, the static library ``libmj_franka.a`` (the same objects the Python
extension is built from) and a relocatable CMake package, so ``pip install mj-franka`` is enough
to build a native program or extension against the release you import::

    cmake -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" ...

    find_package(mj_franka CONFIG REQUIRED)
    target_link_libraries(my_target PRIVATE mj_franka::mj_franka)
    mjf_link_mujoco(my_target)

Without CMake, compile with ``-I`` :func:`get_include` and MuJoCo's include directory, and link
:func:`get_library` and the mujoco wheel's library (docs/cpp.md gives the full line).
"""

from __future__ import annotations

from pathlib import Path

__all__ = ["get_cmake_dir", "get_include", "get_library"]

_CPP = Path(__file__).resolve().parent / "cpp"
_NOT_HERE = (
    "this mj_franka install has no C++ package ({path}). It ships in mj-franka wheels; from a "
    "source checkout, build and install it with CMake instead (docs/guide.md, 'The same in C++')."
)


def _existing(path: Path) -> str:
    if not path.exists():
        raise FileNotFoundError(_NOT_HERE.format(path=path))
    return str(path)


def get_include() -> str:
    """Absolute path of the directory that contains ``mj_franka/``, the C++ headers.

    :raises FileNotFoundError: this install has no C++ package (not a wheel).
    """
    _existing(_CPP / "include" / "mj_franka" / "build_config.hpp")
    return str(_CPP / "include")


def get_library() -> str:
    """Absolute path of the static library, ``libmj_franka.a``.

    It needs MuJoCo (the mujoco wheel's library, which ``import mujoco`` loads) and the
    platform's threads at link time.

    :raises FileNotFoundError: this install has no C++ package (not a wheel).
    """
    return _existing(_CPP / "lib" / "libmj_franka.a")


def get_cmake_dir() -> str:
    """Absolute path of the directory that contains ``mj_franka-config.cmake``.

    Pass it as ``CMAKE_PREFIX_PATH`` (or ``mj_franka_DIR``); then
    ``find_package(mj_franka CONFIG REQUIRED)`` defines ``mj_franka::mj_franka``,
    ``mjf_link_mujoco`` and the packaged models' paths, ``mj_franka_PANDA_XML`` and
    ``mj_franka_FR3_XML``. MuJoCo is the mujoco wheel in the same environment.

    :raises FileNotFoundError: this install has no C++ package (not a wheel).
    """
    d = _CPP / "lib" / "cmake" / "mj_franka"
    _existing(d / "mj_franka-config.cmake")
    get_include()
    get_library()
    return str(d)
