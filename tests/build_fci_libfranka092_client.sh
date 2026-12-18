#!/usr/bin/env bash
# Build tests/fci_libfranka092_client.cpp (#24) against libfranka 0.9.2's headers (tag 0.9.2,
# pinned below) and link it to the libfranka 0.9.2 that franky-control 2.1.0+libfranka.0.9.2
# installed in <venv> (tests/requirements-fci-franky-sim-panda.txt): the binary a Panda's franky
# client runs. Linux x86-64, a C++17 compiler (c++ or $CXX), git.
#
#   bash tests/build_fci_libfranka092_client.sh <venv> <output binary> [<source>]
#
# <source> defaults to tests/fci_libfranka092_client.cpp; tests/fci_combined_client.cpp (#97)
# builds the same way.
set -euo pipefail
venv=$1 out=$2
here=$(cd "$(dirname "$0")" && pwd)
source=${3:-$here/fci_libfranka092_client.cpp}
commit=f3b8d775a9c847cab32684c8a316f67867761674  # libfranka tag 0.9.2
libs=$(ls -d "$venv"/lib/python3.*/site-packages/franky_control.libs)
lib=$(cd "$libs" && ls libfranka-*.so.0.9.2)
headers=$(mktemp -d)
trap 'rm -rf "$headers"' EXIT
git -c advice.detachedHead=false clone -q --depth 1 --branch 0.9.2 \
  https://github.com/frankaemika/libfranka "$headers/libfranka"
[ "$(git -C "$headers/libfranka" rev-parse HEAD)" = "$commit" ] || {
  echo "libfranka tag 0.9.2 is not $commit" >&2; exit 1; }
"${CXX:-c++}" -std=c++17 -O2 -Wall -I "$headers/libfranka/include" "$source" \
  -o "$out" -L "$libs" "-l:$lib" "-Wl,-rpath,$libs"
echo "built $out against libfranka $commit, linked to $libs/$lib"
