#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "$0")/.." && pwd)"
build_dir="$(mktemp -d)"
trap 'rm -rf "$build_dir"' EXIT

common_flags=(-std=c++11 -Wall -Wextra -Werror)
include_flags=(-I"$repo_root/tests/mocks" -I"$repo_root/src")

g++ "${common_flags[@]}" "${include_flags[@]}" \
  "$repo_root/tests/host_tests.cpp" -o "$build_dir/host_tests"
"$build_dir/host_tests"

g++ "${common_flags[@]}" "${include_flags[@]}" \
  -DSERVOSTREAM_ENABLE_EASE_QUAD=0 \
  "$repo_root/tests/easing_disabled.cpp" -o "$build_dir/easing_disabled"
"$build_dir/easing_disabled"

echo "Host test suite: PASS"
