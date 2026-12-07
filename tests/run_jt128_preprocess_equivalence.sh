#!/usr/bin/env bash
# Run on Thor after rebuilding FAST-LIVO; optional argument is its package build directory.
set -euo pipefail
test_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
build_dir="${1:-$test_dir/../build/fast_livo}"
flags_file="$build_dir/CMakeFiles/pre.dir/flags.make"
export LD_LIBRARY_PATH="/opt/ros/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
work="$(mktemp -d)"
trap 'rm -f -- "$work/compare"; rmdir -- "$work"' EXIT

# Use the production target's defines, includes and float optimization flags.
while IFS= read -r line; do
  case "$line" in
    'CXX_DEFINES = '*|'CXX_INCLUDES = '*|'CXX_FLAGS = '*)
      key="${line%% = *}"
      printf -v "$key" '%s' "${line#* = }"
      ;;
  esac
done < "$flags_file"
eval 'c++ '"$CXX_DEFINES $CXX_INCLUDES $CXX_FLAGS"' "$test_dir/jt128_preprocess_equivalence.cpp" "$build_dir/libpre.a" -lpcl_common -L/opt/ros/jazzy/lib -Wl,-rpath,/opt/ros/jazzy/lib -lrclcpp -o "$work/compare"'
"$work/compare"
