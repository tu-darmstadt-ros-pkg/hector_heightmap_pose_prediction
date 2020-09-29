#!/bin/bash
# Usage: run_benchmarks.sh [heightmap_generation|pose_prediction] [google benchmark args...]
# Runs both benchmarks if no name is given. Requires a build with -DBUILD_BENCHMARKS=ON.
# Sets the CPU governor to performance for stable timings and restores it afterwards.
command -v cpupower >/dev/null || { echo "cpupower not found. Install linux-tools-common."; exit 1; }

case "$1" in
  heightmap_generation | pose_prediction )
    benchmarks=( "$1" )
    shift
    ;;
  * )
    benchmarks=( heightmap_generation pose_prediction )
    ;;
esac

previous_governor=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor)
sudo cpupower frequency-set --governor performance >/dev/null || exit 1
trap 'sudo cpupower frequency-set --governor "$previous_governor" >/dev/null' EXIT

for benchmark in "${benchmarks[@]}"; do
  ros2 run hector_heightmap_pose_prediction "benchmark_$benchmark" "$@"
done
