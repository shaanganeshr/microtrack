# microtrack

A lightweight C++17 multi-object tracking library built around a stack-allocated constant-velocity Kalman filter, Hungarian data association, and track lifecycle management.

## Features

- **Fixed-size stack allocation:** Uses compile-time fixed-size matrices for 4-state (`[x, y, vx, vy]`), 2-measurement (`[x, y]`) Kalman filtering with zero heap allocations per step.
- **Hungarian assignment:** Optimal bipartite matching between predicted tracks and frame detections via `microtrack::hungarian_solve`.
- **Track lifecycle management:** Handles `Pending`, `Confirmed`, and `Deleted` states using configurable `max_distance`, `min_hits`, and `max_age` parameters.
- **Cross-platform build & tests:** Configured with CMake and CTest, tested on Windows (MSVC) and Ubuntu via GitHub Actions CI.

## Benchmarks

Measured in `Release` mode on Windows 11 (MSVC) against OpenCV 4.15.0 using identical 4-state (`[x, y, vx, vy]`), 2-measurement (`[x, y]`) constant-velocity models (`dt = 1.0`). Results vary slightly with CPU frequency and background load.

### Kalman Filter (Single Object, Predict + Update)

| Implementation | Time / Step | Speedup |
| :--- | :---: | :---: |
| **`microtrack::KalmanFilter`** | `355.3 ns` | **~25.9×** |
| `cv::KalmanFilter` (OpenCV 4.15.0) | `9,190.4 ns` | 1.0× |

### Multi-Object Tracker Scaling (vs. OpenCV + Shared Hungarian Solver)

Because OpenCV's `video` module does not ship a built-in SORT-style multi-object tracker or Hungarian solver, the OpenCV baseline pairs `N` `cv::KalmanFilter` instances with `microtrack::hungarian_solve` for an apples-to-apples comparison.

| Active Objects (`N`) | `microtrack::Tracker` | OpenCV + Hungarian | Speedup |
| :---: | :---: | :---: | :---: |
| 10 | `6.00 µs` (~166,575 FPS) | `75.72 µs` (~13,207 FPS) | **~12.6×** |
| 50 | `39.78 µs` (~25,137 FPS) | `257.35 µs` (~3,886 FPS) | **~6.5×** |
| 100 | `122.89 µs` (~8,137 FPS) | `550.82 µs` (~1,815 FPS) | **~4.5×** |

As `N` grows, the shared O(N³) Hungarian assignment step makes up a larger fraction of total frame time, narrowing the relative gap while `microtrack` remains faster across all tested densities.

## Building & Running Tests

```bash
cmake -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

## Running benchmarks

```powershell
cmake -B build-bench -DMICROTRACK_BUILD_BENCHMARKS=ON -DOpenCV_DIR="C:/dev/opencv/build"
cmake --build build-bench --config Release --target benchmark_tracker
$env:PATH = "C:\dev\opencv\build\bin\Release;$env:PATH"
.\build-bench\Release\benchmark_tracker.exe
```