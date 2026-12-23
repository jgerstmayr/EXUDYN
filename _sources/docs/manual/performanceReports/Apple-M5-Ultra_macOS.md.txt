# Performance report: Apple M5 Ultra, macOS

The primary series of runAll.py, each model with the C++ module of the paper; macOS 27.2 on an Apple M5 Ultra.

The performance tests of the Exudyn paper, see {ref}`sec-overview-basics-performancepaper`.

| | |
|---|---|
| processor | Apple M5 Ultra, 30 cores, 30 logical processors |
| platform | macOS (`macOS-27.2.1-arm64-arm-64bit-Mach-O`) |
| Python | 3.13.18 |
| Exudyn | 1.14.551.dev1 |
| C++ module | regular or fast, per model below |
| date of the run | 2026-12-21 |

The times are the solver's `timer.total` in seconds, the minimum over the repetitions; the speedup is the time on 1 thread divided by the time on n threads. The paper: Exudyn 1.6 on an Intel i9-7940X, for the particles a node with 2 Xeon 8358, its times scaled to the steps of this run and its best speedup among the numbers of threads of this run.

## Time and best speedup

| model | job | module | 1 thread | best | threads | speedup | paper: 1 thread | paper: speedup |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | fast | 13.9 | 9.1 | 4 | 1.53 | 68.1 | 4.19 (12) |
| 10000 mass-spring-dampers | `msd10000` | fast | 7.24 | 3.54 | 16 | 2.05 | 34.4 | 4.67 (12) |
| 500 robots, redundant coordinates | `robots` | fast | 17.1 | 8.06 | 24 | 2.12 | 121 | 2.58 (12) |
| 500 robots, KinematicTree | `robotsKT` | fast | 1.73 | 0.594 | 24 | 2.92 | 13.3 | 6.28 (12) |
| PARTS, small | `partsSmall` | regular | 2.56 | 0.999 | 24 | 2.56 | 8.1 | 3.46 (8) |
| PARTS, large | `partsLarge` | regular | 2.2 | 0.76 | 16 | 2.89 | 8.19 | 3.87 (12) |
| belt drive, 480 elements | `beltDrive` | regular | 22.8 | 13.2 | 8 | 1.73 | 97.8 | 3.03 (12) |
| 18-piston engine, mesh size 0.01 | `engine` | regular | 2.59 | 1.44 | 4 | 1.79 | 76.7 | 4.30 (12) |
| 100000 particles | `particles` | regular | 70.1 | 7.39 | 32 | 9.48 | 195 | 8.59 (32) |

## The models

| model | steps | tEnd [s] | bodies | ODE2 / AE coordinates | solver |
|---|---|---|---|---|---|
| 2000 mass-spring-dampers | 100000 | 100 | 2000 | 2000 / 0 | GeneralizedAlpha, modified Newton, EigenSparse |
| 10000 mass-spring-dampers | 10000 | 10 | 10000 | 10000 / 0 | GeneralizedAlpha, modified Newton, EigenSparse |
| 500 robots, redundant coordinates | 1000 | 1 | 6 x 500 | 21000 / 21000 | GeneralizedAlpha, modified Newton, EigenSparse |
| 500 robots, KinematicTree | 1000 | 1 | 6 x 500 | 3000 / 0 | RK44 |
| PARTS, small | 2000 | 20 | 288 | 864 / 777 | Newmark (index 2), modified Newton, EigenSparse |
| PARTS, large | 1000 | 20 | 576 | 1728 / 1553 | Newmark (index 2), modified Newton, EigenSparse |
| belt drive, 480 elements | 5000 | 0.5 | 482 | 1926 / 8 | TrapezoidalIndex2, modified Newton, EigenSparse |
| 18-piston engine, mesh size 0.01 | 2000 | 0.05 | 37 | 567 / 37 | GeneralizedAlpha, modified Newton, EigenSparse |
| 100000 particles | 1000 | 0.1 | 100000 | 600000 / 0 | ExplicitEuler |

## Speedup over the number of threads

The best of each model in bold.

| model | job | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | 1.21 | **1.53** | 1.50 | 1.44 | 1.36 | 1.19 | 0.89 |
| 10000 mass-spring-dampers | `msd10000` | 1.21 | 1.68 | 1.95 | 2.04 | **2.05** | 1.98 | 1.72 |
| 500 robots, redundant coordinates | `robots` | 1.28 | 1.72 | 2.03 | 2.10 | 2.12 | **2.12** | 1.88 |
| 500 robots, KinematicTree | `robotsKT` | 1.55 | 2.28 | 2.54 | 2.77 | 2.89 | **2.92** | 2.58 |
| PARTS, small | `partsSmall` | 1.47 | 2.22 | 2.52 | 2.50 | 2.46 | **2.56** | 2.07 |
| PARTS, large | `partsLarge` | 1.51 | 2.24 | 2.76 | 2.87 | **2.89** | 2.79 | 2.40 |
| belt drive, 480 elements | `beltDrive` | 1.28 | 1.61 | **1.73** | 1.67 | 1.66 | 1.63 | 1.24 |
| 18-piston engine, mesh size 0.01 | `engine` | 1.38 | **1.79** | 1.54 | 1.61 | 1.68 | 1.73 | 1.69 |
| 100000 particles | `particles` | 1.79 | 3.18 | 4.91 | 6.34 | 7.32 | 8.99 | **9.48** |

## Speedup by the size of the model

From which size the threads pay off: the speedup against 1 thread, the best of each size in bold.

mass-spring-dampers, fast module:

| masses | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0237 | 0.29 | 0.24 | 0.08 | 0.03 | 0.03 | 0.02 | 0.01 |
| 2 | 0.0267 | 0.32 | 0.26 | 0.09 | 0.03 | 0.03 | 0.03 | 0.01 |
| 5 | 0.0465 | 0.50 | 0.35 | 0.12 | 0.05 | 0.05 | 0.04 | 0.01 |
| 10 | 0.0746 | 0.50 | 0.49 | 0.21 | 0.08 | 0.08 | 0.07 | 0.02 |
| 20 | 0.145 | 0.64 | 0.70 | 0.29 | 0.15 | 0.14 | 0.11 | 0.04 |
| 50 | 0.337 | 0.65 | 0.86 | 0.50 | 0.27 | 0.27 | 0.23 | 0.08 |
| 100 | 0.667 | 0.83 | 0.83 | 0.61 | 0.45 | 0.43 | 0.36 | 0.15 |
| 200 | 1.35 | 0.97 | **1.05** | 0.63 | 0.70 | 0.64 | 0.54 | 0.26 |
| 500 | 3.51 | 1.15 | **1.37** | 0.93 | 0.78 | 0.69 | 0.92 | 0.54 |
| 1000 | 7 | 1.19 | **1.46** | 1.21 | 1.07 | 0.98 | 0.82 | 0.59 |
| 2000 | 13.9 | 1.21 | **1.53** | 1.50 | 1.44 | 1.36 | 1.19 | 0.89 |

robots, redundant coordinates, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0344 | 1.13 | **1.18** | 0.64 | 0.48 | 0.47 | 0.29 | 0.16 |
| 2 | 0.0628 | 1.13 | **1.30** | 0.80 | 0.62 | 0.60 | 0.40 | 0.27 |
| 5 | 0.156 | 1.15 | **1.35** | 1.11 | 0.93 | 0.87 | 0.61 | 0.48 |
| 10 | 0.317 | 1.21 | **1.51** | 1.21 | 1.20 | 1.13 | 0.89 | 0.72 |
| 20 | 0.638 | 1.25 | **1.60** | 1.47 | 1.34 | 1.25 | 1.25 | 1.02 |
| 50 | 1.64 | 1.29 | 1.70 | **1.76** | 1.76 | 1.69 | 1.54 | 1.31 |
| 100 | 3.31 | 1.27 | 1.70 | 1.86 | 1.86 | **1.87** | 1.80 | 1.61 |
| 200 | 6.76 | 1.27 | 1.72 | 1.97 | 2.06 | **2.09** | 2.06 | 1.95 |
| 500 | 17.1 | 1.28 | 1.72 | 2.03 | 2.10 | 2.12 | **2.12** | 1.88 |

robots, KinematicTree, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.00741 | **1.52** | 1.42 | 0.57 | 0.20 | 0.19 | 0.16 | 0.05 |
| 2 | 0.00745 | 0.95 | 0.87 | 0.50 | 0.21 | 0.20 | 0.16 | 0.05 |
| 5 | 0.0172 | 1.08 | **1.23** | 0.87 | 0.43 | 0.42 | 0.34 | 0.11 |
| 10 | 0.0341 | 1.34 | **1.61** | 0.98 | 0.68 | 0.69 | 0.58 | 0.19 |
| 20 | 0.069 | 1.45 | **1.99** | 1.35 | 1.01 | 0.97 | 0.89 | 0.36 |
| 50 | 0.173 | 1.52 | **2.13** | 1.77 | 1.49 | 1.45 | 1.37 | 0.75 |
| 100 | 0.345 | 1.47 | **2.23** | 2.16 | 1.93 | 1.95 | 1.79 | 1.21 |
| 200 | 0.689 | 1.51 | 2.20 | **2.45** | 2.38 | 2.37 | 2.31 | 1.76 |
| 500 | 1.73 | 1.55 | 2.28 | 2.54 | 2.77 | 2.89 | **2.92** | 2.58 |
