# Performance report: AMD Ryzen 9 9950X, Windows

The run with Exudyn 1.13, the primary and the secondary series of `runAll.py`, summarized in `measuredResults.json`; the job `engineNoPrecompute` ran the engine with `precomputeMarkerModes = False` on 1, 8 and 16 threads.

The performance tests of the Exudyn paper, see {ref}`sec-overview-basics-performancepaper`.

| | |
|---|---|
| processor | AMD Ryzen 9 9950X 16-Core Processor, 16 cores, 32 logical processors |
| platform | Windows (`Windows-11-10.0.26200-SP0`) |
| Python | 3.13.15 |
| Exudyn | 1.13.642.dev1 |
| C++ module | regular or fast, per model below |
| date of the run | 2026-11-14 |

The times are the solver's `timer.total` in seconds, the minimum over the repetitions; the speedup is the time on 1 thread divided by the time on n threads. The paper: Exudyn 1.6 on an Intel i9-7940X, for the particles a node with 2 Xeon 8358, its times scaled to the steps of this run and its best speedup among the numbers of threads of this run.

## Time and best speedup

| model | job | module | 1 thread | best | threads | speedup | paper: 1 thread | paper: speedup |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | fast | 23.8 | 6.75 | 8 | 3.53 | 68.1 | 4.19 (12) |
| 10000 mass-spring-dampers | `msd10000` | fast | 12.4 | 3.12 | 16 | 3.98 | 34.4 | 4.67 (12) |
| 500 robots, redundant coordinates | `robots` | fast | 27.4 | 8.76 | 16 | 3.13 | 121 | 2.58 (12) |
| 500 robots, KinematicTree | `robotsKT` | fast | 2.71 | 0.516 | 16 | 5.27 | 13.3 | 6.28 (12) |
| PARTS, small | `partsSmall` | regular | 3.48 | 0.731 | 16 | 4.76 | 8.1 | 3.46 (8) |
| PARTS, large | `partsLarge` | regular | 3.61 | 0.658 | 16 | 5.48 | 8.19 | 3.87 (12) |
| belt drive, 480 elements | `beltDrive` | regular | 34.9 | 12 | 12 | 2.90 | 97.8 | 3.03 (12) |
| 18-piston engine, mesh size 0.01 | `engine` | regular | 3.64 | 1.3 | 16 | 2.79 | 76.7 | 4.30 (12) |
| 100000 particles | `particles` | regular | 150 | 17.7 | 32 | 8.45 | 195 | 8.59 (32) |
| 2000 mass-spring-dampers | `msdRegular` | regular | 29.7 | 8.04 | 8 | 3.69 | 68.1 | 4.19 (12) |
| 500 robots, redundant coordinates | `robotsRegular` | regular | 31 | 9.3 | 16 | 3.33 | 121 | 2.58 (12) |
| 500 robots, KinematicTree | `robotsKTRegular` | regular | 4.3 | 0.648 | 8 | 6.63 | 13.3 | 6.28 (12) |
| 2000 mass-spring-dampers, no load balancing | `msdNoLB` | fast | 23.6 | 6.12 | 8 | 3.86 | 68.5 | 5.05 (12) |
| 500 robots, redundant coordinates, no load balancing | `robotsNoLB` | fast | 28.1 | 8.73 | 16 | 3.22 | 122 | 2.38 (12) |
| PARTS, large | `partsFast` | fast | 3.2 | 0.612 | 16 | 5.22 | 8.19 | 3.87 (12) |
| PARTS, small | `partsFast` | fast | 3.1 | 0.687 | 16 | 4.51 | 8.1 | 3.46 (8) |
| belt drive, 480 elements | `beltDriveFast` | fast | 28.8 | 10.7 | 12 | 2.68 | 97.8 | 3.03 (12) |
| 18-piston engine, mesh size 0.01 | `engineNoPrecompute` | regular | 24.6 | 5.11 | 16 | 4.81 | 76.7 | 4.30 (12) |

## Speedup over the number of threads

The best of each model in bold.

| model | job | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | 1.55 | 2.47 | **3.53** | 3.29 | 3.26 | 3.06 | 2.84 |
| 10000 mass-spring-dampers | `msd10000` | 1.49 | 2.46 | 3.62 | 3.84 | **3.98** | 3.80 | 3.86 |
| 500 robots, redundant coordinates | `robots` | 1.38 | 2.14 | 2.92 | 3.02 | **3.13** | 2.90 | 2.95 |
| 500 robots, KinematicTree | `robotsKT` | 1.92 | 3.19 | 4.88 | 4.82 | **5.27** | 4.35 | 4.48 |
| PARTS, small | `partsSmall` | 1.62 | 2.81 | 4.29 | 4.59 | **4.76** | 3.89 | 3.96 |
| PARTS, large | `partsLarge` | 1.73 | 2.93 | 4.66 | 5.08 | **5.48** | 4.80 | 4.89 |
| belt drive, 480 elements | `beltDrive` | 1.48 | 2.17 | 2.79 | **2.90** | 2.87 | 2.61 | 2.59 |
| 18-piston engine, mesh size 0.01 | `engine` | 1.56 | 2.32 | 2.29 | 2.58 | **2.79** | 2.44 | 2.56 |
| 100000 particles | `particles` | 1.92 | 3.45 | 5.77 | 7.33 | 8.37 | 7.71 | **8.45** |
| 2000 mass-spring-dampers | `msdRegular` | 1.59 | 2.56 | **3.69** | 3.51 | 3.40 | 3.04 | 2.90 |
| 500 robots, redundant coordinates | `robotsRegular` | 1.40 | 2.20 | 3.03 | 3.23 | **3.33** | 3.09 | 3.13 |
| 500 robots, KinematicTree | `robotsKTRegular` | 2.10 | 3.64 | **6.63** | 6.26 | 6.00 | 6.13 | 6.35 |
| 2000 mass-spring-dampers, no load balancing | `msdNoLB` | 1.64 | 2.65 | **3.86** | 3.17 | 3.30 | 3.04 | 3.07 |
| 500 robots, redundant coordinates, no load balancing | `robotsNoLB` | 1.34 | 2.12 | 2.93 | 3.04 | **3.22** | 2.86 | 2.96 |
| PARTS, large | `partsFast` | 1.70 | 2.91 | 4.55 | 4.90 | **5.22** | 4.76 | 4.79 |
| PARTS, small | `partsFast` | 1.63 | 2.81 | 4.20 | 4.39 | **4.51** | 3.84 | 3.85 |
| belt drive, 480 elements | `beltDriveFast` | 1.46 | 2.09 | 2.67 | **2.68** | 2.66 | 2.42 | 2.35 |
| 18-piston engine, mesh size 0.01 | `engineNoPrecompute` | - | - | 3.86 | - | **4.81** | - | - |

## Speedup by the size of the model

From which size the threads pay off: the speedup against 1 thread, the best of each size in bold.

mass-spring-dampers, fast module:

| masses | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0359 | 0.41 | 0.31 | 0.18 | 0.12 | 0.09 | 0.04 | 0.05 |
| 2 | 0.0455 | 0.52 | 0.36 | 0.29 | 0.15 | 0.11 | 0.08 | 0.06 |
| 5 | 0.073 | 0.53 | 0.52 | 0.34 | 0.15 | 0.10 | 0.08 | 0.06 |
| 10 | 0.122 | 0.71 | 0.70 | 0.68 | 0.35 | 0.28 | 0.19 | 0.16 |
| 20 | 0.226 | 0.92 | 0.99 | 0.90 | 0.48 | 0.39 | 0.23 | 0.16 |
| 50 | 0.521 | 0.98 | **1.44** | 1.41 | 0.69 | 0.65 | 0.48 | 0.34 |
| 100 | 1.07 | 1.18 | 1.51 | **1.98** | 1.12 | 1.06 | 0.81 | 0.64 |
| 200 | 2.13 | 1.31 | 1.86 | **2.00** | 1.64 | 1.45 | 1.28 | 1.07 |
| 500 | 5.14 | 1.40 | 2.11 | **2.71** | 2.03 | 1.71 | 1.86 | 1.77 |
| 1000 | 10.3 | 1.43 | 2.26 | **3.04** | 2.57 | 2.38 | 2.10 | 1.86 |
| 2000 | 23.8 | 1.55 | 2.47 | **3.53** | 3.29 | 3.26 | 3.06 | 2.84 |

robots, redundant coordinates, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0499 | 1.20 | 1.41 | **1.67** | 0.93 | 0.85 | 0.78 | 0.68 |
| 2 | 0.0965 | 1.22 | 1.65 | **1.89** | 1.27 | 1.13 | 0.95 | 0.92 |
| 5 | 0.236 | 1.26 | 1.76 | **2.11** | 1.71 | 1.57 | 1.33 | 1.22 |
| 10 | 0.468 | 1.28 | 1.87 | **2.39** | 1.95 | 1.93 | 1.62 | 1.57 |
| 20 | 0.949 | 1.31 | 1.95 | **2.56** | 2.34 | 2.24 | 1.90 | 1.83 |
| 50 | 2.46 | 1.36 | 2.05 | **2.76** | 2.67 | 2.66 | 2.33 | 2.30 |
| 100 | 5.13 | 1.37 | 2.08 | 2.82 | 2.83 | **2.86** | 2.60 | 2.62 |
| 200 | 10.5 | 1.39 | 2.11 | 2.87 | 2.93 | **2.99** | 2.76 | 2.78 |
| 500 | 27.4 | 1.38 | 2.14 | 2.92 | 3.02 | **3.13** | 2.90 | 2.95 |

robots, KinematicTree, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.00673 | 0.93 | 0.76 | 0.63 | 0.41 | 0.23 | 0.26 | 0.13 |
| 2 | 0.0112 | **1.18** | 1.08 | 0.99 | 0.70 | 0.38 | 0.39 | 0.29 |
| 5 | 0.0255 | 1.26 | 1.52 | **1.89** | 1.44 | 0.93 | 0.63 | 0.43 |
| 10 | 0.0495 | 1.51 | 2.04 | **2.20** | 1.76 | 1.62 | 1.21 | 1.13 |
| 20 | 0.0969 | 1.63 | 2.52 | **3.01** | 2.24 | 2.01 | 1.72 | 1.20 |
| 50 | 0.239 | 1.72 | 2.66 | **3.71** | 3.10 | 2.97 | 2.34 | 2.14 |
| 100 | 0.482 | 1.68 | 2.86 | **4.15** | 3.79 | 3.73 | 2.87 | 2.78 |
| 200 | 0.981 | 1.73 | 2.84 | **4.39** | 4.12 | 4.15 | 3.33 | 3.32 |
| 500 | 2.71 | 1.92 | 3.19 | 4.88 | 4.82 | **5.27** | 4.35 | 4.48 |
