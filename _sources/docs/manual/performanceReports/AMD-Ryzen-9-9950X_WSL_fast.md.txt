# Performance report: AMD Ryzen 9 9950X, WSL

The performance tests of the Exudyn paper, see {ref}`sec-overview-basics-performancepaper`.

| | |
|---|---|
| processor | AMD Ryzen 9 9950X 16-Core Processor, 16 cores, 32 logical processors |
| platform | WSL (`Linux-6.18.40.1-microsoft-standard-WSL2-x86_64-with-glibc2.39`) |
| Python | 3.13.9 |
| Exudyn | 1.14.584.dev1 |
| C++ module | fast (exudynCPPfast) for all models |
| date of the run | 2026-12-22 |

The times are the solver's `timer.total` in seconds, the minimum over the repetitions; the speedup is the time on 1 thread divided by the time on n threads. The paper: Exudyn 1.6 on an Intel i9-7940X, for the particles a node with 2 Xeon 8358, its times scaled to the steps of this run and its best speedup among the numbers of threads of this run.

## Time and best speedup

| model | job | module | 1 thread | best | threads | speedup | paper: 1 thread | paper: speedup |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | fast | 18.1 | 8.36 | 8 | 2.17 | 68.1 | 4.19 (12) |
| 10000 mass-spring-dampers | `msd10000` | fast | 8.77 | 3.88 | 8 | 2.26 | 34.4 | 4.67 (12) |
| 500 robots, redundant coordinates | `robots` | fast | 28.3 | 9.53 | 12 | 2.96 | 121 | 2.58 (12) |
| 500 robots, KinematicTree | `robotsKT` | fast | 2.62 | 0.502 | 16 | 5.22 | 13.3 | 6.28 (12) |
| PARTS, small | `partsSmall` | fast | 2.96 | 0.88 | 8 | 3.36 | 8.1 | 3.46 (8) |
| PARTS, large | `partsLarge` | fast | 2.64 | 0.737 | 12 | 3.58 | 8.19 | 3.87 (12) |
| belt drive, 480 elements | `beltDrive` | fast | 25.3 | 10.8 | 8 | 2.35 | 97.8 | 3.03 (12) |
| 18-piston engine, mesh size 0.01 | `engine` | fast | 2.53 | 1.17 | 4 | 2.15 | 76.7 | 4.30 (12) |
| 100000 particles | `particles` | fast | 76.4 | 16 | 16 | 4.77 | 195 | 8.59 (32) |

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
| 2000 mass-spring-dampers | `msd` | 1.28 | 1.87 | **2.17** | 1.91 | 1.78 | 1.65 | 1.37 |
| 10000 mass-spring-dampers | `msd10000` | 1.35 | 1.86 | **2.26** | 2.09 | 1.95 | 1.83 | 1.55 |
| 500 robots, redundant coordinates | `robots` | 1.43 | 2.20 | 2.86 | **2.96** | 2.95 | 2.60 | 2.30 |
| 500 robots, KinematicTree | `robotsKT` | 1.82 | 3.17 | 5.18 | 5.06 | **5.22** | 4.92 | 4.38 |
| PARTS, small | `partsSmall` | 1.58 | 2.46 | **3.36** | 3.13 | 3.07 | 2.68 | 2.42 |
| PARTS, large | `partsLarge` | 1.62 | 2.51 | 3.43 | **3.58** | 3.36 | 3.14 | 2.89 |
| belt drive, 480 elements | `beltDrive` | 1.45 | 1.96 | **2.35** | 2.29 | 2.20 | 2.00 | 1.72 |
| 18-piston engine, mesh size 0.01 | `engine` | 1.57 | **2.15** | 1.88 | 2.01 | 1.97 | 1.89 | 1.80 |
| 100000 particles | `particles` | 1.71 | 2.84 | 4.05 | 4.51 | **4.77** | 4.60 | 4.32 |

## Speedup by the size of the model

From which size the threads pay off: the speedup against 1 thread, the best of each size in bold.

mass-spring-dampers, fast module:

| masses | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0325 | 0.20 | 0.17 | 0.13 | 0.09 | 0.07 | 0.04 | 0.04 |
| 2 | 0.0406 | 0.24 | 0.21 | 0.15 | 0.10 | 0.08 | 0.04 | 0.03 |
| 5 | 0.0632 | 0.36 | 0.30 | 0.22 | 0.12 | 0.10 | 0.07 | 0.05 |
| 10 | 0.101 | 0.49 | 0.43 | 0.32 | 0.22 | 0.15 | 0.10 | 0.09 |
| 20 | 0.181 | 0.61 | 0.65 | 0.53 | 0.29 | 0.25 | 0.17 | 0.15 |
| 50 | 0.426 | 0.76 | 1.00 | 0.93 | 0.53 | 0.48 | 0.39 | 0.23 |
| 100 | 0.834 | 0.94 | 1.01 | **1.29** | 0.75 | 0.69 | 0.52 | 0.44 |
| 200 | 1.66 | 1.06 | **1.31** | 1.27 | 1.03 | 0.96 | 0.76 | 0.62 |
| 500 | 4.01 | 1.17 | 1.53 | **1.73** | 1.23 | 1.12 | 1.11 | 0.89 |
| 1000 | 8.93 | 1.36 | 1.85 | **2.14** | 1.74 | 1.57 | 1.39 | 1.10 |
| 2000 | 18.1 | 1.28 | 1.87 | **2.17** | 1.91 | 1.78 | 1.65 | 1.37 |

robots, redundant coordinates, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0447 | 1.20 | 1.30 | **1.35** | 0.81 | 0.73 | 0.57 | 0.51 |
| 2 | 0.0834 | 1.22 | 1.49 | **1.60** | 0.99 | 0.86 | 0.72 | 0.66 |
| 5 | 0.201 | 1.26 | 1.62 | **1.95** | 1.41 | 1.29 | 1.06 | 0.86 |
| 10 | 0.396 | 1.30 | 1.76 | **2.08** | 1.61 | 1.50 | 1.32 | 1.14 |
| 20 | 0.794 | 1.34 | 1.84 | **2.22** | 1.93 | 1.85 | 1.53 | 1.24 |
| 50 | 2.13 | 1.40 | 1.98 | **2.47** | 2.35 | 2.20 | 1.87 | 1.60 |
| 100 | 4.42 | 1.42 | 2.08 | **2.60** | 2.49 | 2.33 | 2.08 | 1.83 |
| 200 | 9.48 | 1.50 | 2.15 | **2.75** | 2.73 | 2.62 | 2.30 | 1.67 |
| 500 | 28.3 | 1.43 | 2.20 | 2.86 | **2.96** | 2.95 | 2.60 | 2.30 |

robots, KinematicTree, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.00716 | 0.94 | 0.82 | 0.64 | 0.29 | 0.25 | 0.18 | 0.14 |
| 2 | 0.0119 | 0.98 | 0.92 | 0.82 | 0.47 | 0.44 | 0.28 | 0.23 |
| 5 | 0.0276 | 1.18 | 1.35 | **1.67** | 0.98 | 0.77 | 0.60 | 0.49 |
| 10 | 0.054 | 1.51 | 1.98 | **2.25** | 1.54 | 1.36 | 1.07 | 0.84 |
| 20 | 0.107 | 1.67 | 2.59 | **3.23** | 2.21 | 2.02 | 1.71 | 1.41 |
| 50 | 0.264 | 1.79 | 2.86 | **4.08** | 3.23 | 3.06 | 2.69 | 2.27 |
| 100 | 0.523 | 1.76 | 3.10 | **4.63** | 4.07 | 3.91 | 3.50 | 3.07 |
| 200 | 1.05 | 1.80 | 3.10 | **4.98** | 4.73 | 4.20 | 4.36 | 3.86 |
| 500 | 2.62 | 1.82 | 3.17 | 5.18 | 5.06 | **5.22** | 4.92 | 4.38 |
