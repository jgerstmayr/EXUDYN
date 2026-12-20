# Performance report: AMD Ryzen 9 9950X, WSL

The primary series of runAll.py with --module fast; WSL 2 under Windows 11 on the machine of the Windows report.

The performance tests of the Exudyn paper, see {ref}`sec-overview-basics-performancepaper`.

| | |
|---|---|
| processor | AMD Ryzen 9 9950X 16-Core Processor, 16 cores, 32 logical processors |
| platform | WSL (`Linux-6.18.40.1-microsoft-standard-WSL2-x86_64-with-glibc2.39`) |
| Python | 3.13.9 |
| Exudyn | 1.14.531.dev1 |
| C++ module | fast (exudynCPPfast) for all models |
| date of the run | 2026-12-20 |

The times are the solver's `timer.total` in seconds, the minimum over the repetitions; the speedup is the time on 1 thread divided by the time on n threads. The paper: Exudyn 1.6 on an Intel i9-7940X, for the particles a node with 2 Xeon 8358, its times scaled to the steps of this run and its best speedup among the numbers of threads of this run.

## Time and best speedup

| model | job | module | 1 thread | best | threads | speedup | paper: 1 thread | paper: speedup |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | fast | 17.5 | 6.07 | 8 | 2.89 | 68.1 | 4.19 (12) |
| 10000 mass-spring-dampers | `msd10000` | fast | 7.64 | 2.85 | 12 | 2.69 | 34.4 | 4.67 (12) |
| 500 robots, redundant coordinates | `robots` | fast | 26.4 | 8.13 | 8 | 3.25 | 121 | 2.58 (12) |
| 500 robots, KinematicTree | `robotsKT` | fast | 2.54 | 0.523 | 8 | 4.86 | 13.3 | 6.28 (12) |
| PARTS, small | `partsSmall` | fast | 2.37 | 0.587 | 8 | 4.04 | 8.1 | 3.46 (8) |
| PARTS, large | `partsLarge` | fast | 2.46 | 0.463 | 8 | 5.32 | 8.19 | 3.87 (12) |
| belt drive, 480 elements | `beltDrive` | fast | 25.5 | 10.2 | 8 | 2.50 | 97.8 | 3.03 (12) |
| 100000 particles | `particles` | fast | 78.5 | 16.4 | 16 | 4.80 | 195 | 8.59 (32) |
| 18-piston engine, mesh size 0.01 | `engine` | fast | 2.67 | 1.27 | 4 | 2.10 | 76.7 | 4.30 (12) |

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
| 100000 particles | 1000 | 0.1 | 100000 | 600000 / 0 | ExplicitEuler |
| 18-piston engine, mesh size 0.01 | 2000 | 0.05 | 37 | 567 / 37 | GeneralizedAlpha, modified Newton, EigenSparse |

## Speedup over the number of threads

The best of each model in bold.

| model | job | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | 1.44 | 2.21 | **2.89** | 2.50 | 2.28 | 2.16 | 1.40 |
| 10000 mass-spring-dampers | `msd10000` | 1.47 | 2.14 | 2.67 | **2.69** | 2.54 | 2.42 | 1.76 |
| 500 robots, redundant coordinates | `robots` | 1.52 | 2.42 | **3.25** | 3.22 | 3.18 | 3.08 | 2.16 |
| 500 robots, KinematicTree | `robotsKT` | 1.74 | 3.09 | **4.86** | 4.73 | 4.60 | 4.50 | 3.37 |
| PARTS, small | `partsSmall` | 1.60 | 2.97 | **4.04** | 3.83 | 3.72 | 3.24 | 2.30 |
| PARTS, large | `partsLarge` | 1.71 | 2.82 | **5.32** | 4.25 | 4.27 | 4.22 | 3.11 |
| belt drive, 480 elements | `beltDrive` | 1.48 | 2.03 | **2.50** | 2.41 | 2.31 | 2.10 | 1.35 |
| 100000 particles | `particles` | 1.76 | 2.90 | 4.11 | 4.57 | **4.80** | 4.65 | 3.69 |
| 18-piston engine, mesh size 0.01 | `engine` | 1.56 | **2.10** | 1.79 | 1.88 | 1.85 | 1.83 | 1.37 |

## Speedup by the size of the model

From which size the threads pay off: the speedup against 1 thread, the best of each size in bold.

mass-spring-dampers, fast module:

| masses | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0274 | 0.19 | 0.15 | 0.12 | 0.06 | 0.04 | 0.03 | 0.02 |
| 2 | 0.0345 | 0.23 | 0.19 | 0.14 | 0.09 | 0.05 | 0.04 | 0.02 |
| 5 | 0.0564 | 0.44 | 0.27 | 0.18 | 0.11 | 0.09 | 0.06 | 0.03 |
| 10 | 0.0877 | 0.49 | 0.39 | 0.26 | 0.16 | 0.13 | 0.09 | 0.05 |
| 20 | 0.158 | 0.57 | 0.59 | 0.42 | 0.28 | 0.22 | 0.15 | 0.08 |
| 50 | 0.381 | 0.73 | **1.00** | 0.87 | 0.55 | 0.46 | 0.32 | 0.22 |
| 100 | 0.745 | 0.91 | 0.99 | **1.34** | 0.90 | 0.66 | 0.49 | 0.32 |
| 200 | 1.51 | 1.08 | **1.37** | 1.33 | 1.07 | 0.95 | 0.73 | 0.45 |
| 500 | 3.56 | 1.21 | 1.65 | **1.86** | 1.32 | 1.14 | 1.21 | 0.70 |
| 1000 | 8.2 | 1.41 | 2.05 | **2.41** | 1.93 | 1.85 | 1.57 | 0.95 |
| 2000 | 17.5 | 1.44 | 2.21 | **2.89** | 2.50 | 2.28 | 2.16 | 1.40 |

robots, redundant coordinates, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0411 | 1.19 | **1.36** | 1.33 | 0.81 | 0.66 | 0.52 | 0.43 |
| 2 | 0.0793 | 1.22 | 1.57 | **1.67** | 0.95 | 0.83 | 0.71 | 0.33 |
| 5 | 0.194 | 1.28 | 1.75 | **2.07** | 1.48 | 1.29 | 1.08 | 0.90 |
| 10 | 0.377 | 1.34 | 1.87 | **2.23** | 1.78 | 1.62 | 1.38 | 1.06 |
| 20 | 0.762 | 1.38 | 2.00 | **2.56** | 2.00 | 1.88 | 1.65 | 1.34 |
| 50 | 2 | 1.42 | 2.14 | **2.80** | 2.50 | 2.73 | 2.08 | 1.36 |
| 100 | 4.38 | 1.55 | 2.27 | **2.98** | 2.77 | 2.72 | 2.41 | 1.67 |
| 200 | 8.98 | 1.49 | 2.25 | 2.94 | **3.06** | 2.89 | 2.77 | 2.04 |
| 500 | 26.4 | 1.52 | 2.42 | **3.25** | 3.22 | 3.18 | 3.08 | 2.16 |

robots, KinematicTree, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.00676 | 0.92 | 0.76 | 0.58 | 0.26 | 0.22 | 0.16 | 0.13 |
| 2 | 0.0121 | **1.00** | 0.91 | 0.83 | 0.47 | 0.36 | 0.29 | 0.23 |
| 5 | 0.0283 | 1.23 | 1.33 | **1.73** | 0.87 | 0.75 | 0.63 | 0.39 |
| 10 | 0.0546 | 1.54 | 1.92 | **2.27** | 1.46 | 1.37 | 1.09 | 0.81 |
| 20 | 0.107 | 1.68 | 2.48 | **3.22** | 2.17 | 2.04 | 1.69 | 1.39 |
| 50 | 0.265 | 1.80 | 2.77 | **4.09** | 2.77 | 2.96 | 2.49 | 2.04 |
| 100 | 0.524 | 1.76 | 3.00 | **4.63** | 3.31 | 3.48 | 3.39 | 2.78 |
| 200 | 1.09 | 1.85 | 3.14 | **5.01** | 4.24 | 4.26 | 4.41 | 3.25 |
| 500 | 2.54 | 1.74 | 3.09 | **4.86** | 4.73 | 4.60 | 4.50 | 3.37 |
