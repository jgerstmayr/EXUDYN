# Performance report: AMD Ryzen 9 9950X, Windows

The performance tests of the Exudyn paper, see {ref}`sec-overview-basics-performancepaper`.

| | |
|---|---|
| processor | AMD Ryzen 9 9950X 16-Core Processor, 16 cores, 32 logical processors |
| platform | Windows (`Windows-11-10.0.26200-SP0`) |
| Python | 3.13.15 |
| Exudyn | 1.14.582.dev1 |
| C++ module | fast (exudynCPPfast) for all models |
| date of the run | 2026-12-22 |

The times are the solver's `timer.total` in seconds, the minimum over the repetitions; the speedup is the time on 1 thread divided by the time on n threads. The paper: Exudyn 1.6 on an Intel i9-7940X, for the particles a node with 2 Xeon 8358, its times scaled to the steps of this run and its best speedup among the numbers of threads of this run.

## Time and best speedup

| model | job | module | 1 thread | best | threads | speedup | paper: 1 thread | paper: speedup |
|---|---|---|---|---|---|---|---|---|
| 2000 mass-spring-dampers | `msd` | fast | 27 | 9.42 | 8 | 2.86 | 68.1 | 4.19 (12) |
| 10000 mass-spring-dampers | `msd10000` | fast | 14 | 4.41 | 16 | 3.16 | 34.4 | 4.67 (12) |
| 500 robots, redundant coordinates | `robots` | fast | 29.6 | 10.5 | 16 | 2.83 | 121 | 2.58 (12) |
| 500 robots, KinematicTree | `robotsKT` | fast | 2.63 | 0.516 | 16 | 5.09 | 13.3 | 6.28 (12) |
| PARTS, small | `partsSmall` | fast | 3.84 | 0.974 | 16 | 3.95 | 8.1 | 3.46 (8) |
| PARTS, large | `partsLarge` | fast | 3.39 | 0.787 | 16 | 4.30 | 8.19 | 3.87 (12) |
| belt drive, 480 elements | `beltDrive` | fast | 31.6 | 11.9 | 16 | 2.66 | 97.8 | 3.03 (12) |
| 18-piston engine, mesh size 0.01 | `engine` | fast | 3.17 | 1.18 | 16 | 2.68 | 76.7 | 4.30 (12) |
| 100000 particles | `particles` | fast | 144 | 17.5 | 32 | 8.21 | 195 | 8.59 (32) |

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
| 2000 mass-spring-dampers | `msd` | 1.41 | 2.13 | **2.86** | 2.75 | 2.66 | 2.35 | 2.25 |
| 10000 mass-spring-dampers | `msd10000` | 1.36 | 2.11 | 2.89 | 3.05 | **3.16** | 2.66 | 2.58 |
| 500 robots, redundant coordinates | `robots` | 1.36 | 2.02 | 2.61 | 2.72 | **2.83** | 2.46 | 2.43 |
| 500 robots, KinematicTree | `robotsKT` | 1.78 | 2.98 | 4.53 | 4.78 | **5.09** | 4.05 | 4.36 |
| PARTS, small | `partsSmall` | 1.57 | 2.56 | 3.65 | 3.79 | **3.95** | 3.23 | 3.19 |
| PARTS, large | `partsLarge` | 1.61 | 2.61 | 3.83 | 4.06 | **4.30** | 3.68 | 3.66 |
| belt drive, 480 elements | `beltDrive` | 1.47 | 2.09 | 2.61 | 2.64 | **2.66** | 2.46 | 2.32 |
| 18-piston engine, mesh size 0.01 | `engine` | 1.53 | 2.28 | 2.20 | 2.50 | **2.68** | 2.38 | 2.52 |
| 100000 particles | `particles` | 1.90 | 3.40 | 5.63 | 7.17 | 8.16 | 7.51 | **8.21** |

## Speedup by the size of the model

From which size the threads pay off: the speedup against 1 thread, the best of each size in bold.

mass-spring-dampers, fast module:

| masses | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0459 | 0.43 | 0.31 | 0.25 | 0.14 | 0.10 | 0.05 | 0.04 |
| 2 | 0.0575 | 0.54 | 0.41 | 0.25 | 0.18 | 0.13 | 0.06 | 0.05 |
| 5 | 0.088 | 0.54 | 0.50 | 0.38 | 0.24 | 0.20 | 0.14 | 0.10 |
| 10 | 0.141 | 0.68 | 0.67 | 0.65 | 0.34 | 0.20 | 0.21 | 0.12 |
| 20 | 0.254 | 0.84 | 0.89 | 0.74 | 0.44 | 0.34 | 0.24 | 0.18 |
| 50 | 0.597 | 0.92 | **1.28** | 1.25 | 0.75 | 0.64 | 0.59 | 0.51 |
| 100 | 1.19 | 1.08 | 1.38 | **1.73** | 1.01 | 1.01 | 0.81 | 0.65 |
| 200 | 2.28 | 1.18 | 1.56 | **1.72** | 1.37 | 1.29 | 1.08 | 0.94 |
| 500 | 5.67 | 1.24 | 1.78 | **2.22** | 1.75 | 1.60 | 1.58 | 1.43 |
| 1000 | 11.9 | 1.35 | 1.99 | **2.55** | 2.25 | 2.14 | 1.87 | 1.70 |
| 2000 | 27 | 1.41 | 2.13 | **2.86** | 2.75 | 2.66 | 2.35 | 2.25 |

robots, redundant coordinates, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0518 | 1.13 | 1.33 | **1.41** | 0.94 | 0.85 | 0.72 | 0.61 |
| 2 | 0.0996 | 1.15 | 1.52 | **1.73** | 1.20 | 1.15 | 0.86 | 0.84 |
| 5 | 0.244 | 1.17 | 1.61 | **2.00** | 1.62 | 1.49 | 1.19 | 1.08 |
| 10 | 0.488 | 1.21 | 1.70 | **2.11** | 1.80 | 1.77 | 1.49 | 1.37 |
| 20 | 1.05 | 1.32 | 1.90 | **2.39** | 2.22 | 2.15 | 1.75 | 1.72 |
| 50 | 2.67 | 1.33 | 1.93 | **2.47** | 2.43 | 2.42 | 2.01 | 2.02 |
| 100 | 5.6 | 1.36 | 2.00 | 2.54 | 2.62 | **2.66** | 2.22 | 2.27 |
| 200 | 11.5 | 1.38 | 2.03 | 2.60 | 2.73 | **2.80** | 2.39 | 2.41 |
| 500 | 29.6 | 1.36 | 2.02 | 2.61 | 2.72 | **2.83** | 2.46 | 2.43 |

robots, KinematicTree, fast module:

| robots | 1 thread | 2 | 4 | 8 | 12 | 16 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.0065 | 0.81 | 0.65 | 0.56 | 0.31 | 0.24 | 0.24 | 0.14 |
| 2 | 0.0113 | **1.10** | 1.00 | 0.84 | 0.62 | 0.42 | 0.39 | 0.24 |
| 5 | 0.0257 | 1.17 | 1.39 | **1.78** | 1.22 | 1.15 | 0.75 | 0.64 |
| 10 | 0.0496 | 1.46 | 1.97 | **2.14** | 1.58 | 1.57 | 1.16 | 0.98 |
| 20 | 0.0975 | 1.56 | 2.39 | **3.03** | 2.01 | 1.84 | 1.57 | 1.29 |
| 50 | 0.239 | 1.63 | 2.58 | **3.57** | 2.90 | 2.77 | 2.34 | 2.07 |
| 100 | 0.507 | 1.69 | 2.91 | **4.20** | 3.99 | 3.94 | 2.98 | 2.88 |
| 200 | 1.03 | 1.71 | 2.84 | **4.36** | 4.23 | 4.33 | 3.29 | 3.37 |
| 500 | 2.63 | 1.78 | 2.98 | 4.53 | 4.78 | **5.09** | 4.05 | 4.36 |
