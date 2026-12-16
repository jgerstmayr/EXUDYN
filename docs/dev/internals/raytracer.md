# The raytracer inside

The raytracer draws a view on the CPU, with shadows, soft shadows, sharp and blurred reflections, transparency with
refraction, emission and fog. What a user sets and what each setting costs is {ref}`sec-overview-basics-raytracing`,
{ref}`sec-raytracer-quality` and {ref}`sec-raytracer-materials`; the scopes it draws into its image are
[scope.md](scope.md). This page is how an image is computed, and why so.

## 1. The files

| file | what |
|---|---|
| `src/Graphics/Raytracing.h` | `RaytracingSettings` (the settings of one image, its arrays and scratch arrays), `RaytracingLight`, `RTCompactTriangle`, the class `Raytracer`; `RTfloat` is `float` |
| `src/Graphics/Raytracing.cpp` | `SoftwareRenderer` (one image), `ComputePixelColor` (one ray), the grid traversal, the shadows, the filter of the shadow map, lines, texts, scopes, `CopyVisSettings2RTS` |
| `src/Linalg/SearchTree.h` | `SearchTreeBase<RTfloat>`: the uniform grid, its cell counts (`ComputeSearchTreeBinCounts`) and the 3D-DDA of a line (`GetBinsCrossedByLineInit`, `...Update`) |
| `definitions/structureDefsVisualizationSettings.py` | `VSettingsRaytracer`, `VSettingsRaytracerAdvanced`, `VSettingsMaterial`, and `lightRadius` of the lights |

## 2. One image

`SoftwareRenderer(viewID, ...)` runs from the renderer thread or, for `RedrawAndGetImage(useRaytracer=True)`, from the
Python thread; one image at a time per `Raytracer` (section 6: one per render window, one for the Python thread).

1. **Settings**: `CopyVisSettings2RTS` copies and clamps the settings (section 7); the image has
   `A·W/f × A·H/f` pixels, W, H the window, A = `multiSampling`, f = `imageSizeFactor`.
2. **The scene in view coordinates**: all triangles (the 6-node triangles split, the textured ones as plain triangles
   with their texture in `triangleTextures`), spheres and lines of the visible systems are transformed by the modelview
   matrix; the camera looks along -z. Then the static overlay (status text, contour bar, ...) as triangles behind the
   dynamic ones and in front of them; a ray stops at such a triangle and takes its colour unshaded (`IsStaticTriangle`).
3. **The grid** over the bounding box of all of it (section 3), rebuilt for every image.
4. **The shadow map**, if a light casts soft shadows (section 5.2), at reduced resolution.
5. **The final pass**: one primary ray per pixel through `ComputePixelColor`, in tiles on the threads (section 6).
6. **Overlays** by rasterization into the image with its depths: lines and edges (`RasterizeLine`, in steps of at
   most one pixel, a line shorter than a pixel as its two end points), texts (`DrawString`), scopes and the buttons,
   sliders and labels (`DrawPixelGraphics`).
7. **Down-sampling** by A: the mean of A×A pixels, for A = 3 the kernel 1-2-1; the result is kept as `LastImage`,
   which the window shows as a texture (`RaytraceBackend`, `ViewWindow::PresentImage`), or stored for
   `RedrawAndGetImage`; the raytracer itself makes no OpenGL call.

## 3. The grid

A uniform grid in view coordinates. `ComputeSearchTreeBinCounts(n·searchTreeFactor, box)` distributes n cells
(n triangles and spheres) by the aspect of the box, each direction 2 to 500; the grid gets `2·sx × 2·sy × sz` cells,
about 4 cells per item, finer in the image plane. A triangle is entered in the cells its box covers that it really
intersects (`AddItemTriangle`), a sphere in those of its box; spheres have the item numbers after the triangles.

`BuildFlatSearchTree` then stores the cells as one index array `binItems` with offsets `binOffsets` (CSR) and the
triangles as `compactTriangles` (v0 and the two edges, 36 bytes), the input of the intersection test; the
`GLTriangle` (128 bytes) is read only to shade a hit (#3474).

`TraverseGrid(origin, direction, cutOff, visit, tStart)` walks the cells along the ray (3D-DDA) and calls `visit(item)` for
each item until it returns true. It is the one traversal of closest-hit and shadow rays:

- **Mailbox**: the last 32 items by index modulo 32; an item that lies in several cells is tested once per ray.
- **Cut-off**: it stops when the next cell begins beyond `cutOff` (the closest hit so far, or the distance of the
  light), with a relative margin of 1e-4 for the round-off of t.
- **Start**: a camera ray begins at the near plane (`tStart` from `minDistanceZ`), so that the cells before it are not
  visited: a camera next to a dense mesh before its near plane tests none of its triangles (#4225).
- The **triangle test** (`IntersectRayWithTriangleGeometry`, Moeller-Trumbore) gives t, u, v only; `ShadeTriangleHit`
  (interpolated normal and colour, material, side) and the texture follow only for a hit closer than the closest one
  (#3468). A texture of type mask cuts the hit out where its alpha is < 0.5. Spheres have a closed form
  (`IntersectRayWithSphere`, #2709).

## 4. One ray

`ComputePixelColor(origin, direction, ..., reflectionDepth, transparencyDepth, shadowMode, ..., weight)`:

- **Closest hit** within the frustum of OpenGL for a primary ray of the perspective view (#3000) and the clipping
  plane; no hit gives the background (the gradient for primary rays, `backgroundColorReflections` for others).
- **Shading**: ambient light times colour, plus the material's `emission`, plus per active light the diffuse term
  with attenuation and a Phong highlight (`specular`, `shininess`), each times the light that reaches the hit
  (section 5). A face seen from its back takes `backFaceColor` if its alpha > 0 (#3275).
- **Reflection**: with `reflectivity` > 0, up to `maxReflectionDepth`; with `roughness` > 0, for the faces seen
  directly, `reflectionSamples` rays over a cone of angular radius `roughness`, on the rotated spiral of section 5.1,
  averaged; a ray into the surface takes the mirror direction (#3473).
- **Refraction**: with alpha < 1, up to `maxTransparencyDepth`, by `ior`; total internal reflection gives the
  background. The colour is `(local·(1-r) + reflected·r)·alpha + refracted·(1-alpha)`, then fog by the distance.
- A reflected or refracted ray starts 1e-4 along its direction from the hit and `secondaryRayOffset`, 1e-5 of the
  scene size, off the surface on the side it leaves to: at a grazing angle the offset along the ray alone lies within
  the round-off of the hit, and the ray hit the same surface again (#4026).
- `weight` is the share of the ray in the pixel: the product of the reflectivities and of 1 - alpha passed, divided
  by the rays of a blurred reflection.

## 5. Shadows

### 5.1 The light that reaches a hit

Per light with `shadow > 0` the hit casts shadow rays from `hit + offset·direction`, the offset 0.001 of the scene
size (#3470). `ShadowTransmission` returns 0 at an opaque item and the product of (1 - alpha) of the transparent items
in between, each counted once, if transparency is rendered (`maxTransparencyDepth > 0`, #3471). It first tests the
opaque item that blocked the last shadow ray of this thread and light (`RTS.lastOccluder[thread][light]`, reset with
every image, #3474).

**Soft shadows**: a light with `lightRadius > 0` and `lightRadiusVariations` = N > 1 is a disk of N samples, for a
point light of radius `lightRadius`, for a directional light of angular radius `lightRadius` (#3472). Sample i lies on
a Fibonacci spiral, radius ∝ sqrt((i+0.5)/N), angle i times the golden angle plus a rotation `HashAngle(hit)` from the
bits of the hit point - deterministic and the same on every platform (#3475). Each sample weighs 1/N.

**Adaptive samples** (`adaptiveShadowSamples` = k, #3476): sample 0 (the innermost) and the k-1 outermost are traced
first; if all agree, the others take their value untraced, else they are traced. Penumbra details smaller than the
spacing of these samples are missed.

Soft shadows are computed for the faces seen directly only; a hit of a reflected or refracted ray casts one hard
shadow ray per light, and none (counts as lit) if its `weight` is below `minimumShadowWeight` (#3486).

### 5.2 The shadow map

Used if a light casts soft shadows (active, `shadow > 0`, `lightRadius > 0`), N > 1 and S·A > 1, S =
`shadowScalingFactor` (#3469):

1. **Shadow pass** at `W/(f·S) × H/(f·S)` pixels, independent of A: per pixel a primary ray with `shadowMode = 1`,
   which computes only the lit fraction per light (`ShadowValue`, 4 floats; 1 where the ray misses) and its depth.
2. **Smoothing**, `shadowSmoothingSteps` passes (`SmoothShadowValues`) in parallel rows from one array into the other,
   which are swapped (#3468): the 3x3 neighbours weighted by 1/(1+(dz/tol)²), tol = 0.002 of the scene size, so that
   shadow does not bleed across silhouettes; a pixel whose neighbourhood contains both 0 and 1 keeps its value (#3477).
3. **Final pass** with `shadowMode = 2`: `UpsampleShadow` takes the shadow at the pixel's own hit from the four nearest
   map values, bilinear times the same depth weight, plain bilinear if all four are of another depth (#3477).

### 5.3 Rays per image

P pixels, L shadowed lights, n_l the samples actually traced per light (N, or k where they agree), R the secondary
rays (per reflecting or transparent hit one ray plus one hard shadow ray per light, recursively):

| case | rays |
|---|---|
| no soft shadow | P·(1 + L) + R |
| shadow map (S·A > 1) | P/(S·A)²·(1 + Σ n_l) + P + R |
| per pixel (S = 0, or S = 1 with A = 1) | P·(1 + Σ n_l) + R |

## 6. Threads

`RaytracerParallelFor` starts `numberOfThreads` threads of the raytracer's own for each pass (0: the logical
processors, #3445), the calling thread being thread 0; they do not belong to the TaskManager of the solvers, so the
raytracer runs while a solver runs (#3438). The image is cut into `numberOfThreads × tilesPerThread` tiles, which
the threads take one after the other; `raytracerThreadIndex` (thread-local) selects the per-thread scratch arrays and
occluder cache, at most `maxNThreads` = 256. The shadow pass and the final pass run on tiles, the smoothing on blocks
of rows; an exception of a thread is passed on after all threads ended. The rasterized overlays and the down-sampling
run on the calling thread.

Two raytracers exist: the backend of a render window owns one (`RaytraceBackend`), and the global `raytracer` serves
the Python thread (`RedrawAndGetImage`, the images without a window), so that each is called from one thread only.
`SoftwareRenderer` is given the settings it reads - the snapshot of the render thread, or the live settings of the
main thread - and copies the view (`RenderState`) under the lock of the view, which the render thread holds while it
draws a frame.

## 7. The settings it reads

- `raytracer`: `maxReflectionDepth` (2), `maxTransparencyDepth` (2), `reflectionSamples` (8), `lightRadiusVariations`
  (1), `multiSampling` (1..4), `imageSizeFactor` (1..16), `numberOfThreads` (0), `globalFogDensity`,
  `globalFogColor`, `keepWindowActive`, `verbose`, `material0` ... `material9`.
- `raytracer.advanced`: `shadowScalingFactor` (3), `shadowSmoothingSteps` (3), `adaptiveShadowSamples` (6),
  `minimumShadowWeight` (0), `tilesPerThread` (12), `searchTreeFactor` (1), `zBiasLines`, `showText`,
  `backgroundColorReflections`, `backFaceColor`.
- `openGL.light0` ... `light3`: `enable`, `position` (4th component 0: directional), `diffuse`, `specular`, the
  attenuations, `shadow` (only > 0 counts), `lightRadius`, `useCameraFrame`; `openGL.lightModelAmbient`,
  `lineWidth`, `faceTransparencyGlobal`, `zMaxSceneFactor`, `showTextures`, `advanced.clippingPlaneColor`,
  `advanced.polygonOffset`; `general.backgroundColor`, `backgroundColorBottom`, `useGradientBackground`,
  `minSceneSize`; the view's camera (perspective, clipping plane, near and far plane) and scene flags.

## 8. Measurements

`python/PerformanceModels/raytracerShadowBenchmark.py` renders the scene of `raytracerNOGLFWtest.py` at 1200 x 1000:
the ten bodies on their circle (21172 triangles, grid 84 x 84 x 12), light0 at [8, -6, 10, 1] with `lightRadius =
0.5`, reflection and transparency depth 2, a chrome floor of reflectivity 0.12. It prints the best time and an MD5 of
the upper 90 % of each image (the version text changes); `--compare` checks a change for speed and an unchanged image,
`--reference` adds the mean absolute difference (0..255) to N = 240 traced per pixel. It is not a performance test,
the images differ between platforms. 16 cores / 32 logical processors, `numberOfThreads = 0`, the code as of #3477 and #3486:

| configuration | time [s] | difference to N = 240 |
|---|---:|---:|
| no shadow | 0.059 | - |
| hard shadow | 0.082-0.085 | 1.30 |
| N = 13, S = 3 (the test model) | 0.093-0.103 | 0.08 |
| N = 50, S = 3 | 0.118-0.120 | 0.06 |
| N = 13, per pixel (S = 0) | 0.211-0.216 | 0.26 |
| N = 13, S = 3, `lightRadius = 0` (no map, hard shadow) | 0.083 | - |

Blurred reflections (N = 13, S = 3; difference to 64 reflected rays): sharp 0.094 s (0.637); 4 rays 0.235 s, 8 rays
0.406-0.424 s (0.157), 16 rays 0.833 s - about 0.045 s per reflected ray with its shadow rays. With
`minimumShadowWeight = 0.2`: sharp 0.091 s, 8 rays 0.301 s (0.226).

## 9. Decisions

| decision | why |
|---|---|
| a uniform grid, no BVH | rebuilt per image in O(n); the triangle data of 2e4 triangles fits the cache; no user scene is known in which the grid is the limit; a BVH would also change the order of the tests, so equal-distance hits |
| flat grid and occluder cache kept | 2-5 % in the benchmark scene, bitwise the same image; more in scenes with many triangles and large umbras |
| rotated Fibonacci samples, adaptive probes | the fixed spiral gave bands and rings; the rotation gives noise, which the map smooths: half the error at the same N, N = 50 28 % faster |
| a depth-weighted map instead of box filters and nearest-neighbour upsampling | no shadow across silhouettes, no passes at full resolution |
| soft shadows on directly seen faces only | the reflection of a shadow is weighted by the reflectivity; cost does not grow with the depths |
| `minimumShadowWeight` default 0 | the same images; it saves 3 % for sharp, 29 % for blurred reflections at the price of their shadows |
| no probe rays for blurred reflections | measured: -10 % time but more error than 16 rays without probes; the rays that hit nothing are cheap anyway |
| no shadow maps by rasterization, no ray packets | a second renderer with its own bias artefacts; packets tie the code to a vector width |

The saw teeth at the shadow terminator of faceted bodies are the interpolated normals on flat triangles, at N = 1 as
well, not an effect of the map.

## 10. Tests

`raytracerNOGLFWtest.py` (checksum of the benchmark scene, soft shadows, reflections, transparency),
`raytracerGlossyReflectionTest.py` (#3473, #3486), `raytracerBackFaceTest.py`, `raytracerTransparentPlaneTest.py`
(the transparent plane at a grazing angle, #4026), `raytracerShortLinesTest.py` (polylines without gaps, also of
segments shorter than a pixel, #4091), `raytracerDuringSolveTest.py` (the own
threads while a solver runs), `rendererMaterialsTest.py`, `scopeTest.py`; the low-resolution images of
`python/testing/test_graphicsRegression.py` compare with reference PNGs within a tolerance (#2704).
