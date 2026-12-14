# The renderer refactoring: graphics data, GLFW client, renderer interface

The design of the refactoring of the graphics data, the GLFW client and the OpenGL renderer, which comes before and
independently of a new renderer. Its companion [modernRenderer.md](modernRenderer.md) designs the new renderer that
plugs into the interface built here. Sources (2026-12-13):

- `tmp/Renderer2.0/renderingModern.md` - the first evaluation (APIs, quality features, phases);
- `tmp/Renderer2.0/inventory.md` - the inventory of today's code: every class, static, thread access and Python entry
  point, with file:line; the tables of section 5 below are built on it;
- `tmp/Renderer2.0/sokolTest/README.md` - the measured prototype of sokol_gfx with GLFW (GL and D3D11, several windows,
  threads, read-back, picking, performance).

| part | state | plan |
|---|---|---|
| sections 1-7 | design, agreed by the maintainer (2026-12-14) | group RG27 of the plan 1.15: the steps of section 6 are RG27.1-RG27.10 |
| step 1 of section 6 | built: the image test `python/testing/test_rendererImages.py` in a hidden window (`exudyn.special.userInterface.hiddenRenderWindow`), the bugs #4169-#4171, the dead code | RG27.1 closed |
| step 2 of section 6 | built: `GLTextArena`, the split cache in `GraphicsData` (made by the first renderer that draws a build, with the edges it asks for - not at the end of the build, so that `GetGraphicsData` does not pay for a split it does not use), `graphicsData` (building) and `graphicsDataShown` of `VisualizationSystem` with `GraphicsData::Swap` and the lock-free read guard `GraphicsDataListReadGuard` (a counter of readers, -1 while swapping; nested guards allowed) | RG27.2 closed |
| step 3 of section 6 | built: `GraphicsMesh` (immutable, a process-unique `meshID`, counted), `BodyGraphicsData` as the handle `shared_ptr<const GraphicsMesh>` of the item (the generated member type unchanged, so no change in `definitions/`), `GLInstance` for the plain triangles of the bodies of the table in 3.1, the flattening and the ordered visitor of 3.3, display lists per mesh in the legacy renderer (3.6), `exudyn.special.renderer.useMeshInstances` with the counts `numberOfMeshes` and `numberOfMeshDisplayLists`, the performance model `perfGraphicsRigidBodies.py`; no `MeshStore` - the meshes are owned by their handles and instances, the display-list cache expires by `weak_ptr` | RG27.3 closed |
| step 4 of section 6 | built: `RendererService` (the former static `GlfwRenderer` as one object, `rendererService`), `GlfwPlatform` (glfwInit/Terminate with the activation policy of macOS, the event pump with the X error handler, the render thread, the single-thread rule of macOS), `ViewWindow` per view (window, RenderState link, content scaling, icon bar state, scope mouse state) in a `ViewWindowList`, the GLFW callbacks find their view by the window user pointer and call the `On*` members of its renderer; the per-frame scratch arrays and the window geometry helpers are members; `rendererActive` and `stopRenderer` atomic - no visible change, the same images, 4.1 says what stayed for the later steps | RG27.4 closed |
| step 5 of section 6 | built: `InputController` with the key table of `GlfwClientInput.cpp` (one row per binding: key, required and ignored modifiers, repeat, scope, action; `keyBindingsEmitter.py` compares the rows with the documented bindings), `ViewInput` per `ViewWindow` (mouse mode, drag start, stored rotation, last click, joystick values), `SelectionState` in the service (highlight and status message); the key, mouse and joystick code in `GlfwClientInput.cpp` - no visible change, the same images, 4.2 says what stayed | RG27.5 closed |
| step 6 of section 6 | built: `OverlayGraphics` (`OverlayGraphics.h`: rectangles, lines, texts and images of the `TextureStore` in pixels of the window) replaces `ScopePlot::Graphics` for the scopes and the controls and holds the icon bar, which `IconBarBuild` lays out from the same code as before; one `DrawOverlay` of the service draws the three in the pixel projection; `OverlayBuilder` (`OverlayBuilder.h/.cpp`, a namespace) holds the static overlay (`GetGraphicsDataStatic`, `AddRuler`, `ItemColorBarData`) and `SensorTraceLines`, moved out of `Raytracing.cpp` unchanged - no visible change, the same images, 4.3 says what stayed | RG27.6 closed |
| step 7 of section 6 | built: the interface `RenderBackend` (`RenderBackend.h`: `Initialize`, `RenderView`, `Shutdown`), `LegacyGLBackend` (`LegacyGLBackend.cpp`: the scene, the static overlay, the fonts, the display lists, the scene textures, the selection buffer and `DrawOverlay`, moved out of `RendererService` with their members and not rewritten), `RaytraceBackend` (`RaytraceBackend.cpp`: the raytracer's frame shown by `ViewWindow::PresentImage`, a texture per view refilled with `glTexSubImage2D`), the raytracer without GL and GLFW calls (`LastImage`, `keepWindowAlive`); `Render` chooses the backend by `camera.useRaytracer` - no visible change, the same images, 4.4 says what stayed | RG27.7 closed |
| step 8 of section 6 | built: the settings snapshot of the service (`SnapshotSettings` before every pass of the loop, `ChangeSettings` and `ChangeViewSettings` for the writes of the renderer), the builds and the raytracer take the settings they read, `std::recursive_mutex` per view (`GetRenderStateMutex`) held for a frame, a zoom, an input action and by the Python thread for the state functions, the flags of `PostProcessData` atomic, a `Raytracer` per `RaytraceBackend` and the global one for the Python thread, no `exit()`, the user-function handshake by a condition variable (#4208: one build per frame) - no visible change, the same images, 4.5 says what stayed | RG27.8 closed |
| step 9 of section 6 | built: the plain cylinders, the smooth cones and the cubes of the primitives as instances of shared unit meshes (`EXUvis::UnitCylinderMesh`, `UnitConeMesh`, `UnitCubeMesh` in `VisualizationPrimitives.cpp`, built once per process by the tessellation itself), `GLInstance` with a scale and a color, `glScalef` and the color of the instance in the legacy drawing; the measurement: a frame of 2000 bodies with nodes, markers, joints and loads 117 → 66 ms, the build unchanged; the images identical | RG27.9 closed |
| step 10 of section 6 | built: `useMeshInstances` removed, the debug comments and stale notes of the files read once more, `docs/dev/internals/renderer.md` from sections 2-5 and 7 of this note, which are replaced by section 2 | RG27.10 closed, the group closed |
| section 8 | decisions and open questions | - |

**Principle.** Every step leaves the visible behaviour unchanged: the same images, the same Python API, the same
`GetGraphicsData` output, the same settings. The legacy OpenGL 1.x renderer stays the renderer of this group; it gets
faster where the data allows it (retained meshes), not new features.

---

## 1. What the refactoring is for

1. **Retained meshes for bodies.** Today every update flushes the graphics data and rebuilds it
   (`VisualizationSystem.cpp:313`); a rigid body copies its `BodyGraphicsData` and transforms every vertex and normal on
   the CPU (`AppendMovedTriangles`, `VisualizationPrimitives.cpp:557-575`), a ground body copies its static geometry
   again. After the refactoring a body emits an **instance** - a reference to its mesh and a transformation. The legacy
   renderer draws a mesh as a **display list** with `glMultMatrixf`, the new renderer as a GPU buffer; nothing is copied
   per update.
2. **No global renderer state.** `GlfwRenderer` is a class of static members only (33 static data members, about 140
   static functions, one instance `glfwRenderer`); one mouse state machine serves all views. It becomes objects: one
   renderer service, one object per view.
3. **One interface for the renderers.** OpenGL and the CPU raytracer are called from different places today, and the
   raytracer pushes its image into the window itself (`DrawImageRGBA`). A `RenderBackend` interface takes the legacy
   OpenGL code, the raytracer and later the modern renderer.
4. **Thread safety that holds by construction.** The render thread reads the graphics data without the lock, writes into
   `visualizationSettings` and `RenderState` while Python reads and writes them, and shares one global raytracer with the
   Python thread (inventory section 7). The refactoring gives each shared structure one owner and one access rule.
5. **The bugs found by the inventory** (section 6, step 1).

Not part of this group: shaders, a new GL context type, sokol, new visual features - all in
[modernRenderer.md](modernRenderer.md).

**Limits.** The work stays in C++. Exceptions, named early:
- the generated visualization items: the member type of `graphicsData` (section 3.2) - a change in
  `definitions/` and the item generator, invisible in Python;
- `exudyn.special.renderer.useMeshInstances` (an experimental switch for the transition, section 6), removed at the
  end of the group (step 10).
No user-visible setting, function or output changes.

---

## 2. The structure as built

What the group built - the graphics data with its meshes, instances and unit meshes, the service, the platform and the
views, the input, the overlays, the two backends, the rules of the threads, the tests and the measurements - is
described in [docs/dev/internals/renderer.md](../internals/renderer.md), the page that is maintained; the sections of
the design that it replaced (the structure, the graphics data, the GLFW client, the structure table) are in the history
of this file.

---

## 6. Steps (group RG27: step k is RG27.k)

Each step: no visible change, the full suite, the graphics fingerprints and the image tests of step 1 unchanged.

| step | content | effort |
|---|---|---|
| 1 | **Safety net and the bugs of the inventory.** (a) An image test of the legacy OpenGL renderer: a hidden GLFW window (`GLFW_VISIBLE` false), a set of models rendered at a fixed size, compared with stored images by the tolerant metric of `graphicsRegression.py`; runs only where a GL context can be created (skipped on CI without GPU). (b) The bugs found while reading: `CloseViewWindow` stops the whole renderer (#4169); the always-true multisampling condition and `glEnable(GL_MULTISAMPLE)` before the context is current (#4170); `DeleteFonts` after `glfwTerminate`, sphere lists never deleted (#4171); dead code (`BitmapFont::DrawString`, `fontScale`, `hMatrix4f`, `detachGLFWthread`, debug globals of the raytracer). | M |
| 2 | **Graphics data.** Character arena for texts; split cache for triangles6 and lines3; double buffer with read guard (3.4). Measure the build time of the performance models before and after. | M |
| 3 | **Meshes and instances.** `GraphicsMesh`, `MeshStore`, the item member as `shared_ptr` (definitions), `GLInstance`, `AddBodyGraphicsDataInstance` for the bodies of the table in 3.1, `Flatten` for `GetGraphicsData`, the raytracer and the special cases; display lists per mesh in the legacy renderer (3.6). `exudyn.special.renderer.useMeshInstances` (default True; False draws everything flattened, to compare) for the duration of the group. A performance model with 1000 rigid bodies. | L |
| 4 | **`RendererService` and `ViewWindow`.** The static class becomes objects (4.1), mechanically; callbacks with the window user pointer; `GlfwPlatform` holds GLFW, the thread, the macOS rules. | L |
| 5 | **Input per view.** `InputController`, the key table (4.2), `ViewInput` per view, `SelectionState`. | M |
| 6 | **Overlays.** `OverlayBuilder` and `OverlayGraphics` for all overlays including the icon bar (4.3). | M |
| 7 | **`RenderBackend`.** `LegacyGLBackend` and `RaytraceBackend` behind the interface (4.4); `PresentImage` per view; the raytracer without GL calls. | M |
| 8 | **Threads.** Settings snapshot and change requests, `RenderState` lock, atomics, raytracer per backend, no `exit()` (4.5). | M |
| 9 | **Unit meshes for the small shapes** (optional, by measurement): cylinders, cones, spheres, cubes of nodes, markers, joints and loads as instances of shared unit meshes with a scaling transformation, instead of tessellating them in every update. | M |
| 10 | Cleanup review; `useMeshInstances` removed; internals page `docs/dev/internals/renderer.md` from sections 2-4 of this note. | S |

Steps 2 and 3 are the data change that the maintainer named as the first work (2026-12-13); steps 4-8 are the client.
Steps 1-3 do not depend on the decision for the modern renderer.

---

## 8. Decisions

Agreed by the maintainer (2026-12-14): the item member as `shared_ptr<const GraphicsMesh>` (3.2); the legacy image test
of step 1 with a hidden window, run locally and skipped where no GL context can be created; the group as proposed in
section 6 (RG27), with #4169-#4171 in step 1; `exudyn.special.renderer.useMeshInstances` as the temporary switch of
step 3, so that one build compares both paths.
