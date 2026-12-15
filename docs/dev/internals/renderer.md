# The renderer inside

The render window of Exudyn is a GLFW client in C++ that draws the graphics data of the systems with the modern
renderer (sokol_gfx, section 12), the OpenGL 1.x renderer (its fallback) or the raytracer, takes the keys and the
mouse, and shows the overlays - the status text, the icon bar, the scopes and the controls. What a user sees and sets
is {ref}`sec-graphics-rendererwindow` and the visualization settings; the raytracer is [raytracer.md](raytracer.md),
the scopes are [scope.md](scope.md). This page is how the graphics data is built and shared, how the client is put
together, and which thread may touch what. The design of the modern renderer and its remaining steps (Direct3D 11,
Metal) are `docs/dev/design/modernRenderer.md`.

## 1. The files

| file | what |
|---|---|
| `src/Graphics/GraphicsData.h` | the primitives (`GLLine`, `GLLine3`, `GLSphere`, `GLCircleXY`, `GLText`, `GLTriangle`, `GLTexturedTriangle`, `GLTriangle6`), the character arena `GLTextArena`, the immutable `GraphicsMesh`, `GLInstance`, `GraphicsData` with its lock, swap and read guard (`GraphicsDataListReadGuard`) |
| `src/Graphics/VisualizationPrimitives.h/.cpp` | `EXUvis`: the drawing primitives the items call (cylinders, cones, cubes, spheres, arrows, bases, texts), the body graphics (`AddBodyGraphicsData`, `AddBodyGraphicsDataInstance`, the colored and mapped variants), the unit meshes of the small shapes, the flattening `FlattenInstancesIfNeeded`, the ordered visitor `ForEachTriangleInOrder`, the split of the curved primitives `SplitCurvedIfChanged` |
| `src/Graphics/VisualizationSystem.h/.cpp` | one per `MainSystem`: the visualization items, the two `GraphicsData` (building, shown), `UpdateGraphicsData`, the contour colors, the graphics user functions |
| `src/Graphics/VisualizationSystemContainer.h/.cpp`, `VisualizationSystemContainerBase.h` | the container of the systems: the settings, the `RenderState` of each view (the camera) with its lock, `BodyGraphicsData` (the handle of a mesh) and its Python conversion, the materials, the controls, the image requests |
| `src/Graphics/PostProcessData.h/.cpp` | the flags and counters between the solver and the renderer (atomic), the user-function handshake, `SystemAccessGuard` |
| `src/Graphics/GlfwClient.h`, `GlfwClient.cpp` | `RendererService` (the one renderer object, `rendererService`), `GlfwPlatform`, `ViewWindow` and `ViewWindowList`, `RendererThread`, the frame (`Render`), the zooms, the image read-back and saving, the window geometry |
| `src/Graphics/GlfwClientInput.cpp` | `InputController` with the key table, the key, mouse and joystick callbacks and the `Key*` actions |
| `src/Graphics/GlfwClientExtended.cpp` | the icon bar (its state, layout, mouse and build into the overlay), the mouse of the controls and the scopes, the settings dialogs queued to Python |
| `src/Graphics/GlfwClientBase.h` | `ViewInput` (the mouse state of a view), `SelectionState` |
| `src/Graphics/RenderBackend.h` | the interface `RenderBackend`: `Initialize`, `RenderView`, `Shutdown` |
| `src/Graphics/LegacyGLBackend.cpp` | `LegacyGLBackend` (declared in `GlfwClient.h`): the OpenGL 1.x drawing of the scene and the static overlay, the shadows, the fonts, the display lists of spheres and meshes, the scene textures, the selection buffer, `DrawOverlay` |
| `src/Graphics/RaytraceBackend.cpp` | `RaytraceBackend`: its `Raytracer`, the image shown through `ViewWindow::PresentImage` |
| `src/Graphics/OverlayGraphics.h`, `OverlayBuilder.h/.cpp` | `OverlayGraphics` (rectangles, lines, texts, images in pixels of the window); the namespace `OverlayBuilder`: the static overlay in modelview coordinates (`GetGraphicsDataStatic`, `AddRuler`, `ItemColorBarData`), `SensorTraceLines` |
| `src/Graphics/ScopePlot.h/.cpp`, `RendererControls.h/.cpp`, `IconBar.cpp` | the scopes, the controls and the icons, built on the CPU |
| `src/Graphics/TextureStore.h`, `GlfwClientText.h`, `GlfwClientBitmapText.h`, `characterBitmap.cpp` | the process-wide textures with versions; the bitmap font |
| `src/Main/rendererPythonInterface.cpp` | the queues from the render thread to the Python main thread (dialogs, executable strings, key press user function) |
| `src/Main/MainSystemContainer.cpp` | `MainRenderer`, the Python side `SC.renderer`: start, stop, the state functions, `RedrawAndGetImage`, `GetGraphicsData`, the zooms without a window |
| `src/Main/Experimental.h` | `exudyn.special.renderer`: the counts `numberOfMeshes`, `numberOfMeshDisplayLists` and `numberOfModernMeshes` that tests read; `hasModernRenderer`, `useModern`, `ModernRendererSelfTest`, `SelectAt` |
| `src/Graphics/ModernGL.h/.cpp`, `ModernBackend.h/.cpp`, `SokolImpl.cpp`, `ModernSelfTest.cpp`, `include/sokol/` | the modern renderer (section 12), compiled with `EXUDYN_MODERN_RENDERER` (the default build on Windows and Linux); `useModern = False` at `Start()` brings back the OpenGL 1.x renderer |

## 2. The structure

```
SystemContainer
  VisualizationSystemContainer                settings, the RenderState of each view with its lock, materials, controls, scopes
    VisualizationSystem  (one per MainSystem)
      GraphicsData  shown / building          double buffer (3.4)
        primitive arrays                      lines, lines3, spheres, circles, texts, triangles, triangles6, textured
        instances                             mesh, position, rotation, scale, color, itemID (3.1)
        split cache, instance triangles       made by the first reader that needs them (3.3, 3.5)
      the items hold BodyGraphicsData         the handle shared_ptr<const GraphicsMesh> of their graphics (3.2)

RendererService  (one object)
  GlfwPlatform          glfwInit/Terminate, the event pump, the render thread, the single-thread rule of macOS
  ViewWindow[4]         per view: the GLFW window, the link to its RenderState, ViewInput, the icon bar state,
                        the scope mouse state, the content scale, the texture of a presented image
  InputController       the key table; the callbacks find their view by the window user pointer
  SelectionState        the highlighted item and the status message (process-wide, as the settings are)
  settingsSnapshot      the copy of the visualization settings a pass of the loop reads (8)
  LegacyGLBackend, RaytraceBackend     chosen per view by camera.useRaytracer
```

## 3. The graphics data

### 3.1 Instances

A `GLInstance` is a body drawn by a reference to its mesh: `itemID`, the `shared_ptr<const GraphicsMesh>` (which keeps
the mesh alive while a frame draws it), `position`, `rotation` and `applyRotation` (false for a translation only, as a
mass point), `scale` and `color` with `applyScale` and `applyColor` (the small shapes below), `trianglesBefore` (the
plain triangles added before the instance: the order of the items) and `flattenedOffset` (where its triangles start
in `instanceTriangles`, once flattened). An instance covers the plain triangles of the mesh, the large part of every
body; the lines, spheres, circles, texts, 6-node triangles and textured triangles of a body are copied and
transformed by `AddBodyGraphicsDataInstance` as before (few, and drawn by other code paths). A mesh built by a
`graphicsDataUserFunction` is `transient` and is copied, not instanced: it changes every update. The contour colors
of rigid bodies (`contour.rigidBodiesColored`) take the copying path `AddBodyGraphicsDataColored`, as they depend on
the state; `ObjectUserBody` maps every point through its position function and copies.

| drawing | how |
|---|---|
| `ObjectRigidBody`, `RigidBody2D`, `MassPoint`, `MassPoint2D`, `Mass1D`, `RotationalMass1D`, `ObjectGround`, each link of `ObjectKinematicTree` | one `GLInstance` per body or link (`AddBodyGraphicsDataInstance`) |
| the plain cylinders, smooth cones and cubes of the primitives (`EXUvis::DrawCylinder`, `DrawCone`, `DrawOrthoCube`: nodes, markers, joints, loads, arrows, bases) | one `GLInstance` of a unit mesh shared by the process, with the scale (radius, radius, length), the rotation that takes the z axis into the axis of the shape, and the color |
| flexible bodies, beams, shells, solids, FFRF, sensors, connectors, contact, all other primitives | the primitive arrays, as before |

**The unit meshes** (`UnitCylinderMesh(nTiles)`, `UnitConeMesh(nTiles)`, `UnitCubeMesh()` in
`VisualizationPrimitives.cpp`, under a mutex): a cylinder or cone of unit radius and length along z per tile count and
the unit cube, built once per process by the tessellation itself into a temporary `GraphicsData`, not counted in
`numberOfMeshes`; the mesh is `uniformColor` - its triangles carry no color of their own, every instance gives its
color. They give the same triangles as the direct tessellation to round-off. A cylinder with an inner radius, a
changing radius or a part of the circumference, a flat-shaded cone and the edges of a cube stay with the
tessellation. The shapes become instances only in a `GraphicsData` that `acceptsInstances` - the two of a
`VisualizationSystem`, whose readers know `glInstances`; the overlays of the OpenGL client and of the raytracer and
the temporary data are read as triangles only and get the tessellation.

### 3.2 Meshes

- `GraphicsMesh` holds the eight primitive arrays in body coordinates and is **immutable**: built once when Python
  writes `graphicsData` of an item (`PyWriteBodyGraphicsDataList`) and never changed afterwards; a new `graphicsData`
  builds a new mesh. `PyGetBodyGraphicsDataList` reads it back unchanged.
- The visualization item holds `BodyGraphicsData`, the handle `std::shared_ptr<const GraphicsMesh>` (never null: the
  bodies without graphics share one empty mesh) with `BeginBuild`/`FinishBuild` for the Python writer and `Mesh()`
  for the readers. The instance holds another pointer, so a `ModifyObject` from Python while the render thread draws
  the old frame is safe: the old mesh lives until the last instance that refers to it is dropped - the build releases
  the instances of the frame before right after the swap, so a replaced mesh dies with the next build.
- Each mesh carries a process-unique `meshID` (a counter): the OpenGL backend keys its display lists by it and drops
  the entries whose mesh has died (a `weak_ptr` per entry, checked at the start of every frame). There is no mesh
  store: the handles and the instances own the meshes; `GraphicsMesh::numberOfMeshes` counts them for the tests.

### 3.3 Flattening: one function for everything that needs global triangles

`EXUvis::FlattenInstancesIfNeeded(graphicsData)` writes the instances as global triangles into
`graphicsData.instanceTriangles`, once per build and only when a reader needs them (under the data lock, like the
split cache), so that a frame drawn from display lists never pays for it. `MovedTriangle(triangle, instance)` scales
the points, transforms the normals by the inverse scale and normalizes them, rotates, moves and writes the color of
the instance. It is used by the raytracer and by the OpenGL backend where a display list does not fit: shadow volumes
(a light with `shadow > 0`), transparency (`facesTransparent`) and depth sorting, `GL_SELECT` picking, a highlighted
item, clipping planes, the drawn normals.

`SC.renderer.GetGraphicsData()` does not flatten: `EXUvis::ForEachTriangleInOrder` visits the plain triangles and the
instances, moved on the fly, in the order of the items (`trianglesBefore`), so that the output is that of the copying
build (the graphics fingerprints of `python/testing/graphicsReferences` are its contract). `ComputeMaxScene`
transforms every point of the instanced meshes: the same box as before (a transformed bounding box would be larger
and move the view).

### 3.4 The double buffer and the read guard

`VisualizationSystem` holds two `GraphicsData`: `graphicsData` (building, written by `UpdateGraphicsData`) and
`graphicsDataShown` (read by the renderers, `GetGraphicsData` and `ComputeMaxScene`, linked into the list of the
container). The builder fills the building one without holding the readers up and swaps the two at the end
(`GraphicsData::Swap`). Readers hold a `GraphicsDataListReadGuard` for the whole frame: a lock-free counter of
readers, -1 while the swap runs, nested guards allowed, so the swap waits for a frame to end and a frame never sees a
half-built graphics data - also when Python rebuilds through `RedrawAndGetImage(useRaytracer=True)` or
`GetGraphicsData` while a window runs. The split cache and the flattening are made under `LockData` by the first
reader that needs them, as a renderer that re-splits is also a writer of the shown data.

### 3.5 Texts and the split cache

- `GLText::textOffset` is an offset into the character arena of the `GraphicsData` (`GLTextArena`, a `std::vector<char>`
  cleared with the arrays): no allocation per text and update.
- The 6-node triangles and the quadratic lines are split into flat ones by the first renderer that draws a build
  (`EXUvis::SplitCurvedIfChanged`), with the `openGL.advanced` tiling settings it used and the curved edges asked for
  (`showFaceEdges`, `showMeshEdges`); a renderer re-splits only if these changed since. Not at the end of the build:
  `GetGraphicsData` refines uniformly and would pay for a split it does not use.

## 4. The service, the platform and the views

- `RendererService` is the one renderer object (`rendererService`); the free functions that Python calls
  (`PyStartOpenGLRenderer`, ...) call its members. Its members keep their `viewID` arguments: the views are drawn one
  after the other, and the per-frame scratch arrays (the traces, the sphere shadow triangles, the overlay graphics)
  are members of the service.
- `GlfwPlatform` holds `multiThreaded` (the macOS rule in `SetMultiThreaded`: single-threaded there and with
  `general.useMultiThreadedRendering=False`), `error`, the `RendererThread`, `Init` (the error callback, `glfwInit`,
  the activation policy of macOS), `Terminate` (the Cocoa event pass, `glfwTerminate`, the policy back), `PollEvents`
  and `WaitEventsTimeout` with the X error handler of Linux. A failed `glfwInit` or window sets `platform.error` (1,
  2) and returns; `StartRenderer`, which waits for `rendererActive` or the error, raises the Exudyn error in the Python
  thread - the render thread never ends the process.
- `ViewWindow` (one per view, in the checked array `ViewWindowList`) knows its `viewID` and its renderer, sets itself
  as the user pointer of its window, and holds the content scaling, the icon bar state, the scope mouse state, the
  `ViewInput` and the texture of a presented image. The GLFW callbacks are static trampolines of one line
  (`key_callback` -> `ViewWindow::Of(window).Service().OnKey(...)`); `window_refresh_callback` -> `Render`.
- The window geometry of a view is recorded when its window closes and applied when it opens again; the hidden
  windows of `exudyn.special.userInterface.hiddenRenderWindow` draw and are read back without appearing.

## 5. Input

- The key table is a `std::vector<KeyBinding>` built by the constructor of `InputController`, one row per binding: the
  GLFW key, the modifiers the binding needs, the modifiers it ignores (CONTROL where it makes the step small), whether
  it repeats while the key is held, its scope (`Regular`: unless `interactive.ignoreKeys`; `View`: also only unless
  `window.lockModelView`) and its action, a lambda that calls a `Key*` member of `RendererService` with the `KeyEvent`
  (view, state, const settings view, key, modifiers). `OnKey` handles ESCAPE, Q and F2 before the table, as they act
  with `ignoreKeys` as well, queues the key press user function and then lets every matching row act.
- The help text of the keys stays in `python/exudyn/misc/keyBindings.py` (Python prose for the help dialog and the
  manual); `tools/generators/keyBindingsEmitter.py` reads the rows of the C++ table and reports what one of the two
  has and the other has not.
- `ViewInput` is the mouse state of a view: the buttons, the mode, the drag start, the stored center point and
  rotation, the last click of the double click, the mouse coordinates and the joystick values; a drag in one view
  does not change the mode of another. The joystick acts on the view with the focus. `SelectionState` (the service)
  holds the highlighted item and the status message, process-wide as the settings `interactive.highlight*` are.
- The mouse of the icon bar, the controls and the scopes is in `GlfwClientExtended.cpp`.

## 6. Overlays

- `OverlayGraphics` holds rectangles, lines, texts and images of the `TextureStore` in pixels of the window. The
  scopes (`ScopePlot::BuildScopes`), the controls (`RendererControls::BuildControls`) and the icon bar
  (`RendererService::IconBarBuild`, after `DrawIconBar` has updated the state and the animation of the bar) build
  into the one scratch `overlayGraphics` of the service, each at its place of the frame (`Render`: before or after
  `SaveImage` by `controls.showInImages` and `iconBar.showInImages`); the backend's `DrawOverlay` draws it in the pixel
  projection, the lines of one width in one `glBegin`, smoothed for the scopes only. The raytracer takes the same
  `OverlayGraphics` (`Raytracer::DrawPixelGraphics`) and leaves the images out, so it does not draw the icon bar.
- The static overlay - the status texts, the coordinate system with its shaded arrows, the world basis, the bounding
  box, the ruler, the color bar - is a `GraphicsData` in the modelview coordinates of the orthographic frame
  (`OverlayBuilder::GetGraphicsDataStatic`), the sensor traces are scene lines (`SensorTraceLines`): both have 3D
  content that pixel primitives cannot carry, and both renderers draw them.

## 7. The backends

`RenderBackend` is `Initialize(viewID)` (the resources in the context the views share), `RenderView(viewID, width,
height)` (the scene with its static overlay into the current context), `Shutdown()`, and with defaults that do
nothing `DrawOverlay` (the pixel overlays), `SelectItem` (the item under the mouse) and `BeginImage`/`EndImage` (a
frame into an offscreen target). `Render` of the service takes the raytracer for a view with `camera.useRaytracer`,
else the realtime backend of the process (`RealtimeBackend()`: the modern renderer if it is active, else
`LegacyGLBackend`), switches the refresh callback off around `RenderView` (a second `Render` from the polled events
would wait on the semaphore of the first), then draws the pixel overlays through `OverlayBackend(viewID)` (the
OpenGL backend for a raytraced view), saves the image and swaps the buffers. The selection by the mouse asks the
realtime backend (`SelectItem`: the selection buffer of the OpenGL renderer, the ID target of the modern one), for
every view, also a raytraced one (the geometry is the same); the read-back of a frame for `SaveImage` and
`RedrawAndGetImage` (`SaveSceneToFile`) takes the offscreen image of the modern renderer where it draws the view,
else the back buffer after the overlays.

**`LegacyGLBackend`** reads the views, the settings, the container and the selection of the service by reference
members. Its drawing of the instances:

- `MeshListsOf` compiles two display lists per mesh (the faces with their colors and normals - none for a
  `uniformColor` mesh - and the edges with the edge flags) the first time it draws the mesh, in the GL context shared
  by the views, and keeps them in `meshDisplayLists`, keyed by `meshID` with a `weak_ptr` to the mesh;
  `PurgeMeshDisplayLists` at the start of every frame deletes the lists of the meshes that died, `DeleteGLlists` all
  of them when the renderer stops. `exudyn.special.renderer.numberOfMeshDisplayLists` counts them.
- `DrawInstances`: `glPushMatrix`, `glMultMatrixf` with the rotation and position (or `glTranslatef`), `glScalef` and
  the color of the instance if it has them (`GL_NORMALIZE` is on, so the normals follow), `glCallList`, `glPopMatrix`.
- The selection highlight, transparency, depth sorting, shadows, clipping, the drawn normals and `GL_SELECT` take the
  flattened path of 3.3 for all instances of the system. The fast path covers the common case: opaque bodies without
  shadows.

**`RaytraceBackend`** owns a `Raytracer` and shows `Raytracer::LastImage` with `ViewWindow::PresentImage`: a texture
per view, made at the first frame and when the size changes, refilled with `glTexSubImage2D` else. The raytracer
makes no GL or GLFW call; the events of a window during a long frame are polled by the `keepWindowAlive` callback the
backend sets (`raytracer.keepWindowActive` decides). The global `raytracer` serves the Python thread
(`RedrawAndGetImage(useRaytracer=True)` without a window).

## 8. Threads and the shared data

The render thread draws on Windows and Linux; on macOS and with `general.useMultiThreadedRendering=False` the Python
thread draws in `DoIdleTasks` and the solver's idle calls. The Python thread builds the graphics data in both modes
(`UpdateGraphicsData` from the solver or from `RedrawAndGetImage`). Who may touch what:

| shared data | rule |
|---|---|
| graphics data | the double buffer and the read guard of 3.4 |
| the visualization settings read by the render thread | `RendererService::settingsSnapshot`, copied from the container under `settingsMutex` by `SnapshotSettings` at the start and at the start of every pass of the loop (`DoRendererTasks`); `visSettings` of the service is a const pointer to it, and the build of the pass, the overlay builder, the scopes and the raytracer take the settings they read as a parameter (the builds of the Python thread without a window read the live ones) |
| the visualization settings written by the render thread | `ChangeSettings` and `ChangeViewSettings`: a function applied to the container's settings and to the snapshot under the lock - the key and icon toggles (`KeyToggleShow` by a pointer to the member), the update interval, the image counter, the offset of the controls, the window geometry, the normalized clipping plane, the multi-threaded flag of macOS, the camera position of a camera-centric perspective view, which `ComputeZoomAll` and `ComputeZoomToItem` give back to their caller |
| the settings written by Python | the generated property setters take no lock; the snapshot makes a torn read affect one frame at most |
| `RenderState` of a view | a `std::recursive_mutex` per view (`GetRenderStateMutex` of the base, `LockState` of the service): the render thread holds it for a frame (a raytraced frame for its duration), a zoom, the auto rotation and each input callback; the Python thread in `GetState`, `SetState`, `SetModelView`, `EnableView`, `DisableView` and the zoom functions without a window; the main-thread raytracer while it copies the view. Recursive, as a frame is drawn from inside an action and the Python functions nest |
| `rendererActive`, `stopRenderer`, the flags and counters of `PostProcessData` | `std::atomic` |
| the raytracer | one per `RaytraceBackend`, the global one for the Python thread |
| the graphics user functions | drawn by the Python thread: the render thread sets `requestUserFunctionDrawing` and waits on the condition variable `userFunctionDrawingDone` of `PostProcessData` (`wait_for` with 500 ms and the predicate on the request); `FinishUserFunctionDrawing` of the main thread clears the request under the mutex and notifies, also on an error of the user function - one build per frame |
| the dialogs, executable strings and the key press user function | queued to the Python main thread by `rendererPythonInterface.cpp`, served in `DoIdleTasks` |
| `TextureStore` | process-wide, versioned; the backend holds the GPU copies keyed by the versions |

## 9. Tests

- `python/testing/test_rendererImages.py`: the images of the OpenGL renderer in a hidden window from a child process,
  compared with the references `graphicsReferences/openGL_*.png` by the tolerant metric of `graphicsRegression.py`;
  the variants (no faces, transparent faces, a shadow, multisampling), the window of a second view closed while the
  renderer runs, a restart in one process, the graphics of a body modified while the renderer runs (its mesh and the
  display lists of the old one replaced: `numberOfMeshes` and `numberOfMeshDisplayLists` as before). Skipped where no
  OpenGL context can be created.
- `test_rendererUserFunctionHandshake.py`: a child process with the hidden multi-threaded renderer and a real-time
  simulation, the calls of a graphics user function at least three quarters of the frames.
- `test_graphicsRegression.py`, `test_graphicsMiniExamples.py`: the fingerprints of `GetGraphicsData`, the contract of
  the ordered visitor; `test_rendererState.py`, `test_rendererExitCode.py`; the test models of `python/TestModels/graphics`.
- `python/PerformanceModels/perfGraphicsRigidBodies.py`: the build and the frame of 1000 rigid bodies.

## 10. Measurements

A hidden window of 640 x 480, the renderer polled every millisecond, this machine (2026-12-14):

| scene | a frame with the triangles copied and transformed | with instances |
|---|---|---|
| 1000 rigid bodies x 1024 triangles | 94 ms | 32 ms, the floor of `RedrawAndGetImage` (4000 bodies: 567 → 31 ms) |
| 2000 rigid bodies with nodes, markers, joints and loads as solids, 960 000 triangles | 117 ms | 66 ms |

`GetGraphicsData` did not gain: the transformation moved from the build into the conversion, and the tessellation of
a small shape was cheap next to the conversion. A graphics user function is served once per frame (60 builds per
second at the vertical sync; 32 before the handshake by the condition variable, as the render thread slept in steps
that the Windows timer rounded to 15.6 ms).

## 11. Decisions

- The item holds its mesh as `shared_ptr<const GraphicsMesh>` and the instance another pointer; no mesh store, the
  display-list cache expires by `weak_ptr`.
- The split of the curved primitives and the flattening of the instances are made by the first reader that needs
  them, not at the end of the build.
- `GetGraphicsData` visits the instances in the order of the items, so that its output and the fingerprints are those
  of the copying build.
- The help text of the keys stays in Python; the C++ table and the Python list are compared by a generator.
- The static overlay stays a `GraphicsData` in modelview coordinates and the traces stay scene lines: 3D content.
- The selection by the mouse uses the OpenGL selection buffer for every backend; the read-back of a frame is window
  code of the service.
- The small shapes become instances only in a `GraphicsData` that `acceptsInstances`; every other data is read as
  triangles only.
- The settings snapshot is a member of the service, not of the container; the setters of Python take no lock.
- The modern renderer loads its own few GL entry points through `glfwGetProcAddress` instead of the vendored `glad`
  of `include/glfw/deps`, which is generated for GL 3.2 and lacks the sampler binding of GL 3.3.

## 12. The modern renderer

The modern renderer draws with [sokol_gfx](https://github.com/floooh/sokol) (`include/sokol/sokol_gfx.h`, one header
at a pinned commit, zlib license, see `include/sokol/README.md`) and is built next to the OpenGL 1.x renderer, its
fallback, with the compile switch `EXUDYN_MODERN_RENDERER`: the default of `setup.py` on Windows and Linux
(`modernRenderer` in `[tool.exudyn]`; off with `exudev build --no-modern-renderer` or `EXUDYN_MODERN_RENDERER=0`;
in Visual Studio the define of the configurations), not on macOS, where its GL backend would need a core profile
context in which the OpenGL renderer cannot draw - macOS keeps the OpenGL renderer until the Metal backend (M9).
Without the switch nothing of it is compiled and `exudyn.special.renderer.hasModernRenderer` is False. The renderer
of a process is chosen at `Start()` by `exudyn.special.renderer.useModern` (True where the build has it): the OpenGL
renderer draws with `useModern = False`, and with a warning where the context is below GL 4.1 or a core profile; the
two draw the same scene alike to the pixel differences of their techniques (the shadows, the smoothing), which the
tests measure. The OpenGL renderer stays as the fallback as long as the maintainer decides (D21). The design and the
remaining steps are `docs/dev/design/modernRenderer.md`; this section says what is built.

- `SokolImpl.cpp` is the one translation unit of the sokol_gfx implementation (`SOKOL_IMPL`, `SOKOL_GLCORE`,
  `SOKOL_DEBUG` in a debug build); its `SOKOL_ASSERT` raises the Exudyn error through `ModernGL::SokolAssertFailed`
  instead of ending the process. No GL header is included before it: on Windows sokol loads its entry points itself.
- `ModernGL` (ModernGL.h/.cpp) is the GL side of Exudyn's own code: the few entry points beyond GL 1.1 it calls,
  loaded through `glfwGetProcAddress` (`Load`, `GL()`); what the context is (`Info`: version, profile, samples);
  the hand-over between the legacy drawing and a sokol pass in one frame and one compatibility context
  (`BeginSokolPass` pushes the legacy state and resets sokol's state cache, `EndSokolPass` pops it and unbinds
  sokol's program, vertex array, buffers, framebuffer, samplers and active texture); the one context for all views
  (`AttachWindowToContext`, `MakeContextCurrent`, `SwapBuffers`: a window of the views 1-3 is drawn with the
  context of the main window - on Windows created with `GLFW_NO_API` and given the pixel format of the main window,
  WGL takes the context to it; on X11 created with a context of its own that is never used, because only so the
  window gets the visual of the main context, which a window without API lacks when the context is multisampled,
  GLX takes the main context to it; not on macOS); the logger of sokol with counters and the last messages.
- `ModernSelfTest.cpp` is `ModernGL::SelfTest`, bound as `exudyn.special.renderer.ModernRendererSelfTest()`: a
  hidden window with the context as the renderer creates it, `sg_setup` in it, one frame with the legacy drawing
  before and after a sokol pass (a display list made before `sg_setup`, `glBegin` and a client vertex array after
  the pass, the pixels of every part read back), the second window drawn with the same context, the cost of the
  hand-over. `python/testing/test_modernRendererM0.py` runs it in a child process and is skipped in a build without
  the switch. Measured on NVIDIA (GL 4.6 compatibility): the reset of sokol's state cache 8 µs, the push and pop of
  the legacy state 4 µs per frame.
- `ModernBackend` (ModernBackend.h/.cpp) is the backend behind `RenderBackend`, chosen by
  `exudyn.special.renderer.useModern` at `Start()`: `RendererService::InitCreateWindow` loads `ModernGL` after the
  main window and takes the backend if the context is GL 4.1 or newer and not a core profile, else the legacy
  renderer draws with a warning (`modernRendererActive`); without the compile switch `useModern` warns at `Start()`.
  The windows of the views 1-3 are then drawn with the context of the main window (`RendererService::MakeContextCurrent`,
  `SwapBuffers`) where `ModernGL::SharedContextAvailable()`, created as `ModernGL::ViewWindowWithoutContext()` says. The frame of a
  view is one sokol pass on the default framebuffer, cleared to the background color: the gradient background, the
  sensor traces, then every system not hidden in the view in the order of the legacy renderer - the faces (the
  instances grouped by mesh, one instanced draw per mesh from a GPU buffer per `GraphicsMesh`, keyed by `meshID` and
  released when the mesh dies; the spheres as instances of a sphere mesh per resolution; the triangles, split
  6-node triangles and textured triangles of the frame through stream buffers), the lines (the spheres below the
  resolution as crosses, the circles, the lines and split quadratic lines), the edges (from the edge part of the
  mesh buffers and the triangles of the frame, in `openGL.faceEdgesColor`). The shaders are GLSL 4.10 strings in
  ModernBackend.cpp: the four lights of `SetGLLights` per pixel (Blinn-Phong, two-side, local viewer, attenuation),
  the contour colors decoded as `EXUvis::DecodeContourColor`, the texture modes modulate, replace and mask,
  `facesTransparent` as the alpha cap of the legacy renderer; the faces have the depth bias of `glPolygonOffset`.
  The **texts** of a system come after its edges: the bitmap font of the legacy backend (`charBitmap64`) is an
  atlas texture (`MakeFontAtlas`, 16 cells per row, white with the glyph in the alpha), a text is a quad per
  character whose corners are the anchor moved in eye coordinates (`TextVertex`), scaled as the legacy renderer
  scales it (`general.textOffsetFactor`, `textAlwaysInFront`, `textHasBackground` as a cell in the color with the
  glyph in black); the line text of `general.useBitmapText = False` is not drawn. The **static overlay**
  (`OverlayBuilder::GetGraphicsDataStatic`: the computation info, the coordinate system, the color bar, the
  message) is drawn at the end of the same pass in the orthographic frame, its arrows lit by the one light of the
  legacy overlay, the rest unlit; the **pixel overlays** (scopes, controls, icon bar) come through
  `RenderBackend::DrawOverlay` in a second pass that keeps the frame, from one stream of `OverlayVertex` in batches
  by texture and line width (the images of the `TextureStore`, the texts from the atlas). The **highlight**
  (`interactive.highlightItem*` or the selection, with the timeout of the legacy renderer) is applied on the CPU to
  the instance colors and the vertex colors, with the same colors for faces, lines and texts as the legacy renderer;
  the **clipping plane** of the view is cut in the fragment shaders (`Clip`: a world point beyond the plane is
  discarded), exactly instead of by whole triangles. **Picking** (`SelectItem`, called by `RendererService::MouseSelect`
  through the backend) draws the scene once more into an RGBA32UI target (`EnsureIdTarget`: the itemID of every
  vertex or instance in two halves of 16 bits, the depth of the fragment as the bits of a float) with the pipelines
  of the ID pass, reads the 5x5 pixels around the mouse back through a framebuffer object of the context (sokol has
  no read-back) and takes the nearest pixel with an item of `interactive.advanced.selectionLeftMouseItemTypes`, as
  the `GL_SELECT` area of the legacy renderer; `exudyn.special.renderer.SelectAt(x, y)` asks the next frame for the
  selection of a pixel, for tests. The **shadows** of the lights with `light*.shadow > 0` come from a shadow map
  per light (`RenderShadowMaps`, before the pass of the frame: a depth-only pass of the faces from the light, a
  directional light with an orthographic box and a positional one with a frustum around the center of the view,
  covering twice the scene size, `openGL.advanced.shadowMapResolution` pixels; `shadowGLSL` samples the map with a
  comparison sampler, 3x3 texels, and darkens the lit color of a face by the strength of the light's shadow where
  the face lies in it, the lights multiplying as the shadow planes of the legacy renderer). The **depth sorting**
  (`openGL.advanced.depthSorting`) draws the instances as their triangles and sorts all triangles of a system by
  their depth in the eye frame, farthest first (`SortTriangleScratch`); with `facesTransparent` the texts come
  before the faces as in the legacy renderer, and the spheres take part in the transparency (the legacy display
  lists do not). An **image** of a view (`BeginImage`, `EndImage`, through `RenderBackend`) is the frame drawn into
  an offscreen target of `exportImages.imageSize` (the window size if 0: a hidden window or a small screen does
  not limit it), multisampled as the window and resolved, with the overlays of the images drawn into it by
  `DrawOverlay`, read back through a framebuffer object; `RendererService::SaveSceneToFile` takes it for
  `RedrawAndGetImage` and the image files, and encodes a PNG in a worker thread (`imageWriter`, one file at a
  time, joined before the next and when the renderer stops; a failure is reported at that join). The **normals**
  of `openGL.drawFaceNormals` and `drawVertexNormals` are lines in the colors of the OpenGL renderer, the instances
  flattened for them; the **line text** of `general.useBitmapText = False` is the strokes of `OpenGLText` as
  `TextVertex` lines at the anchor (the pipeline `textLine`, the text shader with `u < 0`), with
  `openGL.advanced.textLineWidth` and `textLineSmooth`; `shadeModelSmooth = False` takes the normal of the face
  from the derivatives of the eye position per pixel. Lines are `SG_PRIMITIVETYPE_LINES` with the width of
  `glLineWidth` (`SetLineWidth`: `openGL.lineWidth`, the traces with `sensors.traces.lineWidth`), set before the
  pass; the stream buffers are written several times per frame between draws, which the GL backend of sokol allows
  and D3D11 (M8) will not. `openGL.materialAmbientAndDiffuse` and `openGL.shadow` are read by neither renderer.
  `python/testing/test_modernRenderer.py` draws the scene of the image test with both renderers in a child process
  and compares the images - the scene, the texts, the controls, the static overlay, the highlight, the selection,
  the shadow of a light, the depth-sorted transparent faces - by a loose fraction of differing pixels, checks the
  cut of the clipping plane and the size of an offscreen image and its PNG; `test_rendererImages.py` compares the
  images of each renderer with its own references (`graphicsReferences/openGL_*.png`, `modern_*.png`);
  `python/PerformanceModels/perfGraphicsRigidBodies.py` measures the frame of 1000 bodies with both;
  `exudyn.special.renderer.numberOfModernMeshes` counts the GPU meshes.
