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
| step 9 of section 6 | built: the plain cylinders, the smooth cones and the cubes of the primitives as instances of shared unit meshes (`EXUvis::UnitCylinderMesh`, `UnitConeMesh`, `UnitCubeMesh` in `VisualizationPrimitives.cpp`, built once per process by the tessellation itself), `GLInstance` with a scale and a color (3.1), `glScalef` and the color of the instance in the legacy drawing (3.6); the measurement in 3.6: a frame of 2000 bodies with nodes, markers, joints and loads 117 → 66 ms, the build unchanged; the images identical | RG27.9 closed |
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
- `exudyn.special.renderer.useMeshInstances` (an experimental switch for the transition, section 6) - removed at the
  end of the group.
No user-visible setting, function or output changes.

---

## 2. The structure after the refactoring

```
SystemContainer
  VisualizationSystemContainer (VSC)           unchanged role: settings, views' RenderState, materials, controls, scopes
    VisualizationSystem  (one per MainSystem)
      GraphicsData  shown / building           double buffer (3.4)
        primitive arrays  (as today)           lines, lines3, spheres, circles, texts, triangles, triangles6, textured
        instances                              (mesh, transform, itemID, flags)                     NEW (3.1)
        split cache                            triangles6 / lines3 split once per build             NEW (3.5)
    MeshStore                                  immutable meshes (shared_ptr), from BodyGraphicsData  NEW (3.2)

RendererService  (one object, was: static GlfwRenderer)
  GlfwPlatform          glfwInit/Terminate, event loop, render thread, macOS single-thread mode
  ViewWindow[4]         per view: GLFWwindow, link to RenderState, ViewInput (mouse mode, drag), icon bar state,
                        scope mouse state, content scale, its RenderBackend instance
  InputController       key and mouse callbacks (window user pointer -> ViewWindow), key table
  OverlayBuilder        static overlay, scopes, controls, icon bar -> OverlayGraphics (pixel primitives, CPU)
  ImageExporter         read-back, PNG/TGA in a worker thread, image data for RedrawAndGetImage
  SelectionState        highlight, status message (process-wide, as today)
  UIBridge              the Python queues of rendererPythonInterface.cpp (process-wide, one Python main thread)

RenderBackend (interface)
  LegacyGLBackend       today's drawing code, display lists for meshes
  RaytraceBackend       Raytracer per view; its image presented by the window's GL code
  (ModernBackend)       modernRenderer.md
```

---

## 3. The graphics data

### 3.1 Instances

```cpp
//! a body drawn by a reference to its mesh: the mesh in body coordinates, the transformation to global coordinates
class GLInstance
{
public:
	Index itemID;                       //!< as for every primitive
	std::shared_ptr<const GraphicsMesh> mesh;   //!< immutable; kept alive by the instance while a frame draws it
	Matrix3DF rotation;                 //!< body to global
	Float3 position;
	bool applyRotation;                 //!< false for a translation only (mass points)
	Float3 scale;                       //!< applied before the rotation (step 9: the unit meshes of the small shapes)
	Float4 color;                       //!< the color of all vertices, if applyColor (step 9)
	bool applyScale, applyColor;
	Index trianglesBefore;              //!< the triangles of glTriangles added before this instance: the order of the items
	Index flattenedOffset;              //!< where its triangles start in instanceTriangles, once flattened
};
std::vector<GLInstance> glInstances;     //!< member of GraphicsData
```

An instance covers the plain triangles (`glTriangles`) of the mesh, the large part of every body; the lines, spheres,
circles, texts, 6-node triangles and textured triangles of a body are copied and transformed as before (few, and
drawn by other code paths). A mesh built by a `graphicsDataUserFunction` is `transient` and is copied, not instanced:
it changes every update. The contour colors take the copying path. The scale and the color serve the small shapes of step 9: a plain
cylinder, a smooth cone or a cube of the primitives (`EXUvis::DrawCylinder`, `DrawCone`, `DrawOrthoCube`) is one
instance of a unit mesh shared by the process - a cylinder or cone of unit radius and length per tile count, the
unit cube - with the scale (radius, radius, length), the rotation that takes the z axis into the axis of the
shape, and the color of the shape; the mesh is `uniformColor`, its triangles carry no color of their own. The
flattening (`MovedTriangle`) scales the points, transforms the normals by the inverse scale and normalizes them,
and writes the color. The shapes become instances only in a `GraphicsData` that `acceptsInstances` - the two of a
`VisualizationSystem`, whose readers know `glInstances`; the overlays of the OpenGL client and of the raytracer
and the temporary data are read as triangles only and get the tessellation (the coordinate-system arrows of the
raytraced overlay vanished before this flag). The unit meshes are built by the tessellation itself into a temporary
`GraphicsData`, are not counted in `numberOfMeshes`, and give the same triangles as the direct tessellation to
round-off. A cylinder with an inner radius, a changing radius
or a part of the circumference, a flat-shaded cone, and the edges of a cube stay with the tessellation.

Who emits instances, and who stays with primitives:

| drawing | today | after |
|---|---|---|
| `ObjectRigidBody`, `RigidBody2D`, `MassPoint`, `MassPoint2D`, `Mass1D`, `RotationalMass1D` | `AddBodyGraphicsData` (copy + transform) | `AddBodyGraphicsDataInstance` (one `GLInstance`) |
| `ObjectGround` | `AddBodyGraphicsData` at the reference position, every update | one instance; the mesh is never copied |
| `ObjectKinematicTree` | `AddBodyGraphicsData` per link | one instance per link |
| contour colors on rigid bodies (`contour.rigidBodiesColored`) | `AddBodyGraphicsDataColored` | unchanged: the colors depend on the state |
| `ObjectUserBody` (`AddBodyGraphicsDataMapped`) and every `graphicsDataUserFunction` | per update from Python | unchanged (a new mesh per update gains nothing) |
| flexible bodies, beams, shells, solids, FFRF, nodes, markers, loads, sensors, connectors, contact | primitives | the primitives stay; the plain cylinders, smooth cones and cubes they draw are instances of unit meshes (step 9) |

### 3.2 Meshes: `GraphicsMesh` and the `MeshStore`

- `GraphicsMesh` is today's `BodyGraphicsData` content (the eight primitive arrays in body coordinates), plus its
  bounding box, made **immutable**: it is built once when Python writes `graphicsData` (`PyWriteBodyGraphicsDataList`,
  `VisualizationSystemContainer.cpp:625`) and never changed afterwards. A new `graphicsData` from Python builds a new
  mesh.
- The visualization item holds `BodyGraphicsData`, which is now the handle `std::shared_ptr<const GraphicsMesh>` (never
  null: the bodies without graphics share one empty mesh) with `BeginBuild`/`FinishBuild` for the Python writer and
  `Mesh()` for the readers; the generated member type is unchanged, so `definitions/` is untouched. The instance holds
  another pointer. So a `ModifyObject` from Python while the render thread draws the old frame is safe: the old mesh
  lives until the last instance that refers to it is dropped - the build releases the instances of the frame before
  right after the swap, so a replaced mesh dies with the next build, not one later.
- `PyGetBodyGraphicsDataList` reads the mesh back unchanged.
- Each mesh carries a process-unique `meshID` (a counter): the backends key their display-list caches by it and drop
  entries whose mesh has died (a `weak_ptr` per cache entry, checked at the start of every frame). There is no
  `MeshStore`: the handles and instances own the meshes; `GraphicsMesh::numberOfMeshes` counts them for the tests.

### 3.3 Flattening: one function for everything that needs global triangles

`EXUvis::FlattenInstancesIfNeeded(graphicsData)` writes the instances as global triangles into
`graphicsData.instanceTriangles`, once per build and only when a reader needs them (under the data lock, like the
split cache), so that a frame drawn from display lists never pays for it. It is used by:
- the CPU raytracer (until it gets a two-level search tree, modernRenderer.md section 6);
- the legacy renderer where a display list does not fit: shadow volumes (a light with `shadow > 0`), transparency
  (`facesTransparent`) and depth sorting, `GL_SELECT` picking, a highlighted item, clipping planes, the drawn normals.

`renderer.GetGraphicsData()` does not flatten: `EXUvis::ForEachTriangleInOrder` visits the plain triangles and the
instances, moved on the fly, in the order of the items (`trianglesBefore`), so that **the output stays identical** (the
graphics fingerprints of `python/testing/graphicsReferences` and the MiniExample references did not change).
`ComputeMaxScene` transforms every point of the instanced meshes: the same box as before (a transformed bounding box
would be larger and move the view).

### 3.4 Double buffer and the lock

- `VisualizationSystem` holds two `GraphicsData`: `building` (written by `UpdateGraphicsData`) and `shown` (read by the
  renderers, `GetGraphicsData`, `ComputeMaxScene`). The builder fills `building` without holding the reading side up and
  swaps the two under the lock at the end.
- Readers hold a **read guard** for the whole frame (a lock-free counter of readers, -1 while the swap runs, so that a
  nested guard never deadlocks against a waiting swap), so the swap waits
  for a frame to end, and a frame never sees a half-built graphics data - also when Python rebuilds through
  `RedrawAndGetImage(useRaytracer=True)` or `GetGraphicsData` while a window runs (inventory section 1.2).
- Memory: two copies of the primitive arrays; with instances the large part (body meshes) is no longer in them.

### 3.5 Texts and the split cache

- `GLText::text` is a `char*` allocated with `new[]` per text and update. It becomes an offset into a character arena
  of the `GraphicsData` (`std::vector<char>`, cleared with the arrays): no allocation per text, no `delete[]` loop in
  `FlushData`, and `ResizableArray` keeps its plain copies.
- `SplitTriangles6` and `SplitLines3` ran per frame and per view in both renderers. The split is stored in the
  `GraphicsData` by the first renderer that draws a build (`EXUvis::SplitCurvedIfChanged`, under the data lock), with
  the `openGL.advanced` tiling settings it used and the curved edges asked for; a renderer re-splits only if these
  changed since. Not at the end of the build: `GetGraphicsData` refines uniformly and would pay for a split it does
  not use (measured: 13 against 79 ms for 128,000 6-node triangles).

### 3.6 Legacy drawing of instances

- `GlfwRenderer::MeshListsOf` compiles two display lists per mesh (the faces with their colors and normals; the
  edges with the edge flags) the first time it draws the mesh, in the GL context shared by the views, and keeps them in
  `meshDisplayLists`, keyed by `meshID` with a `weak_ptr` to the mesh; `PurgeMeshDisplayLists` at the start of every
  frame deletes the lists of the meshes that died, `DeleteGLlists` all of them when the renderer stops.
- Per instance (`DrawInstances`): `glPushMatrix`, `glMultMatrixf` with the rotation and position (or `glTranslatef`),
  `glCallList`, `glPopMatrix`. Normals: the transformation is a rotation, so `GL_NORMALIZE` (already on) is enough.
- The small shapes of step 9: `glScalef` with the scale of the instance before the list is called (`GL_NORMALIZE`
  takes care of the normals), the color of the instance set once before the list, and the list of a `uniformColor`
  mesh sets no color per vertex. Measured (`tmp/rg279/smallShapes.py`, 2000 rigid bodies with revolute joints and
  forces, nodes, markers, joints and loads drawn as solids, 960 000 triangles): a frame 117 → 66 ms with the
  instances (the flattened path varies between 117 and 183 ms from run to run), `GetGraphicsData` 84 → 89 ms: the
  build gains nothing, as the tessellation of a shape was already cheap next to the conversion. The joints alone
  (384 000 triangles) stay at the 50 ms of the immediate-mode drawing, the loads alone at the floor of the window.
- The selection highlight, transparency (`facesTransparent` of the view), depth sorting, shadows, clipping, the drawn
  normals and `GL_SELECT` take the flattened path of section 3.3 for all instances of the system - exactly the drawing
  of today. The fast path covers the common case: opaque bodies without shadows.
- Measured (`perfGraphicsRigidBodies.py`, 1000 rigid bodies x 1024 triangles, a hidden window of 640 x 480, the
  renderer polled every millisecond): a frame 94 → 32 ms, which is the floor of `RedrawAndGetImage` (4000 bodies: 567
  → 31 ms); `GetGraphicsData` (build and conversion) 87 → 53 ms while the renderer runs, 48 → 55 ms without a
  renderer: the transformation moved from the build into the conversion. The raytracer flattens and is as before.

---

## 4. The GLFW client

### 4.1 From statics to objects

The static members of `GlfwRenderer` (inventory section 2) move as follows:

| group (inventory 2.x) | members | new owner |
|---|---|---|
| windows and views (2.1) | `renderViews`, `contentScaling`, `iconBarStates`, `scopeMouseStates`, function-local textures of `DrawImageRGBA`, `scopeGraphics`, `controlGraphics` | `ViewWindow` (per view); scratch arrays per frame in the backend |
| threading, lifecycle (2.2) | `rendererActive`, `stopRenderer` (become `std::atomic<bool>`), `useMultiThreadedRendering`, `rendererThread`, `rendererError`, `renderFunctionRunning`, `showMessageSemaphore`, `idleOperationDepth`, `pollEventsInIdleTasks`, `rendererTasksCount`, `verboseRenderer` | `RendererService` / `GlfwPlatform` |
| timing (2.3) | `lastGraphicsUpdate`, `lastEventUpdate`, `rendererStartTime`, `lastTryCloseWindow`, `lastTimeAutoRotate`, `doAutoRotate`, `callBackRefreshSignal`, `iconBarStandardUpdateInterval` | `RendererService`; auto rotation per `ViewWindow` |
| mouse, keys, selection, message (2.4) | `stateMachine` (one `RenderStateMachine` for all views) | split: mouse mode, drag start, stored rotation -> `ViewInput` per view; highlight and status message -> `SelectionState` (process-wide, as the settings `interactive.highlight*` are) |
| fonts, text (2.5) | `bitmapFont`, `textureNumberRGBbitmap`, `bitmapFontListBase`, `charBuffer`, `depthMask` | `LegacyGLBackend` (GL names belong to the context); `bitmapFont` shared read-only (CPU data) |
| display lists, scratch (2.6) | `spheresListBase`, `lines3Split`, `triangles6Split`, `triangles6Edges`, `traceLines`, `sphereShadowTriangles`, `graphicsDataStatic` | `LegacyGLBackend`; the splits move to the graphics data (3.5); `graphicsDataStatic` -> `OverlayBuilder` output per view |
| textures (2.7) | `sceneTextures` | the backend (GPU copies, keyed by the versions of the global `TextureStore`, which stays process-wide by design, #3029) |
| links (2.8) | `graphicsDataList`, `visSettings`, `basicVisualizationSystemContainer` | `RendererService` members (still one SystemContainer shown at a time) |
| raytracer (2.9) | global `raytracer`, `inSoftwareRenderer` | one `Raytracer` per `RaytraceBackend` (per view) and one for windowless calls from Python; the re-entry guard disappears |
| others (2.10) | `scopeMessage`, `visualizationSystemUpdateGraphicsDataTimeoutWarned`, `GraphicsDataContext` statics | stay (Python-thread or warn-once statics), documented as such |

`glfwRenderer` remains the one instance, now a normal object (`RendererService rendererService`); the free functions
that Python calls (`PyStartOpenGLRenderer`, ...) call its member functions. `RenderViewList::GetViewID` (linear search
per callback) is replaced by `glfwSetWindowUserPointer(window, &viewWindow)`.

**Built in step 4 (RG27.4), and what it left to the later steps.** The move was mechanical: every member of
`GlfwRenderer` lost its `static`, the class is `RendererService`, the instance `rendererService`, the ~150 member
functions keep their names and their `viewID` arguments. `ViewWindow` (the former `RenderView`) knows its `viewID`
and its renderer, sets itself as the user pointer of its window in `SetWindow`, and holds the content scaling, the
icon bar state and the scope mouse state of the view; `ViewWindowList` (the former `RenderViewList`) stays as the
checked array of the four views - the "array in `RendererService`" of section 5 with its guards. The GLFW callbacks
are static trampolines of one line each (`key_callback` -> `ViewWindow::Of(window).Service().OnKey(...)`), the bodies
are the members `OnKey`, `OnScroll`, `OnMouseButton`, `OnCursorPosition`, `OnWindowClose`, `OnContentScale`,
`window_refresh_callback` -> `Render`. `GlfwPlatform` holds `multiThreaded` (the macOS rule in `SetMultiThreaded`),
`error`, the `RendererThread`, `Init` (error callback, `glfwInit`, the activation policy), `Terminate` (the Cocoa
event pass of #2906, `glfwTerminate`, the policy back), `PollEvents` and `WaitEventsTimeout` with the X error handler
kept. The window geometry helpers of #2689 and #3774 are members (they read the settings of the renderer), the
function-local scratch arrays (`traceLines`, `sphereShadowTriangles`, `scopeGraphics`, `controlGraphics`) are members
of the service, as the views are drawn one after the other. Not moved, by the plan of section 6: `stateMachine` (step
5), the fonts, display lists, scene textures and `depthMask` (step 7, `LegacyGLBackend`), the function-local texture
of `DrawImageRGBA` (step 7, `PresentImage`), the settings snapshot and the remaining `exit()` calls (step 8); the
Python queues of `rendererPythonInterface.cpp` are untouched. The auto rotation stays "main view only".

### 4.2 Input

`key_callback` is 580 lines (`GlfwClient.cpp:221-801`). The `InputController` splits it into a table of key bindings
(key, modifiers, action function, help text) - the same table that `docs/generated/keyBindings.md` is generated from
today by its own list, which then reads the table. The mouse callbacks act on the `ViewInput` of their view: a drag in
view 2 no longer changes the mode of view 0.

**Built in step 5 (RG27.5), and what it left.** The key table is a `std::vector<KeyBinding>` built by the constructor
of `InputController` in `GlfwClientInput.cpp`, one row per binding: the GLFW key, the modifiers the binding needs, the
modifiers it ignores (CONTROL where it makes the step small), whether it repeats while the key is held, its scope
(`Regular`: unless `interactive.ignoreKeys`; `View`: also only unless `window.lockModelView`) and its action, a lambda
that calls a `Key*` member of `RendererService` with the `KeyEvent` (view, state, settings, key, modifiers). `OnKey`
handles ESCAPE, Q and F2 before the table, as they act with `ignoreKeys` as well, queues the key press user function
and then lets every matching row act, as the chain of `if` did. The help text stays in `python/exudyn/misc/keyBindings.py`:
it is Python prose for the help dialog and the manual, and moving it into C++ would have put the prose into string
literals and the dialog behind a binding; instead `keyBindingsEmitter.py` reads the rows of the C++ table (the key and
the two modifier columns are on one line for it) and reports what one of the two tables has and the other has not.
`ViewInput` (`GlfwClientBase.h`) is a member of `ViewWindow`: the mouse buttons, the mode, the drag start, the stored
center point and rotation, the last click of the double click, the points of the mouse coordinates and the joystick
values; `SelectionState` is a member of the service. The raytracer and `GetGraphicsDataStatic` take both instead of the
`RenderStateMachine`; `RedrawAndGetImage` without a window passes default ones. Not moved: the mouse code of the icon
bar, the controls and the scopes stays in `GlfwClientExtended.cpp` (step 6, the overlays); the joystick acts on the
view with the focus, as before.

### 4.3 Overlays

The overlays are already built on the CPU for both renderers, except the icon bar (inventory 10.1). The
`OverlayBuilder` produces one `OverlayGraphics` per view and frame (pixel coordinates: lines, triangles, textured
quads, texts): the static overlay (`GetGraphicsDataStatic`, `AddRuler`), sensor traces, scopes (`BuildScopes`),
controls (`BuildControls`) and the icon bar (its layout and hit testing from `GlfwClientExtended.cpp:484-1058`, its
images from `IconBar::DrawIcon`). Every backend draws `OverlayGraphics`; the raytracer could then also put the icon bar
into its images (not done unless asked).

**Built in step 6 (RG27.6), and what it left.** `OverlayGraphics` (`OverlayGraphics.h`) is the former
`ScopePlot::Graphics` with one more item, the image of a texture of the `TextureStore` filling a rectangle; the scopes
(`ScopePlot::BuildScopes`) and the controls (`RendererControls::BuildControls`) build into it unchanged, and the icon
bar is built into it by `RendererService::IconBarBuild` - the drawing code of `DrawIconBar` with its lambdas, the y
axis turned from the layout (y down, as the mouse) to the primitives (y up) -, after `DrawIconBar` has updated the
state and the animation of the bar from GLFW (mouse, hovered, buttons, the control key). `RendererService::DrawOverlay`
draws one `OverlayGraphics` in the pixel projection, the lines of one width in one `glBegin`, the lines smoothed for the
scopes only (`openGL.advanced.lineSmooth`, as before; the frames of the controls and the bar stay crisp), so the scopes
no longer need the projection of the scene; `Raytracer::DrawPixelGraphics` takes it and leaves the images out, so the
raytracer still does not draw the icon bar. There is no `OverlayBuilder` class: the namespace `OverlayBuilder`
(`OverlayBuilder.h/.cpp`) holds what section 5 lists for it - `GetGraphicsDataStatic` with `AddRuler` and
`ItemColorBarData`, and `SensorTraceLines` -, moved out of `Raytracing.cpp` without a change; the static overlay stays
`GraphicsData` in the modelview coordinates of the orthographic frame and the traces stay scene lines, since both have
3D content (the shaded arrows of the coordinate system, the world basis, the bounding box; the traces in the scene)
that pixel primitives cannot carry, and both renderers draw them as they did. Not done: one builder call per frame
that produces the complete overlay of a view - the three pixel overlays are built and drawn in turn into the one
scratch `overlayGraphics` of the service, at the places of the frame where they were drawn before (`Render`: before or
after `SaveImage` by `controls.showInImages` and `iconBar.showInImages`); the backend of step 7 gets `DrawOverlay`
as its one entry for pixel overlays.

### 4.4 The renderer interface

```cpp
class RenderBackend
{
public:
	virtual ~RenderBackend() = default;
	virtual bool Initialize(ViewWindow& view) = 0;            //!< resources in the view's context
	virtual void RenderView(ViewWindow& view, const FrameInput& frame) = 0;   //!< scene + overlay -> the window
	virtual bool Pick(ViewWindow& view, Index x, Index y, PickResult& result) = 0;
	virtual bool ReadImage(ViewWindow& view, ImageBuffer& image) = 0;  //!< the last frame, for ImageExporter
	virtual void Shutdown(ViewWindow& view) = 0;
};
//! all a backend reads in a frame: the shown graphics data of each system (read guard held), the hidden systems, the
//! settings snapshot, the camera of the view, the overlay
struct FrameInput { ... };
```

- `LegacyGLBackend` is today's `Render3Dobjects`, `RenderGraphicsData`, shadows, text, `MouseSelectOpenGL`,
  `SaveSceneToFile`, moved and not rewritten (plus display lists for instances, 3.6).
- `RaytraceBackend` calls its `Raytracer` and gives the image to `ViewWindow::PresentImage`, which the window's GL code
  draws (today `DrawImageRGBA`, one static texture for all views, re-uploaded each frame: becomes a texture per view,
  uploaded with `glTexSubImage2D`). The raytracer no longer calls GL or `GlfwPollEvents` itself.
- Which backend a view uses: `view*.camera.useRaytracer`, as today. The modern renderer is chosen as described in
  modernRenderer.md section 2.

**Built in step 7 (RG27.7), and what it left.** The interface is smaller than sketched above: `Initialize(viewID)`
(the fonts and display lists in the context the views share), `RenderView(viewID, width, height)` (the scene with its
static overlay into the current context) and `Shutdown()`. `Pick` and `ReadImage` are not in it: the selection by the
mouse goes through the OpenGL selection buffer for every view, also a raytraced one (the geometry is the same), so it
stays a member of `LegacyGLBackend` that the service calls; the read-back of the frame for `SaveImage` reads the back
buffer after the overlays, for both backends, and stays window code of the service. `LegacyGLBackend` (declared in
`GlfwClient.h`, code in `LegacyGLBackend.cpp`) holds what section 5 lists for it - `Render3Dobjects`,
`RenderGraphicsData`, the shadows, the fonts and `DrawString`, the display lists of spheres and meshes, the scene
textures, `MouseSelectOpenGL`, `DrawOverlay` - with their members, moved and not rewritten; it reads the views, the
settings, the container and the selection of the service by reference members under their old names, so that the moved
code did not change. `RaytraceBackend` calls the global raytracer and shows `Raytracer::LastImage` with
`ViewWindow::PresentImage`: a texture per view, made at the first frame and when the size changes, refilled with
`glTexSubImage2D` else. The raytracer makes no GL or GLFW call any more: `DrawImageRGBA` is gone, and the events of a
window during a long frame are polled by the `keepWindowAlive` callback the backend sets (`raytracer.keepWindowActive`
decides, as before). `Render` of the service chooses the backend by `camera.useRaytracer`, switches the refresh callback
off around `RenderView` for both (a second `Render` from the polled events would wait on the semaphore of the first),
then draws the pixel overlays, saves the image and swaps. Left to step 8: one `Raytracer` per backend, the settings
snapshot, `FrameInput`; the modern renderer of RG28 is the third backend.

### 4.5 Threads

The threading model stays (render thread on Windows and Linux, single-threaded on macOS and with
`general.useMultiThreadedRendering=False`, the event-pump rules of #2643 and #2878). What changes:

| shared data | today | after |
|---|---|---|
| graphics data | lock only for flush and build | double buffer, read guard per frame (3.4) |
| `visualizationSettings` read by the render thread | read live, while Python writes | a **snapshot** copied at frame start under a settings lock; the frame reads only the snapshot |
| `visualizationSettings` written by the render thread (35 places: key and icon toggles, `saveImageFileCounter`, ZoomAll camera, window geometry) | direct writes | through `SettingsChange` requests applied under the same lock |
| `RenderState` (per view) | written by both without lock | a small lock per view; `GetState`/`SetState` copy under it |
| `rendererActive`, `stopRenderer`, `PostProcessData` flags | plain `bool` | `std::atomic<bool>` |
| raytracer | one global object, `bool inSoftwareRenderer` | one per backend and one for Python calls |
| `glfwInit` or window failure | `exit(EXIT_FAILURE)` ends Python | `rendererError` set, `Start()` returns False with the message |

Python writes into `visualizationSettings` through the generated property setters, which take no lock; the snapshot
makes a torn read affect one frame at most. Locking the setters is a generator change and not part of this group.

**Built in step 8 (RG27.8), and what it left.** The snapshot is a member of `RendererService` (`settingsSnapshot`),
not of the container: `SnapshotSettings` copies the container's settings under `settingsMutex` at `Start` and at the
start of every pass of the loop (`DoRendererTasks`); `visSettings` of the service is a const pointer to the snapshot,
and the build of the pass reads it too - `UpdateGraphicsData(settings)` of the container and of each
`VisualizationSystem` take the settings they read, so that the builds of the Python thread without a window read the
live settings; `OverlayBuilder`, `ScopePlot::BuildScopes` and `Raytracer::SoftwareRenderer` take them for the same
reason. The writes of the renderer go through `ChangeSettings` and `ChangeViewSettings` - a function applied to the
container's settings and to the snapshot under the lock: the key and icon toggles (`KeyToggleShow` by a pointer to the
member, the faces cycle as one function), the update interval, the image counter, the offset of the controls, the
window geometry when a window closes, the normalized clipping plane, the multi-threaded flag of macOS, and the camera
position of a camera-centric perspective view, which `ComputeZoomAll` and `ComputeZoomToItem` give back to their
caller instead of writing the settings; `KeyEvent::settingsView` is const. The lock per view is a
`std::recursive_mutex` in `RenderViewDataVSC` (`GetRenderStateMutex` of the base): the render thread holds it for a
frame (`Render` - a raytraced frame for its duration), a zoom, the auto rotation and each input callback, the Python
thread in `GetState`, `SetState`, `SetModelView`, `EnableView`, `DisableView` and the zoom functions without a window,
the main-thread raytracer while it copies the view; `RenderState` itself is unchanged, there is no copy under the lock.
The flags and counters of `PostProcessData` are `std::atomic`. `RaytraceBackend` owns a `Raytracer`, the global one
serves the Python thread, the re-entry guard `inSoftwareRenderer` is gone. The render thread no longer calls `exit()`:
a failed `glfwInit` or window sets `platform.error` and returns, and `StartRenderer` raises the Exudyn error in the
Python thread in both modes, as it did for the timeout. The user-function handshake (RG27.8.1, #4208): the render
thread waits on a condition variable of `PostProcessData` (`FinishUserFunctionDrawing` of the main thread clears the
request under its mutex and notifies) with a timeout of 500 ms, instead of sleeping in steps of 2 ms that the Windows
timer rounded to 15.6 ms: one build per frame with a user function (60 per second at the vertical sync, 32 before),
checked by `test_rendererUserFunctionHandshake.py`. Left: `FrameInput` (the backends read the service), the
setters of Python without a lock (above).

---

## 5. What happens to each C++ structure

| structure (file) | change | step |
|---|---|---|
| `GLLine`, `GLLine3`, `GLSphere`, `GLCircleXY`, `GLTriangle`, `GLTexturedTriangle`, `GLTriangle6` (`GraphicsData.h`) | unchanged | - |
| `GLText` | `char* text` -> offset into the character arena | 2 |
| `hMatrix4f`, commented members `isStatic`, `isRigid`, `transformation` | removed (replaced by `GLInstance`) | 2 |
| `GraphicsData` | + `glInstances`, + split cache, + character arena, + `Flatten`; lock semantics as 3.4 | 2, 3 |
| `BodyGraphicsData`, `BodyGraphicsDataList` (`VisualizationSystemContainer.h`) | builder of `GraphicsMesh`; the items hold `shared_ptr<const GraphicsMesh>` | 3 |
| `VisualizationSystem` | two `GraphicsData` (shown/building); `systemData`, `mainSystemUF` backlinks ("REMOVE") stay until a step removes them | 2 |
| `VisualizationSystemData` | unchanged | - |
| `PostProcessData` | flags `std::atomic` | 8 |
| `RenderState` (`VisualizationSystemContainerBase.h`) | camera math stays (shared, GL-free); + per-view lock; mouse fields filled by `ViewInput` | 8 |
| `VisualizationSystemContainerBase` | stays the renderer's view of the model; + `GetRenderStateMutex`; `UpdateGraphicsData` takes the settings it reads (the snapshot lives in the service: `SnapshotSettings`, `ChangeSettings`) | 8 |
| `VisualizationSystemContainer`, `RenderViewDataVSC` | + `MeshStore` access; image request data unchanged | 3 |
| `RenderView`, `RenderViewList` (`GlfwClient.h`) | -> `ViewWindow`, array in `RendererService` | 4 |
| `GlfwRenderer` (static) | -> `RendererService` + `GlfwPlatform` + `InputController` + `LegacyGLBackend` | 4-7 |
| `RenderStateMachine`, `RendererMode` (`GlfwClientBase.h`) | split into `ViewInput` (per view) and `SelectionState` | 5 |
| `DrawImageRGBA` (`GlfwClientBase.h`) | -> `ViewWindow::PresentImage`, texture per view | 7 |
| `GetGraphicsDataStatic`, `AddRuler`, `ItemColorBarData` (`Raytracing.cpp`) | move to `OverlayBuilder` (they are not raytracer code) | 6 |
| `Raytracer` and its structs (`Raytracing.h`) | instance per backend; no GL calls; `SensorTraceLines` to `OverlayBuilder` | 7, 8 |
| `BitmapFont` (`GlfwClientBitmapText.h`) | shared CPU font; dead `DrawString` with `glBitmap` removed | 1 |
| `OpenGLText` (`GlfwClientText.h`) | into `LegacyGLBackend` | 7 |
| `TextureStore`, `Texture` | unchanged (process-wide, versioned); GPU copies per backend | 7 |
| `ScopePlot::*`, `RendererControls::*` | unchanged (CPU); their drawing via `OverlayGraphics` | 6 |
| `IconBar` (namespace) | unchanged (CPU images); layout and hit testing from `GlfwRenderer` move to `OverlayBuilder`/`InputController` | 6 |
| `KeepXErrorHandler`, `RendererThread`, `ScopedIdleOperation` | into `GlfwPlatform`, unchanged | 4 |
| `EXUvis::AddBodyGraphicsData` (`VisualizationPrimitives.cpp`) | + `AddBodyGraphicsDataInstance`; the copying variant stays for `Flatten` | 3 |
| `EXUvis::SplitTriangles6`, `SplitLines3` | called once per build (3.5) | 2 |
| `rendererPythonInterface.cpp` queues | owned by `UIBridge`, unchanged semantics | 4 |
| `MainRenderer` (`MainSystemContainer.cpp`, `SC.renderer`) | unchanged API; calls `rendererService` | 4 |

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

## 7. Tests

- The graphics fingerprints (`python/testing/graphicsReferences`, `test_graphicsRegression.py`,
  `test_graphicsMiniExamples.py`) are the contract of `GetGraphicsData`; they must not change. `CheckBrickTransformations`
  checks the rigid-body transformation through the flattened output, so it also checks `Flatten`.
- New in step 1: legacy OpenGL images (hidden window), so that steps 3-8 can show that the drawing is unchanged.
- New in step 3 (in `test_rendererImages.py`): the image with `useMeshInstances = False` equals the default; a
  `SetObjectParameter` of the brick's `graphicsData` during the running renderer draws the new mesh (the reference
  `openGL_modified.png`) and keeps no dead mesh or cache entry (`exudyn.special.renderer.numberOfMeshes` and
  `numberOfMeshDisplayLists` as before the change).
- Performance models: the build time and the frame time for many rigid bodies, recorded like the solver timings.

---

## 8. Decisions

Agreed by the maintainer (2026-12-14): the item member as `shared_ptr<const GraphicsMesh>` (3.2); the legacy image test
of step 1 with a hidden window, run locally and skipped where no GL context can be created; the group as proposed in
section 6 (RG27), with #4169-#4171 in step 1; `exudyn.special.renderer.useMeshInstances` as the temporary switch of
step 3, so that one build compares both paths.
