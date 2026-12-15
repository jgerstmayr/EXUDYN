# The modern renderer: sokol_gfx on OpenGL first, then Direct3D 11 and Metal

The design of a new realtime renderer for Exudyn, which replaces the OpenGL 1.x renderer once it draws everything the
old one draws. It plugs into the `RenderBackend` interface and uses the meshes and instances of the refactoring,
[rendererRefactoring.md](rendererRefactoring.md), which comes first. This note gives the way to go; the options that
were weighed are in the sources (2026-12-13):

- `tmp/Renderer2.0/renderingModern.md` - the first evaluation: the API options (own OpenGL, Vulkan, WebGPU, bgfx,
  sokol_gfx, Diligent), the quality techniques with references, the phases;
- `tmp/Renderer2.0/inventory.md` - today's code;
- `tmp/Renderer2.0/sokolTest/README.md` - the prototype: sokol_gfx (commit c5c5f3b3, 2026-12-13) with GLFW on GL and
  D3D11, measured on this machine (NVIDIA RTX, AMD iGPU, WARP).

| part | state | plan |
|---|---|---|
| sections 1-6 | design, agreed by the maintainer (2026-12-14) | group RG28 of the plan 1.15: M0-M10 of section 7 are RG28.1-RG28.11, after RG27.1-RG27.3 |
| section 8 | the later features, kept with priorities | parts of the group or later groups |
| section 9 | where the renderer can fail during the transition | the safeguards are parts of M0, M1, M7 |
| section 10 | decisions of the maintainer | - |
| M0 | built (RG28.1, 2026-12-14): what is built is `docs/dev/internals/renderer.md` section 12; the X11 glue is compiled, not run; Wayland is untested | - |
| M1 | built (RG28.2, 2026-12-14): `ModernBackend`, `useModern` with the fallback below GL 4.1, the views 1-3 without a context of their own; the static overlay and the pixel overlays stay legacy until M3 | - |
| M2 | built (RG28.3, 2026-12-14): the primitive arrays, textures, contour colors, edges, `facesTransparent` as the alpha cap; lines 1 px wide through `glLineWidth` (quads come with M8); no shadows, depth sorting or normals (M5) | - |
| M3 | built (RG28.4, 2026-12-14): the texts from an atlas of the bitmap font, the static overlay in the pass of the frame, the pixel overlays through `RenderBackend::DrawOverlay`; the line text (`general.useBitmapText = False`) is not drawn | - |
| M4 | built (RG28.5, 2026-12-14): the ID target (RGBA32UI, the depth as float bits) read back around the mouse through a framebuffer object, `RenderBackend::SelectItem`; the highlight on the CPU; the clipping plane in the fragment shaders; `exudyn.special.renderer.SelectAt` for tests | - |
| M5 | built (RG28.6, 2026-12-15): a shadow map per light with a shadow (`openGL.advanced.shadowMapResolution`, 3x3 PCF with a comparison sampler), the strength of `light*.shadow` kept; a positional light inside the scene gets a wide frustum, what lies outside twice the scene size around the center of the view casts no shadow; the depth sorting over all triangles of a system (the instances flattened), the spheres transparent too | - |
| M6 | built (RG28.7, 2026-12-15): `RenderBackend::BeginImage`/`EndImage`, the frame into an offscreen target of `exportImages.imageSize` with the overlays, read back through a framebuffer object; the PNG encoded in a worker thread for both renderers; the raytraced view keeps its path | - |
| M7 | done (RG28.8, 2026-12-15): the normals, the line text and the flat shading drawn; the default build has the modern renderer on Windows and Linux (`useModern = True`), macOS keeps the legacy renderer until Metal; the image tests of each renderer against its own references, both measured in `perfGraphicsRigidBodies.py`; tested on Windows and Linux (WSLg); **the legacy renderer stays as the fallback** (maintainer 2026-12-15, D21): M8 and M9 keep the GL window path, M10 waits | - |
| M8 | done (RG28.9, 2026-12-15): the platform layer `ModernPlatform` with the Direct3D 11 implementation (the device, WARP where asked for or without a GPU, a swapchain per window, the read-backs) and the GL one; the shaders in `shaders/modern.glsl`, compiled by the stage `shaderEmitter.py` (sokol-shdc, a development tool) into the generated header; Direct3D 11 is the default on Windows, `exudev build --modern-gl` keeps the GL backend there; the legacy renderer draws in GL windows (`useModern = False`, or no device). Open: the lines of the scene 1 px wide on D3D11 (#4210, quads), the image tests on CI (#4211, the workflow is the maintainer's) | - |

**Priority.** A sustainable, stable renderer at parity with today's comes first; the quality features of the first
evaluation (section 8) come after parity and never at the cost of stability.

---

## 1. The decisions

1. **API layer: `sokol_gfx.h`** (one header, zlib license, vendored and pinned in `include/sokol/`, updated only as a
   deliberate step - its API had breaking changes in 2025 and 2026). It is a thin layer of buffers, images, shaders,
   pipelines and passes over OpenGL, Direct3D 11, Metal, WebGPU and (new) Vulkan; all rendering techniques stay
   Exudyn code.
2. **OpenGL first, the other backends by a switch, not by a rewrite.** The question "a newer OpenGL now, sokol later"
   has one answer: sokol's OpenGL backend *is* the newer OpenGL (GL 4.1 core features, GLSL 410). Code written against
   OpenGL 3.3/4.1 directly would have to be written a second time for sokol; code written against sokol on its GL
   backend moves to Direct3D 11 or Metal by a compile switch (`SOKOL_GLCORE` -> `SOKOL_D3D11` / `SOKOL_METAL`) and the
   shaders of that backend. The prototype shows sokol's GL backend running in the context Exudyn creates today (a
   compatibility context, GL 4.6 on NVIDIA), next to the legacy fixed-function drawing, even in one frame.
3. **Backends in this order**: OpenGL on all platforms (Windows, Linux; macOS 4.1 core) -> **Direct3D 11 as the default
   on Windows** (better drivers on Intel iGPUs, WARP for remote desktop, VMs and image tests without GPU) -> **Metal on
   macOS** (OpenGL there is deprecated and frozen at 4.1). Vulkan only when sokol's backend has matured, and only if
   Linux needs it.
4. **One GL context for all views** (prototype question 2): sokol keeps one global VAO, global FBOs and one state cache,
   which do not survive shared contexts on all drivers. The windows of views 1-3 are drawn with the context of the
   main window: on Windows created with `GLFW_NO_API` and given the pixel format of the main window
   (`wglMakeCurrent(dc, ctx)` + `SwapBuffers(dc)`); on Linux created with an unused context of their own, which gives
   them the visual of the main context (a window without API has the default visual of the screen, which a
   multisampled context does not accept), then `glXMakeCurrent` with the main context; on macOS the GL views use
   `NSOpenGLContext setView`, until Metal replaces them). This is platform glue of about 100 lines per OS, in one file
   per platform. With D3D11 and Metal: one device, one swapchain per window - no glue.
5. **Shaders**: GLSL 410 written by hand for the GL backend phase (a handful of shaders: meshes, lines, points/spheres,
   text, overlay, ID pass, shadow depth). Since the D3D11 backend (M8) the shaders are annotated GLSL
   (`src/Graphics/shaders/modern.glsl`) compiled offline by `sokol-shdc` into the GLSL/HLSL header
   `src/Autogenerated/modernShaders.h`, committed as a generated file and regenerated by the stage
   `shaderEmitter.py` of `tools/generators` (development tool only, found through `SOKOL_SHDC` or the PATH; the
   build needs no shader compiler). MSL joins the languages with Metal (M9).
6. **No new settings group.** The renderer is invisible to the user: `openGL.*` keeps its meaning ("the realtime
   renderer": lights, line width, multisampling, shadow, transparency, textures), whatever the backend. A new feature
   adds members to `openGL` or `openGL.advanced`. The materials are `raytracer.material0..9` as today (`VSC::materials`),
   so a material looks alike in the raytracer and in the modern renderer. Per view, `view*.camera.useRaytracer` selects
   the raytracer as today.
7. **The legacy renderer stays during the transition** behind the interface, selected per process (section 2). When
   it is removed is decided after M7, from the tests of the modern renderer on all platforms with GL 4.1: if they show
   problems, the legacy renderer stays as the fallback also while D3D11 and Metal come (M8, M9), which then need the
   GL window path next to the D3D11/Metal one (section 2).

---

## 2. Selecting the renderer, and the transition

| phase | build | run time |
|---|---|---|
| development (steps M1-M6) | compile switch `EXUDYN_MODERN_RENDERER` (in `BasicDefinitions.h`, off by default; `exudev build --modern-renderer`); a build with it has both renderers | `exudyn.special.renderer.useModern = True` before `renderer.Start()` chooses the modern one for all views of the process; default False |
| parity (M7, done) | the switch on by default on Windows and Linux (`exudev build --no-modern-renderer` without); macOS without it until Metal (its GL backend needs a core context, in which the legacy renderer cannot draw) | default `useModern = True` where the build has it; `False` brings back the legacy renderer |
| D3D11 (M8, done) / Metal (M9) | backend chosen at compile time per platform (Windows D3D11 with `EXUDYN_MODERN_D3D11`, `exudev build --modern-gl` for its GL backend; macOS Metal; Linux GL) | the legacy renderer needs GL and cannot draw into D3D11 or Metal windows; it is the fallback (D21), so `useModern = False` creates GL windows with the legacy renderer and the default creates D3D11/Metal windows - two window paths in `RendererService::InitCreateWindow` and `CreateViewWindow`, chosen once per process before the first window (`modernWindowsWithoutAPI`); where the device cannot be made, the GL path with the legacy renderer and a warning |
| removal (M10) | legacy code and `EXUDYN_MODERN_RENDERER` removed; the time is the maintainer's decision, after the modern renderer has proven itself on all platforms and backends (D21) | `special.renderer.useModern` deprecated |

Why per process and not per view: the renderer of a view is chosen when its window and resources are created; a
per-view switch of the realtime renderer would double every resource cache and gains nothing for the user. The per-view
choice that users have today - realtime or raytracer - stays per view.

Why `exudyn.special` and not `visualizationSettings`: it is an experimental flag for the transition and acts outside
the solver (CLAUDE.md, *the common way*); it disappears with the legacy renderer. The `visualizationSettings` are not
merged or renamed.

---

## 3. Architecture of `ModernBackend`

```
ModernBackend : RenderBackend
  SokolContext            sg_setup once per process (one GL context / one D3D11 device), sg_shutdown at the end;
                          all sg_* calls in the render thread (prototype question 2c)
  GpuMeshCache            per GraphicsMesh (meshID): vertex + index buffers of faces and edges, created at first use,
                          dropped when the mesh dies
  GpuTextureCache         per TextureStore entry and version
  FrameBuffers per view   instance buffer (stream), dynamic buffers for the primitive arrays (stream),
                          offscreen targets for export, the ID target, the shadow maps
  Pipelines               mesh (lit, per-pixel), mesh edges, lines (screen-space quads), points/spheres, text,
                          overlay (2D), ID pass, shadow depth
```

Frame of one view (the order of today's `Render3Dobjects`, so that images match):

1. background (gradient as today), camera from `RenderState` (the shared, GL-free camera code);
2. opaque pass: instances (one draw per mesh with its instances), the primitive arrays of flexible bodies and items
   uploaded per frame into stream buffers (triangles, split triangles6, textured triangles), spheres, circles;
3. edges and lines (face edges, mesh edges, lines, split lines3, sensor traces);
4. transparent pass: transparent faces sorted per instance and per item as today's `depthSorting`;
5. texts in 3D (bitmap font as a texture atlas from the existing `BitmapFont`, the same glyphs as today);
6. overlay: `OverlayGraphics` of the refactoring (static overlay, scopes, controls, icon bar) in pixel coordinates;
7. on request: the ID pass at 1x for a click (picking), read-back of the frame for an image.

---

## 4. Parity: what the legacy renderer does, and how the modern one does it

| legacy (inventory section 4) | modern, at parity (M2-M6) |
|---|---|
| `glBegin` per triangle, colors and normals per vertex | indexed buffers per mesh; stream buffers for the per-frame primitives |
| 4 fixed-function lights, Gouraud, one shininess (`SetGLLights`) | the same 4 lights and parameters per pixel (Blinn-Phong), `materialShininess`/`materialSpecular` as today; the material mapping of section 8 later |
| contour colors decoded at draw time | the same decoding in the shader (`DecodeContourColor` constants) |
| display lists for spheres by resolution | a sphere mesh per resolution, instanced |
| `GLCircleXY` tessellated per frame | a circle line strip, instanced |
| stencil shadow volumes per triangle and light | shadow map per light with `shadow > 0` (hard, with PCF); the shadow strength of `light*.shadow` kept |
| `faceTransparencyGlobal`, CPU depth sort | the same per-item sort; order-independent transparency later |
| `GL_SELECT` picking | ID target (R32UI) at 1x, one pixel read back (prototype: exact, < 0.1 ms) |
| clipping by whole-triangle culling on the CPU | a clip plane in the shaders (exact cut, as the raytracer draws it) - a visible improvement, wanted; the cut shows the surface triangles only, the quantities in the interior of finite elements on the cut face are a later feature |
| bitmap text, textured quads per character | one atlas texture of the same bitmap font, one draw per text batch |
| textures (`TextureStore`, `GL_REPLACE`/`MODULATE`, mask) | the same modes in the shader |
| `glReadPixels` from the back buffer | offscreen target of the requested size, read back through the native handle (prototype question 4), PNG in a worker thread |
| multisampling (`openGL.multiSampling`) | MSAA render target with resolve |
| highlight of the selected item, edges modes, face normals | the same, by flags per instance or per primitive range |

---

## 5. Platforms and threads

| platform | backend | windows of views 1-3 | threads |
|---|---|---|---|
| Windows | D3D11 (since M8, `ModernD3D11.cpp`; WARP without a GPU or with `useSoftwareDevice`), GL with `--modern-gl` | D3D11: a swapchain per window; GL: one context, WGL glue | render thread as today (windows, events and drawing in it) |
| Linux | GL | one context, GLX glue (to be tested: Mesa, NVIDIA; Wayland through GLFW's EGL path) | as today |
| macOS | GL 4.1 core (M1-M7), Metal (M9) | GL: `NSOpenGLContext setView`; Metal: a `CAMetalLayer` per window (an Objective-C file) | single-threaded as today (main-thread rule of Cocoa) |
| no window | raytracer as today; later offscreen with D3D11/WARP or EGL | - | Python thread |

The GL context of the modern renderer is requested as GL 4.1 core where available (macOS requires it), else the default
context (the prototype ran in the default compatibility context). The entry points beyond GL 1.1 that Exudyn's own
code calls are loaded through `glfwGetProcAddress` (`ModernGL::Load`); sokol_gfx loads its own. The vendored `glad`
of `include/glfw/deps` is not used: it is generated for GL 3.2 and lacks the sampler binding of GL 3.3 that the
hand-over to the legacy drawing unbinds (M0).

---

## 6. Tests

- The image test of the refactoring (legacy, hidden window) gets a modern variant: the same models, the same size,
  compared with the legacy images by a tolerant metric for parity (M7), and with their own references afterwards.
- D3D11 with WARP renders without a GPU (M8: `test_modernRenderer.py` draws the scene on WARP as well); the image
  tests on the Windows CI runners are the maintainer's step in the workflow (#4211).
- Performance models: frame time and build time for many rigid bodies, particles, an FE mesh, per backend.
- The graphics fingerprints are unaffected: they test the graphics data, not the renderer.

---

## 7. Steps (group RG28: Mk is RG28.(k+1))

| step | content | effort |
|---|---|---|
| M0 | sokol_gfx vendored (pinned commit, license file), `EXUDYN_MODERN_RENDERER` switch, `exudev build --modern-renderer`; the GL loader; one-context glue for Windows and Linux; the prototype's sequence for legacy and sokol in one context kept as a test | M |
| M1 | `ModernBackend` skeleton: instances and meshes, the 4 lights per pixel, background, camera, multi-view; `special.renderer.useModern` | M |
| M2 | the primitive arrays: triangles (+ split triangles6), textured triangles, lines (+ lines3), spheres, circles, contour colors, edges | M |
| M3 | texts (bitmap atlas), overlay (`OverlayGraphics`: static overlay, scopes, controls, icon bar), sensor traces | M |
| M4 | picking by the ID target; highlight; clipping plane in the shaders | S-M |
| M5 | shadows (shadow maps with PCF), transparency as today | M |
| M6 | image export (offscreen, any size, read-back, PNG in a worker thread), `RedrawAndGetImage` | S-M |
| M7 | parity: image tests against legacy, performance models, tests on Windows, Linux and macOS GL 4.1; the modern renderer becomes the default; the decision when the legacy renderer goes | M |
| M8 | D3D11 backend: `sokol-shdc` stage in `tools/generators`, swapchains per window, WARP; default on Windows; image tests on CI; the GL window path kept for the legacy renderer if it stays the fallback | M-L |
| M9 | Metal backend on macOS (Objective-C glue, `CAMetalLayer`) | M-L |
| M10 | removal of the legacy renderer, at the time decided after M7; cleanup review | M |

The quality features of section 8 follow M7 as their own steps, each with a setting in `openGL` and off where it costs
much.

---

## 8. Later features, kept from the first evaluation (with priorities)

From `renderingModern.md` sections 5 and 9; none is needed for parity. Priority P2 after M7, P3 later.

| feature | gain | priority |
|---|---|---|
| per-pixel physically based shading with the mapping of `VSettingsMaterial` (roughness from shininess, specular as F0, reflectivity, emission) | the raytracer's materials in realtime | P2 |
| soft shadows (PCSS with `lightRadius` of the raytracer), contact shadows | similar penumbrae as the raytracer | P2 |
| ambient occlusion (SSAO/GTAO) | contact regions and cavities readable | P2 |
| anti-aliased lines with constant pixel width, mesh edges by barycentric coordinates | crisp lines at any zoom, HiDPI | P2 |
| impostor spheres and cylinders (exact surface, exact depth) | particles: 10^5-10^6 interactively | P2 |
| progressive accumulation when the view stands still (jittered AA, soft shadows, AO), also for exported images | quality images in a fraction of a second | P2 |
| native 6-node triangles and 3-node lines evaluated in the vertex shader (instanced refinement patches); beams as swept tubes | 6 nodes per element instead of k^2 flat triangles | P2 |
| order-independent transparency (weighted blended; depth peeling for images) | transparency without sorting artefacts | P3 |
| image-based lighting from a procedural sky, tone mapping, sRGB output | nicer metal and light falloff | P3 |
| SDF text (stb_truetype, an embedded open font), Unicode symbols | scalable text, HiDPI, video | P3 |
| normal, roughness and height maps; planar reflection of a floor; procedural ground textures | surface detail | P3 |
| GPU path tracer in compute shaders with a two-level BVH shared with the CPU raytracer | raytracer images interactively | P3 |
| Dear ImGui for the overlay and an in-window settings editor | replaces hand-written controls; a dependency decision | P3, needs a decision |
| WebGPU/browser target | Jupyter in the browser | not planned |

---

## 9. Where the renderer can fail during the transition

The user never gets a build in which no renderer works: the legacy renderer is the default until M7 and stays
selectable until M10, and the raytracer and `GetGraphicsData` do not depend on the realtime renderer. The places where
the modern renderer can draw nothing, and what prevents a user from being left without a picture:

| where | what fails | safeguard |
|---|---|---|
| M1-M6 | the modern renderer is incomplete: before M3 no texts or overlay, before M4 no picking, before M5 no shadows, before M6 no image export | only in builds with `EXUDYN_MODERN_RENDERER` and `useModern = True`; the default stays legacy |
| M7, Windows | no GL 4.1 context: old Intel iGPUs, Remote Desktop without GPU (GL 1.1 of Windows), some VMs | context creation checked at `Start()`; below GL 4.1 the legacy renderer is taken with a warning (automatic fallback, M1) |
| M7, Linux | the one-context glue for views 1-3 (GLX; Wayland through EGL) is untested; Mesa without GPU gives llvmpipe (GL 4.5, slow) | tested in M0 on X11 and Wayland; a failure of the glue closes views 1-3 with a warning, view 0 still draws |
| M7, macOS | a core context has no fixed-function drawing, so the legacy and the modern renderer cannot share a context there (prototype); untested on this machine | the renderer is chosen before the first window (`useModern` read at `Start()`, a later change warns); the macOS test of M7 needs a Mac |
| M8, M9 | a D3D11/Metal build: the legacy renderer cannot draw into these windows | the legacy renderer is the fallback, so the GL window path stays in the build (section 2): `useModern = False` and a failed device both take it; WARP draws D3D11 without a GPU (M8: tested) |
| the refactoring, steps 4, 7, 8 | the client is moved from statics to objects, the backends behind an interface, the threads changed: a mistake can stop the legacy renderer itself | each step lands only with the legacy image test of its step 1 and the suite; macOS (single-threaded mode) needs a test on a Mac per step |

---

## 10. Decisions of the maintainer (2026-12-14)

Decisions 1-6 of section 1, the exact clipping plane, the removal of the legacy renderer decided after M7 (decision 7),
the automatic fallback to the legacy renderer with a warning when no GL 4.1 context can be created (in M1), the groups
RG27 and RG28.

**2026-12-15 (after M7)**: the legacy renderer stays as the fallback of the modern one (`useModern = False`, the
automatic fallback) through M8 and M9; its removal (M10) is not scheduled (D21). The reason beyond the safeguards of
section 9: platforms without OpenGL 4.1, such as the Raspberry Pi, keep a renderer; the legacy renderer may lose
features over time, it stays a fallback and not a second full renderer.

**2026-12-15 (after M8)**: the maintainer's notes - the modern renderer works excellently on Windows; the open
questions of section 11 are to be planned: the default of `depthSorting`, the materials, the settings of the
raytracer that the modern renderer could realize, the resolution of the shadow maps under zoom.

---

## 11. Beyond parity: the settings the modern renderer adds, and the open questions (2026-12-15)

What the legacy renderer never had and the raytracer has, and what the parity steps left as they were. Each item
names the way to go and the step it would become; the steps are proposals until the maintainer approves them
(CLAUDE.md rule 10) - they are listed, not added to the plan.

**Depth sorting on by default.** `openGL.advanced.depthSorting` is False because the sort of the legacy renderer is
slow (display lists give way to a sorted triangle soup on the CPU). The modern renderer sorts all triangles of a
system including the instances (M5) at a cost that stays small for the scenes with transparency; a scene without
a transparent face pays nothing when the sort is skipped. Proposal: the modern renderer sorts whenever the frame
has a transparent face (`facesTransparent`, an alpha below 1 in a color, a material with transparency) and
ignores the flag; `depthSorting` keeps its meaning for the legacy renderer only, its description says so. The
flag goes with the legacy renderer (M10). Later, order-independent transparency (section 8) removes the sort
itself. Step: M11, S.

**Materials.** Today a face selects a material of the raytracer by the fourth value of its color, 1000 + the index
(`Raytracing.h`, `materialOffset`; `graphics.material.indexChrome` and `materialIndex=` of the graphics
functions), the base color of the material where the red value is negative; the raytracer decodes it per hit
(`ColorRGBA2MaterialColor`) and never interpolates the fourth value between vertices. The realtime renderers
clamp the alpha to 1, so a material face is opaque in the view and gets the material only in the raytraced image.
The encoding has no problem for the modern renderer as long as the index is decoded where the contour colors are
decoded, on the CPU when the vertices and instances are filled (`FillInstance`, `AppendTriangles`: an alpha of
1000 or more becomes a material index in a separate vertex attribute or instance field, the alpha of the
material takes its place; the index is flat, never interpolated), and the ten `raytracer.material0..9` go into a
uniform block of the fragment shader (`VSettingsMaterial`: base color, specular, shininess, reflectivity,
roughness, transparency, emission). Storing the materials in a channel of their own inside C++ (a material index
per vertex in `GraphicsData`, the colors plain RGBA) would change `GraphicsData`, the Python conversion and the
raytracer for no gain in the shading; it becomes worth it only if the float encoding causes trouble - it has not
(the index is exact in a float up to 2^24, and the raytracer has used it since 1.9). Proposal: keep the encoding,
decode it on the CPU as the contour colors, shade the materials in the fragment shader. Step: M12 (with the
shading below), M.

**The settings of the raytracer in the modern renderer.** The user sets the lights, materials and the look once,
for the raytracer and the realtime view; what the modern renderer can realize of them, and how:

| setting | the raytracer | the modern renderer (proposal) | step |
|---|---|---|---|
| `raytracer.material0..9`: base color, specular, shininess, roughness, reflectivity, emission, transparency | per hit | per pixel: a physically based shading with the mapping of section 8 (roughness from shininess and roughness, specular as F0, emission added, transparency as the alpha of the sorted pass; reflectivity as a reflection of the sky and the background only - no mirror images of the scene) | M12, M |
| `openGL.light*.lightRadius`, `raytracer.lightRadiusVariations` | soft shadows by sampling the disk of the light | percentage-closer soft shadows (PCSS) on the shadow map: the penumbra width from the light radius and the distance between occluder and receiver, the number of taps from `lightRadiusVariations`; `openGL.advanced.shadowMapResolution` stays | M13, M |
| `raytracer.ambientLightColor`, `openGL.light*.ambient` | the ambient term | the same term today; ambient occlusion (SSAO, section 8) darkens it in cavities and contacts, a setting `openGL.advanced.ambientOcclusion` off by default | later, P2 |
| `raytracer.backFaceColor` | faces seen from the back in one color | the same in the fragment shader (`gl_FrontFacing`), a parity gap today | M11, S |
| `raytracer.reflectionSamples`, the sharp and blurred reflections, the refraction | traced | not in realtime beyond the sky reflection above; a planar reflection of the floor is a later feature (section 8, P3) | - |
| fog, the background of the raytracer | per ray | fog as a depth blend to the background color in the fragment shader; the gradient background stays | M11, S |
| `raytracer.multiSampling`, `imageSizeFactor` | supersampling of the image | `openGL.multiSampling` (MSAA) today; the progressive accumulation of section 8 for still views and images | later, P2 |

The settings keep their groups (`openGL` for the realtime renderer, `raytracer` for the raytracer; what both read is
documented in both); no new group (decision 6). The realtime view then shows what the raytraced image will show,
except reflections and refraction.

**The resolution of the shadow maps under zoom.** The shadow map of a light covers twice the scene size around the
center of the view (M5), at `shadowMapResolution` texels: zoomed in, a texel of the map covers many pixels of the
window and the shadow edges blur; as the camera moves, the texel grid of the map moves with the center of the
view, so the edges flicker. Not fixed at once; the way to go, in two parts:

1. **Fit and snap** (M14, S-M): the box of the light is fitted to what is visible - the intersection of the view
   frustum with the bounding box of the scene, transformed into the frame of the light - instead of twice the
   scene size, so that a zoomed-in view gets all texels for what it shows; and the box is moved in whole texels
   only (the origin snapped to the texel grid in light space), so that a moving camera does not move the shadow
   edges - the standard technique of stable shadow maps. The directional lights get this in full; a positional
   light keeps its frustum around the visible part.
2. **Cascades** (later, P2): for large scenes seen from close (a vehicle on a long track) one map cannot serve both
   the foreground and the distance; two or three cascaded shadow maps split the view depth, each fitted and
   snapped, the fragment shader picks the cascade by depth and blends at the border. A setting
   `openGL.advanced.shadowCascades` (1 today).

Proposed steps, to be approved: M11 depth sorting by default in the modern renderer, the back-face color and the
fog (S); M12 materials and physically based shading (M); M13 soft shadows PCSS (M); M14 the shadow maps fitted
and snapped (S-M). M11-M14 would be RG28.12-RG28.15 after M9 (Metal), or before it since none needs a Mac.
