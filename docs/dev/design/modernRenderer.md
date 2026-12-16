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
| section 11 | beyond parity: the settings of the raytracer in the modern renderer, the shadows under zoom, the texts, a settings group | M11-M14 approved (2026-12-15): RG28.12-RG28.15, before M9 |
| section 12 | the raytracer on the GPU (M15) | noted, not planned |
| M0 | built (RG28.1, 2026-12-14): what is built is `docs/dev/internals/renderer.md` section 12; the X11 glue is compiled, not run; Wayland is untested | - |
| M1 | built (RG28.2, 2026-12-14): `ModernBackend`, `useModern` with the fallback below GL 4.1, the views 1-3 without a context of their own; the static overlay and the pixel overlays stay legacy until M3 | - |
| M2 | built (RG28.3, 2026-12-14): the primitive arrays, textures, contour colors, edges, `facesTransparent` as the alpha cap; lines 1 px wide through `glLineWidth` (quads come with M8); no shadows, depth sorting or normals (M5) | - |
| M3 | built (RG28.4, 2026-12-14): the texts from an atlas of the bitmap font, the static overlay in the pass of the frame, the pixel overlays through `RenderBackend::DrawOverlay`; the line text (`general.useBitmapText = False`) is not drawn | - |
| M4 | built (RG28.5, 2026-12-14): the ID target (RGBA32UI, the depth as float bits) read back around the mouse through a framebuffer object, `RenderBackend::SelectItem`; the highlight on the CPU; the clipping plane in the fragment shaders; `exudyn.special.renderer.SelectAt` for tests | - |
| M5 | built (RG28.6, 2026-12-15): a shadow map per light with a shadow (`openGL.advanced.shadowMapResolution`, 3x3 PCF with a comparison sampler), the strength of `light*.shadow` kept; a positional light inside the scene gets a wide frustum, what lies outside twice the scene size around the center of the view casts no shadow; the depth sorting over all triangles of a system (the instances flattened), the spheres transparent too | - |
| M6 | built (RG28.7, 2026-12-15): `RenderBackend::BeginImage`/`EndImage`, the frame into an offscreen target of `exportImages.imageSize` with the overlays, read back through a framebuffer object; the PNG encoded in a worker thread for both renderers; the raytraced view keeps its path | - |
| M7 | done (RG28.8, 2026-12-15): the normals, the line text and the flat shading drawn; the default build has the modern renderer on Windows and Linux (`useModern = True`), macOS keeps the legacy renderer until Metal; the image tests of each renderer against its own references, both measured in `perfGraphicsRigidBodies.py`; tested on Windows and Linux (WSLg); **the legacy renderer stays as the fallback** (maintainer 2026-12-15, D21): M8 and M9 keep the GL window path, M10 waits | - |
| M8 | done (RG28.9, 2026-12-15): the platform layer `ModernPlatform` with the Direct3D 11 implementation (the device, WARP where asked for or without a GPU, a swapchain per window, the read-backs) and the GL one; the shaders in `shaders/modern.glsl`, compiled by the stage `shaderEmitter.py` (sokol-shdc, a development tool) into the generated header; Direct3D 11 is the default on Windows, `exudev build --modern-gl` keeps the GL backend there; the legacy renderer draws in GL windows (`useModern = False`, or no device). The lines of the scene are quads of their width on every backend (RG28.9.1, #4210); `general.useBitmapText` deprecated, the line text removed (RG28.9.3, #4212). The image tests on CI: the job `renderer_images` of wheels.yml, WARP on Windows, llvmpipe on Linux (RG28.9.2, #4211) | - |
| M9 | built (RG28.10, 2026-12-15), the test on a Mac open: `ModernMetal.mm` - the sokol implementation, the default Metal device, a `CAMetalLayer` per window, the passes of a frame into images of the window copied into the layer at `Present` (sokol presents a Metal swapchain at the end of every pass), autorelease pools around the passes, the read-backs through blits on sokol's queue, the self-test; `ModernPlatform::WindowTarget` instead of `Swapchain`, `ColorFormat` (BGRA8 on Metal); the shaders also in the Metal shading language; compiled on Windows and Linux only so far | - |
| M11 | done (RG28.12, 2026-12-15): the transparent faces always sorted (`depthSorting` for the legacy renderer only), the transparent instances and spheres with them, nothing sorted in a frame without transparency; the back-face color and the fog of the raytracer in the fragment shaders, the fog checked against the raytracer's image | - |
| M12 | done (RG28.13, 2026-12-15): the full list of materials as rows of a float texture, shaded as by the raytracer (base color, alpha, highlights, emission, reflectivity towards `backgroundColorReflections`); no mirror image, roughness or refraction | - |
| M13 | done (RG28.14, 2026-12-15): percentage-closer soft shadows for a light with `lightRadius` > 0 and `raytracer.lightRadiusVariations` > 1 (the default), the penumbra of the raytracer's light disk; 16 + 37 samples per light and pixel | - |
| M14 | done (RG28.15, 2026-12-15): the box of a directional light fitted to the visible part of the scene (the view rays between the depths of the scene size around the center), its size in steps of 2^(1/8), snapped to its texels; the frustum of a positional light fitted to the same points unless the light lies among them; tenfold zoomed, the shadow covers the raytracer's pixels to 0.5 % (4 % before). Not fitted: the depth of the visible part, which the projection onto the light plane widens - cascades (`shadowCascades`, section 11) would narrow it | - |
| M14+ | done (RG28.16, 2026-12-15): up to 3 cascades along the depth of the view, fitted to the intersection of the view frustum with the box of the scene; the bias of the map a length at the receiver with an offset along the normal (the shadow of a positional light attached to its caster, the same image at the scales 1e-3, 1 and 1e3); the penumbra from the harmonic mean of the blocker gaps, 37 points on a golden-angle spiral; textures with mipmaps, anisotropic filtering and the edges of sharp texels smoothed | - |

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
| macOS | Metal (since M9, `ModernMetal.mm`); GL 4.1 core with `--modern-gl` (the legacy renderer cannot draw in a core context) | Metal: a `CAMetalLayer` per window, drawn into images of the window and copied into the layer at `Present` | single-threaded as today (main-thread rule of Cocoa) |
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
  tests run on CI in the job `renderer_images` of wheels.yml (WARP on Windows, llvmpipe under Xvfb on Linux).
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

**2026-12-15 (section 11)**: M11-M14 approved as RG28.12-RG28.15, done before M9 (Metal), since none needs a Mac.
The materials of the modern renderer are the full list of `SC.renderer.materials`, not only the ten of the settings.
`general.useBitmapText = False` (the line text) is removed from both renderers, the flag deprecated and ignored
(RG28.9.3). A settings group of the modern renderer is proposed, not decided (section 11). The realtime path stays
as planned - compatibility and speed; the raytracer may move to the GPU later (section 12, M15), noted, not planned.

---

## 11. Beyond parity: the settings the modern renderer adds, and the open questions (2026-12-15)

What the legacy renderer never had and the raytracer has, and what the parity steps left as they were. Each item
names the way to go and its step; M11-M14 are approved (2026-12-15) and are RG28.12-RG28.15 of the plan.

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
shade the materials in the fragment shader with the full list of materials (below). Step: M12 (with the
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
2. **Cascades** (done in RG28.16): for large scenes seen from close (a vehicle on a long track) one map cannot
   serve both the foreground and the distance; up to three cascades split the view depth of the intersection of
   the view frustum with the box of the scene, each fitted and snapped, the fragment shader picks the cascade by
   depth, without a blend at the border. No setting: fewer cascades for a shallow view. The bias of the map is a
   length at the receiver, with an offset along the normal, not a depth of the map.

**The full list of materials.** `raytracer.material0..9` are the ten materials a user edits in the settings; the
list the raytracer reads is `SC.renderer.materials` (`VisualizationSystemContainer::materials`, its first ten copied
from the settings before each image, `CopyMaterialsFromVisualizationSettings`), which `Set` extends beyond ten. The
modern renderer reads the same list, of any length: a small float texture with one row per material (base color
and alpha, specular and shininess, emission and reflectivity, roughness and the index of refraction), made anew
when the list changes, read by `texelFetch` in the fragment shader - a uniform block would limit the number. An
index beyond the list takes the last material, as the raytracer does.

**The texts.** The modern renderer draws the texts as the legacy renderer does, from the same bitmap font (one font
of 64 pixels, `characterBitmap.cpp`, scaled), now as one atlas texture; the line text of `general.useBitmapText =
False` is removed from both renderers (RG28.9.3). Alternatives without a larger library, in the order of their gain
for the cost:

1. **A signed distance field of the bitmap font**: computed once at startup from the 64-pixel glyphs (an exact
   distance transform, about 100 lines, no dependency), sampled with a smooth step in the fragment shader - crisp
   texts at every size and zoom, outlines and a shadow of the text as options; the same glyphs.
2. **Mipmaps of the atlas**: the small texts without the aliasing of a minified 64-pixel font; a few lines, but
   blurrier than 1.
3. **stb_truetype** (one header, public domain) with an embedded open font (DejaVu Sans, about 700 kB): any size,
   Unicode symbols (Greek letters, arrows) - the only way to new glyphs; the size of the wheel grows by the font.

1 is the proposal (section 8 lists the SDF text as P3); 3 only if Unicode symbols are wanted.

**A settings group of the modern renderer (proposal, maintainer's question 2026-12-15).** Decision 6 keeps the
renderer invisible: `openGL` is the realtime renderer, whatever the backend. With the legacy renderer staying as the
fallback (D21) and more settings to come that only the modern renderer reads, a sub-structure
`visualizationSettings.openGL.modernRenderer` would show the user which settings the fallback ignores. The rule
would be: a setting that the raytracer and the modern renderer share stays where it is (`raytracer.material*`,
`raytracer.globalFog*`, `raytracer.advanced.backFaceColor`, `openGL.light*.lightRadius`); a setting that only the
modern renderer reads goes into `openGL.modernRenderer`:

| setting | today | in the group |
|---|---|---|
| `shadowMapResolution` | `openGL.advanced.shadowMapResolution` | moved, the old name forwarded with a deprecation |
| `shadowCascades` | - | not needed: up to 3 cascades of section 11, fewer for a shallow view |
| `softShadows` | - | the PCSS of M13 on or off without changing `lightRadius`, which the raytracer reads |
| `ambientOcclusion`, `accumulation` | - | the P2 features of section 8 |

M11-M14 add no setting of their own (they read the settings above and the shared ones), so the decision is not
needed before them; it is needed with the first setting that only the modern renderer reads. Recommendation: the
group, introduced with that setting, with decision 6 changed accordingly.

**sokol-shdc and the wheels.** The shaders are compiled by the generator stage into the committed header
`modernShaders.h`; the build of a wheel, locally and on CI, needs no shader compiler. Only a developer who changes
`shaders/modern.glsl` needs the sokol-shdc binary (WORKFLOW.md).

Steps, approved 2026-12-15: M11 the transparent faces always sorted in the modern renderer, the back-face color and
the fog (S, RG28.12); M12 the materials of the raytracer (M, RG28.13); M13 soft shadows PCSS (M, RG28.14); M14 the
shadow maps fitted and snapped (S-M, RG28.15); all before M9 (Metal).

---

## 12. The raytracer on the GPU (M15, noted 2026-12-15, not planned)

The realtime renderer rasterizes: shadows, reflections and refractions are approximations there (shadow maps, the
reflection of the background), which is right for everyday use, robotics and demos - fast and compatible down to
OpenGL 4.1. Images and videos of the quality of the raytracer need rays; the CPU raytracer gives them, at seconds
per image.

**The hardware ray tracing** of today's graphics cards (DXR, Vulkan ray tracing, Metal ray tracing) accelerates the
traversal of a BVH and the ray-triangle tests, and is reachable only through Direct3D 12, Vulkan or Metal 3 - another
API generation than Direct3D 11 and OpenGL 4.1, with acceleration structures and ray-generation shaders of its own,
not covered by sokol. It would be a fourth platform layer with heavy dependencies, without a fallback on Linux
without Vulkan or on a Raspberry Pi. Not the way.

**The way: the raytracer as a compute shader** of the modern renderer. A ray tracer needs no ray-tracing cores: the
scenes of Exudyn have at most a few million triangles, and a compute shader that walks a BVH in a GPU buffer traces
an image with reflections, refraction and soft shadows in tens of milliseconds on a mid-range GPU, where the CPU
raytracer needs seconds. sokol_gfx has compute passes and storage buffers, and sokol-shdc compiles compute shaders
in the stage of M8, so the infrastructure carries over; the scene buffers of the modern renderer feed both modes.

- The images of the CPU raytracer - its materials, shadows, reflections, refraction, fog - in the window, nearly
  interactive, with progressive accumulation while the view stands still; images and videos at any size.
- The CPU raytracer stays the reference and the path without a GPU.
- Requirements: Direct3D 11 (feature level 11, WARP too), OpenGL 4.3 on Linux, OpenGL ES 3.1 on the Raspberry Pi 4
  and 5; macOS only with Metal (M9).
- The BVH and the GPU buffers are shared with the acceleration of the future contact module (RG18), which needs the
  same structures; the raytracer on the GPU follows that work. Possibly Windows first.
- The user switches as today, `view*.camera.useRaytracer`, with a setting whether it runs on the GPU.

## 13. The transparent triangles sorted on the graphics card (noted 2026-12-16, RG28.12.2)

**Built** (2026-12-16, #4233; how it works: docs/dev/internals/renderer.md section 12). Different from the way below:
the triangles are collected and uploaded every frame (keeping them on the GPU while the graphics data do not change
is left: collecting and uploading are the 14 ms of the CPU that remain at 500k triangles); the compute pass writes
an index buffer, drawn with the mesh pipeline, instead of vertex pulling; the blocks of the radix sort have 4096
keys, the rank in a chunk of 256 counts the bits of a mask per digit. The radix passes cost no measurable time.

**Now** (RG28.12.1): every frame with a transparent face collects the transparent triangles of the system into one
vertex list (the instances flattened, `FlattenInstancesIfNeeded`), sorts them back to front on the CPU by a radix
sort of the depths of their centers, uploads the sorted vertices and draws them in one call. The Panda scene with 4
robots and `facesTransparent` (506k triangles): 31 ms per frame, of which about 7 ms collect, 10 ms sort and move
the vertices, the rest upload and draw; the opaque scene 16 ms.

**The way** (maintainer 2026-12-16): the renderer sorts by itself where the graphics API offers compute shaders -
Direct3D 11 (feature level 11, WARP too) and Metal - and keeps the CPU sort on OpenGL, whose shaders are compiled
for 4.1 (the level of macOS), which has no compute shaders.

- The transparent triangles stay in a GPU buffer that is uploaded when the graphics data change, not every frame.
- A compute pass per frame computes the key of each triangle (the depth of its center in the view, the bits of the
  float made monotone as in `SortTriangles`) and sorts the keys with the triangle indices by a stable radix sort
  (8 bits per pass, a histogram and a prefix sum per pass in storage buffers).
- The draw reads the sorted indices: the vertex shader takes the triangle and the corner from `gl_VertexIndex`
  and the vertices from the storage buffer (vertex pulling), so that no index buffer is written on the CPU.
- Stable like the CPU sort, so that both give the same order for equal depths and the same image: the image tests
  run on both paths and compare them with each other.
- The CPU sort stays the path of OpenGL, and of Direct3D 11 if the device refuses the compute pass; a switch in
  `exudyn.special.renderer` forces it, for the tests and to compare.
- Order-independent transparency (section 8) is not this step: it changes the image where transparent layers of
  different colors overlap.

**The test** of transparency, on both paths: three overlapping transparent quads of different colors and alphas at
different depths, created in two orders, the colors at their overlaps checked against the back-to-front blending
computed in the test; a transparent instance and a transparent sphere between them; the GPU path against the CPU
path to the pixel tolerance of graphicsRegression.
