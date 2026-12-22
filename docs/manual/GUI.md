(sec-graphicsvisualization)=
# Renderer, graphics and visualization

Everything about what you see: the window the renderer opens, the view it shows, the
images and animations it can save, and how to draw your own geometry. The renderer draws
the visualization state of the `MainSystem` `mbs` into a 3D window, and more than 200
parameters control what it draws, see
{ref}`sec-overview-basics-visualizationsettings`.

(sec-graphics-rendererwindow)=
## The renderer window

The window itself, and everything that is operated in it. For the raytracer, which draws the same model offline and at a higher quality, see {ref}`sec-overview-basics-raytracing`.

(sec-overview-basics-renderer)=
### Renderer and 3D graphics

A 3D renderer is attached to the simulation. Visualization is started with  `SC.renderer.Start()`, see the examples and tutorials.
In order to show your model in the render window, you have to provide 3D graphics data to the bodies. Flexible bodies (e.g., FFRF-like) can visualize their meshes. Further items (nodes, markers, ...) can be visualized with default settings, however, often you have to turn on drawing or enlarge default sizes to make items visible. Item number can also be shown.
Finally, sensor traces (trajectories) can be shown in the render window, see the `VisualizationSettings` in  {ref}`sec-visualizationsettingsmain`.

The renderer uses a window of a library called GLFW, which is platform-independent, and draws into it with the
modern renderer (Direct3D 11 on Windows, Metal on macOS, OpenGL 4.1 on Linux, through sokol_gfx) or with the
OpenGL 1.x renderer, which draws the same scene and is the fallback where no device or no OpenGL 4.1 context can be
made (a warning says so). `exudyn.special.renderer.useModern = False` before `SC.renderer.Start()` chooses the
OpenGL 1.x renderer on purpose, `exudyn.special.renderer.hasModernRenderer` says whether the build has the modern
one and `modernBackend` which backend it draws with. On Windows without a GPU (a remote desktop, a virtual machine)
the modern renderer draws with the software rasterizer of Direct3D 11 (WARP), which
`exudyn.special.renderer.useSoftwareDevice = True` also chooses on purpose. The settings of
`visualizationSettings.openGL` apply to both; the modern renderer draws shadows from shadow maps
(`openGL.advanced.shadowMapResolution`), soft with the light's `lightRadius`, always sorts the transparent faces,
draws the materials, the fog and the back-face color of the raytracer, cuts the clipping plane exactly and exports
images of any size (`exportImages.imageSize`). The renderer serves to check a model and to present its motion: the
modern renderer keeps the meshes of the bodies on the graphics card, so that scenes of more than ten million triangles
are drawn interactively, given enough graphics memory.

 **Note**:

- For closing the render window, press key 'Q' or Escape or just close the window.
- There is no way to contruct models inside the renderer (no 'GUI').
- Fewer triangles still draw faster: coarser STL meshes, fewer segments of spheres and cylinders (`general.sphereTiling`,
  `general.cylinderTiling`), in particular with the OpenGL 1.x renderer.
- After `visualizationSettings.general.reallyQuitTimeLimit` seconds a 'do you really want to quit' dialog opens for safety on pressing 'Q' or Escape while a simulation runs; pressing the key a second time within 2 seconds quits without it, also without tkinter. To close the window with its close button while a simulation runs, you need to click a second time after `reallyQuitTimeLimit` seconds (usually 900 seconds).

 Here are the **main features of the renderer**, using keyboard and mouse, for details see {ref}`sec-graphicsvisualization`:

- press key H to show help in renderer
- move model by pressing left mouse button and drag
- rotate model by pressing right mouse button and drag
- for further mouse functionality, see {ref}`sec-gui-sec-mouseinput`
- change visibility (wire frame, solid, transparent, ...) by pressing T
- zoom all: key A
- open visualization dialog: key V, see {ref}`sec-overview-basics-visualizationsettings`
- open Python command dialog: key X, see {ref}`sec-overview-basics-commandandhelp`
- show item number: double click on graphics element with left mouse button; a single click only activates the window,
  or selects with `interactive.advanced.selectionDoubleClick = False`
- show item dictionary: click on graphics element with right mouse button
- for further keys, see {ref}`sec-gui-sec-keyboardinput` or press H in renderer
- raytracing mode, see {ref}`sec-overview-basics-raytracing`

Depending on your model (size, place, ...), you **may need to adjust the following general visualization** and `openGL` **parameters** in `visualizationSettings`, see {ref}`sec-visualizationsettingsmain`:

- change window size
- light and light position; switch `openGL.lightPositionsInCameraFrame` to switch between model-fixed or camera-fixed lights
- shadow (turned off by using shadow=0; turned on by using, e.g., a value of 0.3) and shadow polygon offset; shadow slows down graphics performance by a factor of 2-3, depending on your graphics card
- visibility of nodes, markers, etc. in according bodies, nodes, markers, ..., `visualizationSettings`
- move camera with a selected marker: adjust `trackMarker` in `visualizationSettings.interactive`

**NOTE**: changing `visualizationSettings` is not thread-safe, as it allows direct access to the C++ variables.
In most cases, this is not problematic, e.g., turning on/off some view parameters my just lead to some short-time artifacts if
they are changed during redraw. However, more advanced quantities (e.g., `trackMarker` or changing strings) may lead to problems,
which is why it is strongly recommended to:

- set all `visualizationSettings` **before start of renderer**

(sec-gui-sec-mouseinput)=
### Mouse input

The following table includes the mouse functions; it is generated from the one table of bindings in
`exudyn.misc.keyBindings`, which the help dialog of the render window shows as well:

```{include} /docs/generated/mouseBindings.md
```

Current mouse coordinates can be obtained via `SystemContainer.renderer.GetMouseCoordinates()`.

The item selected by the double click is returned by `SC.renderer.GetItemSelection()` as `[mbs number, ItemType,
index, depth]`, and `SC.renderer.GetSelectionPosition()` returns the point `[x, y, z]` in global coordinates on the
surface of that item at the selected pixel, or `None` if nothing was selected - for example to find which face of a
part drawn as one ground object was clicked. Both renderers take the point from their depth buffer; the OpenGL 1.x
renderer takes the nearest depth within 3 pixels around the mouse, so on a surface seen at a slant its point may lie
up to about one pixel in front of the surface.

#### 6D mouse

Graphics engines, especially in CAD and finite elements allow input of special 3D or 6D mouse devices.
There is a basic interface for so-called 3D mouse / 6D mouse or space mouse, allowing to map the 6D joystick to translation and rotation,
see `visualizationSettings.interactive.useJoystickInput` and similar options.
The interface only works, if the device maps 6 coordinates to the joystick input of GLFW (tested with 3DCONNEXION mouse).

(sec-gui-sec-keyboardinput)=
### Keyboard input

The following table includes the keyboard shortcuts available in the window; it is generated from the
same table as the help dialog, which opens with the key **H**:

```{include} /docs/generated/keyBindings.md
```

**Keys that macOS takes.** macOS keeps some keys of the render window for itself, so that they do not reach it (from
the default shortcuts of macOS, *System Settings - Keyboard - Keyboard Shortcuts*, not checked on every version):

- the top row of an Apple keyboard sends its special functions - F1 and F2 the brightness, **F3 Mission Control**
  (it switches to the overview of the windows and desktops), F4 Spotlight or Launchpad, F5 the dictation or the
  keyboard light, F7 to F12 the media and the volume - unless **fn** is held or *Use F1, F2, etc. keys as standard
  function keys* is switched on in the keyboard settings; then **F2**, **F3** and **F5** reach the renderer, except
  F11 (*Show Desktop*);
- **CTRL+F2** (*Move focus to the menu bar*), **CTRL+F3** (*Move focus to the Dock*) and the other CTRL+F1 to CTRL+F8
  of keyboard navigation, also with fn;
- **CTRL+LEFT**, **CTRL+RIGHT** (*Move a space left/right*), **CTRL+UP** (*Mission Control*) and **CTRL+DOWN**
  (*Application windows*): the small steps of the arrow keys; and CTRL+1 to CTRL+7 where *Switch to Desktop n* is on.

Their functions are reached by the icon bar: the icon **mouse coordinates** switches the mouse coordinates (F3), with
SHIFT the model view parameters (CTRL+F3) and with CTRL the renderer diagnosis (CTRL+F2), the icon **ruler** the ruler
(F5); the model view is stored also by the button *store view* of the visualization settings dialog (key V),
and ignoring the keys (F2) is `interactive.ignoreKeys` there. A shortcut of macOS can also be switched off in the
keyboard settings, so that the key reaches the renderer again.

(sec-gui-rendererdiagnosis)=
#### Renderer diagnosis

CTRL+F2 shows three lines in the status line of the view, and CTRL+F2 again hides them; for example for a ground with
two spheres and three bodies under gravity, whose loads are drawn as arrows, in a real-time simulation:

```
renderer: modern renderer, Direct3D 11 (feature level 11.1) / NVIDIA GeForce RTX 5090 / samples 1; window 1024x768, scaling 1
frames/s: 31.9 (draw 0.17 ms), graphics updates/s: 31.9 (build 0.02 ms)
scene: 176 triangles (instances 48, spheres 128), 51 lines, 1 texts, 4 instances
```

- **renderer**: the modern renderer with its backend and graphics device (Direct3D 11, Metal or OpenGL 4.1), the
  OpenGL 1.x renderer with the version and the graphics card of its context, or the raytracer, which a view uses with
  CTRL+R; then the size of the window in pixels and its display scaling;
- **frames/s**: the frames the window draws per second and the time the CPU takes to draw the scene of one frame
  (the graphics card may still work after it); **graphics updates/s**: how often the graphics data of the systems is
  built anew from the state of the simulation, and the time of a build. Both are measured over half a second. The
  frames follow `general.graphicsUpdateInterval` (keys 1 to 5) and are fewer than the updates where drawing takes
  longer; a paused or finished simulation draws without updates;
- **scene**: what the renderer draws of the scene of the view, each primitive once (not again for the shadows or
  the selection): the **triangles** of the faces - with those of the bodies drawn as instances of their meshes and of
  the spheres at their tiling - the **lines** - lines, the segments of the circles, the edges of the faces, the
  sensor traces and the spheres drawn as points -, the **texts** of the items and the **instances**. The counts follow
  `showFaces`, `showFaceEdges`, `showLines` and the other switches of the scene of the view; the status line, the
  coordinate system and the icon bar are not counted.

`SC.renderer.GetDiagnosis()` gives the same as a dictionary, with the counts also without a render window.
CTRL+F2 and the icon bar switch the visualization setting `window.showRendererDiagnosis` of the view
(`view0.window.showRendererDiagnosis` for the first one), which a script, the settings dialog and a stored
configuration set as well - on macOS, where the system may take CTRL+F2, the setting shows the diagnosis from the start:

```python
SC.visualizationSettings.view0.window.showRendererDiagnosis = True
```

(sec-gui-sec-iconbar)=
### Icon bar

When the mouse comes near the right border of the render window without a button pressed, an icon bar folds in;
it folds out shortly after the mouse leaves it. With the raytracer, whose frames are slow, it appears and disappears
at once. Each icon does what its key does, and the mouse over an icon shows what it
does and the key.

Four icons have a **second layer**: when the mouse stays 0.3 seconds on one of them, a row of icons of the same size
opens to its left, at its height. The row stays while the mouse is on it, and closes when the mouse goes to another
icon of the bar or 0.3 seconds after it went elsewhere; it is shown only where the window is wide enough for it. A
click on the icon itself does what its tooltip says: nothing for the views, and the dialog of the visualization
settings for display and contour plot, with only the groups of the icon expanded. From the top:

- **quit**: closes the renderer, as ESCAPE;
- **zoom all** (A) and **zoom to a region**: after the icon, two clicks into the window are the corners of the
  region, which then fills the window (a right click cancels); dragging a rectangle with the left mouse button and
  SHIFT held does the same without the icon; CTRL+A zooms to the selected item;
- **views**: the second layer has the views in the planes XY, YX, YZ, ZY, XZ and ZX and the 3D view (CTRL+1,
  CTRL+4, CTRL+3, CTRL+6, CTRL+2, CTRL+5, CTRL+7); with SHIFT, the view in a plane from behind;
- **ruler** (F5) and **mouse coordinates** (F3); with SHIFT the model view parameters (CTRL+F3), with CTRL the
  renderer diagnosis (CTRL+F2), see {ref}`sec-gui-rendererdiagnosis` - the keys that macOS takes;
- **display**: the second layer switches the **lines**, **edges** and **faces** of the scene, **transparent faces**
  and the **shadow** - 0.25 for `openGL.light0`, or no shadow of any light; a click on the icon opens the dialog of
  the visualization settings with `camera`, `scene` and `window` of the view of the window expanded;
- **contour plot**: the second layer sets `contour.outputVariable` to none or to Position $p$, Displacement $u$,
  DisplacementLocal ${}^b u$, Velocity $v$, Acceleration $a$, CurvatureLocal ${}^b\kappa$, ForceLocal ${}^b f$,
  TorqueLocal ${}^b\tau$, StressLocal ${}^b\sigma$ or StrainLocal ${}^b\varepsilon$, where $b$ marks the body frame;
  the icon shows the symbol of the current one; a click on the icon opens the dialog of the visualization settings
  with the group `contour` expanded; a component the new variable does not have becomes -1;
- **contour component**: the second layer sets `contour.outputVariableComponent`: -1 for the norm (Mises for a
  stress, eq for the equivalent strain), then x, y, z of a vector, xx, yy, zz, yz, xz, xy of a stress or strain in
  the Voigt order, 0, 1, ... of coordinates, and 0 / x, 1 / y, ... where the kind of the variable is not clear; the
  icon shows the current component, a click takes the next one. A new variable or component starts the range of
  the contour plot anew;
- **graphics update interval**: each click takes the next of 0.02, 0.1, 0.5, 2 and 100 seconds (keys 1 to 5) and,
  sorted in, the interval the model set when the bar was first drawn; the icon shows the number of the current one
  in this list and the tooltip the list;
- **show nodes, bodies, connectors, markers, loads, sensors** (N, B, C, M, L, S); with SHIFT, their numbers
  (CTRL+N, ...), which the icon marks with #;
- **scopes**: the sensor values plotted in the window, see {ref}`sec-gui-scopes`;
- **visualization settings**: opens the dialog, as V;
- **CFG0** to **CFG3**: switch to one of the four configurations stored in `~/.exudyn/config.json`, to
  its settings and its model view, as far as it stores them; CTRL and the icon store the current
  settings and model view in it, see {ref}`sec-usersettings-storedconfigurations`.

An icon that switches something on is drawn pressed while it is on. Only OpenGL draws the bar: it is part of the
saved images of the window, as far as it is shown, only if `visualizationSettings.general.iconBar.showInImages` is True
(default False), and never part of the images the raytracer makes without the window, as it is shown only for the
mouse. The tooltips have the size of the version string, `window.globalFontSize` times 0.75 at the display scaling.
`visualizationSettings.view0.window.showIconBar` (per view: `view1`, ... for the other views) switches it off. The
other settings of the bar, in `visualizationSettings.general.iconBar`, hold for all views: `scaling` scales the icons
relative to the display scaling of the monitor times `general.displayScaleFactor` - they are made smaller where the
window is not high enough for all of them -, `foldDistance` sets how near to the border the mouse must come,
`timeout` how many milliseconds the bar stays after the mouse left it, and `startTime` how many milliseconds it is
shown when the window opens.

(sec-gui-scopes)=
### Scopes

A scope plots stored sensor values in a region of the render window, faster than matplotlib and as part of the
saved images, so that an animation of the solution viewer shows the plots with the model. Each view has three
scopes, `visualizationSettings.view0.window.scope0`, `scope1` and `scope2` (`view1`, ... for the other views), shown
with `window.showScopes` or the scope icon of the icon bar. OpenGL and the raytracer draw them alike, so that they
are in the saved images of the window and in those of the raytracer, with `visualizationSettings.interactive.controls.showInImages`
(default True) as the buttons, sliders and labels, which are drawn over them, see {ref}`sec-gui-controls`; a window
with the raytracer has them in its frames anyway.

- **The sensors** of a scope are rows of integers, `[sensorY, componentY]` for a component over time, or
  `[sensorY, componentY, sensorX, componentX, mbsNumber]`, with `sensorX = -1` for the time; `componentY = -1` plots
  all components. `[[0, 1], [2, 3]]` plots component 1 of sensor 0 and component 3 of sensor 2, the components
  counted from 0 without the time. Only sensors with `storeInternal=True` keep their values; for another one, the
  console and the window say once that it is not shown.
- **The legend** writes the name of the sensor and, for a sensor of more than one component, the component:
  `m0.Pos-X`, and `m0.Pos-Y over m0.Pos-X` for a line over another sensor; a sensor name that says what it measures
  makes the legend. A sensor with `componentNames`, one name per value, shows these instead: `bearing-mu`,
  `bearing-h0` for a `SensorUserFunction` named `bearing` with `componentNames=['mu','h0']`; `PlotSensor` takes
  them as well.
- **Without any sensor list** in the three scopes of the view, they show the first three sensors of mbs 0 that store
  their values, one per scope, with all their components - a look at the results without a setting.
- **The values** are those up to the visualization time, as the sensor traces show them; `timeHistory` limits them
  to the last seconds, and a plot over time then scrolls. `minMaxX` and `minMaxY` fix the ranges, both 0 fits them
  to the values. Over time, `xResolution` values are drawn per pixel of the width (1 by default); more are reduced
  to the minimum and the maximum of each pixel column, so that peaks stay. Over another sensor every stored value is
  drawn, and with `xResolution` below 1 every (1/`xResolution`)-th, e.g. every 5th for 0.2.
- **The place and the axes** of each scope: `location`, `[[xmin, ymin], [xmax, ymax]]` relative to the window from
  its top left corner (the defaults are the right third of the width, a third of the height each, so that the three
  scopes fill the height), `useGrid`
  (0, 1 at the ticks, 2 also at the sub-ticks), `xLabel`, `yLabel` and `showLegend`. The label of the vertical axis is
  drawn upwards left of the tick labels: `yLabel`, or if it is empty the output variable that all lines of the scope
  show, such as `Position` or `Velocity Y`; lines of different variables, loads and user function sensors get none.
- **Logarithmic axes**: `logX` and `logY` make an axis logarithmic, for a quantity over several decades such as a
  Stribeck curve, the friction coefficient over the speed. The ticks are at the decades, labeled as on a linear axis
  (`0.001`, `100`, `1e+05`), every 2nd or 5th decade where the labels would not fit, with sub-ticks at 2 to 9 times
  them; where fewer than two decades are in the range, the sub-ticks are labeled as far as they fit, and a range of
  less than a decade with fewer than three labels gets the ticks of a linear axis. Values <= 0 are left out, and a
  line breaks there; over time on a logarithmic horizontal axis the values from the first positive time are drawn.
  `minMaxX` and `minMaxY` are values, e.g. `[0.01, 100]`; a range with a value <= 0 is fitted to the positive values.
  The margin of a fitted range, the zoom and the drag with the mouse act on the logarithms.
- **The look of all scopes** is in `visualizationSettings.sensors.scopes`: `backgroundColor`, `frameColor`,
  `axesColor`, `lineWidth` and `fontSizeFactor`, the font size relative to `window.globalFontSize` of the view. The
  lines take 16 colors, the first seven those of `PlotSensor`, and are dotted beyond 16 lines and dashed beyond 32.

```python
SC.visualizationSettings.view0.window.showScopes = True
SC.visualizationSettings.view0.window.scope0.sensors = [[sPosition, 1], [sVelocity, 1]] #y-components over time
SC.visualizationSettings.view0.window.scope1.sensors = [[sVelocity, 1, sPosition, 1, 0]] #velocity over position
SC.visualizationSettings.view0.window.scope1.xLabel = 'position (m)'
```

**Static graphics** in the coordinates of the graph - a threshold, an analytic reference, a marked value - are set
with `SC.renderer.scopes`, see {ref}`sec-rendererscopes`: one list of dicts of the types `'Line'` (a polyline,
with a `name` also in the legend), `'Text'` and `'Point'` (a circle of `radius` pixels), each with the `view` and the
`scope` it belongs to, its `color` and whether it is drawn in `front` of the sensor lines. They are clipped to the
plot and do not change the automatic range; they are not settings and stay until `ClearGraphics()` or `SC.Reset()`.
On a logarithmic axis the points are given as values and placed at their logarithms; the segment between two points
is straight in the plot, a line breaks at a point with a value <= 0, and a text or a point there is left out.

```python
SC.renderer.scopes.SetGraphics([
    {'type': 'Line', 'points': [[0, 0.5], [10, 0.5]], 'color': [1, 0, 0, 1], 'name': 'limit'}, #view 0, scope 0
    {'type': 'Text', 'position': [0.2, 0.55], 'text': 'limit', 'color': [1, 0, 0, 1]},
    {'type': 'Point', 'position': [0, 0], 'radius': 5, 'scope': 2}])
```

`scopeExample.py` plots a double pendulum while it is simulated - the heights over the last 5 seconds, a velocity,
and the paths of the masses with the circle of the first mass and the reach of the second as static lines - and
shows the same plots in the solution viewer afterwards.

**Zoom and move a scope**: while the simulation is idle - paused with SPACE, finished, or the solution viewer
stopped, so that no new state arrives -, the mouse wheel over the plot of a scope zooms it about the mouse, with SHIFT
only the horizontal axis and with CTRL only the vertical one, and dragging with the left mouse button moves its lines.
The tick labels follow; on a logarithmic axis the zoom and the drag act on the logarithms. A double click on the
scope, a new state of the simulation, or a change of the `location`, `minMaxX`, `minMaxY`, `logX` or `logY` of the
scope shows the ranges of its settings again; the zoomed ranges are kept in the render state of the view, not in the
settings. Outside the scopes, or while the simulation runs, the mouse acts on the model as before.

(sec-gui-controls)=
### Buttons, sliders and labels

Buttons and sliders drawn in the render window, as the icon bar, let a model be changed while it is simulated,
without a separate dialog, and labels show a value while it runs. `SC.renderer.AddButton`, `SC.renderer.AddSlider`
and `SC.renderer.AddLabel` add one and return its ID:

- **location** `[[x0, y0], [x1, y1]]`, its corners relative to the window from its top left corner, so that it
  scales with the window; the **text** is centered, its capital letters in the middle of the element (of a slider
  above its track), in **fontSize** points as `window.globalFontSize`, scaled with the display scaling; **color** is
  the color of the text and **backgroundColor** that of the element, whose alpha value is its transparency; what is
  not given (None) is taken from `visualizationSettings.interactive.controls`, `fontSize` (12), `textColor` and `backgroundColor`,
  when the element is added;
- a text wider than its element is drawn in full, centered on the element and kept inside the window: it runs beyond
  the frame, which keeps the location of the element as the mouse area does, with a thin halo in the background color
  of the element, so that it stays readable on the scene;
- a **button** is a push button, which sends 1 when it is released over it, or with `toggle=True` switches its state
  between 0 and 1;
- a **slider** has a value in `minMax`, which follows the mouse while it is dragged, and which the mouse wheel over
  it moves by 1/100 of its track (1/1000 with CTRL); `format` writes the value after the text and a space, a
  Python format with `{}` or `{:.Nf}`, `{:.Ne}`, `{:.Ng}` (default `'= {:.3g}'`); with `log=True` the position on the track is the logarithm of the value,
  each decade equally long, for a range over several decades such as a speed from 0.1 to 30000 rpm (`minMax` positive);
  its text and the user function get the value itself;
- a **label** is a text without state, which takes no mouse; `SetControlText` changes its text, as that of a button
  or slider.

All elements call **one user function**, `SC.renderer.SetControlUserFunction(f)` with `f(controlID, data)` and
`data = [state, 0, 0]`: 0 or 1 for a button, the value of a slider, and 0 for each label after a frame that shows a
label, so that the function can update its text; an image without a window that shows the labels,
`RedrawAndGetImage(useRaytracer=True)` with `controls.showInImages`, calls it for each label before it is drawn. As
the key press function, it is called in the main (Python) thread, from a queue that the renderer fills, while a simulation runs or in `SC.renderer.DoIdleTasks()`; of a slider
that is dragged only its last value waits. `SetControlState`, `GetControlState`, `GetControls`, `DeleteControl` and
`ClearControls` change and read them from Python; `SC.renderer.GetDictionary()` contains them, without the user
function.

The mouse acts on the icon bar first, then on the buttons and sliders, then on the scopes, and only then on the
model, so that a click on a button never rotates the model.

**Moving the elements**: `visualizationSettings.interactive.controls.offset` `[dx, dy]` (default `[0, 0]`), relative
to the window width and height with `dy` downwards, is added to the location of every element at every frame, for the
drawing, the raytraced images and the mouse; a script or the settings dialog moves all elements with it while the
window is open, and `GetControls()` gives the locations as they were added. Dragging any button, slider or label with
**CTRL + left mouse button** moves all elements together by setting `offset`; the element itself does not act, and a
part of the elements stays inside the window. The other settings of `interactive.controls` (`left`, `top`,
`columnWidth`, `rowHeight`, `rowGap`, `fontSize`, `textColor`, `backgroundColor`) act only when an element is added.

In the window, OpenGL draws the elements over each frame, also over a raytraced one. With
`visualizationSettings.interactive.controls.showInImages` True (default) they and the scopes are in every image: OpenGL draws them before the
frame is saved (the images of `exportImages` and `recordImagesInterval`, the solution viewer, `RedrawAndGetImage()`),
and the raytracer draws them into the images it makes without the window, `RedrawAndGetImage(useRaytracer=True)`,
with or without a started renderer. Both draw the same rectangles and texts, built once, so that the elements look
alike in both. With False, they and the scopes are on the screen only. The icon bar has its own flag,
`general.iconBar.showInImages` (default False), for the saved images of the window; whether the scopes are shown at all is
`window.showScopes`.

`exudyn.interactive.WindowControls` gives each element its own Python function and places the elements without a
location in a column at the left side of the window, below the texts of the renderer; its arguments `left`, `top`,
`columnWidth`, `rowHeight` and `rowGap` set the left and the upper edge of the column, its width, the height of each
element and the space between two of them, relative to the window, and `fontSize` the text of the elements; each
argument that is None (default) is the setting of the same name in `visualizationSettings.interactive.controls` (0.01,
0.25, 0.3, 0.07, 0.005 and 12 points), so that one setting changes the column of all `WindowControls`. With the color bar
of a contour plot shown, `top` must be about 0.5, so that the column does not overlap it; the value depends on the
aspect ratio of the window and the font sizes. The function of a label returns
its text; it is called after each frame that shows the label and before an image without a window that shows it, at
most once per `period` seconds if given, and by
`UpdateLabels()`. An error of the function after a frame is a warning (`renderer.callbackFailed`), given once with the
ID and the text of the label, which keeps its text, and again only after the function has succeeded in between;
`UpdateLabels()` raises it:

```python
from exudyn.interactive import WindowControls
controls = WindowControls(SC)
controls.Slider('stiffness', minMax=[100, 2000], value=500,
                function=lambda value: mbs.SetObjectParameter(oSpring, 'stiffness', value))
controls.Button('gravity', toggle=True, state=1,
                function=lambda state: mbs.SetLoadParameter(lGravity, 'loadVector', [0, -9.81*mass*state, 0]))
controls.Label(lambda: 'y = {:.3f} m'.format(mbs.GetSensorValues(sHeight)[1]))
```

`renderWindowControls.py` changes a mass on a spring-damper with sliders and buttons while it is simulated, and a
label shows its height.

(sec-overview-basics-visualizationsettings)=
### Visualization settings dialog

Visualization settings are used for user interaction with the model. E.g., the nodes, markers, loads, etc., can be visualized for every model. There are default values, e.g., for the size of nodes, which may be inappropriate for your model. Therefore, you can adjust those parameters. In some cases, huge models require simpler graphics representation, in order not to slow down performance -- e.g., the number of faces to represent a cylinder should be small if there are 10000s of cylinders drawn. Even computation performance can be slowed down, if visualization takes lots of CPU power. However, visualization is performed in a separate thread, which usually does not influence the computation exhaustively.

Details on visualization settings and its substructures are provided in {ref}`sec-visualizationsettingsmain`. These settings may also be edited by pressing 'V' in the active render window (does not work, if there is no active render loop using, e.g., `SC.renderer.DoIdleTasks()` ).
`python -m exudyn dialogs vis` opens the same dialog with no model and no renderer, which is the way
to look a setting up while writing the script; see {ref}`sec-commandline`.
The visualization settings dialog is shown exemplarily in {numref}`fig-visualizationsettings`.
Note that this dialog is automatically created and uses Python's `tkinter`, which is lightweight, but not very well suited if display scalings are large (e.g., on high resolution laptop screens). If working with Spyder, it is recommended to restart Spyder, if display scaling is changed, in order to adjust scaling not only for Spyder but also for Exudyn.

**Working in the dialog.** A setting is edited **in its cell**: select the row and type, or pick
from the list where the value is a `bool` or one of the Exudyn enumeration types; RETURN or
leaving the field applies the value, ESCAPE keeps the old one, and a double click toggles a
`bool`. Hovering a row shows its description, its type and, for a vector or matrix setting, its
size. Every change is applied immediately.

The row at the bottom holds the **line that sets the selected setting**, ready to be pasted into a
script, with a button that copies it:

```python
  SC.visualizationSettings.openGL.lineWidth = 2.0
```

A setting whose value differs from the Exudyn **default** is shown in colour, from the moment the
dialog opens, so that a model's own settings can be told from the rest. The button **diff & store...**
opens a window that lists the differences as the code that makes them, copies all of it at once, and
stores it; a choice at its top switches between three views:

- **differences to the defaults**: everything that differs from the defaults. A setting that
  `~/.exudyn/config.json` already stores is listed with the others and then named again under a
  comment saying so, because a stored setting *is* a difference to the default. **store in
  config.json** writes them into that file, so that every run starts with them — including the size
  and position of the render window, which are ordinary settings (`view*.window.renderWindowSize` and
  `renderWindowPosition`).
- **changes since opened**: everything changed since the dialog was opened.
- **window positions**: the size and position of every window that is open; **store in config.json**
  writes them, so that each opens where you left it: this dialog, the other interactive dialogs such
  as the `SolutionViewer`, the `PlotSensor` windows, and the render window - where it *is*, which
  becomes `view0.window.renderWindowSize` and `renderWindowPosition` in the file and in this dialog.

**reset**, **revert** and **undo** take changes back; ESCAPE or the close button of the window closes
the dialog. The visualization settings dialog has one more button, **store view**: it shows the code that gives a
script the current model view of the render window, as CTRL+F3 prints it,

```python
SC.renderer.Start()
SC.renderer.SetModelView(zoom=2.386449,
                         rotationVector=[-0.7689536,0.05280677,0.2063775],
                         centerPoint=[0.04670653,0.02902222,0])
```

to paste into the script, so that every run starts with this view; it writes no file.

Both storing buttons show exactly what they will write, and ask, before anything is written; see
[](#sec-usersettings). A geometry that **is** stored is used whenever a dialog opens, whatever
`visualizationSettings.dialogs.storeDialogPositions` says — that flag decides whether a dialog stores
*itself* when it closes.

To find a setting without knowing which folder it sits in, use the **find** field at the top or
press CTRL+F: it searches the names first and the descriptions second, RETURN or F3 steps to the
next hit, and the drop-down beside it lists the hits so that one can be picked.

The appearance of visualization settings dialogs may be adjusted by directly modifying `exudyn.misc.GUI` variables (this may change in the future). For example write in your code before opening the render window (treeEdit and treeview both mean the settings dialog currently used for visualization settings and partially for right-mouse-click):

```{include} /docs/generated/notebooks/snippets/visualization-dialogs.md
```

(fig-visualizationsettings)=
```{figure} /docs/figures/visualizationSettings.png
:width: 700

View of visualization settings
```

Note: Press 'V' in render window to open dialog.

The visualization settings structure can be accessed in the system container `SC` (access per reference, no copying!), accessing every value or structure directly, e.g.,

```{include} /docs/generated/notebooks/snippets/visualization-settings.md
```

(sec-overview-basics-commandandhelp)=
### Execute command and help

In addition to the Visualization settings dialog, a simple help window opens upon pressing key 'H'.
It is also possible to execute single Python commands during simulation by pressing 'X', which opens a dialog, saying 'Exudyn Command Window'.
Note that the dialog may appear behind the visualization window!
This dialog may be very helpful in long running computations or in case that you may evaluate variables for debugging.
The Python commands are evaluated in the global python scope, meaning that `mbs` or other variables of your scripts are available.
User errors are caught by exceptions, but in severe cases this may lead to crash.
To print values, always use `print(...)` to see the string representation of an object.

 Useful examples (single lines) may be:

```{include} /docs/generated/notebooks/snippets/visualization-commands.md
```

 You can also do quite fancy things during simulation, e.g., to deactivate joints (of course this may result in strange behavior):

```{include} /docs/generated/notebooks/snippets/visualization-deactivate.md
```

Note that you could also change `visualizationSettings` in this way, but the Visualization settings dialog is much more convenient.
Changing `simulationSettings` within the execute command is dangerous and must be treated with care.

Some parameters, such as `simulationSettings.timeIntegration.endTime` are copied into the internal solver's `mbs.sys['dynamicSolver'].it` structure.

Thus, changing `simulationSettings.timeIntegration.endTime` has no effect during simulation.
As a rule of thumb, all variables that are not stored inside the solvers structures may be adjusted by the `simulationSettings` passed to the solver (which are then not copied internally); see the C++ code for details. However, behavior may change in future and unexpected behavior or and changing `simulationSettings` will likely cause crashes if you do not know exactly the behavior, e.g., changing output format from text to binary ... !
Specifically, `newton` and `discontinuous` settings cannot be changed on the fly as they are copied internally.

(sec-graphics-modelview)=
## The model view

What the camera looks at, how a view is kept, and how it can be made to follow the model.

(sec-renderstate)=
### Render state

The system container function `SC.renderer.GetState()` returns a dictionary with current information on the renderer.
This information is updated whenever the renderer performs redrawing or when according changes in the renderer are performed.

After `SC.renderer.Start()`, `SC.renderer.GetState()` returns a dictionary such as this one - here of a renderer that
opened no window:

```{include} /docs/generated/notebooks/snippets/visualization-renderState.md
```

Most entries in `renderState` are having single precision due to compatibility with values entered in OpenGL.
The most typical scenario for using `SC.renderer.SetState(...)` is to restore a previous view or to start a simulation with a specific view, projection or similar. For exactly that case there is `SC.renderer.RestoreSavedState()`, which reads the state that `SC.renderer.Stop()` saved in `exu.sys` and returns `False` if there is none yet. Furthermore, mouse and joystick values can be used for interactive models.
Note that a simpler way to restore the model view is based on pressing CTRL-F3, to obtain the current model view values, see {ref}`sec-overview-basics-storingmodelview`.

There is a set of variables, which can be actively changed by calling  `SC.renderer.SetState(renderState)` with `renderState`
containing a modified dictionary:

- `centerPoint`: this is a 3D vector (list/numpy-array) containing the center point for the current view, in the coordinates of the view: a point $\pv$ of the model is at the center with `centerPoint` = $\Rm\tp \pv$, $\Rm$ = `modelRotation`; modifying this vector allows to track objects in you simulation, **however**, it is highly recommended to use `trackMarker` in `visualizationSettings.interactive` for tracking of objects!
- `rotationCenterPoint`: the centerpoint for rotation with mouse (pressing right button)
- `maxSceneSize`: this value is used in the 3D view, clipping objects nearer or farer than this size; also used for perspective view; computed automatically based on the model
- `zoom`: half the visible height of the view, a length: the window shows the model from `-zoom` to `+zoom` vertically around the center point, and `zoom` times the window ratio horizontally (in a model-centric perspective view: in the plane of the center point); larger values give smaller objects
- `boundingBox`: a list of two vectors `pMin` and `pMax`, representing the bounding box of the current view (rotated into the screen plane); thus, `pMax[0]-pMin[0]` is the width of the scene, `pMax[0]-pMin[0]` is the height of the scene, and `pMax[2]-pMin[2]` is the depth of the scene; this value cannot be set with `SC.renderer.SetState(...)`
- `modelRotation`: this is the $3 \times 3$ rotation matrix used for model rotation; changing this matrix allows to rotate the model in the view; overwriting modelRotation, centerPoint and zoom with stored values allows to reset to a certain (default) view
- `projectionMatrix`: the $4 \times 4$ matrix for camera projection (as a homogeneous transformation, according to classical OpenGL standard)

Note that other items in renderState are ignored when calling `SC.renderer.SetState(renderState)`. The read only variables in `SC.renderer.GetState()` are:

- `currentWindowSize`: contains current window size, which is different from default values in visualizationSettings, if window is scaled by user
- `currentWindowPosition`: the top left corner of the render window, as the window manager reports it — the OpenGL area, not the title bar. It follows the window while it is open, and setting it through `SC.renderer.SetState(...)` also sets `view*.window.renderWindowPosition`, as `currentWindowSize` does for the size
- `displayScaling`$^*$: contains display scaling (monitor scaling; content scaling) as returned by GLFW and Windows (always 1 on Linux); used internally in renderer to scale fonts
- `mouseCoordinates`$^*$: returns 2D vector of current mouse coordinates on screen
- `openGLcoordinates`$^*$: returns 3D vector of current mouse coordinates
- `joystickAvailable`$^*$: set True, if a special 6D mouse is available (only works for special hardware, e.g., 3Dconnexion space mouse)
- `joystickPosition`$^*$: contains current joystick position vector information
- `joystickRotation`$^*$: contains current joystick rotation vector information (linearized rotation angles)

$^*$Note that values with an asterisk are only available if the renderer has already been started using `SC.renderer.Start()`.

(sec-renderer-modelsize)=
### Tiny and huge models

`ZoomAll` and the automatic near and far planes follow the size of the scene, so that a model of a few millimeters is
shown as one of a few meters. Two settings are lengths, against scenes without size - points drawn in pixels, texts:

- `visualizationSettings.general.minSceneSize` (default 0.01): a scene is not smaller than this; for a model of less
  than about 1 cm, set it to about a tenth of the model size;
- `visualizationSettings.general.boundingBoxZoomAllOffset` (default 0.001): the margin of `ZoomAll` around the scene;
  usually `boundingBoxZoomAllFactor` (default 1.2, relative) decides; for a model of less than about 1 cm, set it to
  about a hundredth of the model size.

For huge models nothing needs to be set; for very large or very small node or connector sizes, see
`visualizationSettings.nodes.defaultSize` and `connectors.defaultSize`.

(sec-renderer-modelcameracentric)=
### Model-centric and camera-centric view

`visualizationSettings.view0.camera.modelCentricView` (per view: `view1`, ...) chooses what moves when the view
changes - the model in front of a fixed camera, or a camera inside the model:

| | model-centric view (`modelCentricView = True`, default) | camera-centric view (`modelCentricView = False`) |
|---|---|---|
| what moves | the model: `modelRotation` and `centerPoint` of the render state, changed by the mouse, the keys and `SetModelView`, rotate and shift the model in front of the camera | the camera: it sits at `camera.cameraPosition` (model coordinates) and is turned by `modelRotation`; the model stays where it is |
| what is visible | the whole scene: the camera stays far enough away, the near and far planes lie `2 * maxSceneSize * zMaxSceneFactor` in front of and behind the focal plane; in a perspective view the near plane is at least `0.001*maxSceneSize` from the eye, at most half the distance of the eye, so that a scaled scene gives the same image | what lies in front of the camera: the near plane is at the smallest distance to the eye, 0.1 or `0.001*maxSceneSize` if that is smaller |
| `perspective` > 0 | the eye is `zoom/perspective` in front of the focal plane; the zoom moves the eye, the angle of view stays (`tan` of half the angle = `perspective`) | the eye is the camera; the zoom acts as the zoom of a lens (`tan` of half the angle = `perspective*zoom/(0.5*maxSceneSize)`) |
| `ZoomAll` | centers the scene and sets the zoom | also puts the camera, in a perspective view, in front of the center of the scene, at the distance at which it shows the whole scene |
| `trackMarker` | the scene follows the marker | the camera follows the marker: `cameraPosition` is relative to its tracked position, in model coordinates |

The camera-centric view is the view of a driver or of a camera inside a model - a vehicle, a robot cell, a building -,
mostly with perspective; for everything else the model-centric view is the simpler one. `nearFarPlaneOffset` overrides
the computed near and far planes in both views, its third value 1 switching them on. With `trackMarkerOrientation`
set, the view also turns with the marker, in both views. The raytracer uses the same projection as OpenGL, and
the shadows stay correct where the camera-centric view clips them at the near or far plane.

A camera that moves with a vehicle (marker `mVehicle`), 2 behind and 0.5 above it; where it looks is turned by the
mouse or set by `SC.renderer.SetModelView(rotationVector=...)`:

```python
camera = SC.visualizationSettings.view0.camera
camera.modelCentricView = False
camera.perspective = 0.5
camera.trackMarker = mVehicle
camera.cameraPosition = [-2, 0, 0.5]   #relative to the marker, in model coordinates
SC.visualizationSettings.general.autoFitScene = False #ZoomAll at the start would set cameraPosition
```

(sec-overview-basics-storingmodelview)=
### Storing the model view

The **simplest way to store the model view** is to **press CTRL-F3** when the renderer is running, to get the code for setting the model view printed to the console, e.g.,
(on macOS, CTRL+F3 is a shortcut of the system, *Move focus to the Dock*, and does not reach the renderer; use the
button **store view** of the visualization settings dialog, key `V`, SHIFT and the icon mouse coordinates of the
icon bar, or switch the shortcut off in the system
settings, *Keyboard - Keyboard Shortcuts - Keyboard*):

- `Set current view: SC.renderer.SetModelView(zoom=8.8,rotationVector=` `[-0.8120557,0.4727261,0.7176849],centerPoint=[1.562,-1.526,0])`

Then, just copy the code after `SC.renderer.Start`, see the following code snippet:

```{include} /docs/generated/notebooks/snippets/visualization-modelView.md
```

---

If you are using an interactive Python, there is a automated way to store and restore the current view (zoom, centerpoint, orientation, etc.) by using `SC.renderer.GetState()` and `SC.renderer.SetState()`,
see also {ref}`sec-renderstate`.
A simple way is to reload the stored render state (model view) after simulating your model once at the end of the simulation (note that `visualizationSettings.general.autoFitScene` should be set False if you want to use the stored zoom factor):

```{include} /docs/generated/notebooks/snippets/visualization-restoreState.md
```

---

Whenever `SC.renderer.Start()` is called, the renderState is reset (because it is assumed that the model has been changed and the previous view is invalid). However, you always can store and restore the renderstate manually.
`ZoomAll` and `SetModelView` also set the view without a running renderer, for the raytracer, see {ref}`sec-raytracer-usage`.

If you wish to include all details of your view, like to rotation, you can obtain the current model view from the console after a simulation, e.g.,

```text
  In[1] : SC.renderer.GetState()
  Out[1]:
  {'centerPoint': [1.0, 0.0, 0.0],
   'maxSceneSize': 2.0,
   'zoom': 1.0,
   'currentWindowSize': [1024, 768],
   'modelRotation': [[ 0.34202015,  0.        , 0.9396926 ],
                     [-0.60402274,  0.76604444, 0.21984631],
                     [-0.7198463 , -0.6427876 , 0.26200265]])}
```

which contains the last state of the renderer (NOTE: here, only part of the render state is shown for simplicity!).
Now copy the output and set this with `SC.renderer.SetState` in your Python code to have a fixed model view in every simulation (`SC.renderer.SetState` AFTER `SC.renderer.Start()`):

```{include} /docs/generated/notebooks/snippets/visualization-setState.md
```

Note that in the current version of Exudyn there is more data stored in render state, which is not used in `SC.renderer.SetState`,
see also {ref}`sec-renderstate`.

---

(sec-overview-advanced-camerafollowing)=
### Camera following objects and interacting with model view

For some models, it may be advantageous to track the translation and/or rotation of certain bodies, e.g., for cars, (wheeled) robots or bicycles.
Since Exudyn 1.4.18 you can attach view to a marker, using the visualization setting

```{include} /docs/generated/notebooks/snippets/visualization-trackMarker.md
```

in which `nMarker` represents the desired marker number to follow.
See also related options in `SC.visualizationSettings.interactive` in {ref}`sec-vsettingsinteractive`.

The following paragraph represents a slower, slightly outdated approach, which may be interesting for advanced usage of object tracking.
To do so, the current render state (`SC.renderer.GetState()`, `SC.renderer.SetState(...)`) can be obtained and modified, in order to always follow a certain position.
As this needs to be done during redraw of every frame, it is conveniently done in a graphicsUserFunction, e.g., within the ground body. This is shown in the following example, in which `mbs.variables['nTrackNode']` is a node number to be tracked:

```{include} /docs/generated/notebooks/snippets/visualization-trackNode.md
```

NOTE that this approach is slower and it may lead to a (usually silient) crash after closing the renderer, as the renderer thread is somehow coupled to Python which is prohibited from Python side.

(sec-graphics-imagesanimations)=
## Images, animations and the solution viewer

Looking at a solution after it was computed, and taking pictures of it.

(sec-overview-basics-solutionviewer)=
### Solution viewer

Exudyn offers a convenient WYSIWYS -- 'What you See is What you Simulate' interface, showing you the computation results during simulation in the render window.
If you are running large models, it may be more convenient to watch results after simulation has been finished.
For this, you can use

- `interactive.SolutionViewer`, see {ref}`sec-mainsystemextensions-solutionviewer`
- `interactive.AnimateModes`, lets you view the animation of computed modes, see {ref}`sec-interactive-animatemodes`

shown exemplary in {numref}`fig-solutionviewer`.

(fig-solutionviewer)=
```{figure} /docs/figures/solutionViewer.png
:width: 800

The dialog of the `SolutionViewer`
```

The `SolutionViewer` is a player for the stored solution of a dynamic simulation or of a series of static
solutions, in a `tkinter` dialog of its own. The solution is stored while the simulation runs every
`solution.file.writePeriod`, in memory with `solution.storeInternal` or in the solution file.

- **The play bar**: to the start of the range, one step back, play (the large triangle) or **Pause**, one step
  forward, to the end of the range; beside it the step shown and the last step. The slider below it is the step
  shown; a time typed into **t =** goes to the step nearest to it. The fields take their value with RETURN or
  when the focus goes elsewhere; ESCAPE gives the value back.
- **Increment** (1 to 1000) and **Period** (0.005 s to 60 s) are sliders on logarithmic scales with rounded
  values: the steps taken between two images, and the time between them. A click beside the knob of a slider
  moves it by one step or to the next value.
- **Loop** plays the range again and again, **Once** stops at its end, **Back and forth** turns at both ends.
- The folder **Range**: playing and recording use the steps from one time to the other; **from here** and **to
  here** take the step shown, **all** the whole solution.
- The folder **Create animations**: **Record frames** writes every image shown while playing to `exportImages.saveImageFileName` (default
  `images/frame`, in `exudyn.config.outputDirectory` if that is set) as 'frame00000.png' with increasing number,
  using PNG by default. For **creating animations**, see {ref}`sec-overview-basics-animations`: set the range,
  choose **Once**, switch on **Record frames** and press **Play**.
- **Make mp4** opens the dialog that converts the recorded images into a video, with the directory and the file
  pattern of the images that Record frames writes (`exudyn.interactive.ExportedImagesLocation`), see the next
  section; afterwards it offers to delete the images. **Delete images** deletes them, and the next recording
  starts at number 0 again.
- Keys: SPACE plays and pauses, LEFT and RIGHT go one step, HOME and END to the start and the end of the range,
  + and - change the period, ESCAPE or Q close the dialog and the render window.
- The sliders follow the width of the window. `SolutionViewer(..., windowSize=[width, height])` gives
  the window a size; otherwise it opens at the size stored for it in `~/.exudyn/config.json` - by
  **diff & store...**, *window positions*, of the settings dialog, or when it closes while
  `visualizationSettings.dialogs.storeDialogPositions` is on.

The solution should be loaded with
`LoadSolutionFile('solution/coordinatesSolution.txt')`, where 'solution/coordinatesSolution.txt' is the default solution file,
see

- `exu.SimulationSettings().solution.file.name`

**By default and as a recommended way**, if no solution is provided, `SolutionViewer` reloads the solution of the
previous simulation that is referred to from `mbs.sys['simulationSettings']`. The solution of an earlier run - belonging
to the same mbs - is loaded with `LoadSolutionFile`, in the model or at the command line / IPython:

```{include} /docs/generated/notebooks/snippets/visualization-solutionViewer.md
```

An example for the `SolutionViewer` is integrated into the `Examples/` directory, see `solutionViewerTest.py`.

(sec-overview-basics-animations)=
### Storing images and generating animations

In many dynamics simulations, it is very helpful to create animations in order to better understand the motion of bodies. Specifically, the animation can be used to visualize the model much slower or faster than the model is computed.

Images can be stored conveniently either in the way shown below for series of images, or using the SolutionViewer, {ref}`sec-overview-basics-solutionviewer`.
For single images, you can use

- `SC.renderer.RedrawAndGetImage()`

to obtain single images at dedicated time instants.
If the renderer is active, you directly get a snapshot of the current view, in about the time of one frame (16 ms at 60 Hz for a simple scene). With `exudyn.special.userInterface.hiddenRenderWindow = True` set before `SC.renderer.Start()`, the render window is never shown: the fast way to many images in a script, on a computer with a graphics driver.
Without `SC.renderer.Start()`, the modern renderer on Windows (Direct3D 11) and macOS (Metal) draws the image in the calling thread without any window: the first image sets up the graphics device (a fraction of a second), each further one takes about a millisecond for a simple scene; the scene is fitted at the first image as `Start()` fits it, and the view can be set with `SC.renderer.SetModelView`. With OpenGL (Linux) the renderer needs the context of a window: `Start()` with `hiddenRenderWindow`, or `useRaytracer=True`.

**Camera images from further views.** A view enabled without a window, `SC.renderer.EnableView(3, createWindow=False)`, gives images with `SC.renderer.RedrawAndGetImage(viewID=3)` while view 0 is on the screen or hidden: the modern renderer draws them offscreen at the size of `view3.window.renderWindowSize`, as fast as the main view (the OpenGL renderer needs `useRaytracer=True` for them). For the cameras of a robot, each camera is a marker on its body, and the view sits at the marker with `view3.camera.modelCentricView = False`, `trackMarkerPosition = [1,1,1]` and `trackMarkerOrientation = [1,1,1]`, looking along the -z axis of the marker frame with its y axis up; setting `view3.camera.trackMarker` before each image lets one view serve several cameras, and `camera.nearFarPlaneOffset` leaves out the parts of the robot closer than the near plane. See python/TestModels/graphics/robotCamerasTest.py.

#### Software rendering

Setting the flag `useRaytracer=True` in `RedrawAndGetImage`, the software raytracer will be used; without a started renderer it is the only way to get an image, and the view is set before with `ZoomAll` or `SetModelView` - see {ref}`sec-raytracer-usage`.
It retrieves images without opening the render window, as wanted in automated image retrieval or on HPC environments where OpenGL may not be available.
The images contain the scopes ({ref}`sec-gui-scopes`) and, with `visualizationSettings.interactive.controls.showInImages` (default True), the buttons, sliders and labels ({ref}`sec-gui-controls`), as the frames of the window do; the icon bar is not in them.

Retrieved images can be conveniently used with `matplotlib` for further manipulation or storing, also see examples:

```python
  import matplotlib.pyplot as plt

  #zoom all or set model view first!
  #...

  image=SC.renderer.RedrawAndGetImage()
  plt.imsave("testImage.jpg", image)
  plt.imshow(image)
  plt.axis('off')
  plt.show()
```

#### Generating animations

Animations are created based on a series of images (frames, snapshots) taken during simulation. It is important, that the current view is used to record these images -- this means that the view should not be changed during the recording of images.
The easiest way to create animations, is using the SolutionViewer with its integrated features, see {ref}`sec-overview-basics-solutionviewer`.

To turn on recording of images during solving, set the following flag to a positive value

- `simulationSettings.solution.recordImagesInterval = 0.01`

which means, that after every 0.01 seconds of simulation time, an image of the current view is taken and stored in the directory and filename (without filename ending) specified by

- `SC.visualizationSettings.exportImages.saveImageFileName = "myFolder/frame"`

By default, a consecutive numbering is generated for the image, e.g., 'frame0000.png, frame0001.png,...'. Note that the standard file format PNG with ending '.png' uses compression libraries included in glfw, while the alternative TGA format produces '.tga' files which contain raw image data and therefore can become very large.

To create animation files, an external tool FFMPEG is used to efficiently convert a series of images into an animation. Since Exudyn V1.9.83, ffmpeg is integrated into the solution viewer (button 'Make mp4') and into `exudyn.interactive.ConvertImages2Video`, which require the Python package `ffmpeg-python` and the program `ffmpeg` itself:

```
conda install ffmpeg          #the program ffmpeg, into the active conda environment
pip install ffmpeg-python     #the Python package that calls it
```

This works on Windows, Linux and macOS (checked on all three), needs no Homebrew on macOS, and the program is
then found from the terminal of that environment. Without conda, the program comes from the package manager of the
system (e.g. `apt install ffmpeg`, with `sudo`, or Homebrew on macOS) and the Python package from pip as above.

- **macOS**: an ffmpeg without the `libx264` encoder (as the one of conda-forge on macOS) makes `ConvertImages2Video`
  take the encoder of macOS, `h264_videotoolbox`, and say so. From the command line, in the folder of the images:

  ```
  ffmpeg -i frame%05d.png -c:v h264_videotoolbox -b:v 8M animation.mp4
  ```

The images are written to `exportImages.saveImageFileName` (default `images/frame`), relative to the current
directory of Python - in a terminal the directory the script was started from - or to
`exudyn.config.outputDirectory` if that is set; `ExportedImagesLocation(SC.visualizationSettings)` gives that
directory and the file pattern. `ConvertImages2Video` returns the path of the video and raises an error if the
first image is not found or ffmpeg fails, which the dialog shows.
See the {ref}`GUI chapter <sec-graphicsvisualization>` for the visualization settings that
control image export.

(sec-graphics-addgraphics)=
## How to add graphics

Drawing geometry of your own. The dictionary format the drawing functions take is described in {ref}`sec-graphicsdata`.

### Graphics user functions via Python

There are some user functions in order to customize drawing:

- You can assign graphicsData to the visualization to most bodies, such as rigid bodies in order to change the shape. Graphics can also be imported from files (`exu.graphics.FromSTLfileASCII`, `exu.graphics.FromSTLfile`, ) using the established format {ref}`STL <STL>` (STereoLithography or Standard Triangle Language; file format available in nearly all CAD systems).
- Some objects, e.g., `ObjectGenericODE2` or `ObjectRigidBody`, provide customized a function `graphicsDataUserFunction`. This user function just returns a list of GraphicsData, see {ref}`sec-graphicsdata`. With this function you can change the shape of the body in every step of the computation.
- Specifically, the `graphicsDataUserFunction` in `ObjectGround` can be used to draw any moving background in the scene.

Note that all kinds of `graphicsDataUserFunction`s need to be called from the main (=computation) process as Python functions may not be called from separate threads (GIL). Therefore, the computation thread is interrupted to execute the `graphicsDataUserFunction` between two time steps, such that the graphics Python user function can be executed. There is a timeout variable for this interruption of the computation with a warning if scenes get too complicated.

(sec-overview-basics-colorrgba)=
### Color, RGBA and alpha-transparency

Many functions and objects include color information. In order to allow alpha-transparency, all colors contain a list of 4 RGBA values, all values being in the range [0..1]:

- red (R) channel
- green (G) channel
- blue (B) channel
- alpha (A) value, representing the so-called **alpha-transparency** (A=0: fully transparent, A=1: solid)

E.g., red color with no transparency is obtained by the color=[1,0,0,1].
Color predefinitions are found in `graphics.py`, e.g., using `graphics.color.red` or `graphics.color.steelblue` as well a list of 16 colors `graphics.colorList`, which is convenient to be used in a loop creating objects.
The names `color4red`, `color4steelblue`, ..., `color4list` of `exudyn.graphicsDataUtilities` are deprecated; they are the same values.

(sec-utf8)=
### Character encoding: UTF-8

Character encoding is a major issue in computer systems, as different languages need a huge amount of different characters,
see the amusing blog of Joel Spolsky:
[The Absolute Minimum Every Software Developer Absolutely, Positively Must Know About Unicode ...](https://www.joelonsoftware.com/2003/10/08/the-absolute-minimum-every-software-developer-absolutely-positively-must-know-about-unicode-and-character-sets-no-excuses/)
More about encoding can be found in [Wikipedia:UTF-8](https://en.wikipedia.org/wiki/UTF-8). UTF-8 encoding tables can be found within the wikipedia article and a comparison with the first 256 characters of unicode is provided at [UTF-8 char table](https://www.utf8-chartable.de/).

For short, Exudyn uses UTF-8 character encoding in texts / strings drawn in OpenGL renderer window.
However, the set of available UTF-8 characters in Exudyn is restricted to a very small set of characters (as compared to available characters in UTF-8).
For an example of available UTF-8 characters, see `examples/solutionViewerTest.py`.

Greek characters include all lower case characters (including variations) and only upper case characters, which are different from latin characters: $\alpha, \beta, \gamma, ... \sigma, \varphi, \varepsilon; \Gamma, \Delta, \Theta, \Lambda, \Xi, \Pi, \Sigma, \Phi, \Psi, \Omega$.
