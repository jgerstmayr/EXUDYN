#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The buttons, sliders and labels of the render window (#3400, #4101, #4125, #4127, #4141, #4154), without a window:
#           SC.renderer.AddButton, AddSlider and AddLabel return their IDs, SetControlState and GetControlState set and
#           give [state, 0, 0], SetControlText sets a text, the user function f(id, data) is called with
#           callUserFunction as a click calls it, a slider with log=True keeps its value on a logarithmic track,
#           GetDictionary/SetDictionary carry them with their IDs, and what is wrong is refused.
#           With controls.showInImages (default) the raytraced image of RedrawAndGetImage has them: the frame of a
#           button, its text centered, the knob of a linear and a logarithmic slider at its value, a space between
#           the text and the value of a slider, the ink of a text growing with the square of its size, a text wider
#           than its element drawn in full beyond the frame, which keeps its location, and the scopes; without, nothing.
#           visualizationSettings.interactive.controls.offset shifts all elements in the image, their locations unchanged.
#           An element added without fontSize, color or backgroundColor takes them from visualizationSettings.interactive.controls.
#           exudyn.interactive.WindowControls calls the function of each element, takes the text of a label from its
#           function, also for a raytraced image without a window, warns once about a label function that raises, and places elements without location in a column,
#           whose position and size are those of visualizationSettings.interactive.controls unless its arguments give them.
#           A mass on a spring-damper is simulated with the stiffness and the gravity set through the controls, a
#           label shows its height.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import MarkerBodyMass, LoadMassProportional, NodePointGround, SensorNode
from exudyn.interactive import WindowControls
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('rendererControlsTest: ' + message)
        testError += 1

def Refused(function, errorType):
    try:
        function()
    except errorType:
        return True
    return False

SC = exu.SystemContainer()
mbs = SC.AddSystem()
renderer = SC.renderer

#the API of the renderer
bPush = renderer.AddButton('push', location=[[0.02, 0.02], [0.15, 0.08]])
bToggle = renderer.AddButton('light', toggle=True, state=1)
sValue = renderer.AddSlider('q1', location=[[0.7, 0.9], [0.98, 0.97]], minMax=[-3, 3], value=0.5, format='= {:.2f} rad')
Check([bPush, bToggle, sValue] == [0, 1, 2], 'the IDs ' + str([bPush, bToggle, sValue]))
Check(renderer.GetControlState(sValue) == [0.5, 0., 0.] and renderer.GetControlState(bToggle)[0] == 1., 'the initial states')
Check(renderer.AddSlider('default') == 3 and renderer.GetControlState(3)[0] == 0., 'a slider starts at min of [0, 1]')
Check(renderer.GetControls()[-1]['format'] == '= {:.3g}', 'the default format: ' + renderer.GetControls()[-1]['format'])
renderer.DeleteControl(3)
lText = renderer.AddLabel('t = 0 s', location=[[0.7, 0.02], [0.98, 0.08]])
renderer.SetControlText(lText, 't = 1 s')
label = renderer.GetControls()[-1]
Check(label['type'] == 'Label' and label['text'] == 't = 1 s' and 'state' not in label, 'a label: ' + str(label))
Check(Refused(lambda: renderer.SetControlState(lText, 0), exu.ExudynValueError), 'a label has no state')
Check(Refused(lambda: renderer.SetControlText(99, 'a'), exu.ExudynIndexError), 'the text of an unknown ID')
renderer.DeleteControl(lText)
#a logarithmic slider: the value is the value itself, its position on the track its logarithm
sLog = renderer.AddSlider('n', minMax=[0.1, 1000], value=10., log=True, format='= {:.4g} rpm')
logSlider = renderer.GetControls()[-1]
Check(logSlider['log'] and renderer.GetControlState(sLog)[0] == 10., 'a logarithmic slider: ' + str(logSlider))
renderer.SetControlState(sLog, 0.1)
Check(renderer.GetControlState(sLog)[0] == 0.1, 'the value at the low end of a logarithmic slider')
Check(Refused(lambda: renderer.AddSlider('n', minMax=[0, 1000], log=True), ValueError), 'a logarithmic slider from 0')
renderer.DeleteControl(sLog)

calls = []
renderer.SetControlUserFunction(lambda controlID, data: calls.append((controlID, list(data))))
renderer.SetControlState(sValue, 1.25, callUserFunction=True)
renderer.SetControlState(bToggle, [0]) #without the user function
Check(calls == [(sValue, [1.25, 0., 0.])] and renderer.GetControlState(bToggle)[0] == 0., 'the user function: ' + str(calls))

controls = renderer.GetControls()
Check([c['type'] for c in controls] == ['Button', 'Button', 'Slider'] and controls[2]['minMax'] == [-3., 3.]
      and controls[2]['format'] == '= {:.2f} rad' and controls[0]['location'] == [[0.02, 0.02], [0.15, 0.08]]
      and controls[1]['toggle'] and 'toggle' not in controls[2], 'GetControls: ' + str(controls))

#the dictionary of the renderer carries them with their IDs
values = renderer.GetDictionary()
SC2 = exu.SystemContainer()
SC2.renderer.SetDictionary({'controls': values['controls']})
Check(SC2.renderer.GetControls() == controls, 'SetDictionary')
Check(SC2.renderer.AddButton('next') == 3, 'the next ID after those of SetDictionary')
renderer.DeleteControl(bPush)
Check([c['id'] for c in renderer.GetControls()] == [1, 2], 'DeleteControl')

#what is wrong is refused
Check(Refused(lambda: renderer.AddSlider('a', minMax=[1, 0]), exu.ExudynValueError), 'minMax with min > max')
Check(Refused(lambda: renderer.AddSlider('a', format='{:d}'), exu.ExudynValueError), 'a format without a float')
Check(Refused(lambda: renderer.SetControlState(sValue, 7), exu.ExudynValueError), 'a value outside minMax')
Check(Refused(lambda: renderer.SetControlState(bToggle, 0.5), exu.ExudynValueError), 'a button state other than 0, 1')
Check(Refused(lambda: renderer.AddButton('a', location=[[0, 0], [0, 1]]), exu.ExudynValueError), 'a location without width')
Check(Refused(lambda: renderer.AddButton('a', location=[[0, 0], [1.5, 1]]), exu.ExudynValueError), 'a location outside the window')
Check(Refused(lambda: renderer.GetControlState(99), exu.ExudynIndexError), 'an unknown ID')
Check(Refused(lambda: renderer.SetDictionary({'controls': [{'type': 'Button', 'id': 0, 'foo': 1}]}), exu.ExudynValueError), 'an unknown key')
Check(Refused(lambda: renderer.SetControlUserFunction(5), exu.ExudynTypeError), 'a user function that is no function')
renderer.ClearControls()
Check(renderer.GetControls() == [], 'ClearControls')

#the elements in the raytraced image without a window, with controls.showInImages; nothing else is drawn,
#so that the image is white besides them; 640 x 480 pixels, so that the locations are whole pixels
SCi = exu.SystemContainer()
mbsi = SCi.AddSystem()
#a sensor with stored values for a scope; the node and the sensor are not drawn
nScope = mbsi.AddNode(NodePointGround(visualization={'show': False}))
sScope = mbsi.AddSensor(SensorNode(nodeNumber=nScope, storeInternal=True, outputVariableType=exu.OutputVariableType.Position,
                                   visualization={'show': False}))
mbsi.Assemble()
simulationSettingsScope = exu.SimulationSettings()
simulationSettingsScope.timeIntegration.numberOfSteps = 10
simulationSettingsScope.timeIntegration.verboseMode = 0
simulationSettingsScope.solution.file.write = False
mbsi.SolveDynamic(simulationSettingsScope)
vi = SCi.visualizationSettings
vi.view0.window.renderWindowSize = [640, 480]
vi.view0.window.showComputationInfo = False
vi.view0.scene.drawCoordinateSystem = 0
vi.view0.scene.drawWorldBasis = False
ri = SCi.renderer
ri.AddButton('PUSH', location=[[0.05, 0.05], [0.35, 0.15]], fontSize=14) #pixels x 32 to 224, y 24 to 72
sImage = ri.AddSlider('q', location=[[0.05, 0.2], [0.45, 0.3]], minMax=[0, 10], value=2.5, fontSize=14) #x 32 to 288, y 96 to 144
ri.AddLabel('HEIGHT', location=[[0.05, 0.35], [0.35, 0.45]], fontSize=14) #y 168 to 216
ri.ZoomAll()
def RaytracedImage():
    return ri.RedrawAndGetImage(useRaytracer=True).astype(int)
Check(vi.interactive.controls.showInImages and not vi.general.iconBar.showInImages, 'the controls are in the images by default, the icon bar is not')
vi.interactive.controls.showInImages = False
plain = RaytracedImage()
Check(np.ptp(plain.reshape((-1, 3)), axis=0).max() == 0, 'without controls.showInImages the image is not uniform')
vi.interactive.controls.showInImages = True
image = RaytracedImage()
#the frame: the outer pixels of the button, 0.45 of its background color; inside, the background blended with its alpha 0.8
frameColor = [round(0.45*c*255) for c in [0.85, 0.87, 0.9]]
Check(np.all(np.abs(image[24, 32:224] - frameColor) <= 1) and np.all(np.abs(image[71, 32:224] - frameColor) <= 1)
      and np.all(np.abs(image[24:72, 32] - frameColor) <= 1) and np.all(np.abs(image[24:72, 223] - frameColor) <= 1),
      'the frame of the button: ' + str(image[24, 100]))
Check(np.array_equal(image[23, 32:224], plain[23, 32:224]) and np.array_equal(image[24:72, 31], plain[24:72, 31]),
      'the frame is not at the edge of the button')
Check(np.all(np.abs(image[25, 100] - [round(0.8*c*255 + 0.2*255) for c in [0.85, 0.87, 0.9]]) <= 1),
      'the background of the button: ' + str(image[25, 100]))
#the capitals of a button and of a label centered in the element
def DarkRows(y0, y1):
    """the first row and the row after the last of the dark text pixels inside the element from y0 to y1"""
    rows = np.nonzero((image[y0 + 2:y1 - 2, 34:222].max(axis=2) < 100).any(axis=1))[0] + y0 + 2
    return (rows.min(), rows.max() + 1) if len(rows) else (0, 0)
for y0, y1, text in [(24, 72, 'PUSH'), (168, 216, 'HEIGHT')]:
    top, bottom = DarkRows(y0, y1)
    Check(abs(0.5*(top + bottom) - 0.5*(y0 + y1)) <= 1, 'the text ' + text + ' is not centered: rows ' + str((top, bottom)))
#the knob of the slider: its middle in the row of the track, 0.75 of the height, at the position of the value
def KnobCenter(value, log=False):
    """the expected and the drawn middle of the knob in pixels"""
    x0, x1, h = 32, 288, 48
    knob = max(3, min(0.12*h, 0.05*(x1 - x0)))
    xa, xb = x0 + knob + 0.02*h, x1 - knob - 0.02*h
    s = (np.log10(value) - np.log10(0.1))/(np.log10(1000) - np.log10(0.1)) if log else value/10
    columns = np.nonzero(image[96 + 36, 34:286].max(axis=1) < 40)[0] + 34
    return xa + s*(xb - xa), 0.5*(columns.min() + columns.max() + 1) if len(columns) else 0.
expected, drawn = KnobCenter(2.5)
Check(abs(expected - drawn) <= 1, 'the knob of the slider at 2.5 of [0, 10]: ' + str((expected, drawn)))
#controls.offset shifts all elements at every frame, here by 80 and 30 pixels; their locations stay as given
locationsBefore = [c['location'] for c in ri.GetControls()]
vi.interactive.controls.offset = [0.125, 0.0625]
shifted = RaytracedImage()
Check(np.array_equal(shifted[30:, 80:], image[:-30, :-80]) and np.array_equal(shifted[:30], plain[:30])
      and np.array_equal(shifted[:, :80], plain[:, :80]), 'the image with controls.offset is the image without, shifted')
Check([c['location'] for c in ri.GetControls()] == locationsBefore, 'controls.offset changes the locations of GetControls')
vi.interactive.controls.offset = [0, 0]
Check(np.array_equal(RaytracedImage(), image), 'the image after controls.offset is set back')
ri.DeleteControl(sImage)
ri.AddSlider('n', location=[[0.05, 0.2], [0.45, 0.3]], minMax=[0.1, 1000], value=10., log=True, fontSize=14)
image = RaytracedImage()
expected, drawn = KnobCenter(10., log=True)
Check(abs(expected - drawn) <= 1 and abs(drawn - 160) <= 1, 'the knob of a logarithmic slider at 10 of [0.1, 1000]: ' + str((expected, drawn)))
#a space between the text and the value of a slider, also with a format that starts without one
ri.ClearControls()
ri.AddSlider('q', location=[[0.05, 0.2], [0.45, 0.3]], minMax=[0, 10], value=2.5, format='{:.3g} m', fontSize=14)
withoutSpace = RaytracedImage()
ri.ClearControls()
ri.AddSlider('q', location=[[0.05, 0.2], [0.45, 0.3]], minMax=[0, 10], value=2.5, format=' {:.3g} m', fontSize=14)
Check(np.array_equal(RaytracedImage(), withoutSpace), 'the space between the text and the value of a slider')
#the text is drawn with the mean of the font pixels that each image pixel covers: its ink, the darkening summed over
#the label, grows with the square of the font size; one sample per pixel lost thin strokes (0.91 at 7 points)
def Ink(fontSize):
    ri.ClearControls()
    ri.AddLabel('HEIGHT', location=[[0.05, 0.3], [0.95, 0.6]], fontSize=fontSize) #x 32 to 608, y 144 to 288
    gray = RaytracedImage()[150:282, 40:600].mean(axis=2)
    return (gray[2, 2] - gray).sum()
inkRatio = Ink(7)/Ink(28)*16
Check(abs(inkRatio - 1) < 0.06, 'the ink of a text at 7 and 28 points, relative to the area: ' + str(inkRatio))
#a text wider than its element: the frame keeps the location, the text is drawn in full beyond it on both sides
ri.ClearControls()
ri.AddLabel('HEIGHT OF THE MASS IN METERS', location=[[0.3, 0.35], [0.6, 0.45]], fontSize=14) #x 192 to 384, y 168 to 216
image = RaytracedImage()
Check(np.all(np.abs(image[168, 192:384] - frameColor) <= 1) and np.all(np.abs(image[215, 192:384] - frameColor) <= 1)
      and np.array_equal(image[168, :192], plain[168, :192]) and np.array_equal(image[168, 384:], plain[168, 384:])
      and np.array_equal(image[215, :192], plain[215, :192]) and np.array_equal(image[215, 384:], plain[215, 384:]),
      'the frame of a label with a long text keeps its location')
textColumns = np.nonzero((image[170:214].max(axis=2) < 100).any(axis=0))[0]
Check(len(textColumns) > 0 and textColumns.min() < 192 - 20 and textColumns.max() > 384 + 20
      and abs(0.5*(textColumns.min() + textColumns.max() + 1) - 288) <= 2,
      'a long text is drawn in full beyond the frame, centered on the element: ' + str(textColumns[[0, -1]] if len(textColumns) else 'no text'))
vi.interactive.controls.showInImages = False
Check(np.array_equal(RaytracedImage(), plain), 'without controls.showInImages the elements are drawn')
#the scopes are in the images with controls.showInImages, as the elements
ri.ClearControls()
vi.view0.window.scope0.sensors = [[sScope, 0]]
vi.view0.window.showScopes = True
Check(np.array_equal(RaytracedImage(), plain), 'without controls.showInImages the scopes are drawn')
vi.interactive.controls.showInImages = True
Check(not np.array_equal(RaytracedImage(), plain), 'with controls.showInImages the scopes are not drawn')
vi.view0.window.showScopes = False
#an element added without fontSize, color or backgroundColor takes them from visualizationSettings.interactive.controls
defaults = ri.AddButton('default')
vi.interactive.controls.fontSize = 20
vi.interactive.controls.textColor = [1, 0, 0, 1]
vi.interactive.controls.backgroundColor = [0, 0, 1, 0.5]
fromSettings = ri.AddLabel('from the settings')
given = ri.AddSlider('given', fontSize=9, color=[0, 1, 0, 1], backgroundColor=[1, 1, 0, 1])
looks = [(c['fontSize'], c['color'], c['backgroundColor']) for c in ri.GetControls()]
Check(looks == [(12., [0., 0., 0., 1.], [np.float32(c) for c in [0.85, 0.87, 0.9, 0.8]]), (20., [1., 0., 0., 1.], [0., 0., 1., 0.5]),
                (9., [0., 1., 0., 1.], [1., 1., 0., 1.])], 'the look of the elements from controls: ' + str(looks))
#the column of WindowControls from controls, unless the arguments give it
ri.ClearControls()
vi.interactive.controls.left = 0.05
vi.interactive.controls.top = 0.1
vi.interactive.controls.rowGap = 0.03
vi.interactive.controls.columnWidth = 0.2
windowControlsSettings = WindowControls(SCi, rowHeight=0.1)
windowControlsSettings.Button('a')
windowControlsSettings.Label('b')
locations = [c['location'] for c in ri.GetControls()]
Check(np.allclose(locations, [[[0.05, 0.1], [0.25, 0.2]], [[0.05, 0.23], [0.25, 0.33]]], atol=1e-7)
      and [c['fontSize'] for c in ri.GetControls()] == [20.]*2, 'the column of WindowControls from controls: ' + str(locations))
ri.ClearControls()

#WindowControls: the function of each element, the column of the elements without location
mass = 1.
oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[0, -0.5, 0], mass=mass,
                            graphicsDataList=[graphics.Sphere(radius=0.08, color=graphics.color.red, nTiles=24)])
oSpring = mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], stiffness=400., damping=2., referenceLength=0.5)
lGravity = mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMass)), loadVector=[0, -9.81, 0]))
mbs.Assemble()

windowControls = WindowControls(SC)
sStiffness = windowControls.Slider('stiffness', minMax=[50, 2000], value=400.,
                                   function=lambda value: mbs.SetObjectParameter(oSpring, 'stiffness', value))
bGravity = windowControls.Button('gravity', toggle=True, state=1,
                                 function=lambda state: mbs.SetLoadParameter(lGravity, 'loadVector', [0, -9.81*mass*state, 0]))
sDamping = windowControls.Slider('damping', minMax=[0.1, 20], value=2., log=True,
                                 function=lambda value: mbs.SetObjectParameter(oSpring, 'damping', value))
#a label takes its text from its function: when added, after each frame that shows it, and in UpdateLabels
lHeight = windowControls.Label(lambda: 'y = {:.3f} m'.format(mbs.GetObjectOutputBody(oMass, exu.OutputVariableType.Position)[1]))
lFixed = windowControls.Label('spring-damper', period=0.5)
controls = renderer.GetControls()
locations = [c['location'] for c in controls]
Check(abs(locations[0][0][1] - 0.25) < 1e-12 and abs(locations[1][0][1] - (0.25 + 0.07 + 0.005)) < 1e-12
      and abs(locations[0][1][0] - (0.01 + 0.3)) < 1e-12 and locations[0][0][0] == locations[2][0][0]
      and [c['fontSize'] for c in controls] == [12.]*5, 'the column of elements: ' + str(locations))
Check(controls[3]['text'] == 'y = -0.500 m' and controls[4]['text'] == 'spring-damper', 'the texts of the labels: ' + str(controls[3:]))
Check(controls[2]['log'] and controls[2]['state'] == 2., 'the logarithmic slider of WindowControls: ' + str(controls[2]))
Check(Refused(lambda: windowControls.Label(5), TypeError), 'a label needs a function or a str')
windowControls.SetState(sStiffness, 1000., callFunction=True)
windowControls.SetState(bGravity, 0, callFunction=True)
windowControls.SetState(sDamping, 0.5, callFunction=True)
Check(mbs.GetObjectParameter(oSpring, 'stiffness') == 1000. and windowControls.State(bGravity) == 0.
      and mbs.GetObjectParameter(oSpring, 'damping') == 0.5, 'the functions of WindowControls')

#the mass on the spring: with gravity switched off it oscillates about the unloaded length
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 0.5
simulationSettings.timeIntegration.numberOfSteps = 500
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(simulationSettings)
y = mbs.GetObjectOutputBody(oMass, exu.OutputVariableType.Position)[1]
Check(abs(y + 0.5) < 1e-10, 'without gravity the mass stays at the unloaded length: ' + str(y))
#the raytraced image without a window calls the label functions, with controls.showInImages: no frame of a window does
mbs.systemData.SetODE2Coordinates([0, -0.2, 0], configuration=exu.ConfigurationType.Current)
SC.visualizationSettings.view0.window.renderWindowSize = [160, 120]
SC.visualizationSettings.interactive.controls.showInImages = False
renderer.RedrawAndGetImage(useRaytracer=True)
Check(renderer.GetControls()[3]['text'] == 'y = -0.500 m', 'without controls.showInImages an image calls the label functions')
SC.visualizationSettings.interactive.controls.showInImages = True
renderer.RedrawAndGetImage(useRaytracer=True)
Check(renderer.GetControls()[3]['text'] == 'y = -0.700 m', 'the label in an image without a window: ' + renderer.GetControls()[3]['text'])
mbs.systemData.SetODE2Coordinates([0, -0.1, 0], configuration=exu.ConfigurationType.Current)
windowControls.UpdateLabels() #as after a frame that shows the labels
Check(renderer.GetControls()[3]['text'] == 'y = -0.600 m', 'the label shows the state of the model: ' + renderer.GetControls()[3]['text'])

#a label function that raises after a frame: one warning until it succeeds again, the label keeps its text;
#UpdateLabels raises; _UserFunction is called as by the renderer after a frame that shows the label
failing = [False]
def GapText():
    if failing[0]:
        raise ValueError('no contact')
    return 'gap = 1 mm'
lGap = windowControls.Label(GapText)
suppressWarnings = exu.config.suppressWarnings
exu.config.suppressWarnings = True
def NumberOfWarnings():
    return exu.diagnostics.warnings.counts.get('renderer.callbackFailed', 0)
warnings0 = NumberOfWarnings()
failing[0] = True
for frame in range(3):
    windowControls._UserFunction(lGap, [0., 0., 0.])
Check(NumberOfWarnings() == warnings0 + 1 and renderer.GetControls()[-1]['text'] == 'gap = 1 mm',
      'a failing label function warns once and keeps the text: ' + str(NumberOfWarnings() - warnings0))
Check(Refused(windowControls.UpdateLabels, ValueError), 'UpdateLabels raises the error of a label function')
failing[0] = False
windowControls._UserFunction(lGap, [0., 0., 0.]) #succeeds
failing[0] = True
windowControls._UserFunction(lGap, [0., 0., 0.])
Check(NumberOfWarnings() == warnings0 + 2, 'the error is reported again after the function has succeeded')
exu.config.suppressWarnings = suppressWarnings
windowControls.Delete(lGap)

if not testIsActive: #the elements in the window; the solution viewer
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()
    mbs.SolutionViewer()

u = testError + y
exu.Print('rendererControlsTest: errors', testError)
exu.Print('solution of rendererControlsTest=', u)
exu.sys['testResult'] = u
