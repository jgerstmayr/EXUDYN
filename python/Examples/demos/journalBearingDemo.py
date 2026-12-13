#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A hydrodynamic journal bearing in the render window, for teaching: a journal of 50 mm diameter in a bearing
#           of 25 mm length with the relative clearance 1/1000, under a load of 5 kN, driven at a speed set by a slider.
#           With rising speed the journal center lifts off the asperities and moves on a half circle in the direction
#           of rotation towards the center of the bearing (Guembel's half circle; the short bearing theory gives the
#           locus tan(beta) = pi sqrt(1-eps^2)/(4 eps)). The ObjectJournalBearing is the infinitely short bearing with
#           the moving boundary of the film (filmBoundary ZeroPressure), the friction torque of the film and the
#           asperity contact with friction below the transition gap of 3 um (mixed friction), so the Stribeck curve
#           follows from the model. The item draws the bearing in 3D, the gap 500 times magnified, the film, the
#           pressure hill colored by the pressure and the turning basis of the drawn journal (connectors.journalBearings);
#           the theory lines and the trace of the drawn journal center are added. The scopes show the locus against the theory lines (Guembel, short, long),
#           the eccentricity ratio over the Sommerfeld number and the attitude angle over the eccentricity ratio, from
#           the values of OutputVariableType.Info; the button 'Stribeck scopes' shows instead the friction coefficient
#           and the smallest film thickness over the speed. Controls: sliders for speed (logarithmic) and load, a
#           run-up from 1 to 30000 rpm, an extra damper (a squeeze film damper, which does not change the equilibrium),
#           the pressure hill on/off, clear the path; SPACE pauses, Q quits. Oil whirl: load 0.5 kN, speed 30000 rpm,
#           extra damping off.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface
import exudyn.graphics as graphics
from exudyn.interactive import WindowControls
from exudyn.machines import SommerfeldNumber, AttitudeAngle
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#bearing: diameter 50 mm, length 25 mm (L/D = 0.5), radial clearance c = 25 um, oil 0.02 Pa s (ISO VG 46 at about 60 C)
R, L, c, viscosity = 0.025, 0.025, 25e-6, 0.02
F, m = 5000., 20.                       #load [N] downwards and mass [kg] of the journal
hTransition, kAsperity, dAsperity, muDry = 3e-6, 5e9, 2e5, 0.1 #asperity contact: transition gap, stiffness, damping, friction
dExtra = 3e5                            #extra damper [N s/m]
gapMagnification = 500                  #the gap drawn 500 times magnified: the journal radius 12.5 mm in the drawing
rpm = 2*np.pi/60                        #rpm -> rad/s
nMax = 30000.                           #largest speed [rpm]
#the speed follows the slider with the ramp nRampRate [rpm/s] of the simulated time; at the realtime factor 0.2 the
#window shows 8000 rpm per second: a new speed is reached in about 1 s, while the journal visibly follows its locus
nRampRate, realtimeFactor = 40000., 0.2
runUpTime = 3.                          #the run-up from 1 to nMax, exponentially, in simulated seconds

#journal: a planar rigid body turning about +z, driven by a prescribed angular velocity
oGround = mbs.CreateGround()
nJournal = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0], initialCoordinates=[0, -(c - hTransition + F/kAsperity), 0]))
oJournal = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nJournal, mass=m, inertia=0.5*m*R**2))
mJournal = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oJournal))
mBearing = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
lLoad = mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=oJournal)), loadVector=[0, -F, 0]))

oBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mJournal, mBearing], journalRadius=R, bearingRadius=R + c,
                         bearingLength=L, viscosity=viscosity, bearingModel=exu.JournalBearingModel.Short,
                         filmBoundary=exu.JournalBearingFilm.ZeroPressure, transitionGap=hTransition,
                         contactStiffness=kAsperity, contactDamping=dAsperity, dynamicFriction=muDry,
                         frictionProportionalZone=2e-4, visualization=VObjectJournalBearing(show=True, color=[0.7, 0.7, 0.75, 0.6])))
oDamper = mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[mBearing, mJournal], stiffness=[0, 0, 0],
                        damping=[dExtra, dExtra, 0], visualization=VObjectConnectorCartesianSpringDamper(show=False)))
nGround = mbs.AddNode(NodePointGround())
oDrive = mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                       mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nJournal, coordinate=2))], velocityLevel=True))

#sensors: the values of the bearing (Info, with its default component names), the locus and the friction coefficient
sInfo = mbs.AddSensor(SensorObject(objectNumber=oBearing, outputVariableType=exu.OutputVariableType.Info, storeInternal=True,
                                   name='bearing'))
def UFlocus(mbs, t, sensorNumbers, factors, configuration):
    e = mbs.GetObjectOutput(oBearing, exu.OutputVariableType.DisplacementLocal, configuration)
    return [e[0]/c, e[1]/c]
sLocus = mbs.AddSensor(SensorUserFunction(sensorUserFunction=UFlocus, storeInternal=True, name='e/c', componentNames=['x', 'y']))
state = {'load': F, 'nTarget': 10., 'omega': 0., 'runUpStart': None, 'tLast': 0., 'tClear': 0.}
def UFstribeck(mbs, t, sensorNumbers, factors, configuration):
    omega = mbs.GetObjectOutput(oBearing, exu.OutputVariableType.Info, configuration)[2]
    torque = mbs.GetObjectOutput(oBearing, exu.OutputVariableType.Torque, configuration)[2]
    return [abs(omega)/rpm, abs(torque)/(state['load']*R)]
sStribeck = mbs.AddSensor(SensorUserFunction(sensorUserFunction=UFstribeck, storeInternal=True, name='Stribeck',
                                             componentNames=['n', 'mu']))

#the theory in the drawing, in front of the bearing: Guembel's half circle (green) and the locus of the short bearing (orange)
epsList = np.linspace(1e-3, 1, 80)
zFront = 0.65*L                         #in front of the drawn journal, which is 1.2 L long
def Locus(locus, color):
    beta = AttitudeAngle(epsList, locus)
    k = gapMagnification*c
    return graphics.Lines([[k*e*np.sin(b), -k*e*np.cos(b), zFront] for e, b in zip(epsList, beta)], color=color)
mbs.CreateGround(graphicsDataList=[Locus('Guembel', [0, 0.5, 0, 1]), Locus('Short', [0.8, 0.3, 0, 1])])

#the path of the drawn journal center: a user sensor of the magnified center, drawn as a trace (sensors.traces)
def UFpath(mbs, t, sensorNumbers, factors, configuration):
    e = mbs.GetObjectOutput(oBearing, exu.OutputVariableType.DisplacementLocal, configuration)
    return [gapMagnification*e[0], gapMagnification*e[1], zFront]
sPath = mbs.AddSensor(SensorUserFunction(sensorUserFunction=UFpath, storeInternal=True, name='path', componentNames=['x', 'y', 'z']))

def PreStep(mbs, t):
    """the speed: the ramp towards the slider or the run-up; the time span of the path and the scopes"""
    if state['runUpStart'] is not None:
        tau = min((t - state['runUpStart'])/runUpTime, 1.)
        state['omega'] = nMax**tau*rpm #from 1 to nMax rpm
    else:
        dOmega = state['nTarget']*rpm - state['omega']
        dMax = nRampRate*rpm*max(t - state['tLast'], 0.)
        state['omega'] += max(-dMax, min(dMax, dOmega))
    state['tLast'] = t
    mbs.SetObjectParameter(oDrive, 'offset', state['omega'])
    #the path and the scopes show the values since the last 'clear path'
    span = max(t - state['tClear'], 1e-6)
    v.sensors.traces.timeSpan = span
    for scope in [window.scope0, window.scope1, window.scope2]:
        scope.timeHistory = span
    return True
mbs.SetPreStepUserFunction(PreStep)
mbs.Assemble()

#visualization: the section along the axis, the scopes in the right third, the controls at the left side
v = SC.visualizationSettings
v.view0.scene.drawWorldBasis = False
v.view0.scene.drawCoordinateSystem = False
v.general.showSolverInformation = False
v.general.showSolutionInformation = False
v.general.graphicsUpdateInterval = 0.02
v.general.autoFitScene = False
v.nodes.drawSimplified = False         #the basis of the drawn journal as arrows
v.markers.show = False
v.loads.show = False
v.openGL.lineWidth = 2
v.general.cylinderTiling = 128
v.view0.window.renderWindowSize = [1600, 900]
v.contact.show.cylinders = True
v.contact.show.forces = True
v.contact.forcesFactor = 0.6*R/F        #the force of the load drawn 15 mm long
v.contact.forcesRadius = 0.0006
jb = v.connectors.journalBearings
jb.gapMagnification = gapMagnification
jb.showFilm = True
jb.showPressure = True
jb.showBasisJournal = True              #the turning basis at the drawn journal; the node stays at the real position
jb.basisSize = 0.02
jb.pressureScale = 0.5*R/(10*F/(2*R*L))  #10 times the mean pressure drawn as half the radius
jb.pressureTiling = [144, 8]
v.contour.automaticRange = False        #the colors of the pressure fixed: red at 6 times the mean pressure
v.contour.minValue = 0
v.contour.maxValue = 6*F/(2*R*L)
v.contour.advanced.colorBarTiling = 6
jb.alphaTransparency = 0.7             #the film and the hill transparent: the force arrows inside are seen
v.view0.window.showScopes = True
window = v.view0.window
traces = v.sensors.traces
traces.listOfPositionSensors = [sPath]
traces.showPositionTrace = True
traces.traceColors = [0.1, 0.1, 0.6, 1]

#the scopes: the theory as lines; the locus in scope 0 always, scopes 1 and 2 switched by the button 'Stribeck scopes'
eps = np.linspace(1e-3, 0.999, 100)
lengthToDiameter = L/(2*R)
lociTheory = [('Guembel', [0, 0.5, 0, 1], 'Guembel'), ('Short', [0.8, 0.3, 0, 1], 'short bearing'),
              ('Long', [0.5, 0.2, 0.8, 1], 'long bearing')]
def SetScopes(stribeck):
    window.scope0.sensors = [[sLocus, 1, sLocus, 0, 0]]
    window.scope0.xLabel = 'e_x/c'
    window.scope0.yLabel = 'e_y/c'
    window.scope0.minMaxX = [-0.3, 1.6]    #space for the legend at the right side
    window.scope0.minMaxY = [-1.05, 0.15]
    lines = [{'type': 'Line', 'points': [[np.cos(a), np.sin(a)] for a in np.linspace(-np.pi, 0, 61)], 'scope': 0,
              'color': [0.4, 0.4, 0.4, 1], 'name': 'clearance'}]
    lines += [{'type': 'Line', 'points': [[e*np.sin(b), -e*np.cos(b)] for e, b in zip(eps, AttitudeAngle(eps, locus))],
               'scope': 0, 'color': color, 'name': name} for locus, color, name in lociTheory]
    for scope in [window.scope1, window.scope2]:
        scope.logX, scope.logY = False, False
    if not stribeck:
        window.scope1.sensors = [[sInfo, 0, sInfo, 5, 0]] #eps over So
        window.scope1.xLabel = 'Sommerfeld number So'
        window.scope1.yLabel = 'eps'
        window.scope1.logX = True
        window.scope1.minMaxX = [0.01, 100]
        window.scope1.minMaxY = [0, 1]
        lines += [{'type': 'Line', 'points': [[SommerfeldNumber(e, lengthToDiameter), e] for e in eps], 'scope': 1,
                   'color': [0.8, 0.3, 0, 1], 'name': 'short bearing'}]
        window.scope2.sensors = [[sInfo, 4, sInfo, 0, 0]] #beta over eps
        window.scope2.xLabel = 'eps'
        window.scope2.yLabel = 'beta (rad)'
        window.scope2.minMaxX = [0, 1]
        window.scope2.minMaxY = [0, 2.4]   #space for the legend at the top
        lines += [{'type': 'Line', 'points': [[e, b] for e, b in zip(eps, AttitudeAngle(eps, locus))], 'scope': 2,
                   'color': color, 'name': name} for locus, color, name in lociTheory]
    else:
        window.scope1.sensors = [[sStribeck, 1, sStribeck, 0, 0]] #mu over n
        window.scope1.xLabel = 'n (rpm)'
        window.scope1.yLabel = 'mu'
        window.scope1.logX, window.scope1.logY = True, True
        window.scope1.minMaxX = [1, nMax]
        window.scope1.minMaxY = [1e-4, 0.3]
        nP = np.logspace(1, np.log10(nMax), 40) #Petroff, the centered journal
        lines += [{'type': 'Line', 'points': [[n, 2*np.pi*viscosity*n*rpm*R**2*L/(c*state['load'])] for n in nP], 'scope': 1,
                   'color': [0.2, 0.6, 0.2, 1], 'name': 'Petroff'}]
        window.scope2.sensors = [[sInfo, 6, sStribeck, 0, 0]] #h0 over n
        window.scope2.xLabel = 'n (rpm)'
        window.scope2.yLabel = 'h0 (m)'
        window.scope2.logX = True
        window.scope2.minMaxX = [1, nMax]
        window.scope2.minMaxY = [0, 3e-5]
        lines += [{'type': 'Line', 'points': [[1, hTransition], [nMax, hTransition]], 'scope': 2, 'color': [0.5, 0.5, 0.5, 1],
                   'name': 'transition gap'}]
    SC.renderer.scopes.SetGraphics(lines)
SetScopes(0)

#the controls: sliders, buttons and labels in a column at the left side
controls = WindowControls(SC, columnWidth=0.2, rowHeight=0.05, top=0.4) #above them: the time and the color bar of the pressure
def SetSpeed(value):
    state['nTarget'], state['runUpStart'] = value, None
sSpeed = controls.Slider('n', minMax=[10, nMax], value=10, format='= {:.0f} rpm', log=True, function=SetSpeed)
def SetLoad(value):
    state['load'] = value*1e3
    mbs.SetLoadParameter(lLoad, 'loadVector', [0, -state['load'], 0])
sLoad = controls.Slider('F', minMax=[0.2, 15], value=F*1e-3, format='= {:.1f} kN', function=SetLoad)
def ClearPath(buttonState=1):
    state['tClear'] = mbs.systemData.GetTime()
def RunUp(buttonState):
    ClearPath()
    state['runUpStart'] = mbs.systemData.GetTime()
bRunUp = controls.Button('run-up 1..30k rpm', function=RunUp)
bDamping = controls.Button('extra damping', toggle=True, state=1,
                           function=lambda buttonState: mbs.SetObjectParameter(oDamper, 'activeConnector', bool(buttonState)))
controls.Button('pressure', toggle=True, state=1, function=lambda buttonState: setattr(jb, 'showPressure', bool(buttonState)))
controls.Button('clear path', function=ClearPath)
bStribeck = controls.Button('Stribeck scopes', toggle=True, state=0, function=SetScopes)
def Info(): return mbs.GetObjectOutput(oBearing, exu.OutputVariableType.Info)
def SommerfeldText(So): return '{:.3g}'.format(So) if 0 < So < 1e6 else '-' #no Sommerfeld number at rest
controls.Label(lambda: 'n={:.0f}rpm, So={}'.format(Info()[2]/rpm, SommerfeldText(Info()[5])))
controls.Label(lambda: 'eps={:.3f}, beta={:.1f}°'.format(Info()[0], Info()[4]*180/np.pi))
controls.Label(lambda: 'h0={:.2f}um, mu={:.4f}'.format(Info()[6]*1e6, mbs.GetSensorValues(sStribeck)[1]))

suppress = exu.special.userInterface.suppressRenderer
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 3600 if not suppress else 0.2
simulationSettings.timeIntegration.numberOfSteps = int(simulationSettings.timeIntegration.endTime/5e-5)
simulationSettings.timeIntegration.newton.useModifiedNewton = False
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.timeIntegration.realtime.active = not suppress
simulationSettings.timeIntegration.realtime.factor = realtimeFactor
simulationSettings.solution.file.write = False
simulationSettings.solution.sensors.writePeriod = 5e-4 #8 values per turn of the oil whirl at 30000 rpm

#without a window (the test of the examples), the functions are called as a click would call them
if suppress:
    controls.SetState(sSpeed, 3000., callFunction=True)
    controls.SetState(bDamping, 0, callFunction=True)

SC.renderer.Start()
SC.renderer.SetModelView(0.045, [0, 0, 0], [0.012, -0.004, 0]) #the bearing between the controls and the scopes
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()
