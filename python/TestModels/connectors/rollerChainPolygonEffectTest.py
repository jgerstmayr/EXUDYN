#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The polygon effect of a roller chain: a sprocket of chain 08B with 12 teeth turns at a constant speed omega
#           and pays out the chain, whose end is pinned to the sprocket, to a slider pulled by a constant force. The
#           strand leaves the sprocket from the roller that is seated last, so its speed varies between
#           omega r cos(pi/z) and omega r with the tooth frequency. The exact speed follows from the angle of the
#           sprocket: the slider is at the smallest distance that one of the seated rollers allows, through the
#           links between them. The rollers are in ObjectContactCurveCircles on the polynomial outline of
#           RollerChainSprocket.
#           Run alone, it runs longer and shows the model in the SolutionViewer, with scopes of the speed and the
#           acceleration of the slider against the exact ones and of the vertical speed of the strand.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.machines import RollerChain, RollerChainSprocket
from exudyn.cMath import cos, sin, atan2, sqrt, pi
import numpy as np
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('rollerChainPolygonEffectTest: FAILED:', text)

chain = RollerChain.FromStandard('08B')
z = 12
sprocket = RollerChainSprocket(chain, z, profile='minimumGap')
p = chain.pitch
rp = sprocket.pitchRadius
omega = -2*pi #clockwise: the upper strand runs to the right
force = 100 #the pull on the slider
nWrap = 10  #the links on the sprocket: the first one leaves it after about 0.9 s
nStrand = 6 #the links of the strand

SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[x, 0, -0.02], size=0.09, nTiles=9) for x in [-0.005, 0.085, 0.175]]
                                           + [graphics.Brick(centerPoint=[0.13, rp - 0.008, 0], size=[0.18, 0.004, 0.012],
                                                           color=graphics.color.lightgrey)]) #the guide of the slider

#the pins: the first on the sprocket, the last of the wrap at its top (the angle pi/2), then the strand to the right
pins = [np.array([rp*cos(0.5*pi + 2*pi*(nWrap - i)/z), rp*sin(0.5*pi + 2*pi*(nWrap - i)/z)]) for i in range(nWrap + 1)]
pins += [np.array([j*p, rp]) for j in range(1, nStrand + 1)]

#the sprocket at a constant speed after a ramp
nodeSprocket = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0]))
bodySprocket = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nodeSprocket, mass=0.2, inertia=1e-3,
                             visualization=VObjectRigidBody2D(graphicsData=[graphics.RollerChainSprocket(sprocket, boreRadius=0.005, color=graphics.color.steelblue)])))
markerSprocket = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodySprocket))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), markerSprocket],
                              visualization=VRevoluteJoint2D(show=False)))
nGround = mbs.AddNode(NodePointGround())
mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                 mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodeSprocket, coordinate=2))],
              velocityLevel=True, offsetUserFunction_t=lambda mbs, t, itemNumber, lOffset: SmoothStep(t, 0, 0.1, 0, omega),
              visualization=VCoordinateConstraint(show=False)))

#the links, with their reference point at the first pin
linkMass = 7850*(2*p*chain.plateDepth*chain.plateThickness + 0.25*pi*chain.rollerDiameter**2*chain.innerWidth)
inertiaAtPin = linkMass*(p**2 + chain.plateDepth**2)/12 + linkMass*(0.5*p)**2
graphicsLinks = [graphics.RollerChainLink(chain, inner=True), graphics.RollerChainLink(chain, inner=False)]
links = []
firstPins = []
endPins = []
for i in range(len(pins) - 1):
    angle = atan2(pins[i + 1][1] - pins[i][1], pins[i + 1][0] - pins[i][0])
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[pins[i][0], pins[i][1], angle]))
    link = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=linkMass, inertia=inertiaAtPin, centerOfMass=[0.5*p, 0],
                         visualization=VObjectRigidBody2D(graphicsData=graphicsLinks[i % 2])))
    links.append(link)
    firstPins.append(mbs.AddMarker(MarkerBodyRigid(bodyNumber=link)))
    endPins.append(mbs.AddMarker(MarkerBodyRigid(bodyNumber=link, localHT=exu.HT(translation=[p, 0, 0]))))
for i in range(len(firstPins) - 1):
    mbs.AddObject(RevoluteJoint2D(markerNumbers=[endPins[i], firstPins[i + 1]], visualization=VRevoluteJoint2D(show=False)))
markerAnchor = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodySprocket, localHT=exu.HT(translation=[pins[0][0], pins[0][1], 0])))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[markerAnchor, firstPins[0]], visualization=VRevoluteJoint2D(show=False)))

#the slider on a horizontal line, pulled to the right
nodeSlider = mbs.AddNode(NodePoint2D(referenceCoordinates=list(pins[-1])))
slider = mbs.AddObject(MassPoint2D(nodeNumber=nodeSlider, mass=0.05,
                       visualization=VMassPoint2D(graphicsData=[graphics.Brick(size=[0.02, 0.012, 0.012], color=graphics.color.orange)])))
markerSlider = mbs.AddMarker(MarkerBodyPosition(bodyNumber=slider))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[endPins[-1], markerSlider], visualization=VRevoluteJoint2D(show=False)))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                 mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodeSlider, coordinate=1))],
              visualization=VCoordinateConstraint(show=False)))
mbs.AddLoad(LoadForceVector(markerNumber=markerSlider, loadVector=[force, 0, 0], visualization=VLoadForceVector(show=False)))

#the rollers against the sprocket outline
[segmentsData, polynomialData] = sprocket.GenerateSegments()
nData = 4*len(firstPins) #two contact regions per roller
dataNode = mbs.AddNode(NodeGenericData(initialCoordinates=[-1]*nData, numberOfDataCoordinates=nData))
mbs.AddObject(ObjectContactCurveCircles(markerNumbers=[markerSprocket] + firstPins, nodeNumber=dataNode,
              circlesRadii=[0.5*chain.rollerDiameter]*len(firstPins),
              segmentsData=exu.MatrixContainer(segmentsData), polynomialData=exu.MatrixContainer(polynomialData),
              contactStiffness=1e8, contactDamping=1e4, maximumContactRegions=2,
              visualization=VObjectContactCurveCircles(show=False)))

sensorAngle = mbs.AddSensor(SensorNode(nodeNumber=nodeSprocket, storeInternal=True, outputVariableType=exu.OutputVariableType.Coordinates))
sensorVelocity = mbs.AddSensor(SensorNode(name='slider.Vel', nodeNumber=nodeSlider, storeInternal=True,
                                          outputVariableType=exu.OutputVariableType.Velocity))
sensorAcceleration = mbs.AddSensor(SensorNode(name='slider.Acc', nodeNumber=nodeSlider, storeInternal=True,
                                              outputVariableType=exu.OutputVariableType.Acceleration))
#the middle of the third link of the strand, which moves up and down with the roller leaving the sprocket
sensorStrand = mbs.AddSensor(SensorBody(name='strand.Vel', bodyNumber=links[nWrap + 2], localPosition=[0.5*p, 0, 0],
                                        storeInternal=True, outputVariableType=exu.OutputVariableType.Velocity))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
tEnd = 0.4 if testIsActive else 0.8
stepSize = 2e-4
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.timeIntegration.newton.useModifiedNewton = False #the analytic Jacobian of the contacts is cheap
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.sensors.writePeriod = stepSize
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.002
mbs.SolveDynamic(simulationSettings)

#the exact speed of the slider: the smallest of x_i + sqrt(((nStrand + i) p)^2 - dy_i^2) over the rollers i of the wrap
#that are not yet past the departure angle pi/2 - pi/z, differentiated by the angle of the sprocket
data = mbs.GetSensorStoredData(sensorAngle)
t = data[:, 0]
psi = data[:, 3]
psiDot = np.gradient(psi, t)
v = mbs.GetSensorStoredData(sensorVelocity)[:, 1]
vExact = np.zeros(len(t))
for j in range(len(t)):
    xMin = 1e10
    for i in range(nWrap + 1):
        alpha = 0.5*pi + 2*pi*i/z + psi[j]
        if alpha < 0.5*pi - pi/z - 1e-12:
            continue
        dy = rp*sin(alpha) - rp
        root = sqrt(((nStrand + i)*p)**2 - dy**2)
        if rp*cos(alpha) + root < xMin:
            xMin = rp*cos(alpha) + root
            vExact[j] = (-rp*sin(alpha) - dy*rp*cos(alpha)/root)*psiDot[j]
aExact = np.gradient(vExact, t) #with the jumps at the seating of a roller
window = (t > 0.15) & (t <= 0.4) #three tooth periods after the ramp; the same in the longer run outside the test suite
vNominal = abs(omega)*rp
ratio = np.min(v[window])/np.max(v[window])
ratioExact = np.min(vExact[window])/np.max(vExact[window])
errorRMS = np.sqrt(np.mean((v[window] - vExact[window])**2))/vNominal
Check(abs(ratio - ratioExact) < 2e-3, 'the speed ratio min/max ' + str(ratio) + ', exact ' + str(ratioExact))
Check(abs(ratioExact - cos(pi/z)) < 5e-3, 'the exact speed ratio ' + str(ratioExact) + ' against cos(pi/z) ' + str(cos(pi/z)))
Check(errorRMS < 0.01, 'the speed error ' + str(errorRMS) + ' of omega r')
exu.Print('rollerChainPolygonEffectTest: errors', errors, ', speed ratio', ratio, ', exact', ratioExact,
          ', cos(pi/z)', cos(pi/z), ', speed error', errorRMS)

if not testIsActive:
    vs = SC.visualizationSettings
    vs.openGL.light0.shadow = 0.3
    vs.view0.scene.drawWorldBasis = False
    vs.general.autoFitScene = False
    vs.openGL.advanced.initialCenterPoint = [0.085, -0.054, 0] #the model in the upper half, the scopes below
    vs.openGL.advanced.initialMaxSceneSize = 0.3
    vs.openGL.advanced.initialZoom = 0.12
    viewWindow = vs.view0.window
    viewWindow.showScopes = True
    for (i, scope) in enumerate([viewWindow.scope0, viewWindow.scope1, viewWindow.scope2]):
        scope.location = [[i/3, 0.55], [(i + 1)/3, 1]]
    viewWindow.scope0.sensors = [[sensorVelocity, 0]] #the x-component
    viewWindow.scope0.yLabel = 'slider speed (m/s)'
    viewWindow.scope0.minMaxY = [0.96*vNominal*cos(pi/z), 1.04*vNominal]
    viewWindow.scope1.sensors = [[sensorAcceleration, 0]]
    viewWindow.scope1.yLabel = 'slider acceleration (m/s^2)'
    viewWindow.scope1.minMaxY = [-2.5, 2.5]
    viewWindow.scope2.sensors = [[sensorStrand, 1]] #the y-component
    viewWindow.scope2.yLabel = 'vertical speed of the strand (m/s)'
    #the exact speed and acceleration, and the bounds omega r cos(pi/z) and omega r of the speed
    tEndLine = [[0, vNominal], [tEnd, vNominal]]
    SC.renderer.scopes.SetGraphics([
        {'type': 'Line', 'scope': 0, 'points': np.column_stack([t, vExact]).tolist(), 'color': [0, 0, 0, 1], 'width': 2, 'front': True, 'name': 'exact'},
        {'type': 'Line', 'scope': 0, 'points': tEndLine, 'color': [0.8, 0, 0, 0.6], 'width': 1, 'name': 'omega r'},
        {'type': 'Line', 'scope': 0, 'points': [[x, y*cos(pi/z)] for (x, y) in tEndLine], 'color': [0, 0, 0.8, 0.6], 'width': 1,
         'name': 'omega r cos(pi/z)'},
        {'type': 'Line', 'scope': 1, 'points': np.column_stack([t, aExact]).tolist(), 'color': [0, 0, 0, 1], 'width': 2, 'front': True, 'name': 'exact'}])
    mbs.SolutionViewer()

#the failed checks and the speed ratio to 6 digits: the minimum of the sampled speed differs by 4e-12 between builds
exu.sys['testResult'] = errors + round(ratio, 6)
