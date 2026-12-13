#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The roller chains of exudyn.machines: RollerChain, RollerChainSprocket and RollerChainDrive with the
#           ObjectContactCurveCircles they create.
#           - The sprocket of chain 08B with 17 teeth against the dimensions of DIN 8196 (Schlecht, Maschinenelemente
#             2, eq. 22.85 to 22.95): pitch, root and tip diameter, the limits of the seating and flank radius and of
#             the seating angle; its outline closed and counterclockwise, its polynomial contact segments joined.
#           - A drive of three sprockets: every link exactly one pitch long, the rollers on the pitch circles in the
#             seats of the phases, an even number of links, the slack span longer than its chord.
#           - A drive of 12 and 18 teeth, the driver at a constant speed after a ramp, a viscous load on the driven
#             sprocket: the chain cannot slip, so the driven sprocket turns by z1/z2 of the driver's angle.
#           Run alone, it shows the drive in the SolutionViewer.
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
from exudyn.machines import RollerChain, RollerChainSprocket, RollerChainDrive
from exudyn.cMath import atan2, pi, norm
import numpy as np
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('rollerChainDriveTest: FAILED:', text)

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the sprocket of DIN 8196, in mm: 08B, z = 17
chain = RollerChain.FromStandard('08B')
sprocket = RollerChainSprocket(chain, 17)
mm = 1e3
for (value, expected, name) in [(sprocket.pitchDiameter, 69.12, 'd'), (sprocket.rootDiameter, 60.61, 'd_f'),
                                (sprocket.tipDiameterLimits[0], 72.11, 'd_a min'), (sprocket.tipDiameterLimits[1], 76.48, 'd_a max'),
                                (sprocket.seatingRadiusLimits[0], 4.30, 'r1 min'), (sprocket.seatingRadiusLimits[1], 4.44, 'r1 max'),
                                (sprocket.flankRadiusLimits[0], 19.4, 'r2 min'), (sprocket.flankRadiusLimits[1], 31.9, 'r2 max')]:
    digits = len(str(expected).split('.')[1]) #the values to the digits given
    Check(abs(mm*value - expected) <= 0.5*10**-digits, name + ' = ' + str(mm*value) + ', expected ' + str(expected))
Check(abs(sprocket.seatingAngleLimits[0]*180/pi - 114.7) < 0.06 and abs(sprocket.seatingAngleLimits[1]*180/pi - 134.7) < 0.06,
      'the seating angle limits')
profile = sprocket.GenerateProfile()
area = 0.5*np.sum(profile[:, 0]*np.roll(profile[:, 1], -1) - np.roll(profile[:, 0], -1)*profile[:, 1])
Check(area > 0, 'the outline is counterclockwise')
[segmentsData, polynomialData] = sprocket.GenerateSegments()
Check(len(segmentsData) == len(polynomialData), 'one row of polynomialData per segment')
Check(max(norm(segmentsData[i, 2:4] - segmentsData[(i + 1) % len(segmentsData), 0:2]) for i in range(len(segmentsData))) < 1e-15,
      'the segments are joined')
radii = [norm(q) for q in profile]
Check(min(radii) < 0.5*sprocket.rootDiameter and max(radii) <= 0.5*sprocket.tipDiameter*(1 + 1e-12), 'the outline between root and tip')

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a drive of three sprockets
drive3 = RollerChainDrive(chain, [[17, [0, 0], 'L'], [12, [0.25, 0.15], 'L'], [21, [0.4, -0.05], 'L']], slackSide=[0, -1])
pins = drive3.pinPositions
lengths = [norm(pins[(i + 1) % len(pins)] - pins[i]) for i in range(len(pins))]
Check(max(abs(np.array(lengths) - chain.pitch)) < 1e-12, 'all links one pitch long')
Check(drive3.nLinks % 2 == 0 and drive3.nLinks == len(pins), 'an even number of links')
Check(drive3.slackLinks*chain.pitch > drive3.slackChord, 'the slack span is longer than its chord')
for (k, s) in enumerate(drive3.sprockets):
    seats = s.SeatAngles(drive3.phases[k])
    seated = 0
    for q in pins:
        if abs(norm(q - drive3.centers[k]) - s.pitchRadius) < 1e-12:
            a = atan2(q[1] - drive3.centers[k][1], q[0] - drive3.centers[k][0])
            Check(min(abs((a - b + pi) % (2*pi) - pi) for b in seats) < 1e-9, 'a roller on sprocket ' + str(k) + ' off its seat')
            seated += 1
    Check(seated >= 2, 'rollers seated on sprocket ' + str(k))

#a tensioner inside the lower span, as in chainDriveExample.py: its small wrap holds one or two rollers, not a full turn
driveT = RollerChainDrive(chain, [[17, [0, 0], 'L'], [25, [0.32, 0], 'L'], [12, [0.16, -0.028], 'L']], slackSpan=2,
                          slackSide=[0, -1])
seatedT = sum(1 for q in driveT.pinPositions if abs(norm(q - driveT.centers[2]) - driveT.sprockets[2].pitchRadius) < 1e-12)
Check(1 <= seatedT <= 2, 'the rollers on the tensioner: ' + str(seatedT))
Check(driveT.nLinks*chain.pitch < driveT.tautLength + 4*chain.pitch, 'the chain of the tensioner drive is not longer than needed')

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a drive of 12 and 18 teeth, simulated
SC = exu.SystemContainer()
mbs = SC.AddSystem()
z1, z2 = 12, 18
s1 = RollerChainSprocket(chain, z1, profile='minimumGap')
s2 = RollerChainSprocket(chain, z2, profile='minimumGap')
distance = 10*chain.pitch
drive = RollerChainDrive(chain, [[s1, [0, 0], 'R'], [s2, [distance, 0], 'R']])
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5*distance, -0.06, -0.02], size=0.4)])
omega = -2*pi #the driver clockwise: the chain leaves it into the slack span, the upper one
markers = []
nodes = []
for k in range(2):
    sp = drive.sprockets[k]
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[drive.centers[k][0], drive.centers[k][1], drive.phases[k]]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=0.2, inertia=1e-3,
                         visualization=VObjectRigidBody2D(graphicsData=[graphics.RollerChainSprocket(sp, boreRadius=0.005)])))
    nodes.append(node)
    markers.append(mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)))
    markerGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=[drive.centers[k][0], drive.centers[k][1], 0])))
    mbs.AddObject(RevoluteJoint2D(markerNumbers=[markerGround, markers[-1]], visualization=VRevoluteJoint2D(show=False)))
    if k == 0: #the driver: a speed with a ramp
        nGround = mbs.AddNode(NodePointGround())
        mCoordinates = [mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                        mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=2))]
        mbs.AddObject(CoordinateConstraint(markerNumbers=mCoordinates, velocityLevel=True,
                      offsetUserFunction_t=lambda mbs, t, itemNumber, lOffset: SmoothStep(t, 0, 0.1, 0, omega),
                      visualization=VCoordinateConstraint(show=False)))
    else: #a viscous load
        mbs.AddObject(TorsionalSpringDamper(markerNumbers=[markerGround, markers[-1]], damping=0.1,
                                            visualization=VTorsionalSpringDamper(show=False)))
items = drive.CreateItems(mbs, markers, contactStiffness=1e7, contactDamping=1e3, gravity=[0, -9.81])
sensors = [mbs.AddSensor(SensorNode(nodeNumber=n, storeInternal=True, outputVariableType=exu.OutputVariableType.Coordinates))
           for n in nodes]
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
tEnd = 0.25
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/2e-4)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.timeIntegration.newton.useModifiedNewton = False #the analytic Jacobian of the contacts is cheap
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.sensors.writePeriod = 1e-3
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.005
mbs.SolveDynamic(simulationSettings)

#the angles turned in the second half: the ratio of the teeth
phi1 = mbs.GetSensorStoredData(sensors[0])[:, 3]
phi2 = mbs.GetSensorStoredData(sensors[1])[:, 3]
iHalf = len(phi1)//2
ratio = (phi2[-1] - phi2[iHalf])/(phi1[-1] - phi1[iHalf])
Check(abs(ratio - z1/z2) < 0.02*z1/z2, 'the transmission ratio ' + str(ratio) + ', expected ' + str(z1/z2))
exu.Print('rollerChainDriveTest: errors', errors, ', ratio', ratio, ', z1/z2', z1/z2)

if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    SC.visualizationSettings.view0.scene.drawWorldBasis = False
    mbs.SolutionViewer()

#the failed checks and the numbers of links; the transmission ratio is checked above
exu.sys['testResult'] = errors + drive3.nLinks + drive.nLinks + driveT.nLinks
