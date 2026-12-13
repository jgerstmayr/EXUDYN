#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The reaction forces of ObjectJointSliding2D (#3603), with the classical and the new formulation: (1) a mass
#           point sliding freely on a straight clamped cable keeps its velocity - the algebraic coordinate of the
#           sliding coordinate is no multiplier and gives no force; (2) a mass point sliding down a cable inclined by
#           30 degrees, whose slope vectors have the length 2: the velocity g sin(30) t along the cable and the joint
#           force Force, global, m g cos(30) along the unit normal, in both formulations. The result is the number of
#           failed checks plus the velocity of (2).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of (2)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('slidingJoint2DReactionTest: FAILED: ' + message)
        failed += 1

def Slide(classical, stepSize, angle=0., slopeLength=1., g=0., v0=1., tEnd=1., storeSolution=False):
    """a mass point of mass 2 on a clamped cable of 4 elements along the direction of angle, starting at s = 0.5"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    (L, nElements, m) = (4., 4, 2.)
    lElement = L/nElements
    e = np.array([cMath.cos(angle), cMath.sin(angle)])
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    nodes = [mbs.AddNode(Point2DS1(referenceCoordinates=list(lElement*i*e) + list(slopeLength*e))) for i in range(nElements + 1)]
    cables = [mbs.AddObject(Cable2D(length=lElement, massPerLength=1, bendingStiffness=1e3, axialStiffness=1e6,
                                    nodeNumbers=[nodes[i], nodes[i + 1]])) for i in range(nElements)]
    for n in nodes:
        for k in range(4):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=k))]))
    nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=list(0.5*e), initialVelocities=list(v0*e)))
    mbs.AddObject(MassPoint2D(nodeNumber=nPoint, mass=m, visualization=VMassPoint2D(graphicsData=[graphics.Sphere(radius=0.05)])))
    mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
    if g != 0.:
        mbs.AddLoad(Force(markerNumber=mPoint, loadVector=[0, -m*g, 0]))
    cableMarkers = [mbs.AddMarker(MarkerBodyCable2DCoordinates(bodyNumber=c)) for c in cables]
    #the parameter 0.5 of element 0 is at the distance 0.5 also with slopes of length 2: x = 2 xi - 3 xi^2 + 2 xi^3
    nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0, 0.5], numberOfDataCoordinates=2))
    joint = mbs.AddObject(ObjectJointSliding2D(markerNumbers=[mPoint, cableMarkers[0]], slidingMarkerNumbers=cableMarkers,
                                               slidingMarkerOffsets=[i*lElement for i in range(nElements)], nodeNumber=nData,
                                               useClassicalFormulation=classical))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = storeSolution #for the SolutionViewer
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.newton.useModifiedNewton = False
    mbs.SolveDynamic(settings)
    return (SC, mbs, np.array(mbs.GetNodeOutput(nPoint, exu.OutputVariableType.Velocity))[0:2],
            np.array(mbs.GetObjectOutput(joint, exu.OutputVariableType.Force))[0:2])

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) free sliding: the velocity is kept, independent of the step size
for classical in [True, False]:
    for stepSize in [1e-2, 1e-3]:
        (SC, mbs, v, F) = Slide(classical, stepSize)
        exu.Print('free sliding,', 'classical' if classical else 'new', 'formulation, step', stepSize, ': v =', v, ', Force =', F)
        Check(np.max(np.abs(v - [1, 0])) < 1e-12 and np.max(np.abs(F)) < 1e-10,
              'the free sliding, classical=' + str(classical) + ', step ' + str(stepSize) + ': ' + str(v) + ', ' + str(F))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) sliding up and back down a cable inclined by 30 degrees with slopes of length 2, under gravity
(angle, g, v0, tEnd) = (np.pi/6, 10., 2., 0.5)
vExact = (v0 - g*cMath.sin(angle)*tEnd)*np.array([cMath.cos(angle), cMath.sin(angle)])
FExact = 2*g*cMath.cos(angle)*np.array([-cMath.sin(angle), cMath.cos(angle)]) #m g cos(30) along the unit normal, on the point
forces = []
for classical in [True, False]:
    (SC, mbs, v, F) = Slide(classical, 1e-3, angle=angle, slopeLength=2., g=g, v0=v0, tEnd=tEnd)
    exu.Print('inclined cable,', 'classical' if classical else 'new', 'formulation: v =', v, '(exact', vExact, '), Force =', F, '(exact', FExact, ')')
    Check(np.max(np.abs(v - vExact)) < 1e-8 and np.max(np.abs(F - FExact)) < 1e-4*cMath.norm(FExact), #the multipliers to the Newton tolerance
          'the inclined cable, classical=' + str(classical) + ': ' + str(v) + ', ' + str(F))
    forces += [F]
result = cMath.norm(v)

if not testIsActive: #the point sliding up and back on the inclined cable
    (SC, mbs, v, F) = Slide(False, 1e-3, angle=angle, slopeLength=2., g=g, v0=v0, tEnd=tEnd, storeSolution=True)
    mbs.SolutionViewer()

exu.Print('slidingJoint2DReactionTest: failed checks =', failed)
result += failed
exu.Print('solution of slidingJoint2DReactionTest=', result)
exu.sys['testResult'] = result
