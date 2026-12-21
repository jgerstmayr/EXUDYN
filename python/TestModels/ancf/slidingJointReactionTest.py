#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The reaction forces of a sliding joint on a moving cable, ObjectJointCurve on the curve of the elements
#           (MarkerBeamCurve with elementShape): a mass point slides along a free, flexible ANCF cable bent to a quarter
#           circle, without gravity and without supports. The joint forces act equally
#           and oppositely on the point and on the cable, at the same place, so the total linear and angular momentum
#           of point and cable are kept; the change of the sliding coordinate, an algebraic coordinate of the joint, is
#           no multiplier and gives no force. The momenta of the cable are integrated with 4 Gauss points per element
#           (r x v is of degree 6 along it). The angular momentum is kept to 0.015 percent with 800 steps, the error of
#           the time integration; the change of the sliding coordinate taken as a multiplier would give the moment
#           Delta s r' x lambda on the cable and change it by 13 percent. The
#           result is the number of passed checks plus the sliding coordinate at the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-23
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#a quarter circle of radius 1 in the x-y plane, 6 elements; the chord length of the elements is used as their length
nElements, R, rhoA, mPoint = 6, 1., 2., 0.5
angles = [0.5*np.pi*i/nElements for i in range(nElements + 1)]
h = 0.5*np.pi*R/nElements
nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=[R*cMath.sin(a), R - R*cMath.cos(a), 0, cMath.cos(a), cMath.sin(a), 0]))
         for a in angles]
elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], length=h, massPerLength=rhoA,
                                          bendingStiffness=2., axialStiffness=1e4,
                                          visualization=VObjectANCFCable(radius=0.02)))
            for i in range(nElements)]

v0, s0 = 3., 0.1
mass = mbs.CreateMassPoint(referencePosition=[R*cMath.sin(s0/R), R - R*cMath.cos(s0/R), 0],
                           initialVelocity=[v0*cMath.cos(s0/R), v0*cMath.sin(s0/R), 0], mass=mPoint,
                           graphicsDataList=[graphics.Sphere(radius=0.05, color=graphics.color.red)])
mCable = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, elementShape=True))
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, s0]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mCable],
                                       nodeNumber=nData))
mbs.Assemble()

a, b = np.sqrt(3/7 - 2/7*np.sqrt(6/5)), np.sqrt(3/7 + 2/7*np.sqrt(6/5))
gauss = [(-b, (18 - np.sqrt(30))/36), (-a, (18 + np.sqrt(30))/36), (a, (18 + np.sqrt(30))/36), (b, (18 - np.sqrt(30))/36)]
def Momenta():
    v = mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Velocity)
    p = mPoint*v
    L = mPoint*np.cross(mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position), v)
    for e in elements:
        for (xi, w) in gauss:
            x = 0.5*h*(1 + xi)
            v = mbs.GetObjectOutputBody(e, exu.OutputVariableType.Velocity, localPosition=[x, 0, 0])
            r = mbs.GetObjectOutputBody(e, exu.OutputVariableType.Position, localPosition=[x, 0, 0])
            p = p + 0.5*h*w*rhoA*v
            L = L + 0.5*h*w*rhoA*np.cross(r, v)
    return p, L

p0, L0 = Momenta()
settings = exu.SimulationSettings()
settings.timeIntegration.verboseMode = 0
settings.timeIntegration.newton.relativeTolerance = 1e-12 #the momentum to 1e-12: in the local frame of the modified Newton each iteration does not conserve it, the converged solution does
settings.timeIntegration.endTime = 0.4
settings.timeIntegration.numberOfSteps = 800
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.9
settings.timeIntegration.generalizedAlpha.checkInitialConstraints = False
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
settings.solution.file.writePeriod = 0.002
mbs.SolveDynamic(settings)

p1, L1 = Momenta()
s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
exu.Print('linear momentum', p0, '->', p1, ', angular momentum', L0[2], '->', L1[2], ', s =', s)
checks = [cMath.norm(p1 - p0) < 1e-12, cMath.norm(L1 - L0) < 1e-3*cMath.norm(L0), s > 1.2]
exu.Print('checks', checks)

if not testIsActive:
    SC.visualizationSettings.nodes.show = False
    mbs.SolutionViewer()

u = float(sum(checks) + s)
exu.Print('solution of slidingJointReactionTest=', u)
exu.sys['testResult'] = u
