#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerBeamCurve with elementShape=True, the curve of the shapes of the elements:
#           (a) a cable of 8 elements deformed to a sine: the curve is the cable itself, its Hermite polynomials, to
#               round-off; it passes the nodes and is C1 there, with a jump of the curvature;
#           (b) ObjectANCFBeam with 3 nodes on a half circle: the curve is the axis of the elements, their quadratic
#               polynomial; ObjectBeamGeometricallyExact: the chord between the nodes;
#           (c) the rigid body hanging on a cable by a sliding joint, the model of ANCFslidingJoint.py with 24 elements:
#               ObjectJointCurve on the curve of the elements against ObjectJointSliding, and on the B-spline;
#           (d) a mass point on the cable of (c), a load at the joint: the coordinates of the joint are those of the 2
#               nodes of its element.
#           The result is the number of passed checks plus the sliding coordinate of (c) at 0.5 s.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.beams import GenerateBeamElementsAlongLine
from exudyn import cMath
import numpy as np
import warnings

testIsActive = exu.sys.get('testIsActive', False)
checks = []

#(a) a cable of 8 elements on [0, 2] deformed to a sine of amplitude 0.1 by its initial coordinates
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nElements, L = 8, 2.
h = L/nElements
def Sine(x):
    return 0.1*cMath.sin(np.pi*x/L), 0.1*np.pi/L*cMath.cos(np.pi*x/L)
nodes = []
for i in range(nElements + 1):
    x = i*h
    y, y_x = Sine(x)
    nodes.append(mbs.AddNode(NodePointSlope1(referenceCoordinates=[x, 0, 0, 1, 0, 0],
                                             initialCoordinates=[0, y, 0.5*y, 0, y_x, 0.5*y_x])))
elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], length=h, massPerLength=1,
                                          bendingStiffness=1, axialStiffness=1e4)) for i in range(nElements)]
mShape = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, elementShape=True))
mSpline = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
mbs.Assemble()
shapeError, splineError = 0., 0.
for i, element in enumerate(elements):
    for x in np.linspace(0, h, 7):
        exact = np.array(mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, localPosition=[x, 0, 0], configuration=exu.ConfigurationType.Initial))
        shape = mbs.GetMarkerCurveOutput(mShape, s=i*h + x, segment=i, configuration=exu.ConfigurationType.Initial)['position'][0]
        spline = mbs.GetMarkerCurveOutput(mSpline, s=i*h + x, segment=i, configuration=exu.ConfigurationType.Initial)['position'][0]
        shapeError = max(shapeError, cMath.norm(shape - exact))
        splineError = max(splineError, cMath.norm(spline - exact))
#at the nodes: the tangent continuous, the curvature jumps
tangentJump, curvatureJump = 0., 0.
for i in range(1, nElements):
    left = mbs.GetMarkerCurveOutput(mShape, s=i*h, segment=i - 1, configuration=exu.ConfigurationType.Initial)
    right = mbs.GetMarkerCurveOutput(mShape, s=i*h, segment=i, configuration=exu.ConfigurationType.Initial)
    tangentJump = max(tangentJump, cMath.norm(left['position'][1] - right['position'][1]))
    curvatureJump = max(curvatureJump, cMath.norm(left['position'][2] - right['position'][2]))
exu.Print('(a) the cable: the curve of the elements against the cable', shapeError, ', the B-spline', splineError,
          '; at the nodes the jump of the tangent', tangentJump, ', of the second derivative', curvatureJump)
checks += [shapeError < 1e-14, splineError > 1e-6, tangentJump < 1e-13, curvatureJump > 1e-3]

#(b) ObjectANCFBeam with 3 nodes and ObjectBeamGeometricallyExact on a half circle
def Section():
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([1e5, 1e4, 1e4, 10., 20., 20.])
    section.massPerLength = 2.
    section.inertia = 2e-4*np.diag([2, 1, 1])
    return section
R = 1.
for (kind, nodesPerElement) in [('ANCF', 3), ('GE', 2)]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nElements = 4
    phis = np.linspace(0, np.pi, nElements*(nodesPerElement - 1) + 1)
    nodes = []
    for phi in phis:
        p = [R*cMath.cos(phi), R*cMath.sin(phi), 0]
        A = np.array([[-cMath.sin(phi), -cMath.cos(phi), 0], [cMath.cos(phi), -cMath.sin(phi), 0], [0, 0, 1]])
        if kind == 'ANCF':
            nodes.append(mbs.AddNode(NodePointSlope23(referenceCoordinates=p + list(A[:, 1]) + list(A[:, 2]))))
        else:
            nodes.append(mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=p + list(RotationMatrix2EulerParameters(A)))))
    hElement = R*np.pi/nElements
    elements = []
    for k in range(nElements):
        nodeNumbers = nodes[k*(nodesPerElement - 1):k*(nodesPerElement - 1) + nodesPerElement]
        if kind == 'ANCF':
            elements.append(mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodeNumbers, length=hElement, sectionData=Section())))
        else:
            elements.append(mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=nodeNumbers, length=hElement, sectionData=Section())))
    mShape = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, elementShape=True))
    mbs.Assemble()
    error = 0.
    for k, element in enumerate(elements):
        for x in np.linspace(-0.5*hElement, 0.5*hElement, 9):
            s = k*hElement + x + 0.5*hElement
            segment = min(len(phis) - 2, int(s/(hElement/(nodesPerElement - 1)) + 1e-12))
            curve = mbs.GetMarkerCurveOutput(mShape, s=s, segment=segment)['position'][0]
            if kind == 'ANCF': #the axis of the element
                exact = np.array(mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, localPosition=[x, 0, 0]))
            else: #the chord between the nodes
                p0, p1 = [np.array(mbs.GetNodeOutput(n, exu.OutputVariableType.Position)) for n in mbs.GetObject(element)['nodeNumbers']]
                exact = p0 + (x/hElement + 0.5)*(p1 - p0)
            error = max(error, cMath.norm(curve - exact))
    exu.Print('(b)', kind, nodesPerElement, 'nodes per element: the curve of the elements against their shape', error)
    checks += [error < 1e-14]

#(c) the rigid body hanging on a cable by a sliding joint, as in ANCFslidingJoint.py, with 24 elements
def SlidingBody(joint, tEnd=0.5, steps=1000):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    L, rCable = 2, 0.01
    mbs.CreateGround(referencePosition=[0, 0, 0], graphicsDataList=[graphics.CheckerBoard([0.5*L, -1, 0], normal=[0, 1, 0], size=3)])
    rhoA, EA, EI = 7800*rCable**2*np.pi, 0.25e5, 1
    cable = ObjectANCFCable(massPerLength=rhoA, bendingStiffness=EI, bendingDamping=EI*0.02, axialStiffness=EA,
                            axialDamping=EA*0.02, visualization=VObjectANCFCable(radius=rCable))
    ancf = GenerateBeamElementsAlongLine(mbs=mbs, positionStart=[0, 0, 0], positionEnd=[L, 0, 0], numberOfElements=24,
                                         beamTemplate=cable, gravity=[0, -9.81, 0],
                                         groundConstraintsStart=[1, 1, 1, 0, 1, 1], groundConstraintsEnd=[1, 1, 1, 0, 1, 1])
    s0, hy, sz = 0.1*L, 0.4, 5*rCable
    sizes = [5*rCable, hy - 2*rCable, 10*rCable]
    body = mbs.CreateRigidBody(referencePosition=[s0, -0.5*hy, -sz], inertia=InertiaCuboid(2*7800, sizes), gravity=[0, -9.81, 0],
                               graphicsDataList=[graphics.Brick(size=sizes, color=graphics.color.dodgerblue)])
    mTop = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0.5*hy, sz]))
    first = int(s0/(L/24)) #the element of s0, for ObjectJointSliding
    nData = mbs.AddNode(NodeGenericData(initialCoordinates=[-1 if joint != 'sliding' else first, s0], numberOfDataCoordinates=2))
    if joint == 'sliding':
        with warnings.catch_warnings(): #the deprecated items, the reference here
            warnings.simplefilter('ignore', DeprecationWarning)
            markers = [mbs.AddMarker(MarkerBodyBeamShape(bodyNumber=e)) for e in ancf['elements']]
            oJoint = mbs.AddObject(ObjectJointSliding(markerNumbers=[mTop, markers[first]], slidingMarkerNumbers=markers,
                                                      slidingMarkerOffsets=[L/24*i for i in range(24)], nodeNumber=nData,
                                                      constrainRotations=[0, 0, 0]))
    else:
        mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=ancf['elements'], elementShape=(joint == 'elements')))
        oJoint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mTop, mCurve], nodeNumber=nData))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.newton.useModifiedNewton = True
    settings.timeIntegration.generalizedAlpha.checkInitialConstraints = False #ObjectJointSliding has no velocity level
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = not testIsActive and joint == 'elements'
    settings.solution.file.writePeriod = 0.01
    settings.solution.file.name = 'solution/markerBeamCurveElementShapeTest.txt'
    mbs.Assemble()
    mbs.SolveDynamic(settings)
    return (SC, mbs, mbs.GetObjectOutput(oJoint, exu.OutputVariableType.SlidingCoordinate),
            np.array(mbs.GetObjectOutputBody(body, exu.OutputVariableType.Position)), oJoint)

SCc, mbsC, sElements, pElements, jointC = SlidingBody('elements')
_, _, sSliding, pSliding, _ = SlidingBody('sliding')
_, _, sSpline, pSpline, _ = SlidingBody('spline')
exu.Print('(c) the sliding coordinate at 0.5 s: the curve of the elements', sElements, ', ObjectJointSliding', sSliding,
          ', the B-spline', sSpline, '; the body positions differ by', cMath.norm(pElements - pSliding), 'and', cMath.norm(pSpline - pSliding))
checks += [abs(sElements - sSliding) < 1e-6, cMath.norm(pElements - pSliding) < 1e-6, abs(sSpline - sSliding) > 10*abs(sElements - sSliding)]

#(d) the coordinates of the joint: the 2 nodes of the element of its segment, 6 values each
ltg = mbsC.systemData.GetObjectLTGODE2(jointC)
exu.Print('(d) the joint has', len(ltg), 'coordinates')
checks += [len(ltg) == 7 + 2*6]

if not testIsActive:
    SCc.visualizationSettings.markers.show = True
    SCc.visualizationSettings.openGL.light0.shadow = 0.3
    SCc.visualizationSettings.nodes.show = False
    mbsC.SolutionViewer()

u = float(sum(checks) + round(sElements, 8))
exu.Print('checks', checks)
exu.Print('solution of markerBeamCurveElementShapeTest=', u)
exu.sys['testResult'] = u
