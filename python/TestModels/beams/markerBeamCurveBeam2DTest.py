#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerBeamCurve on ObjectBeamGeometricallyExact2D, the curve of the positions of its nodes in the plane:
#           (a) nodes of 2- and 3-node elements on a half circle: the curve lies on the circle within O(h^4), its
#               normal is the normal of the plane, its binormal points outwards; in the segments away from the ends it
#               is the curve of ObjectANCFCable2D with the same nodal positions, to round-off;
#           (b) a bent state with velocities: the Jacobians times the velocities give the velocity and the angular
#               velocity of the frame, which agree with central differences; the rotation coordinates do not enter;
#           (c) with elementShape, the chord between the nodes of 2-node elements and the parabola of 3-node elements;
#           (d) sectionOffset is refused.
#           The result is the number of passed checks plus the curve error of (a) on 16 elements.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []

def Chain2D(mbs, points, angles, length, nodesPerElement=2, kind='GE2D'):
    """a chain of ObjectBeamGeometricallyExact2D (kind 'GE2D') or ObjectANCFCable2D ('cable') through the 2D points,
    the rotations or the slopes from the angles of the tangent"""
    nodes = []
    for (p, phi) in zip(points, angles):
        if kind == 'GE2D':
            nodes.append(mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[p[0], p[1], phi])))
        else:
            nodes.append(mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[p[0], p[1], cMath.cos(phi), cMath.sin(phi)])))
    elements = []
    for k in range((len(points) - 1)//(nodesPerElement - 1)):
        nodeNumbers = nodes[k*(nodesPerElement - 1):k*(nodesPerElement - 1) + nodesPerElement]
        if kind == 'GE2D':
            elements.append(mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=nodeNumbers, length=length,
                massPerLength=1., crossSectionInertia=1e-3, bendingStiffness=10.,
                axialStiffness=1e4, shearStiffness=1e4)))
        else:
            elements.append(mbs.AddObject(ObjectANCFCable2D(nodeNumbers=nodeNumbers, length=length,
                massPerLength=1., bendingStiffness=10., axialStiffness=1e4)))
    return nodes, elements

#(a) the nodes on a half circle of radius R
R = 1.
def Arc(nodesPerElement, nElements, kind='GE2D', elementShape=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nNodes = nElements*(nodesPerElement - 1) + 1
    phis = np.linspace(0, np.pi, nNodes)
    points = [[R*cMath.cos(phi), R*cMath.sin(phi)] for phi in phis]
    nodes, elements = Chain2D(mbs, points, phis + 0.5*np.pi, R*np.pi/nElements, nodesPerElement, kind)
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, elementShape=elementShape))
    mbs.Assemble()
    return SC, mbs, mCurve

def ArcErrors(nodesPerElement, nElements):
    SC, mbs, mCurve = Arc(nodesPerElement, nElements)
    curveError, normalError, binormalError = 0., 0., 0.
    for s in np.linspace(0, R*np.pi, 97):
        phi = s/R
        exact = np.array([R*cMath.cos(phi), R*cMath.sin(phi), 0])
        curve = mbs.GetMarkerCurveOutput(mCurve, s=s)
        curveError = max(curveError, cMath.norm(curve['position'][0] - exact))
        normalError = max(normalError, cMath.norm(curve['frame'][:, 1] - np.array([0, 0, 1])))
        binormalError = max(binormalError, cMath.norm(curve['frame'][:, 2] - exact/R))
    return curveError, normalError, binormalError

for nodesPerElement in [2, 3]:
    errors = [ArcErrors(nodesPerElement, nNodes//(nodesPerElement - 1)) for nNodes in [8, 16]]
    order = cMath.log(errors[0][0]/errors[1][0])/cMath.log(2.)
    exu.Print('(a)', nodesPerElement, 'nodes per element: curve error', errors[0][0], errors[1][0], '(order', order,
              '), normal', errors[1][1], ', binormal', errors[1][2])
    checks += [errors[1][0] < 1e-4, order > 3.5, errors[1][1] < 1e-14, errors[1][2] < 3e-3]
    if nodesPerElement == 2:
        curveError16 = errors[1][0]

#the curve of the cable with the same nodes, in the segments whose 6 nodes are all nodes of the chain
nElements = 12
SCa, mbsGE, mGE = Arc(2, nElements)
SCb, mbsCable, mCable = Arc(2, nElements, 'cable')
h = R*np.pi/nElements
differenceToCable = 0.
for segment in range(2, nElements - 3):
    for u in np.linspace(0, 1, 5):
        s = (segment + u)*h
        a = mbsGE.GetMarkerCurveOutput(mGE, s=s, segment=segment)
        b = mbsCable.GetMarkerCurveOutput(mCable, s=s, segment=segment)
        differenceToCable = max(differenceToCable, np.max(np.abs(a['position'] - b['position'])), np.max(np.abs(a['frame'] - b['frame'])))
exu.Print('(a) the interior segments against ObjectANCFCable2D:', differenceToCable)
checks += [differenceToCable < 1e-13]

#(b) a bent state with velocities: the Jacobians and the angular velocity against central differences
def RandomState(nodesPerElement):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nElements = 6//(nodesPerElement - 1)
    nNodes = nElements*(nodesPerElement - 1) + 1
    xs = np.linspace(0, 1.2, nNodes)
    points = [[x, 0.1*cMath.sin(2*x) + 0.05*x*x] for x in xs]
    nodes, elements = Chain2D(mbs, points, [0.2*cMath.cos(2*x) for x in xs], 1.2/nElements, nodesPerElement)
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
    mbs.Assemble()
    rng = np.random.default_rng(1)
    v = rng.uniform(-1, 1, mbs.systemData.ODE2Size())
    q0 = np.array(mbs.systemData.GetODE2Coordinates())
    mbs.systemData.SetODE2Coordinates_t(v)
    errorJacobians, errorDifferences, rotationColumns = 0., 0., 0.
    dt = 1e-6
    for s in [0.05, 0.37, 0.61, 1.17]:
        curve = mbs.GetMarkerCurveOutput(mCurve, s=s, jacobians=True)
        vLocal = v[curve['coordinates']]
        errorJacobians = max(errorJacobians, cMath.norm(curve['positionJacobian'] @ vLocal - curve['velocity']),
                             cMath.norm(curve['rotationJacobian'] @ vLocal - curve['angularVelocity']))
        #the columns of the rotation coordinates, each third of a node
        rotationColumns = max(rotationColumns, np.max(np.abs(curve['positionJacobian'][:, 2::3])),
                              np.max(np.abs(curve['rotationJacobian'][:, 2::3])))
        states = []
        for sign in [1, -1]:
            mbs.systemData.SetODE2Coordinates(q0 + sign*dt*v)
            states.append(mbs.GetMarkerCurveOutput(mCurve, s=s))
        mbs.systemData.SetODE2Coordinates(q0)
        velocity = (states[0]['position'][0] - states[1]['position'][0])/(2*dt)
        W = (states[0]['frame'] - states[1]['frame'])/(2*dt) @ curve['frame'].T
        omega = np.array([W[2, 1], W[0, 2], W[1, 0]])
        errorDifferences = max(errorDifferences, cMath.norm(velocity - curve['velocity']), cMath.norm(omega - curve['angularVelocity']))
    return errorJacobians, errorDifferences, rotationColumns

for nodesPerElement in [2, 3]:
    errorJacobians, errorDifferences, rotationColumns = RandomState(nodesPerElement)
    exu.Print('(b)', nodesPerElement, 'nodes per element: |Jacobians v - velocities|', errorJacobians,
              ', |velocities - central differences|', errorDifferences, ', rotation columns', rotationColumns)
    checks += [errorJacobians < 1e-12, errorDifferences < 1e-6, rotationColumns == 0.]

#(c) elementShape: the chord of 2-node elements, the parabola through the 3 nodes of 3-node elements
nElements = 4
for nodesPerElement in [2, 3]:
    SC, mbs, mCurve = Arc(nodesPerElement, nElements, elementShape=True)
    nNodes = nElements*(nodesPerElement - 1) + 1
    phis = np.linspace(0, np.pi, nNodes)
    nodesXY = np.array([[R*cMath.cos(phi), R*cMath.sin(phi), 0] for phi in phis])
    hElement = R*np.pi/nElements
    shapeError = 0.
    for k in range(nElements):
        for xi in np.linspace(0, 1, 7):
            s = (k + xi)*hElement
            segment = min(int((s + 1e-12)/(hElement/(nodesPerElement - 1))), nElements*(nodesPerElement - 1) - 1)
            p = mbs.GetMarkerCurveOutput(mCurve, s=s, segment=segment)['position'][0]
            local = nodesXY[k*(nodesPerElement - 1):k*(nodesPerElement - 1) + nodesPerElement]
            if nodesPerElement == 2:
                exact = (1 - xi)*local[0] + xi*local[1]
            else:
                exact = 2*(xi - 0.5)*(xi - 1)*local[0] - 4*xi*(xi - 1)*local[1] + 2*xi*(xi - 0.5)*local[2]
            shapeError = max(shapeError, cMath.norm(p - exact))
    exu.Print('(c) elementShape,', nodesPerElement, 'nodes per element: distance to the shape of the elements', shapeError)
    checks += [shapeError < 1e-14]

#(d) sectionOffset is refused
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nodes, elements = Chain2D(mbs, [[0, 0], [0.5, 0], [1, 0]], [0, 0, 0], 0.5)
mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, sectionOffset=[0.01, 0]))
refused = False
try:
    mbs.Assemble()
except Exception as error:
    refused = 'sectionOffset must be zero on ObjectBeamGeometricallyExact2D' in str(error)
exu.Print('(d) sectionOffset refused:', refused)
checks += [refused]

exu.Print('passed checks:', sum(checks), 'of', len(checks))
u = sum(checks) + round(curveError16, 8)
exu.Print('solution of markerBeamCurveBeam2DTest=', u)
exu.sys['testResult'] = u
