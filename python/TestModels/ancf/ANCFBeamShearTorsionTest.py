#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectANCFBeam in shear and torsion, static, with the 2-node (linear) and the 3-node (quadratic) element:
#           (a) a short cantilever, EI/(GA L^2) = 1, under a small tip force: three quarters of the deflection are
#               shear; against Timoshenko, F L^3/(3 EI) + F L/GA, with GA the entry of the section stiffness matrix
#               (the shear correction factor included): the shear part is exact, the bending part of the linear element
#               is F L^3/(3 EI) (1 - 1/(4 n^2)) for n elements, the one of its single integration point; the quadratic
#               element is exact with one element;
#           (b) a slender cantilever, EI/(GA L^2) = 1e-6: the linear element does not lock in shear - its deflection is
#               the same F L^3/(3 EI) (1 - 1/(4 n^2)) + F L/GA, and the quadratic one is exact;
#           (c) the short cantilever under a large tip force, a tip deflection of half its length, mostly by shear:
#               against ObjectBeamGeometricallyExact with the same section, extrapolated from 16 and 32 elements;
#           (d) a tip torque about the axis, a twist of 0.2 rad and of 2 rad: against T L/GJ; the cross sections turn
#               about the axis, linearly along it, the slopes stay orthonormal and the axis does not move; at 2 rad the
#               slopes of the quadratic element deviate by 6e-5 with one element, with the default cross section
#               penalty factor 1. Both elements are too stiff in torsion, as the slopes interpolated between the nodes
#               shorten inside the element: the linear one by about phi_e^2/3 for a twist phi_e per element, so it
#               converges with the square of the element length, the quadratic one with the fourth power.
#           The result is the number of passed checks plus the tip deflection of (c) and the twist of (d), 3-node.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-30
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

OVT = exu.OutputVariableType
L = 1.
checks = []

def Section(EA, GA, GJ, EI):
    """the section with the stiffness entries EA, GA_y, GA_z, GJ, EI_y, EI_z; GA includes the shear correction"""
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
    section.massPerLength = 1.
    section.inertia = 0.01*np.eye(3)
    return section

def Settings(numberOfLoadSteps):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-10
    settings.staticSolver.numberOfLoadSteps = numberOfLoadSteps
    return settings

def ANCFCantilever(nElements, nodesPerElement, section, force=None, torque=None, numberOfLoadSteps=1):
    """a cantilever along x of nElements elements with 2 or 3 nodes each, clamped at x = 0, a force on the tip node or a
    torque on the end of the last element; solved statically, returns mbs and the nodes along the axis"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nNodes = nElements*(nodesPerElement - 1) + 1
    nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[L*i/(nNodes - 1), 0, 0, 0, 1, 0, 0, 0, 1])) for i in range(nNodes)]
    elements = []
    for k in range(nElements):
        nodeNumbers = nodes[k:k + 2] if nodesPerElement == 2 else nodes[2*k:2*k + 3] #left, (middle,) right
        elements.append(mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodeNumbers, length=L/nElements, sectionData=section)))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in range(9): #clamped: position and both slopes
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=i))]))
    if force is not None:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=force))
    if torque is not None:
        mTip = mbs.AddMarker(MarkerBodyRigid(bodyNumber=elements[-1], localHT=exu.HT(translation=[0.5*L/nElements, 0, 0])))
        mbs.AddLoad(LoadTorqueVector(markerNumber=mTip, loadVector=torque))
    mbs.Assemble()
    mbs.SolveStatic(Settings(numberOfLoadSteps))
    return mbs, nodes

def GeometricallyExactCantilever(nElements, section, force, numberOfLoadSteps):
    """the same cantilever of ObjectBeamGeometricallyExact; returns the tip position"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[L*k/nElements, 0, 0] + eulerParameters0)) for k in range(nElements + 1)]
    for k in range(nElements):
        mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=nodes[k:k + 2], length=L/nElements, sectionData=section))
    oGround = mbs.AddObject(ObjectGround())
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                              mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[0]))]))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[-1])), loadVector=force))
    mbs.Assemble()
    mbs.SolveStatic(Settings(numberOfLoadSteps))
    return mbs.GetNodeOutput(nodes[-1], OVT.Position)

def TipDeflection(nElements, nodesPerElement, section, F):
    mbs, nodes = ANCFCantilever(nElements, nodesPerElement, section, force=[0, 0, F])
    return mbs.GetNodeOutput(nodes[-1], OVT.Displacement)[2]

def Rates(errors):
    """the convergence rates of errors at element numbers doubling from one to the next"""
    return [cMath.log(abs(errors[i]/errors[i + 1]))/cMath.log(2.) for i in range(len(errors) - 1)]

#(a) the short cantilever, EI/(GA L^2) = 1, against Timoshenko; the small force keeps the geometric nonlinearity at 1e-7
EI, GA, F = 100., 100., -0.1
sectionShort = Section(EA=1e5, GA=GA, GJ=50., EI=EI)
exact = F*L**3/(3*EI) + F*L/GA
def LinearElementError(nElements, EI, GA, F):
    """the relative error of the linear element against Timoshenko: its bending part is short by 1/(4 n^2)"""
    bending = F*L**3/(3*EI)
    return -bending/(4*nElements**2)/(bending + F*L/GA)

errors2 = [TipDeflection(nElements, 2, sectionShort, F)/exact - 1 for nElements in [2, 4, 8]]
errors3 = [TipDeflection(nElements, 3, sectionShort, F)/exact - 1 for nElements in [1, 2]]
exu.Print('(a) short cantilever, Timoshenko', exact, ', relative error 2-node 2, 4, 8 elements', errors2,
          ', 3-node 1, 2 elements', errors3)
checks += [max(abs(errors2[i] - LinearElementError(n, EI, GA, F)) for (i, n) in enumerate([2, 4, 8])) < 1e-6,
           max(abs(e) for e in errors3) < 1e-6]

#(b) the slender cantilever, EI/(GA L^2) = 1e-6: shear locking would stiffen it by orders of magnitude
EIs, GAs, Fs = 1., 1e6, -1e-3
sectionSlender = Section(EA=1e7, GA=GAs, GJ=1., EI=EIs)
exactS = Fs*L**3/(3*EIs) + Fs*L/GAs
errorsS = [TipDeflection(nElements, 2, sectionSlender, Fs)/exactS - 1 for nElements in [4, 8, 16]]
errorS3 = TipDeflection(2, 3, sectionSlender, Fs)/exactS - 1
exu.Print('(b) slender cantilever, relative error 2-node 4, 8, 16 elements', errorsS, ', 3-node 2 elements', errorS3)
checks += [max(abs(errorsS[i] - LinearElementError(n, EIs, GAs, Fs)) for (i, n) in enumerate([4, 8, 16])) < 1e-6,
           abs(errorS3) < 1e-6]

#(c) the short cantilever under a large force against the geometrically exact beam, which converges with the square
#of the element length: extrapolated from 16 and 32 elements
Fl = -40.
(p16, p32) = (GeometricallyExactCantilever(16, sectionShort, [0, 0, Fl], 5), GeometricallyExactCantilever(32, sectionShort, [0, 0, Fl], 5))
pReference = p32 + (p32 - p16)/3
uReference = cMath.norm(pReference - [L, 0, 0])
differences = []
for (nElements, nodesPerElement) in [(16, 2), (4, 3)]:
    mbs, nodes = ANCFCantilever(nElements, nodesPerElement, sectionShort, force=[0, 0, Fl], numberOfLoadSteps=5)
    p = mbs.GetNodeOutput(nodes[-1], OVT.Position)
    differences += [cMath.norm(p - pReference)/uReference]
    exu.Print('(c) large force,', nElements, 'elements of', nodesPerElement, 'nodes: tip position', p)
    pLarge = p
exu.Print('(c) geometrically exact, extrapolated', pReference, ', relative difference of the tip displacement 2-node, 3-node', differences)
checks += [differences[0] < 5e-4, differences[1] < 2e-5]

#(d) a tip torque about the axis: the twist T L/GJ; 2-node with 2, 4, 8 elements, 3-node with 1, 2, 4 elements
GJ = 50.
sectionTorsion = Section(EA=1e5, GA=1e4, GJ=GJ, EI=100.)
for twistExact in [0.2, 2.]:
    errorsByNodes = {}
    for (nodesPerElement, elementNumbers) in [(2, [2, 4, 8]), (3, [1, 2, 4])]:
        errors = []
        for nElements in elementNumbers:
            mbs, nodes = ANCFCantilever(nElements, nodesPerElement, sectionTorsion, torque=[twistExact*GJ/L, 0, 0], numberOfLoadSteps=5)
            twists = []
            for n in nodes:
                R = mbs.GetNodeOutput(n, OVT.RotationMatrix).reshape(3, 3)
                twists += [cMath.atan2(R[2, 1], R[1, 1])]
            errors += [twists[-1]/twistExact - 1]
            #the twist is linear along the axis; the axis does not move; the slopes stay orthonormal and turn about x
            linearity = max(abs(twists[i] - twists[-1]*i/(len(nodes) - 1)) for i in range(len(nodes)))
            axisMotion = max(np.abs(mbs.GetNodeOutput(n, OVT.Displacement)).max() for n in nodes)
            slopeError = 0.
            for (i, n) in enumerate(nodes):
                q = mbs.GetNodeOutput(n, OVT.Coordinates) + [0, 0, 0, 0, 1, 0, 0, 0, 1]
                phi = twists[i]
                slopeError = max(slopeError, cMath.norm(q[3:6] - [0, cMath.cos(phi), cMath.sin(phi)]),
                                 cMath.norm(q[6:9] - [0, -cMath.sin(phi), cMath.cos(phi)]))
            if nodesPerElement == 2:
                checks += [linearity < 1e-10, axisMotion < 1e-12, slopeError < 1e-10]
            else:
                checks += [linearity < 1e-5*twistExact**2, axisMotion < 1e-12, slopeError < 2e-5*twistExact**2]
            exu.Print('(d) twist', twistExact, ',', nElements, 'elements of', nodesPerElement, 'nodes: relative error', errors[-1],
                      ', twist along the axis against linear', linearity, ', motion of the axis', axisMotion, ', slopes against the rotated ones', slopeError)
        errorsByNodes[nodesPerElement] = errors
        if nodesPerElement == 3 and twistExact == 2.:
            twistLarge = twists[-1]
    (rates2, rates3) = (Rates(errorsByNodes[2]), Rates(errorsByNodes[3]))
    exu.Print('(d) twist', twistExact, ': rates 2-node', rates2, ', 3-node', rates3)
    #the linear element, too stiff by about phi_e^2/3 for the twist phi_e of an element
    estimate = -(twistExact/8)**2/3
    checks += [all(e < 0 for e in errorsByNodes[2] + errorsByNodes[3]), abs(errorsByNodes[2][-1]/estimate - 1) < 0.05]
    if twistExact == 0.2:
        checks += [all(1.99 < r < 2.01 for r in rates2), all(3.9 < r < 4.1 for r in rates3), abs(errorsByNodes[3][-1]) < 1e-7]
    else: #still before the asymptotic range with 2 elements
        checks += [1.4 < rates2[0] < rates2[1] < 2.01, 3.2 < rates3[0] < rates3[1] < 4.01, abs(errorsByNodes[3][-1]) < 1e-3]

exu.Print('checks:', checks)
u = sum(checks) + pLarge[2] + twistLarge
exu.Print('solution of ANCFBeamShearTorsionTest=', u)
exu.sys['testResult'] = u
