#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectANCFBeam with 3 nodes, a quadratic axis, against the 2-node element and the analytic solutions:
#           (a) a cantilever under a tip force: the deflection against Timoshenko, F L^3/(3 EI) + F L/(GA), with 2-
#               and 3-node elements on the same nodes; the 3-node element converges faster;
#           (b) a slender cantilever, EI/(GA L^2) = 1e-6: the 3-node element with its reduced integration does not
#               lock in shear;
#           (c) a cantilever under a tip torque: the twist T L/(GJ);
#           (d) a free element under gravity, of 2 and 3 nodes: every node falls by g t^2/2 (the mass-weighted
#               Jacobian over the element);
#           (e) the first bending eigenfrequency of the cantilever against Euler-Bernoulli.
#           The result is the number of passed checks plus the tip deflection of (a) with 3-node elements in mm.
#
# Author:   Johannes Gerstmayr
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

checks = []

def Section(EA, GA, GJ, EI, rhoA=1., inertia=0.01):
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
    section.massPerLength = rhoA
    section.inertia = inertia*np.eye(3)
    return section

def Beam(mbs, L, nElements, nodesPerElement, section, clamped=True):
    """a straight beam along x of nElements elements with 2 or 3 nodes each, clamped at x = 0; returns the nodes
    along the axis and the elements"""
    nNodes = nElements*(nodesPerElement - 1) + 1
    nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[L*i/(nNodes - 1), 0, 0, 0, 1, 0, 0, 0, 1])) for i in range(nNodes)]
    elements = []
    for k in range(nElements):
        if nodesPerElement == 2:
            nodeNumbers = [nodes[k], nodes[k + 1]]
        else:
            nodeNumbers = [nodes[2*k], nodes[2*k + 1], nodes[2*k + 2]] #left, middle, right
        elements.append(mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodeNumbers, length=L/nElements, sectionData=section,
                                                     visualization=VObjectANCFBeam(sectionGeometry=exu.BeamSectionGeometry()))))
    if clamped:
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for i in range(9):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=i))]))
    return nodes, elements

def SolveStatic(mbs):
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-10
    settings.staticSolver.numberOfLoadSteps = 1
    mbs.SolveStatic(settings)

def TipDeflection(nElements, nodesPerElement, EI, GA, F, L=1.):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes, elements = Beam(mbs, L, nElements, nodesPerElement, Section(EA=1e6, GA=GA, GJ=1e3, EI=EI))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=[0, 0, F]))
    mbs.Assemble()
    SolveStatic(mbs)
    return mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)[2]

#(a) a cantilever under a small tip force against Timoshenko, on the same nodes: nE 2-node or nE/2 3-node elements
EI, GA, F, L = 100., 1e4, -0.1, 1.
exact = F*L**3/(3*EI) + F*L/GA
exu.Print('(a) cantilever, Timoshenko', exact)
errors2, errors3 = [], []
for nNodes in [5, 9, 17]:
    u2 = TipDeflection(nNodes - 1, 2, EI, GA, F)
    u3 = TipDeflection((nNodes - 1)//2, 3, EI, GA, F)
    errors2.append(abs(u2/exact - 1))
    errors3.append(abs(u3/exact - 1))
    exu.Print('   ', nNodes, 'nodes: 2-node elements', u2, ', 3-node elements', u3)
uA3 = u3
exu.Print('    relative errors 2-node', errors2, ', 3-node', errors3)
checks += [max(errors3) < 1e-6, errors3[-1] < 0.01*errors2[-1]]

#(b) a slender cantilever, EI/(GA L^2) = 1e-6: shear locking would stiffen it by orders of magnitude
EIb, GAb = 1., 1e6
exactB = F*L**3/(3*EIb) + F*L/GAb
uB = TipDeflection(4, 3, EIb, GAb, F)
exu.Print('(b) slender cantilever, 4 3-node elements', uB, ', exact', exactB)
checks += [abs(uB/exactB - 1) < 0.01]

#(c) a tip torque about the axis: the twist T L/GJ
SC = exu.SystemContainer()
mbs = SC.AddSystem()
GJ, T = 50., 0.2
nodes, elements = Beam(mbs, L, 4, 3, Section(EA=1e6, GA=1e4, GJ=GJ, EI=100.))
mbs.AddLoad(LoadTorqueVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=elements[-1], localPosition=[0.5*L/4, 0, 0])),
                             loadVector=[T, 0, 0]))
mbs.Assemble()
SolveStatic(mbs)
twist = mbs.GetObjectOutputBody(elements[-1], exu.OutputVariableType.Rotation, localPosition=[0.5*L/4, 0, 0])[0]
exu.Print('(c) twist', twist, ', exact', T*L/GJ)
checks += [abs(twist/(T*L/GJ) - 1) < 1e-3]

#(d) a free element under gravity: every node falls by g t^2/2
for nodesPerElement in [2, 3]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes, elements = Beam(mbs, L, 1, nodesPerElement, Section(EA=1e5, GA=1e4, GJ=100., EI=100.), clamped=False)
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=elements[0])), loadVector=[0, 0, -10]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 0.1
    settings.timeIntegration.numberOfSteps = 100
    settings.solution.file.write = not testIsActive
    settings.solution.file.name = 'solution/ANCFBeam3NodeTest' + str(nodesPerElement) + '.txt' #its own file, for its viewer
    mbs.SolveDynamic(settings)
    falls = [mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement)[2] for n in nodes]
    exu.Print('(d)', nodesPerElement, 'nodes: the nodes fell by', falls, ', exact', -0.5*10*0.1**2)
    #the slopes have no mass of their own, so the initial accelerations are taken zero: the fall is late by O(h)
    checks += [max(falls) - min(falls) < 1e-12, abs(np.mean(falls)/(-0.05) - 1) < 0.02]
    SCd, mbsD = SC, mbs

#(e) the first bending eigenfrequency of the cantilever: 1.8751^2/(2 pi) sqrt(EI/(rho A L^4))
SC = exu.SystemContainer()
mbs = SC.AddSystem()
rhoA = 1.
nodes, elements = Beam(mbs, L, 8, 3, Section(EA=1e6, GA=1e6, GJ=1e3, EI=EI, rhoA=rhoA, inertia=1e-8), clamped=False)
mbs.Assemble()
#the slopes have no mass of their own: the mass matrix is singular, the sparse solver finds the lowest modes
values, modes = mbs.ComputeODE2Eigenvalues(useSparseSolver=True, numberOfEigenvalues=4, constrainedCoordinates=list(range(9)),
                                           convert2Frequencies=False)
frequencies = np.sqrt(np.abs(values))/(2*np.pi)
fExact = 1.875104**2/(2*np.pi)*cMath.sqrt(EI/(rhoA*L**4))
exu.Print('(e) first bending frequency', frequencies[0], ', Euler-Bernoulli', fExact)
checks += [abs(frequencies[0]/fExact - 1) < 2e-3]

if not testIsActive:
    SCd.visualizationSettings.nodes.show = False
    mbsD.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(uA3*1000, 6))
exu.Print('solution of ANCFBeam3NodeTest=', u)
exu.sys['testResult'] = u
