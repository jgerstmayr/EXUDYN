#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The viscous damping of ObjectBeamGeometricallyExact, from the damping matrix of its BeamSection:
#           (a) the Jacobian of the forces by the velocities against a numerical Jacobian, of one bent and moving
#               element with Euler parameter and with Tait-Bryan nodes;
#           (b) a cantilever released from a static deflection, with the bending damping c EI: the damping ratio of
#               the first mode from the decay of the tip against c omega_1/2, and against the same cantilever of
#               3-node ObjectANCFBeam elements;
#           (c) the energy: the elastic energy of (b) decays, without damping it is kept.
#           The result is the number of passed checks plus the damping ratio of (b).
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
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

checks = []
EA, GA, GJ, EI, rhoA = 1e5, 4e4, 50., 100., 1.

def Section(c=0., inertia=1e-4):
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
    section.dampingMatrix = c*section.stiffnessMatrix
    section.massPerLength = rhoA
    section.inertia = inertia*np.diag([2, 1, 1])
    return section

#(a) the Jacobian by the velocities of one bent, moving element, analytic and numerical
def Node(nodeType, p, R, v, omega):
    if nodeType == 'EP':
        ep = RotationMatrix2EulerParameters(R)
        return NodeRigidBodyEP(referenceCoordinates=list(p) + list(ep), initialVelocities=list(v) + list(AngularVelocity2EulerParameters_t(omega, ep)))
    rot = RotationMatrix2RotXYZ(R)
    return NodeRigidBodyRxyz(referenceCoordinates=list(p) + list(rot), initialVelocities=list(v) + list(AngularVelocity2RotXYZ_t(omega, rot)))

def JacobianVelocities(nodeType, numerical):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    L = 0.5
    n0 = mbs.AddNode(Node(nodeType, [0, 0, 0], RotationMatrixY(0.1) @ RotationMatrixZ(0.2), [0.1, -0.2, 0.3], [1, 2, 3]))
    n1 = mbs.AddNode(Node(nodeType, [0.98*L, 0.05, -0.03], RotationMatrixZ(0.5) @ RotationMatrixX(0.3), [-0.3, 0.2, 0.5], [-2, 1, 4]))
    mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=[n0, n1], length=L, sectionData=Section(c=0.05, inertia=1e-12)))
    mbs.Assemble()
    s = exu.SimulationSettings()
    s.timeIntegration.newton.numericalDifferentiation.doSystemWideDifferentiation = numerical
    s.timeIntegration.newton.numericalDifferentiation.relativeEpsilon = 1e-6
    s.linearSolver.solverType = exu.LinearSolverType.EXUdense
    s.solution.file.write = False
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, s)
    n = mbs.systemData.ODE2Size()
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=0, scalarFactor_ODE2_t=1, scalarFactor_ODE1=0)
    return np.array(solver.GetSystemJacobian())[:n, :n]

for nodeType in ['EP', 'Rxyz']:
    JAnalytic = JacobianVelocities(nodeType, False)
    JNumerical = JacobianVelocities(nodeType, True)
    difference = cMath.norm(JAnalytic - JNumerical)/cMath.norm(JNumerical)
    exu.Print('(a)', nodeType, ': relative difference analytic - numerical Jacobian by the velocities', difference)
    checks += [difference < 1e-5]

#(b), (c) a cantilever of length 1 along x, statically deflected in z by a tip force, then released
L, nElements = 1., 8
omega1 = 1.875104**2*cMath.sqrt(EI/(rhoA*L**4))
c = 2e-3 #the damping matrix c times the stiffness matrix: Kelvin-Voigt damping
def Cantilever(kind, cDamping):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    if kind == 'GE':
        nodes = [mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[L*i/nElements, 0, 0, 0, 0, 0])) for i in range(nElements + 1)]
        elements = [mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=[nodes[i], nodes[i + 1]], length=L/nElements, sectionData=Section(cDamping)))
                    for i in range(nElements)]
        fixed = range(6)
    else:
        nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[L*i/(2*nElements), 0, 0, 0, 1, 0, 0, 0, 1])) for i in range(2*nElements + 1)]
        elements = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes[2*i:2*i + 3], length=L/nElements, sectionData=Section(cDamping)))
                    for i in range(nElements)]
        fixed = range(9)
    for k in fixed:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=k))]))
    load = mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=[0, 0, -1.]))
    sTip = mbs.AddSensor(SensorNode(nodeNumber=nodes[-1], storeInternal=True, outputVariableType=exu.OutputVariableType.Displacement))
    mbs.Assemble()
    staticSettings = exu.SimulationSettings()
    staticSettings.staticSolver.verboseMode = 0
    staticSettings.solution.file.write = False
    mbs.SolveStatic(staticSettings)
    for node in nodes:
        mbs.SetNodeParameter(node, 'initialCoordinates', mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates))
    mbs.SetLoadParameter(load, 'loadVector', [0, 0, 0])
    mbs.Assemble()
    energy0 = sum(mbs.GetObjectOutputBody(e, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0]) for e in elements)
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 0.6 #three periods of the first mode
    settings.timeIntegration.numberOfSteps = 300
    settings.timeIntegration.generalizedAlpha.spectralRadius = 1.
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    mbs.SolveDynamic(settings)
    z = mbs.GetSensorStoredData(sTip)[:, 3]
    peaks = [-z[i] for i in range(1, len(z) - 1) if z[i] < z[i - 1] and z[i] <= z[i + 1]] #the largest deflections downwards
    zeta = cMath.log(peaks[0]/peaks[2])/(2*2*np.pi) if len(peaks) > 2 else 0.
    energy1 = sum(mbs.GetObjectOutputBody(e, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0]) +
                  mbs.GetObjectOutputBody(e, exu.OutputVariableType.KineticEnergy, localPosition=[0, 0, 0]) for e in elements)
    return zeta, energy0, energy1, SC, mbs

zetaGE, energy0, energy1, SCb, mbsB = Cantilever('GE', c)
zetaANCF = Cantilever('ANCF', c)[0]
zetaExact = 0.5*c*omega1
exu.Print('(b) damping ratio of the first mode: geometrically exact', zetaGE, ', ANCF', zetaANCF, ', c omega_1/2 =', zetaExact)
checks += [abs(zetaGE/zetaExact - 1) < 0.05, abs(zetaGE/zetaANCF - 1) < 0.05]
zeta0, energy00, energy01 = Cantilever('GE', 0.)[:3]
exu.Print('(c) energy after 0.6 s, with damping', energy1, 'of', energy0, ', without', energy01, 'of', energy00)
checks += [energy1 < 0.5*energy0, abs(energy01/energy00 - 1) < 1e-3]

if not testIsActive:
    SCb.visualizationSettings.nodes.show = False
    mbsB.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(zetaGE, 6))
exu.Print('solution of geometricallyExactBeamDampingTest=', u)
exu.sys['testResult'] = u
