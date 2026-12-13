#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidTetrahedron (#3453), TET4 and TET10 on a unit cube of six tetrahedra, with material items:
#           the patch test - uniaxial stretch with free lateral contraction, the exact homogeneous solution
#           F = diag(a, b, b) for MaterialSolidBasic and MaterialSolidNeoHooke, displacements, second Piola-Kirchhoff
#           and Cauchy stress -, the analytic Jacobian against numericalJacobian=True at a deformed, moving state for
#           the three solid laws, with Rayleigh damping and with linearKinematics, the mass of the element by
#           MarkerBodyMass, the consistent and the lumped mass by the kinetic energy, an inactive element as a view, and
#           a free cube tumbling under no load: zero strain energy for a rigid rotation, the conserved linear momentum
#           and the energy of the generalized-alpha method with spectral radius 1. The result is the number of failed
#           checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
from itertools import permutations

testIsActive = exu.sys.get('testIsActive', False) #run alone: the renderer and the SolutionViewer of the free cube

youngsModulus, poissonsRatio, density = 1000., 0.3, 100.
lam = youngsModulus*poissonsRatio/((1 + poissonsRatio)*(1 - 2*poissonsRatio)) #Lame parameters
mu = youngsModulus/(2*(1 + poissonsRatio))

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidTetrahedronTest: FAILED: ' + message)
        failed += 1

def Cube(mbs, order, material, initial=None, velocity=None, **parameters):
    """the unit cube of six tetrahedra, the corners positively oriented; TET10 with the mid nodes on the edges;
    returns the elements and the nodes by their reference position"""
    points = [np.array([i % 2, (i//2) % 2, i//4], dtype=float) for i in range(8)]
    nodes = {}
    def Node(p):
        key = tuple(np.round(p, 12))
        if key not in nodes:
            nodes[key] = mbs.AddNode(NodePoint(referenceCoordinates=list(p),
                                               initialCoordinates=[0, 0, 0] if initial is None else list(initial(p)),
                                               initialVelocities=[0, 0, 0] if velocity is None else list(velocity(p))))
        return nodes[key]
    elements = []
    for (a, b, c) in permutations([0, 1, 2]):
        corners = [0, 2**a, 2**a + 2**b, 7]
        X = np.array([points[i] for i in corners])
        if np.linalg.det((X[1:] - X[0]).T) < 0:
            corners[1], corners[2] = corners[2], corners[1]
        P = [points[i] for i in corners]
        nodeNumbers = [Node(p) for p in P]
        if order == 2: #the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3 (Abaqus C3D10)
            nodeNumbers += [Node(0.5*(P[i] + P[j])) for (i, j) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]]
        elements.append(mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodeNumbers, materialNumber=material,
                                                             visualization={'color': graphics.color.lightgreen},
                                                             **parameters)))
    return (elements, nodes)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the patch test: x stretched by a, y and z contract freely by b, S22 = S33 = 0
def LateralStretch(a, law):
    def S22(b):
        if law == 'Basic':
            return lam*(0.5*(a*a - 1) + (b*b - 1)) + mu*(b*b - 1)
        return mu*(1 - 1/b**2) + lam*cMath.log(a*b*b)/b**2 #Neo-Hooke
    b = 1.
    for iteration in range(30):
        b -= S22(b)/((S22(b + 1e-7) - S22(b - 1e-7))/2e-7)
    return b

stretch = 0.2
for order in [1, 2]:
    for (law, materialClass) in [('Basic', MaterialSolidBasic), ('NeoHooke', MaterialSolidNeoHooke)]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        material = mbs.AddMaterial(materialClass(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
        (elements, nodes) = Cube(mbs, order, material)
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for (p, node) in nodes.items(): #x = 0, y = 0, z = 0 symmetry planes, x = 1 moved by the stretch
            for k in range(3):
                if p[k] == 0 or (k == 0 and p[0] == 1):
                    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))],
                                                       offset=stretch if (k == 0 and p[0] == 1) else 0))
        mbs.Assemble()
        settings = exu.SimulationSettings()
        settings.staticSolver.verboseMode = 0
        settings.solution.file.write = False
        settings.staticSolver.newton.relativeTolerance = 1e-12
        settings.staticSolver.newton.absoluteTolerance = 1e-14
        mbs.SolveStatic(settings)

        a = 1 + stretch
        b = LateralStretch(a, law)
        error = max(np.max(np.abs(mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement) - np.array([(a - 1)*p[0], (b - 1)*p[1], (b - 1)*p[2]])))
                    for (p, node) in nodes.items())
        S = mbs.GetObjectOutputBody(elements[0], exu.OutputVariableType.StressLocal, [0.2, 0.3, 0.1])
        sigma = mbs.GetObjectOutputBody(elements[3], exu.OutputVariableType.Stress, [0.1, 0.1, 0.5])
        E = mbs.GetObjectOutputBody(elements[1], exu.OutputVariableType.StrainLocal, [0.25, 0.25, 0.25])
        exu.Print('patch test, TET' + ('4' if order == 1 else '10'), law, ': displacement error', error, ', S_xx =', S[0])
        Check(error < 1e-12, 'patch test displacements ' + law + ' order ' + str(order))
        Check(abs(sigma[0] - a*S[0]/(b*b)) < 1e-10 and np.max(np.abs(S[1:])) < 1e-10 and np.max(np.abs(sigma[1:])) < 1e-10,
              'patch test stresses ' + law + ' order ' + str(order))
        Check(abs(E[0] - 0.5*(a*a - 1)) < 1e-12 and abs(E[1] - 0.5*(b*b - 1)) < 1e-12, 'patch test strains ' + law)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the analytic Jacobian against central differences, at a deformed and moving state
rotation = RotationMatrixZ(0.4) @ RotationMatrixX(0.3)
def Deformed(p):
    return rotation @ (np.diag([1.1, 0.9, 1.05]) @ p) - p + 0.02*np.array([cMath.sin(5*p[k] + k + 1) for k in range(3)])
def Moving(p):
    return np.array([0.3*p[1], -0.2*p[2] + 0.1, 0.5*p[0]]) + 0.1*np.array([cMath.cos(3*x) for x in p])

def Jacobians(order, material, linearKinematics, numericalJacobian):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    Cube(mbs, order, mbs.AddMaterial(material), initial=Deformed, velocity=Moving,
         linearKinematics=linearKinematics, numericalJacobian=numericalJacobian)
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    result = []
    for (factorODE2, factorODE2_t) in [(1, 0), (0, 1)]:
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factorODE2, scalarFactor_ODE2_t=factorODE2_t, scalarFactor_ODE1=0)
        result.append(np.array(solver.GetSystemJacobian())[:n, :n])
    return result

damping = LawDampingRayleigh(alpha=0.3, beta=0.02)
materials = [('Basic', MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio), False),
             ('NeoHooke', MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio), False),
             ('MooneyRivlin', MaterialSolidMooneyRivlin(density=density, c10=200, c01=50, bulkModulus=3000), False),
             ('Basic damped', MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, damping=damping), False),
             ('NeoHooke damped, linear', MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, damping=damping), True)]
for order in [1, 2]:
    for (name, material, linearKinematics) in materials:
        analytic = Jacobians(order, material, linearKinematics, False)
        numerical = Jacobians(order, material, linearKinematics, True)
        for (k, what) in enumerate(['coordinates', 'velocities']):
            scale = np.max(np.abs(numerical[k]))
            difference = np.max(np.abs(analytic[k] - numerical[k]))/scale if scale != 0 else np.max(np.abs(analytic[k]))
            Check(difference < 1e-7, 'Jacobian by the ' + what + ', ' + name + ', order ' + str(order) + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mass: MarkerBodyMass under gravity, the kinetic energy of a translation for the consistent and the lumped mass,
#an inactive element as a view of an active one on the same nodes
for order in [1, 2]:
    for lumpedMass in [False, True]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
        (elements, nodes) = Cube(mbs, order, material, initial=Deformed, velocity=lambda p: np.array([1., 2., 2.]),
                                 lumpedMass=lumpedMass)
        view = mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=mbs.GetObjectParameter(elements[2], 'nodeNumbers'),
                                                    materialNumber=material, activeElement=False))
        mbs.Assemble()
        kineticEnergy = sum(mbs.GetObjectOutputBody(element, exu.OutputVariableType.KineticEnergy, [0, 0, 0]) for element in elements)
        Check(abs(kineticEnergy - 0.5*density*9) < 1e-10, 'the kinetic energy of a translation, lumped ' + str(lumpedMass))
        for quantity in [exu.OutputVariableType.StressLocal, exu.OutputVariableType.Position, exu.OutputVariableType.Velocity]:
            Check(np.max(np.abs(mbs.GetObjectOutputBody(view, quantity, [0.1, 0.2, 0.3]) - mbs.GetObjectOutputBody(elements[2], quantity, [0.1, 0.2, 0.3]))) == 0,
                  'the view gives the outputs of the element')
        Check(mbs.GetObjectOutputBody(view, exu.OutputVariableType.PotentialEnergy, [0, 0, 0]) > 0, 'the view has the strain energy of its element')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a free cube, rotating and moving: no strain energy for the rigid motion, momentum and energy conserved
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
omega = np.array([0.5, 1., 2.])
rigidRotation = RotationMatrixY(0.7) @ RotationMatrixZ(1.2)
(elements, nodes) = Cube(mbs, 2, material, initial=lambda p: rigidRotation @ p - p,
                         velocity=lambda p: np.array([0.2, 0, 0.1]) + np.cross(omega, rigidRotation @ p))
mbs.Assemble()
strainEnergy = sum(mbs.GetObjectOutputBody(element, exu.OutputVariableType.PotentialEnergy, [0, 0, 0]) for element in elements)
Check(abs(strainEnergy) < 1e-12, 'no strain energy for a rigid rotation: ' + str(strainEnergy))

def Energy():
    return sum(mbs.GetObjectOutputBody(element, exu.OutputVariableType.KineticEnergy, [0, 0, 0])
               + mbs.GetObjectOutputBody(element, exu.OutputVariableType.PotentialEnergy, [0, 0, 0]) for element in elements)

def Settings(steps, endTime):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.generalizedAlpha.spectralRadius = 1
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-10
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = 0.01
    return settings

energy0 = Energy()
mbs.SolveDynamic(Settings(200, 1))
energy1 = Energy()
exu.Print('free cube: energy', energy0, '->', energy1, ', relative change', (energy1 - energy0)/energy0)
Check(abs(energy1 - energy0)/energy0 < 1e-3, 'the energy of the free cube')
if not testIsActive: #the tumbling cube
    mbs.SolutionViewer()

#the same cube of TET4 under gravity, by MarkerBodyMass: its mass center, the mean of the centroids of its six elements
#of equal volume, falls as a point
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
velocity0 = np.array([0.2, 0, 0.1])
(elements, nodes) = Cube(mbs, 1, material, velocity=lambda p: velocity0 + np.cross(omega, p))
for element in elements:
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=element)), loadVector=[0, 0, -10]))
mbs.Assemble()
def Center(configuration):
    return np.mean([mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, [0.25, 0.25, 0.25], configuration)
                    for element in elements], axis=0)
endTime = 0.5
mbs.SolveDynamic(Settings(100, endTime))
expected = Center(exu.ConfigurationType.Reference) + endTime*(velocity0 + np.cross(omega, [0.5, 0.5, 0.5])) + 0.5*endTime**2*np.array([0, 0, -10])
difference = np.max(np.abs(Center(exu.ConfigurationType.Current) - expected))
exu.Print('falling cube: the mass center against the point mass, difference', difference)
Check(difference < 1e-8, 'the mass center under gravity')

exu.Print('failed checks:', failed)
u = failed
exu.Print('solution of solidTetrahedronTest=', u)
exu.sys['testResult'] = u
