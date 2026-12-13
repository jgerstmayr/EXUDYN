#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidElement with the trilinear hexahedron HEX8 (Abaqus C3D8): the patch test on a cube of 2 x 2 x 2
#           distorted elements - a homogeneous deformation prescribed at the boundary nodes, the free inner node, a
#           constant stress for MaterialSolidBasic, MaterialSolidNeoHooke and linearKinematics, with 8 and 27 integration
#           points -, a rigid rotation without strain energy, stress and forces, the analytic Jacobian against
#           numericalJacobian=True at a deformed, moving state, the consistent and the lumped mass by the kinetic energy,
#           the refusal of a material with a history, and the first bending eigenfrequency of a clamped block of HEX8
#           against the same block split into TET4 and a reference of TET10. The result is the number of failed checks
#           plus the eigenfrequency of HEX8.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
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

testIsActive = exu.sys.get('testIsActive', False) #run alone: the TET10 reference recomputed and the deformed patch drawn

youngsModulus, poissonsRatio, density = 1000., 0.3, 100.
lam = youngsModulus*poissonsRatio/((1 + poissonsRatio)*(1 - 2*poissonsRatio)) #Lame parameters
mu = youngsModulus/(2*(1 + poissonsRatio))

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidElementHex8Test: FAILED: ' + message)
        failed += 1

hexCorners = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)] #C3D8 node order

def Block(mbs, divisions, size, material, elementType='Hex8', distortion=0., initial=None, velocity=None, **parameters):
    """the block [0, size] of divisions[0] x divisions[1] x divisions[2] cells, as HEX8, or each cell split into six
    TET4 or TET10; the inner grid nodes moved by distortion (as a part of the cell size), the nodes of the boundary
    within their face or edge; returns the elements and the nodes as a dict of the reference position to the node"""
    h = np.array(size, dtype=float)/np.array(divisions)
    def GridPoint(index):
        p = h*np.array(index, dtype=float)
        for d in range(3):
            if 0 < index[d] < divisions[d]:
                p[d] += distortion*h[d]*cMath.sin(1.3*index[0] + 2.1*index[1] + 0.7*index[2] + 1.7*d)
        return p
    nodes = {}
    def Node(p):
        key = tuple(np.round(p, 12))
        if key not in nodes:
            nodes[key] = mbs.AddNode(NodePoint(referenceCoordinates=list(p),
                                               initialCoordinates=[0, 0, 0] if initial is None else list(initial(p)),
                                               initialVelocities=[0, 0, 0] if velocity is None else list(velocity(p))))
        return nodes[key]
    elements = []
    for i in range(divisions[0]):
        for j in range(divisions[1]):
            for k in range(divisions[2]):
                P = [GridPoint((i + a, j + b, k + c)) for (a, b, c) in hexCorners]
                if elementType == 'Hex8':
                    elements.append(mbs.AddObject(ObjectSolidElement(nodeNumbers=[Node(p) for p in P], materialNumber=material,
                                                                     visualization={'color': graphics.color.lightgreen},
                                                                     **parameters)))
                    continue
                byBits = [P[hexCorners.index((b & 1, (b >> 1) & 1, b >> 2))] for b in range(8)]
                for (a, b, c) in permutations([0, 1, 2]): #the six tetrahedra about the diagonal 0-7, conforming
                    T = [byBits[n] for n in [0, 2**a, 2**a + 2**b, 7]]
                    if np.linalg.det(np.array([T[1] - T[0], T[2] - T[0], T[3] - T[0]]).T) < 0:
                        T[1], T[2] = T[2], T[1]
                    nodeNumbers = [Node(p) for p in T]
                    if elementType == 'Tet10': #the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3 (Abaqus C3D10)
                        nodeNumbers += [Node(0.5*(T[m] + T[n])) for (m, n) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]]
                    elements.append(mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodeNumbers, materialNumber=material,
                                                                         **parameters)))
    return (elements, nodes)

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    settings.staticSolver.newton.relativeTolerance = 1e-12
    settings.staticSolver.newton.absoluteTolerance = 1e-14
    return settings

localPoints = [[0, 0, 0], [0.3, -0.7, 0.5], [-0.9, 0.2, 0.95], [1, 1, -1]] #natural coordinates in [-1, 1]^3

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the patch test: the deformation x = F X prescribed at all nodes of the boundary of the distorted cube, the inner node free
F = np.array([[1.10, 0.05, 0.02], [0.03, 0.95, 0.04], [-0.02, 0.01, 1.05]])
def ExpectedStress(law, linearKinematics):
    """the second Piola-Kirchhoff stress (Voigt xx, yy, zz, yz, xz, xy) of the homogeneous deformation"""
    if linearKinematics:
        E = 0.5*(F + F.T) - np.eye(3)
    else:
        E = 0.5*(F.T @ F - np.eye(3))
    S = lam*np.trace(E)*np.eye(3) + 2*mu*E
    if law == 'NeoHooke':
        C = F.T @ F
        Cinv = np.linalg.inv(C)
        S = mu*(np.eye(3) - Cinv) + lam*cMath.log(np.linalg.det(F))*Cinv
    return np.array([S[0, 0], S[1, 1], S[2, 2], S[1, 2], S[0, 2], S[0, 1]])

for (law, materialClass, linearKinematics) in [('Basic', MaterialSolidBasic, False), ('NeoHooke', MaterialSolidNeoHooke, False),
                                               ('Basic', MaterialSolidBasic, True)]:
    for points in [8, 27]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        material = mbs.AddMaterial(materialClass(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
        (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, distortion=0.25,
                                  numberOfIntegrationPoints=points, linearKinematics=linearKinematics)
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        inner = None
        for (p, node) in nodes.items():
            if min(p) > 0 and max(p) < 1:
                inner = (p, node)
                continue
            u = F @ np.array(p) - np.array(p)
            for k in range(3):
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))],
                                                   offset=u[k]))
        mbs.Assemble()
        mbs.SolveStatic(StaticSettings())

        Sexpected = ExpectedStress(law, linearKinematics)
        scale = np.max(np.abs(Sexpected))
        stressError = max(np.max(np.abs(mbs.GetObjectOutputBody(element, exu.OutputVariableType.StressLocal, xi) - Sexpected))
                          for element in elements for xi in localPoints)/scale
        p = np.array(inner[0])
        innerError = np.max(np.abs(mbs.GetNodeOutput(inner[1], exu.OutputVariableType.Displacement) - (F @ p - p)))
        exu.Print('patch test, HEX8,', law, 'linear' if linearKinematics else '', points, 'points: stress error', stressError,
                  ', inner node', innerError)
        Check(stressError < 1e-10, 'patch test stress, ' + law + ', ' + str(points) + ' points: ' + str(stressError))
        Check(innerError < 1e-12, 'patch test inner node, ' + law + ', ' + str(points) + ' points: ' + str(innerError))

patchSC = SC #drawn at the end when run alone

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a rigid rotation of the distorted cube: no strain energy, no stress and no forces
rigidRotation = RotationMatrixY(0.7) @ RotationMatrixZ(1.2)
for law in [MaterialSolidBasic, MaterialSolidNeoHooke]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(law(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, distortion=0.25,
                              initial=lambda p: rigidRotation @ p - p + np.array([0.3, -0.1, 0.2]))
    mbs.Assemble()
    strainEnergy = sum(mbs.GetObjectOutputBody(element, exu.OutputVariableType.PotentialEnergy, [0, 0, 0]) for element in elements)
    stress = max(np.max(np.abs(mbs.GetObjectOutputBody(element, exu.OutputVariableType.Stress, xi)))
                 for element in elements for xi in localPoints)
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    solver = exu.MainSolverStatic()
    solver.InitializeSolver(mbs, settings)
    solver.ComputeODE2RHS(mbs)
    forces = np.max(np.abs(np.array(solver.GetSystemResidual())))
    exu.Print('rigid rotation: strain energy', strainEnergy, ', stress', stress, ', forces', forces)
    Check(abs(strainEnergy) < 1e-12 and stress < 1e-10 and forces < 1e-10, 'rigid rotation: ' + str([strainEnergy, stress, forces]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the analytic Jacobian against central differences, at a deformed and moving state
rotation = RotationMatrixZ(0.4) @ RotationMatrixX(0.3)
def Deformed(p):
    return rotation @ (np.diag([1.1, 0.9, 1.05]) @ p) - p + 0.02*np.array([cMath.sin(5*p[k] + k + 1) for k in range(3)])
def Moving(p):
    return np.array([0.3*p[1], -0.2*p[2] + 0.1, 0.5*p[0]]) + 0.1*np.array([cMath.cos(3*x) for x in p])

def Jacobians(material, numericalJacobian, **parameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    Block(mbs, [2, 1, 1], [1, 0.6, 0.5], mbs.AddMaterial(material), distortion=0.2, initial=Deformed, velocity=Moving,
          numericalJacobian=numericalJacobian, **parameters)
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
mooneyRivlin = MaterialSolidMooneyRivlin(density=density, c10=200, c01=50, bulkModulus=3000)
cases = [('Basic', MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio), {}),
         ('NeoHooke, 27 points', MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio),
          {'numberOfIntegrationPoints': 27}),
         ('MooneyRivlin', mooneyRivlin, {}),
         ('MooneyRivlin, meanDilatation', mooneyRivlin, {'meanDilatation': True}),
         ('Basic damped', MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, damping=damping), {}),
         ('NeoHooke damped, linear', MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, damping=damping),
          {'linearKinematics': True})]
for (name, material, parameters) in cases:
    analytic = Jacobians(material, False, **parameters)
    numerical = Jacobians(material, True, **parameters)
    for (k, what) in enumerate(['coordinates', 'velocities']):
        scale = np.max(np.abs(numerical[k]))
        difference = np.max(np.abs(analytic[k] - numerical[k]))/scale if scale != 0 else np.max(np.abs(analytic[k]))
        Check(difference < 1e-7, 'Jacobian by the ' + what + ', ' + name + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mass: the kinetic energy of a translation of the distorted cube of volume 1, for the consistent and the lumped mass
for lumpedMass in [False, True]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, distortion=0.25, initial=Deformed,
                              velocity=lambda p: np.array([1., 2., 2.]), lumpedMass=lumpedMass)
    mbs.Assemble()
    kineticEnergy = sum(mbs.GetObjectOutputBody(element, exu.OutputVariableType.KineticEnergy, [0, 0, 0]) for element in elements)
    Check(abs(kineticEnergy - 0.5*density*9) < 1e-10, 'the kinetic energy of a translation, lumped ' + str(lumpedMass))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a material with a history is refused, for the tetrahedra only
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                              plasticity=LawPlasticityJ2(yieldStress=10., hardeningModulus=100.)))
Block(mbs, [1, 1, 1], [1, 1, 1], material)
refused = False
printToConsole = exu.config.printToConsole #the error message is expected
exu.config.printToConsole = False
try:
    mbs.Assemble()
except exu.ExudynError as error:
    refused = 'history' in str(error)
exu.config.printToConsole = printToConsole
Check(refused, 'a material with a history is refused')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the first bending eigenfrequency of the block [1 x 0.2 x 0.2] clamped at x = 0, linear kinematics, against the reference
#of TET10 on the same 10 x 2 x 2 cells (0.1005; 0.1002 on 15 x 3 x 3 cells; Euler-Bernoulli 0.1022): the trilinear
#hexahedron locks in bending with full integration (parasitic shear) and lies 7 percent above (2 percent on 20 x 4 x 4
#cells), the split into TET4 locks still more, 28 percent above
def BendingFrequency(elementType, divisions, **parameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    (elements, nodes) = Block(mbs, divisions, [1, 0.2, 0.2], material, elementType=elementType, linearKinematics=True, **parameters)
    mbs.Assemble()
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
    free = [mbs.GetNodeODE2Index(node) + k for (p, node) in nodes.items() if p[0] > 0 for k in range(3)]
    L = np.linalg.cholesky(M[np.ix_(free, free)])
    Linv = np.linalg.inv(L)
    eigenvalues = np.linalg.eigvalsh(Linv @ K[np.ix_(free, free)] @ Linv.T)
    return np.sqrt(eigenvalues[0])/(2*np.pi)

fReference = 0.10049307884212756 #TET10 on the cells [10, 2, 2], recomputed when run alone
if not testIsActive:
    fTet10 = BendingFrequency('Tet10', [10, 2, 2])
    Check(abs(fTet10 - fReference) < 1e-10*fReference, 'the reference of TET10: ' + str(fTet10))
fHex8 = BendingFrequency('Hex8', [10, 2, 2])
fHex8points27 = BendingFrequency('Hex8', [10, 2, 2], numberOfIntegrationPoints=27)
fTet4 = BendingFrequency('Tet4', [10, 2, 2])
fBeam = 1.875104**2/(2*np.pi)*np.sqrt(youngsModulus*0.2**2/12/density) #Euler-Bernoulli, for orientation
exu.Print('first bending eigenfrequency: HEX8', fHex8, ', TET4', fTet4, ', TET10', fReference, ', Euler-Bernoulli', fBeam)
#the stiffness of a rectangular HEX8 is integrated exactly by 2 x 2 x 2 points
Check(abs(fHex8points27 - fHex8) < 1e-10*fHex8, 'HEX8 with 8 and 27 points: ' + str(fHex8points27 - fHex8))
Check(fReference < fHex8 < fTet4, 'HEX8 between TET10 and TET4')
Check(fHex8 < 1.1*fReference, 'HEX8 within 10 percent of TET10: ' + str(fHex8/fReference))

if not testIsActive: #the deformed patch: the constant stress in the distorted elements
    patchSC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    patchSC.visualizationSettings.contour.outputVariableComponent = 0
    patchSC.renderer.Start()
    patchSC.renderer.DoIdleTasks()
    patchSC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed + fHex8
exu.Print('solution of solidElementHex8Test=', u)
exu.sys['testResult'] = u
