#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidElement with the serendipity hexahedron HEX20 (Abaqus C3D20): the shape functions at the nodes,
#           the patch test on a cube of 2 x 2 x 2 distorted elements with straight edges - a homogeneous deformation
#           prescribed at the boundary nodes, the inner nodes free, a constant stress for MaterialSolidBasic,
#           MaterialSolidNeoHooke and linearKinematics, with 27 and 8 integration points -, a rigid rotation without
#           strain energy, stress and forces, the analytic Jacobian against numericalJacobian=True at a deformed, moving
#           state, the consistent mass matrix of an affine element against a finer integration, the kinetic energy of
#           the consistent and the lumped mass, and the first bending eigenfrequency of a clamped block of
#           FEMmodel.CreateBlockMesh against TET10, with the default rule of 8 points (C3D20R) and with the full rule
#           of 27 points (enforceFullIntegration). The result is the number of failed checks plus the eigenfrequency of
#           HEX20 with 27 points.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the TET10 reference recomputed and the deformed patch drawn

youngsModulus, poissonsRatio, density = 1000., 0.3, 100.
lam = youngsModulus*poissonsRatio/((1 + poissonsRatio)*(1 - 2*poissonsRatio)) #Lame parameters
mu = youngsModulus/(2*(1 + poissonsRatio))

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidElementHex20Test: FAILED: ' + message)
        failed += 1

hexCorners = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)] #C3D8 node order
hexEdges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)] #the mid nodes 8..19 of C3D20
naturalNodes = [2*np.array(c, dtype=float) - 1 for c in hexCorners]
naturalNodes += [0.5*(naturalNodes[a] + naturalNodes[b]) for (a, b) in hexEdges]

def ShapeFunctions(p):
    """the serendipity shape functions of HEX20 at the natural coordinates p, for the check of the mass matrix"""
    N = np.zeros(20)
    for (i, c) in enumerate(naturalNodes):
        f = [1 - p[d]**2 if c[d] == 0 else 1 + c[d]*p[d] for d in range(3)]
        N[i] = f[0]*f[1]*f[2]*(0.125*(c @ p - 2) if i < 8 else 0.25)
    return N

def Block(mbs, divisions, size, material, distortion=0., initial=None, velocity=None, **parameters):
    """the block [0, size] of divisions[0] x divisions[1] x divisions[2] HEX20 cells with straight edges; the inner grid
    nodes moved by distortion (as a part of the cell size), the nodes of the boundary within their face or edge, the
    mid nodes at the middle of their edges; returns the elements and the nodes as a dict of the reference position
    to the node"""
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
                P += [0.5*(P[a] + P[b]) for (a, b) in hexEdges]
                elements.append(mbs.AddObject(ObjectSolidElement(nodeNumbers=[Node(p) for p in P], materialNumber=material,
                                                                 visualization={'color': graphics.color.lightgreen},
                                                                 **parameters)))
    return (elements, nodes)

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    settings.staticSolver.newton.relativeTolerance = 1e-12
    settings.staticSolver.newton.absoluteTolerance = 1e-14
    return settings

localPoints = [[0, 0, 0], [0.3, -0.7, 0.5], [-0.9, 0.2, 0.95], [1, 1, -1], [0, -1, 1]] #natural coordinates in [-1, 1]^3

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the shape functions: each node at its natural coordinates, in a distorted block
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
(elements, nodes) = Block(mbs, [2, 1, 1], [1, 0.6, 0.5], material, distortion=0.2)
mbs.Assemble()
nodeError = max(np.max(np.abs(mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, naturalNodes[i])
                              - mbs.GetNodeOutput(node, exu.OutputVariableType.Position)))
                for element in elements for (i, node) in enumerate(mbs.GetObject(element)['nodeNumbers']))
Check(nodeError < 1e-14, 'the nodes at their natural coordinates: ' + str(nodeError))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the patch test: the deformation x = F X prescribed at all nodes of the boundary of the distorted cube, the inner nodes free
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
    for points in [27, 8]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        material = mbs.AddMaterial(materialClass(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
        (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, distortion=0.25,
                                  numberOfIntegrationPoints=points, linearKinematics=linearKinematics)
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        inner = []
        for (p, node) in nodes.items():
            if min(p) > 0 and max(p) < 1:
                inner.append((p, node))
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
        innerError = max(np.max(np.abs(mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement) - (F @ np.array(p) - np.array(p))))
                         for (p, node) in inner)
        exu.Print('patch test, HEX20,', law, 'linear' if linearKinematics else '', points, 'points: stress error', stressError,
                  ', inner nodes', innerError)
        Check(len(inner) == 7, 'patch test: the inner nodes, the centre and six mid nodes')
        Check(stressError < 1e-10, 'patch test stress, ' + law + ', ' + str(points) + ' points: ' + str(stressError))
        Check(innerError < 1e-12, 'patch test inner nodes, ' + law + ', ' + str(points) + ' points: ' + str(innerError))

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
          {'enforceFullIntegration': True}),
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
#the consistent mass matrix of an affine element (a parallelepiped) against 4 x 4 x 4 Gauss points of the shape functions
#above, which integrate N_i N_j det J of the affine element exactly as the 3 x 3 x 3 points of the element do
A = np.array([[0.6, 0.1, 0.05], [-0.05, 0.4, 0.1], [0.08, -0.03, 0.5]]) #dX/d(xi, eta, zeta)
X0 = np.array([0.2, -0.1, 0.3])
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
oAffine = mbs.AddObject(ObjectSolidElement(nodeNumbers=[mbs.AddNode(NodePoint(referenceCoordinates=list(X0 + A @ c))) for c in naturalNodes],
                                           materialNumber=material))
mbs.Assemble()
[M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
(x, w) = np.polynomial.legendre.leggauss(4)
Mexact = np.zeros((20, 20))
for a in range(4):
    for b in range(4):
        for c in range(4):
            N = ShapeFunctions(np.array([x[a], x[b], x[c]]))
            Mexact += w[a]*w[b]*w[c]*density*np.linalg.det(A)*np.outer(N, N)
massError = np.max(np.abs(M[0::3, 0::3] - Mexact))/np.max(np.abs(Mexact))
exu.Print('the mass matrix of an affine HEX20 against 4 x 4 x 4 points:', massError)
Check(massError < 1e-13, 'the mass matrix of an affine element: ' + str(massError))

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
#the zero-energy modes of the stiffness: the six rigid body modes with 27 points; with 8 points (as C3D20R) six more of a
#single element, which a block of 2 x 2 x 2 elements no longer has
def ZeroModes(divisions, points):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    Block(mbs, divisions, [1, 1, 1], material, numberOfIntegrationPoints=points, linearKinematics=True)
    mbs.Assemble()
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
    eigenvalues = np.linalg.eigvalsh(K)
    return int(np.sum(np.abs(eigenvalues) < 1e-9*np.max(np.abs(eigenvalues))))
zeroModes = [ZeroModes([1, 1, 1], 27), ZeroModes([1, 1, 1], 8), ZeroModes([2, 2, 2], 8)]
exu.Print('zero-energy modes: one element, 27 and 8 points, 2 x 2 x 2 elements, 8 points:', zeroModes)
Check(zeroModes == [6, 12, 6], 'the zero-energy modes: ' + str(zeroModes))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the first bending eigenfrequency of the block [1 x 0.2 x 0.2] clamped at x = 0, linear kinematics, the mesh of
#FEMmodel.CreateBlockMesh on 10 x 2 x 2 cells, against TET10 on the same cells (0.1005 in solidElementHex8Test.py; 0.1002
#on 15 x 3 x 3 cells; Euler-Bernoulli 0.1022; TET10 of CreateBlockMesh, another split, gives the same to 2e-10): the
#quadratic hexahedron does not lock and lies 0.014 percent below TET10 with the full rule of 27 points
#(enforceFullIntegration), 0.14 percent below with its default rule of 8 points (as C3D20R);
#HEX8 of solidElementHex8Test.py lies 7 percent above
def BendingFrequency(elementType, divisions, **parameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.2, 0.2], divisions=divisions, elementType=elementType)
    positions = fem.GetNodePositionsAsArray()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in positions]
    itemClass = ObjectSolidTetrahedron if elementType in ('Tet4', 'Tet10') else ObjectSolidElement
    for element in fem.elements[0][elementType]:
        mbs.AddObject(itemClass(nodeNumbers=[nodes[n] for n in element], materialNumber=material, linearKinematics=True, **parameters))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse #the matrices still dense; TET10 has many coordinates
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs, settings)
    free = [mbs.GetNodeODE2Index(node) + k for (p, node) in zip(positions, nodes) if p[0] > 1e-12 for k in range(3)]
    L = np.linalg.cholesky(M[np.ix_(free, free)])
    Linv = np.linalg.inv(L)
    eigenvalues = np.linalg.eigvalsh(Linv @ K[np.ix_(free, free)] @ Linv.T)
    return np.sqrt(eigenvalues[0])/(2*np.pi)

fReference = 0.10049307884212756 #TET10 on the cells [10, 2, 2] of solidElementHex8Test.py
if not testIsActive:
    fTet10 = BendingFrequency('Tet10', [10, 2, 2])
    exu.Print('TET10 of CreateBlockMesh:', fTet10)
fHex20 = BendingFrequency('Hex20', [10, 2, 2], enforceFullIntegration=True)
fHex20default = BendingFrequency('Hex20', [10, 2, 2])
exu.Print('first bending eigenfrequency: HEX20 with 27 points', fHex20, ', with the default rule of 8 points', fHex20default, ', TET10', fReference)
Check(abs(fHex20/fReference - 1) < 0.001, 'HEX20 with 27 points within 0.1 percent of TET10: ' + str(fHex20/fReference))
Check(0.998*fReference < fHex20default < fHex20, 'HEX20 with the default rule of 8 points softer than with 27, within 0.2 percent of TET10')

if not testIsActive: #the deformed patch: the constant stress in the distorted elements
    patchSC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    patchSC.visualizationSettings.contour.outputVariableComponent = 0
    patchSC.renderer.Start()
    patchSC.renderer.DoIdleTasks()
    patchSC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed + fHex20
exu.Print('solution of solidElementHex20Test=', u)
exu.sys['testResult'] = u
