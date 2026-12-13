#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidElement with the pyramid PYRAMID5 (Abaqus C3D5), the hexahedron collapsed into the apex: the shape
#           functions at the nodes, the patch test on a cube of 2 x 2 x 2 distorted cells of six pyramids each about a
#           node at the centre of the cell - a homogeneous deformation prescribed at the boundary nodes, the inner nodes
#           free, a constant stress for MaterialSolidBasic, MaterialSolidNeoHooke and linearKinematics, with 8 and 27
#           integration points, the stress at the apex from the field of the points -, the same with HEX8 and PYRAMID5
#           cells alternating, a rigid rotation without strain energy, stress and forces, the analytic Jacobian against
#           numericalJacobian=True at a deformed, moving state, the consistent mass matrix of an affine element against
#           a finer integration, the kinetic energy of the consistent and the lumped mass, the zero-energy modes, and the
#           first bending eigenfrequency of a clamped block of FEMmodel.CreateBlockMesh against TET10, HEX8 and TET4. The
#           result is the number of failed checks plus the eigenfrequency of PYRAMID5.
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

testIsActive = exu.sys.get('testIsActive', False) #run alone: the references recomputed and the deformed patch drawn

youngsModulus, poissonsRatio, density = 1000., 0.3, 100.
lam = youngsModulus*poissonsRatio/((1 + poissonsRatio)*(1 - 2*poissonsRatio)) #Lame parameters
mu = youngsModulus/(2*(1 + poissonsRatio))

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidElementPyramidTest: FAILED: ' + message)
        failed += 1

hexCorners = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)] #C3D8 node order
cellFaces = [[0, 1, 2, 3], [7, 6, 5, 4], [0, 4, 5, 1], [1, 5, 6, 2], [2, 6, 7, 3], [3, 7, 4, 0]] #inward: the bases of the pyramids
naturalNodes = [np.array(c, dtype=float) for c in [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1), (0, 0, 1)]]

def ShapeFunctions(p):
    """the shape functions of PYRAMID5 at the natural coordinates p = (a, b, c), for the check of the mass matrix"""
    return np.array([0.125*(1 + c[0]*p[0])*(1 + c[1]*p[1])*(1 - p[2]) for c in naturalNodes[:4]] + [0.5*(1 + p[2])])

def Block(mbs, divisions, size, material, distortion=0., initial=None, velocity=None, mixed=False, **parameters):
    """the block [0, size] of divisions[0] x divisions[1] x divisions[2] cells of six pyramids each about a node at the
    centre of the cell, or with mixed=True the cells alternating between HEX8 and the six pyramids; the inner grid nodes
    moved by distortion (as a part of the cell size), the nodes of the boundary within their face or edge; returns the
    elements and the nodes as a dict of the reference position to the node"""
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
                cell = [GridPoint((i + a, j + b, k + c)) for (a, b, c) in hexCorners]
                if mixed and (i + j + k) % 2 == 0:
                    pyramids = [cell]
                else:
                    centre = sum(cell)/8
                    pyramids = [[cell[n] for n in face] + [centre] for face in cellFaces]
                for P in pyramids:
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

#natural coordinates of the pyramid, the apex (0, 0, 1) and another point (a, b, 1) of it among them
localPoints = [[0, 0, -0.5], [0.3, -0.7, 0.5], [-0.9, 0.2, 0.95], [1, 1, -1], [0, 0, 1], [0.4, -0.3, 1]]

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

def PatchTest(law, materialClass, linearKinematics, points, mixed):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(materialClass(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, distortion=0.25, mixed=mixed,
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
    name = ('HEX8 and PYRAMID5, ' if mixed else '') + law + (' linear' if linearKinematics else '') + ', ' + str(points) + ' points'
    exu.Print('patch test,', name + ': stress error', stressError, ', inner nodes', innerError)
    Check(stressError < 1e-10, 'patch test stress, ' + name + ': ' + str(stressError))
    Check(innerError < 1e-12, 'patch test inner nodes, ' + name + ': ' + str(innerError))
    return SC

for (law, materialClass, linearKinematics) in [('Basic', MaterialSolidBasic, False), ('NeoHooke', MaterialSolidNeoHooke, False),
                                               ('Basic', MaterialSolidBasic, True)]:
    for points in [8, 27]:
        patchSC = PatchTest(law, materialClass, linearKinematics, points, False) #the last one drawn at the end when run alone
mixedSC = PatchTest('NeoHooke', MaterialSolidNeoHooke, False, 0, True) #HEX8 and PYRAMID5 conforming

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
#the consistent mass matrix of an affine element against 4 x 4 x 4 Gauss points of the shape functions above with
#det J = det(A) (1 - c)^2/4 of the pyramid X0 + A (a (1 - c)/2, b (1 - c)/2, c), which integrate N_i N_j det J exactly as
#the 3 x 3 x 3 points of the element do
A = np.array([[0.6, 0.1, 0.05], [-0.05, 0.4, 0.1], [0.08, -0.03, 0.5]])
X0 = np.array([0.2, -0.1, 0.3])
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
mbs.AddObject(ObjectSolidElement(nodeNumbers=[mbs.AddNode(NodePoint(referenceCoordinates=list(X0 + A @ c))) for c in naturalNodes],
                                 materialNumber=material))
mbs.Assemble()
[M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
(x, w) = np.polynomial.legendre.leggauss(4)
Mexact = np.zeros((5, 5))
for a in range(4):
    for b in range(4):
        for c in range(4):
            N = ShapeFunctions(np.array([x[a], x[b], x[c]]))
            Mexact += w[a]*w[b]*w[c]*density*np.linalg.det(A)*0.25*(1 - x[c])**2*np.outer(N, N)
massError = np.max(np.abs(M[0::3, 0::3] - Mexact))/np.max(np.abs(Mexact))
exu.Print('the mass matrix of an affine PYRAMID5 against 4 x 4 x 4 points:', massError)
Check(massError < 1e-13, 'the mass matrix of an affine element: ' + str(massError))
Check(abs(np.sum(M[0::3, 0::3])/(density*np.linalg.det(A)*8/3) - 1) < 1e-14, 'the mass of the pyramid of volume det(A) 8/3')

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
#the zero-energy modes of the stiffness of a single element and of a block of 2 x 2 x 2 cells: the six rigid body modes
#for both rules
def ZeroModes(points, single):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    if single:
        mbs.AddObject(ObjectSolidElement(nodeNumbers=[mbs.AddNode(NodePoint(referenceCoordinates=list(A @ c))) for c in naturalNodes],
                                         materialNumber=material, numberOfIntegrationPoints=points, linearKinematics=True))
    else:
        Block(mbs, [2, 2, 2], [1, 1, 1], material, numberOfIntegrationPoints=points, linearKinematics=True)
    mbs.Assemble()
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
    eigenvalues = np.linalg.eigvalsh(K)
    return int(np.sum(np.abs(eigenvalues) < 1e-9*np.max(np.abs(eigenvalues))))
zeroModes = [ZeroModes(points, single) for points in [8, 27] for single in [True, False]]
exu.Print('zero-energy modes, 8 and 27 points, a single element and 2 x 2 x 2 cells:', zeroModes)
Check(zeroModes == [6]*4, 'the zero-energy modes: ' + str(zeroModes))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the first bending eigenfrequency of the block [1 x 0.2 x 0.2] clamped at x = 0, linear kinematics, the mesh of
#FEMmodel.CreateBlockMesh on 10 x 2 x 2 cells of six pyramids each, against TET10 on the same cells (0.1005 in
#solidElementHex8Test.py; 0.1002 on 15 x 3 x 3 cells; Euler-Bernoulli 0.1022), HEX8 (0.1075, 7 percent above) and TET4
#(0.1289, 28 percent above): the pyramids lock as the linear elements do, 11 percent above TET10, between HEX8 and TET4;
#8 and 27 points give the same, as both integrate the stiffness of the affine pyramids of the block exactly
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
fHex8 = 0.10748986556621139 #HEX8 on the cells [10, 2, 2] of solidElementHex8Test.py
if not testIsActive:
    fTet4 = BendingFrequency('Tet4', [10, 2, 2])
    exu.Print('TET10, HEX8 and TET4 of CreateBlockMesh:', BendingFrequency('Tet10', [10, 2, 2]), BendingFrequency('Hex8', [10, 2, 2]), fTet4)
fPyramid5 = BendingFrequency('Pyramid5', [10, 2, 2])
fPyramid5points27 = BendingFrequency('Pyramid5', [10, 2, 2], numberOfIntegrationPoints=27)
exu.Print('first bending eigenfrequency: PYRAMID5', fPyramid5, ', with 27 points', fPyramid5points27, ', TET10', fReference, ', HEX8', fHex8)
Check(fHex8 < fPyramid5 < 1.2*fReference, 'PYRAMID5 between HEX8 and TET4: ' + str(fPyramid5/fReference))
Check(abs(fPyramid5points27/fPyramid5 - 1) < 1e-10, 'PYRAMID5 with 8 and 27 points: ' + str(fPyramid5points27/fPyramid5 - 1))

if not testIsActive: #the deformed patches: the constant stress in the distorted elements, also at the apex
    for SC in [patchSC, mixedSC]:
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
        SC.visualizationSettings.contour.outputVariableComponent = 0
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed + fPyramid5
exu.Print('solution of solidElementPyramidTest=', u)
exu.sys['testResult'] = u
