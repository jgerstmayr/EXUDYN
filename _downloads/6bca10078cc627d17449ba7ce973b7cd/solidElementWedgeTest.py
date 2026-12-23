#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidElement with the wedges WEDGE6 and WEDGE15 (Abaqus C3D6, C3D15): the shape functions at the nodes,
#           the patch test on a cube of 2 x 2 x 2 distorted cells of two wedges each, with straight edges - a
#           homogeneous deformation prescribed at the boundary nodes, the inner nodes free, a constant stress for
#           MaterialSolidBasic, MaterialSolidNeoHooke and linearKinematics, with every rule of the forces of each type -,
#           a rigid rotation without strain energy, stress and forces, the analytic Jacobian against
#           numericalJacobian=True at a deformed, moving state, the consistent mass matrix of an affine element against a
#           finer integration, the kinetic energy of the consistent and the lumped mass, the zero-energy modes, the
#           initial stress of the reduced rule of WEDGE6, and the first bending eigenfrequency of a clamped block of
#           FEMmodel.CreateBlockMesh against TET10 and HEX8. The result is the number of failed checks plus the
#           eigenfrequencies of WEDGE6 and WEDGE15 with their default rules.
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
        exu.Print('solidElementWedgeTest: FAILED: ' + message)
        failed += 1

hexCorners = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)] #C3D8 node order
cellWedges = [[0, 1, 2, 4, 5, 6], [0, 2, 3, 4, 6, 7]] #the two wedges of a cell, about the diagonal 0-2 of the faces z = const
wedgeEdges = [(0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5)] #the mid nodes 6..14 of C3D15
naturalNodes = [np.array(c, dtype=float) for c in [(0, 0, -1), (1, 0, -1), (0, 1, -1), (0, 0, 1), (1, 0, 1), (0, 1, 1)]]
naturalNodes += [0.5*(naturalNodes[a] + naturalNodes[b]) for (a, b) in wedgeEdges]
pointCounts = {'Wedge6': [6, 2], 'Wedge15': [9, 18, 6]} #the default first, the reduced rule last

def ShapeFunctions(nNodes, p):
    """the shape functions of WEDGE6 or WEDGE15 at the natural coordinates p, for the check of the mass matrix"""
    L = [1 - p[0] - p[1], p[0], p[1]]
    z = p[2]
    if nNodes == 6:
        return np.array([0.5*L[k]*(1 + s*z) for s in [-1, 1] for k in range(3)])
    N = [0.5*L[k]*((2*L[k] - 1)*(1 + s*z) - (1 - z**2)) for s in [-1, 1] for k in range(3)]
    N += [2*L[k]*L[(k + 1) % 3]*(1 + s*z) for s in [-1, 1] for k in range(3)]
    N += [L[k]*(1 - z**2) for k in range(3)]
    return np.array(N)

def Block(mbs, divisions, size, material, elementType, distortion=0., initial=None, velocity=None, **parameters):
    """the block [0, size] of divisions[0] x divisions[1] x divisions[2] cells of two wedges each, with straight edges;
    the inner grid nodes moved by distortion (as a part of the cell size), the nodes of the boundary within their face
    or edge, the mid nodes at the middle of their edges; returns the elements and the nodes as a dict of the reference
    position to the node"""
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
                for wedge in cellWedges:
                    P = [cell[n] for n in wedge]
                    if elementType == 'Wedge15':
                        P += [0.5*(P[a] + P[b]) for (a, b) in wedgeEdges]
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

localPoints = [[1/3, 1/3, 0], [0.2, 0.5, 0.5], [0.05, 0.1, 0.95], [1, 0, -1], [0, 0.5, 1]] #natural coordinates of the wedge

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the shape functions: each node at its natural coordinates, in a distorted block
for elementType in ['Wedge6', 'Wedge15']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    (elements, nodes) = Block(mbs, [2, 1, 1], [1, 0.6, 0.5], material, elementType, distortion=0.2)
    mbs.Assemble()
    nodeError = max(np.max(np.abs(mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, naturalNodes[i])
                                  - mbs.GetNodeOutput(node, exu.OutputVariableType.Position)))
                    for element in elements for (i, node) in enumerate(mbs.GetObject(element)['nodeNumbers']))
    Check(nodeError < 1e-14, elementType + ': the nodes at their natural coordinates: ' + str(nodeError))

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

patchSC = []
for elementType in ['Wedge6', 'Wedge15']:
    for (law, materialClass, linearKinematics) in [('Basic', MaterialSolidBasic, False), ('NeoHooke', MaterialSolidNeoHooke, False),
                                                   ('Basic', MaterialSolidBasic, True)]:
        for points in pointCounts[elementType]:
            SC = exu.SystemContainer()
            mbs = SC.AddSystem()
            material = mbs.AddMaterial(materialClass(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
            (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, elementType, distortion=0.25,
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
                              for element in elements for xi in localPoints + [list(c) for c in naturalNodes[:6]])/scale
            innerError = max(np.max(np.abs(mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement) - (F @ np.array(p) - np.array(p))))
                             for (p, node) in inner)
            exu.Print('patch test,', elementType, law, 'linear' if linearKinematics else '', points, 'points: stress error', stressError,
                      ', inner nodes', innerError)
            Check(stressError < 1e-10, 'patch test stress, ' + elementType + ', ' + law + ', ' + str(points) + ' points: ' + str(stressError))
            Check(innerError < 1e-12, 'patch test inner nodes, ' + elementType + ', ' + law + ', ' + str(points) + ' points: ' + str(innerError))
    patchSC.append(SC) #drawn at the end when run alone

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a rigid rotation of the distorted cube: no strain energy, no stress and no forces
rigidRotation = RotationMatrixY(0.7) @ RotationMatrixZ(1.2)
for elementType in ['Wedge6', 'Wedge15']:
    for law in [MaterialSolidBasic, MaterialSolidNeoHooke]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        material = mbs.AddMaterial(law(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
        (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, elementType, distortion=0.25,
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
        exu.Print('rigid rotation,', elementType + ': strain energy', strainEnergy, ', stress', stress, ', forces', forces)
        Check(abs(strainEnergy) < 1e-12 and stress < 1e-10 and forces < 1e-10, 'rigid rotation, ' + elementType + ': ' + str([strainEnergy, stress, forces]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the analytic Jacobian against central differences, at a deformed and moving state
rotation = RotationMatrixZ(0.4) @ RotationMatrixX(0.3)
def Deformed(p):
    return rotation @ (np.diag([1.1, 0.9, 1.05]) @ p) - p + 0.02*np.array([cMath.sin(5*p[k] + k + 1) for k in range(3)])
def Moving(p):
    return np.array([0.3*p[1], -0.2*p[2] + 0.1, 0.5*p[0]]) + 0.1*np.array([cMath.cos(3*x) for x in p])

def Jacobians(elementType, material, numericalJacobian, **parameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    Block(mbs, [2, 1, 1], [1, 0.6, 0.5], mbs.AddMaterial(material), elementType, distortion=0.2, initial=Deformed, velocity=Moving,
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
for elementType in ['Wedge6', 'Wedge15']:
    cases = [('Basic', MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio), {}),
             ('NeoHooke, the second rule', MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio),
              {'numberOfIntegrationPoints': pointCounts[elementType][1]}),
             ('MooneyRivlin', mooneyRivlin, {}),
             ('MooneyRivlin, meanDilatation', mooneyRivlin, {'meanDilatation': True}),
             ('Basic damped', MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, damping=damping), {}),
             ('NeoHooke damped, linear', MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, damping=damping),
              {'linearKinematics': True})]
    for (name, material, parameters) in cases:
        analytic = Jacobians(elementType, material, False, **parameters)
        numerical = Jacobians(elementType, material, True, **parameters)
        for (k, what) in enumerate(['coordinates', 'velocities']):
            scale = np.max(np.abs(numerical[k]))
            difference = np.max(np.abs(analytic[k] - numerical[k]))/scale if scale != 0 else np.max(np.abs(analytic[k]))
            Check(difference < 1e-7, elementType + ': Jacobian by the ' + what + ', ' + name + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the consistent mass matrix of an affine element against a finer integration of the shape functions above: the triangle
#by 5 x 5 Gauss points of the square mapped onto it, xi = u, eta = v (1 - u), times 4 Gauss points along zeta, which
#integrate N_i N_j det J of the affine element exactly as the points of the mass of the element do
A = np.array([[0.6, 0.1, 0.05], [-0.05, 0.4, 0.1], [0.08, -0.03, 0.5]]) #dX/d(xi, eta, zeta)
X0 = np.array([0.2, -0.1, 0.3])
(x5, w5) = np.polynomial.legendre.leggauss(5)
(x4, w4) = np.polynomial.legendre.leggauss(4)
for (elementType, nNodes) in [('Wedge6', 6), ('Wedge15', 15)]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    mbs.AddObject(ObjectSolidElement(nodeNumbers=[mbs.AddNode(NodePoint(referenceCoordinates=list(X0 + A @ c))) for c in naturalNodes[:nNodes]],
                                     materialNumber=material))
    mbs.Assemble()
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
    Mexact = np.zeros((nNodes, nNodes))
    for (a, wa) in zip(0.5*(x5 + 1), 0.5*w5):
        for (b, wb) in zip(0.5*(x5 + 1), 0.5*w5):
            for (c, wc) in zip(x4, w4):
                N = ShapeFunctions(nNodes, np.array([a, b*(1 - a), c]))
                Mexact += wa*wb*(1 - a)*wc*density*np.linalg.det(A)*np.outer(N, N)
    massError = np.max(np.abs(M[0::3, 0::3] - Mexact))/np.max(np.abs(Mexact))
    exu.Print('the mass matrix of an affine', elementType, 'against the finer integration:', massError)
    Check(massError < 1e-13, elementType + ': the mass matrix of an affine element: ' + str(massError))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mass: the kinetic energy of a translation of the distorted cube of volume 1, for the consistent and the lumped mass
for elementType in ['Wedge6', 'Wedge15']:
    for lumpedMass in [False, True]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
        (elements, nodes) = Block(mbs, [2, 2, 2], [1, 1, 1], material, elementType, distortion=0.25, initial=Deformed,
                                  velocity=lambda p: np.array([1., 2., 2.]), lumpedMass=lumpedMass)
        mbs.Assemble()
        kineticEnergy = sum(mbs.GetObjectOutputBody(element, exu.OutputVariableType.KineticEnergy, [0, 0, 0]) for element in elements)
        Check(abs(kineticEnergy - 0.5*density*9) < 1e-10, elementType + ': the kinetic energy of a translation, lumped ' + str(lumpedMass))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the zero-energy modes of the stiffness of a single element and of a block of 2 x 2 x 2 cells: the six rigid body modes
#for each rule; with the reduced rules of a single element one more of WEDGE6 (2 points, its triangle has one point)
#and three more of WEDGE15 (6 points)
def ZeroModes(elementType, points, single):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    if single:
        nNodes = 6 if elementType == 'Wedge6' else 15
        mbs.AddObject(ObjectSolidElement(nodeNumbers=[mbs.AddNode(NodePoint(referenceCoordinates=list(A @ c))) for c in naturalNodes[:nNodes]],
                                         materialNumber=material, numberOfIntegrationPoints=points, linearKinematics=True))
    else:
        Block(mbs, [2, 2, 2], [1, 1, 1], material, elementType, numberOfIntegrationPoints=points, linearKinematics=True)
    mbs.Assemble()
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
    eigenvalues = np.linalg.eigvalsh(K)
    return int(np.sum(np.abs(eigenvalues) < 1e-9*np.max(np.abs(eigenvalues))))
zeroModes = [ZeroModes(elementType, points, single) for elementType in ['Wedge6', 'Wedge15']
             for points in pointCounts[elementType] for single in [True, False]]
exu.Print('zero-energy modes, WEDGE6 and WEDGE15, each rule, a single element and 2 x 2 x 2 cells:', zeroModes)
Check(zeroModes == [6, 6, 7, 6] + [6, 6, 6, 6, 9, 6], 'the zero-energy modes: ' + str(zeroModes))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the initial stress of the two points of the reduced rule of WEDGE6 (zeta = -1/sqrt(3), 1/sqrt(3)) in the undeformed
#element: the stress at a local position is the field linear along the line of the points, constant in the triangle
S0 = np.array([[1., 2., 3., 4., 5., 6.], [3., 1., -2., 0.5, 2., -1.]])
SC = exu.SystemContainer()
mbs = SC.AddSystem()
material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
oWedge = mbs.AddObject(ObjectSolidElement(nodeNumbers=[mbs.AddNode(NodePoint(referenceCoordinates=list(A @ c))) for c in naturalNodes[:6]],
                                          materialNumber=material, numberOfIntegrationPoints=2, initialStress=S0.flatten()))
mbs.Assemble()
zetaPoint = 1/np.sqrt(3)
fieldError = 0.
for (local, expected) in [([0.2, 0.3, -zetaPoint], S0[0]), ([0.6, 0.1, zetaPoint], S0[1]), ([0, 0, 0], 0.5*(S0[0] + S0[1])),
                          ([1, 0, 1], S0[0] + (0.5 + 0.5/zetaPoint)*(S0[1] - S0[0]))]:
    fieldError = max(fieldError, np.max(np.abs(mbs.GetObjectOutputBody(oWedge, exu.OutputVariableType.StressLocal, local) - expected)))
exu.Print('the initial stress of WEDGE6 with 2 points as a field:', fieldError)
Check(fieldError < 1e-13, 'the initial stress of WEDGE6 with 2 points as a field: ' + str(fieldError))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the first bending eigenfrequency of the block [1 x 0.2 x 0.2] clamped at x = 0, linear kinematics, the mesh of
#FEMmodel.CreateBlockMesh on 10 x 2 x 2 cells, against TET10 on the same cells (0.1005 in solidElementHex8Test.py; 0.1002
#on 15 x 3 x 3 cells; Euler-Bernoulli 0.1022) and HEX8 (0.1075, 7 percent above): the quadratic wedge lies 0.07 percent
#below TET10 (0.01 percent with 18 points); the linear wedge locks, 7.1 percent above TET10, as HEX8, with its default
#rule of 6 points and 3.8 percent with the reduced rule of 2 points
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
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse #the matrices still dense; TET10 and WEDGE15 have many coordinates
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs, settings)
    free = [mbs.GetNodeODE2Index(node) + k for (p, node) in zip(positions, nodes) if p[0] > 1e-12 for k in range(3)]
    L = np.linalg.cholesky(M[np.ix_(free, free)])
    Linv = np.linalg.inv(L)
    eigenvalues = np.linalg.eigvalsh(Linv @ K[np.ix_(free, free)] @ Linv.T)
    return np.sqrt(eigenvalues[0])/(2*np.pi)

fReference = 0.10049307884212756 #TET10 on the cells [10, 2, 2] of solidElementHex8Test.py
fHex8 = 0.10748986556621139 #HEX8 on the cells [10, 2, 2] of solidElementHex8Test.py
if not testIsActive:
    exu.Print('TET10 and HEX8 of CreateBlockMesh:', BendingFrequency('Tet10', [10, 2, 2]), BendingFrequency('Hex8', [10, 2, 2]))
fWedge6 = BendingFrequency('Wedge6', [10, 2, 2])
fWedge6reduced = BendingFrequency('Wedge6', [10, 2, 2], numberOfIntegrationPoints=2)
fWedge15 = BendingFrequency('Wedge15', [10, 2, 2])
fWedge15points18 = BendingFrequency('Wedge15', [10, 2, 2], numberOfIntegrationPoints=18)
exu.Print('first bending eigenfrequency: WEDGE6', fWedge6, ', reduced', fWedge6reduced, ', WEDGE15', fWedge15,
          ', with 18 points', fWedge15points18, ', TET10', fReference, ', HEX8', fHex8)
Check(abs(fWedge15/fReference - 1) < 0.001, 'WEDGE15 within 0.1 percent of TET10: ' + str(fWedge15/fReference))
Check(abs(fWedge15points18/fWedge15 - 1) < 0.001, 'WEDGE15 with 9 and 18 points: ' + str(fWedge15points18/fWedge15))
Check(fReference < fWedge6reduced < 1.05*fReference, 'WEDGE6 reduced within 5 percent above TET10: ' + str(fWedge6reduced/fReference))
Check(fWedge6reduced < fWedge6 < 1.1*fReference, 'WEDGE6 stiffer than reduced, within 10 percent of TET10: ' + str(fWedge6/fReference))

if not testIsActive: #the deformed patches: the constant stress in the distorted elements
    for SC in patchSC:
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
        SC.visualizationSettings.contour.outputVariableComponent = 0
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed + fWedge6 + fWedge15
exu.Print('solution of solidElementWedgeTest=', u)
exu.sys['testResult'] = u
