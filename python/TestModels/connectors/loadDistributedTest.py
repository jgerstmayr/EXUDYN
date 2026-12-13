#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  LoadDistributed (#3600), a field of force density of the position and the velocity. (1) A mass point on a
#           spring in the centrifugal field, at MarkerNodePosition and at MarkerBodyPosition with pointWeight: the
#           analytic displacement. (2) A rigid pendulum under the Acceleration type at a point of MarkerBodyPosition
#           against LoadForceVector. (3) The Acceleration type on ObjectSolidFEM against LoadMassProportional, and the
#           centrifugal field on ObjectSolidTetrahedron against ObjectSolidFEM. (4) A rotating annular disc of TET10, a
#           quarter in plane strain, against the analytic radial displacement. (5) The Jacobian of the centrifugal
#           field and of a user function of the position and the velocity against central differences of the
#           right-hand side; the Python and a symbolic user function against the built-in field. (6) A rigid body on MarkerBodyMass, wrong
#           parameters and a missing user function are refused. The result is the number of failed checks plus the
#           radial displacement of the outer radius of (4).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the disc

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('loadDistributedTest: FAILED: ' + message)
        failed += 1

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Fix(mbs, mGround, node, k):
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a mass point on a spring in the centrifugal field about z: k u = m omega^2 (r + u)
(k, m, omega, r) = (100., 2., 3., 1.)
uExact = m*omega**2*r/(k - m*omega**2)
for markerType in ['node', 'body']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    node = mbs.AddNode(NodePoint(referenceCoordinates=[r, 0, 0]))
    body = mbs.AddObject(MassPoint(nodeNumber=node, mass=m))
    if markerType == 'node':
        mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=node))
    else:
        mPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[r, 0, 0]))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mPoint], stiffness=[k, k, k]))
    mbs.AddLoad(LoadDistributed(markerNumber=mPoint, distributedLoadType=exu.DistributedLoadType.Centrifugal,
                                parameters=[0, 0, 0, 0, 0, omega], pointWeight=m))
    mbs.Assemble()
    mbs.SolveStatic(StaticSettings())
    u = mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)
    exu.Print('mass point, marker of the', markerType, ': u =', u[0], ', exact', uExact)
    Check(abs(u[0] - uExact) < 1e-10 and abs(u[1]) + abs(u[2]) < 1e-12, 'the mass point at the marker of the ' + markerType + ': ' + str(u))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a rigid pendulum: the Acceleration type with pointWeight at a point of the body against the force m g there
def Pendulum(distributed):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[1, 0, 0]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=3, inertia=0.5))
    mJoint = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(translation=[-1, 0, 0])))
    mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), mJoint]))
    mPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[0.5, 0.2, 0]))
    if distributed:
        mbs.AddLoad(LoadDistributed(markerNumber=mPoint, parameters=[0, -9.81, 0], pointWeight=2))
    else:
        mbs.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[0, -2*9.81, 0]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.numberOfSteps = 200
    settings.timeIntegration.endTime = 1
    mbs.SolveDynamic(settings)
    return mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates)

difference = np.max(np.abs(Pendulum(True) - Pendulum(False)))
exu.Print('the pendulum, LoadDistributed against LoadForceVector:', difference)
Check(difference < 1e-14, 'the pendulum against LoadForceVector: ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a cube of 2 x 2 x 2 cells on symmetry conditions: Acceleration against LoadMassProportional; the tetrahedra
#against ObjectSolidFEM in the centrifugal field
E, nu, rho = 1000., 0.3, 50.
def Cube(meshOrder, loadType, tetrahedra=False, material=None, linearKinematics=True, initialDeformation=0.,
         loadUserFunction=0, parameters=None, densityWeighted=False, divisions=[2, 2, 2]):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(material if material is not None else MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=divisions, elementType=('Tet4' if meshOrder == 1 else 'Tet10'))
    if not tetrahedra:
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=linearKinematics)
        meshes = [oMesh]
    else:
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
        meshes = [mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[i] for i in element], materialNumber=nMaterial,
                                                       linearKinematics=linearKinematics)) for element in fem.GetSolidElements()]
    if initialDeformation != 0: #a deformed mesh, for the Jacobian
        rng = np.random.default_rng(1)
        for n in nodes:
            mbs.SetNodeParameter(n, 'initialCoordinates', list(initialDeformation*rng.standard_normal(3)))
    loads = []
    for oMesh in meshes:
        mMass = mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh))
        if loadType == 'mass':
            loads += [mbs.AddLoad(LoadMassProportional(markerNumber=mMass, loadVector=[0.3, -0.5, 1.2]))]
        elif loadType == 'acceleration':
            loads += [mbs.AddLoad(LoadDistributed(markerNumber=mMass, parameters=[0.3, -0.5, 1.2]))]
        elif loadType == 'centrifugal':
            loads += [mbs.AddLoad(LoadDistributed(markerNumber=mMass, distributedLoadType=exu.DistributedLoadType.Centrifugal,
                                                  parameters=parameters if parameters is not None else [-0.2, 0.1, 0, 0.5, -0.3, 2.]))]
        else:
            loads += [mbs.AddLoad(LoadDistributed(markerNumber=mMass, distributedLoadType=exu.DistributedLoadType.UserFunction,
                                                  parameters=parameters, loadUserFunction=loadUserFunction,
                                                  densityWeighted=densityWeighted))]
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    if initialDeformation == 0:
        for k in range(3):
            for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
                Fix(mbs, mGround, nodes[i], k)
    mbs.Assemble()
    return SC, mbs, nodes

def Displacements(mbs, nodes):
    return np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])

for meshOrder in [1, 2]:
    results = []
    for loadType in ['mass', 'acceleration']:
        SC, mbs, nodes = Cube(meshOrder, loadType)
        mbs.SolveStatic(StaticSettings())
        results += [Displacements(mbs, nodes)]
    difference = np.max(np.abs(results[0] - results[1]))/np.max(np.abs(results[0]))
    exu.Print('TET' + str(4 if meshOrder == 1 else 10) + ': Acceleration against LoadMassProportional:', difference)
    Check(difference < 1e-12, 'Acceleration against LoadMassProportional, mesh order ' + str(meshOrder) + ': ' + str(difference))

    results = []
    for tetrahedra in [False, True]:
        SC, mbs, nodes = Cube(meshOrder, 'centrifugal', tetrahedra=tetrahedra)
        mbs.SolveStatic(StaticSettings())
        results += [Displacements(mbs, nodes)]
    difference = np.max(np.abs(results[0] - results[1]))/np.max(np.abs(results[0]))
    exu.Print('TET' + str(4 if meshOrder == 1 else 10) + ': centrifugal field, the tetrahedra against ObjectSolidFEM:', difference)
    Check(difference < 1e-10, 'the tetrahedra against ObjectSolidFEM, mesh order ' + str(meshOrder) + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a rotating annular disc, a quarter in plane strain, against the analytic radial displacement
(a, b, height, omegaDisc, rhoDisc) = (1., 2., 0.25, 0.1, 1.)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nMaterial = mbs.AddMaterial(MaterialSolidBasic(density=rhoDisc, youngsModulus=E, poissonsRatio=nu))
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.5*np.pi, height, b - a], divisions=[8, 1, 4], elementType='Tet10')
(inner, outer) = (fem.GetNodesInPlane([0, 0, 0], [0, 0, 1]), fem.GetNodesInPlane([0, 0, b - a], [0, 0, 1]))
(symmetryY, symmetryX) = (fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([0.5*np.pi, 0, 0], [1, 0, 0]))
block = fem.nodes['Position'].copy() #the block onto the quarter ring: x is the angle, z the radius, y the axis
radius = a + block[:, 2]
fem.nodes['Position'] = np.column_stack([radius*cMath.cos(block[:, 0]), radius*cMath.sin(block[:, 0]), block[:, 1]])
[oDisc, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=True)
mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oDisc)),
                            distributedLoadType=exu.DistributedLoadType.Centrifugal, parameters=[0, 0, 0, 0, 0, omegaDisc]))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for n in nodes:
    Fix(mbs, mGround, n, 2) #plane strain
for i in symmetryY:
    Fix(mbs, mGround, nodes[i], 1)
for i in symmetryX:
    Fix(mbs, mGround, nodes[i], 0)
mbs.Assemble()
settings = StaticSettings()
settings.staticSolver.numberOfLoadSteps = 2 #the load factor scales the field
mbs.SolveStatic(settings)
def RadialDisplacement(nodeList, rNodes):
    return np.array([np.dot(mbs.GetNodeOutput(nodes[i], exu.OutputVariableType.Displacement)[0:2], fem.nodes['Position'][i, 0:2])/rNodes
                     for i in nodeList])
#plane stress solution with E/(1-nu^2) and nu/(1-nu) for plane strain
(Ep, nup) = (E/(1 - nu**2), nu/(1 - nu))
uAnalytic = lambda rr: rhoDisc*omegaDisc**2*rr/(8*Ep)*((3 + nup)*(1 - nup)*(a**2 + b**2) + (3 + nup)*(1 + nup)*a**2*b**2/rr**2 - (1 - nup**2)*rr**2)
(uInner, uOuter) = (RadialDisplacement(inner, a), RadialDisplacement(outer, b))
errorDisc = max(np.max(np.abs(uInner - uAnalytic(a)))/uAnalytic(a), np.max(np.abs(uOuter - uAnalytic(b)))/uAnalytic(b))
exu.Print('the rotating disc: radial displacement inner', np.mean(uInner), '(analytic', uAnalytic(a), '), outer', np.mean(uOuter),
          '(analytic', uAnalytic(b), '), relative error', errorDisc)
Check(errorDisc < 5e-3, 'the rotating disc against the analytic solution: ' + str(errorDisc))
result = np.mean(uOuter)

if not testIsActive: #the disc, deformed, with the hoop stress at the nodes
    mbs.Reset()
    mbs.Assemble()
    settings.solution.storeInternal = True #for the SolutionViewer
    settings.solution.file.writePeriod = 0
    mbs.SolveStatic(settings)
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SC.visualizationSettings.contour.outputVariableComponent = 1
    SC.visualizationSettings.bodies.deformationScaleFactor = 1000
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.connectors.show = False
    mbs.SolutionViewer()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the Jacobians against central differences of the right-hand side, a deformed free cube of one cell of TET4 with
#a material of a very small stiffness, so that the field dominates
def UFcentrifugal(mbs, t, loadNumber, position, referencePosition, velocity, density, parameters):
    r = np.array(position) - np.array(parameters[0:3])
    w = np.array(parameters[3:6])
    return -np.cross(w, np.cross(w, r)) #an acceleration
def UFvelocity(mbs, t, loadNumber, position, referencePosition, velocity, density, parameters):
    v = np.array(velocity)
    return -density*parameters[0]*v*np.dot(v, v) - density*parameters[1]*np.array(position)**2 #a force density

def Jacobians(mbs, n):
    """the analytic derivatives of the right-hand side by q and q_t, with the loads, and their central differences"""
    solver = exu.MainSolverStatic()
    solver.InitializeSolver(mbs, StaticSettings())
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0, computeLoadsJacobian=2)
    jacobianX = np.array(solver.GetSystemJacobian())[:n, :n]
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=0, scalarFactor_ODE2_t=1, scalarFactor_ODE1=0, computeLoadsJacobian=2)
    jacobianV = np.array(solver.GetSystemJacobian())[:n, :n]
    def RHS():
        solver.ComputeODE2RHS(mbs)
        return np.array(solver.GetSystemResidual())[:n]
    differences = []
    for (Get, Set) in [(mbs.systemData.GetODE2Coordinates, mbs.systemData.SetODE2Coordinates),
                       (mbs.systemData.GetODE2Coordinates_t, mbs.systemData.SetODE2Coordinates_t)]:
        q0 = np.array(Get())
        D = np.zeros((n, n))
        h = 1e-6
        for k in range(n):
            q = q0.copy(); q[k] += h; Set(q); f1 = RHS()
            q = q0.copy(); q[k] -= h; Set(q); f0 = RHS()
            D[:, k] = (f1 - f0)/(2*h)
        Set(q0)
        differences += [D]
    return jacobianX, jacobianV, differences[0], differences[1]

soft = MaterialSolidNeoHooke(density=rho, youngsModulus=1e-6, poissonsRatio=nu)
jacobianBuiltIn = None
for (name, loadType, function, parameters, densityWeighted) in [('centrifugal', 'centrifugal', 0, None, False),
        ('user function, centrifugal', 'user', UFcentrifugal, [-0.2, 0.1, 0, 0.5, -0.3, 2.], True),
        ('user function of the velocity', 'user', UFvelocity, [0.7, 0.4], False)]:
    SC, mbs, nodes = Cube(1, loadType, material=soft, linearKinematics=False, initialDeformation=0.03,
                          loadUserFunction=function, parameters=parameters, densityWeighted=densityWeighted, divisions=[1, 1, 1])
    n = mbs.systemData.ODE2Size()
    if loadType == 'user' and function == UFvelocity: #a velocity
        rng = np.random.default_rng(2)
        mbs.systemData.SetODE2Coordinates_t(list(0.5*rng.standard_normal(n)))
    jacobianX, jacobianV, differenceX, differenceV = Jacobians(mbs, n)
    scale = np.max(np.abs(differenceX)) + np.max(np.abs(differenceV))
    error = (np.max(np.abs(jacobianX - differenceX)) + np.max(np.abs(jacobianV - differenceV)))/scale
    exu.Print('the Jacobian of the', name, 'against the differences:', error)
    Check(error < 1e-6, 'the Jacobian of the ' + name + ': ' + str(error))
    if name == 'centrifugal':
        jacobianBuiltIn = jacobianX
    elif function == UFcentrifugal:
        error = np.max(np.abs(jacobianX - jacobianBuiltIn))/np.max(np.abs(jacobianBuiltIn))
        exu.Print('the Jacobian of the user function against the built-in field:', error)
        Check(error < 1e-7, 'the Jacobian of the user function against the built-in field: ' + str(error))

#the same field as a symbolic user function: the static displacement of the cube against the built-in field
esym = exu.symbolic
def UFcentrifugalSymbolic(mbs, t, loadNumber, position, referencePosition, velocity, density, parameters):
    r = [position[i] - parameters[i] for i in range(3)]
    w = [parameters[3 + i] for i in range(3)]
    w2 = w[0]*w[0] + w[1]*w[1] + w[2]*w[2]
    wr = w[0]*r[0] + w[1]*r[1] + w[2]*r[2]
    return esym.Vector([w2*r[i] - wr*w[i] for i in range(3)]) #an acceleration

results = []
for symbolic in [False, True]:
    SC, mbs, nodes = Cube(2, 'centrifugal' if not symbolic else 'user', loadUserFunction=0 if not symbolic else UFcentrifugal,
                          parameters=[-0.2, 0.1, 0, 0.5, -0.3, 2.], densityWeighted=True)
    if symbolic:
        load = exu.LoadIndex(mbs.systemData.NumberOfLoads() - 1)
        mbs.SetLoadParameter(load, 'loadUserFunction', CreateSymbolicUserFunction(mbs, UFcentrifugalSymbolic, 'loadUserFunction', load))
        mbs.Assemble()
    mbs.SolveStatic(StaticSettings())
    results += [Displacements(mbs, nodes)]
difference = np.max(np.abs(results[0] - results[1]))/np.max(np.abs(results[0]))
exu.Print('the symbolic user function against the built-in field:', difference)
Check(difference < 1e-10, 'the symbolic user function against the built-in field: ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) refused: MarkerBodyMass on a rigid body, a wrong number of parameters, a user function missing or not used
def Refused(case):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0]*3 + [1, 0, 0, 0]))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1, 1, 1, 0, 0, 0]))
    mPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body))
    if case == 'rigid body':
        mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), parameters=[0, 0, -9.81]))
    elif case == 'parameters':
        mbs.AddLoad(LoadDistributed(markerNumber=mPoint, distributedLoadType=exu.DistributedLoadType.Centrifugal, parameters=[0, 0, 1]))
    elif case == 'no user function':
        mbs.AddLoad(LoadDistributed(markerNumber=mPoint, distributedLoadType=exu.DistributedLoadType.UserFunction))
    elif case == 'user function not used':
        mbs.AddLoad(LoadDistributed(markerNumber=mPoint, parameters=[0, 0, -9.81], loadUserFunction=UFcentrifugal))
    try:
        mbs.Assemble()
    except Exception:
        return True
    return False

for case in ['rigid body', 'parameters', 'no user function', 'user function not used']:
    Check(Refused(case), 'refused: ' + case)

exu.Print('loadDistributedTest: failed checks =', failed)
result += failed
exu.Print('solution of loadDistributedTest=', result)
exu.sys['testResult'] = result
