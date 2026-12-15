#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The parametric stiffening of ObjectFFRFreducedOrder (parametricStiffnessMatrices, parametricStiffnessOffsets,
#           parametricStiffnessReferenceSpeed, parametricStiffnessAxis) on two unbalanced rotors on spring bearings, a
#           disk rotor of steel at 1500 rad/s and a soft bladed rotor (a hub with four blades, stretched by 4 percent at the root)
#           at 20 rad/s, both free bodies on free-free modes with the static centrifugal states of
#           ComputeParametricStiffeningMatrices about z; each spins about its axis z, nutates and whirls by its
#           unbalance: (1) the same rotor with its frame tilted by alpha about x and beta about y, and (2) its mesh tilted
#           in the body frame, the axis of the stiffening then R e_z, give the motion of the rotor along z turned by R;
#           (3) the parameters give the force of the fit in a forceUserFunction with the spin about the tilted body
#           axis; (4) the stiffening changes the motion, the modes of the soft rotor by ten times their size; (5) the Jacobian
#           of the stiffening on Euler parameters and Tait-Bryan angles against the numerical one; (6) the refusals;
#           (7) the disk rotor with the signs of some of its modes flipped before the fit gives the same motion, its
#           modal coordinates with the flipped signs: all data of the stiffening are computed in the basis of the body.
#           The result is the number of failed checks plus the radial stretch of the blade tip at the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
import exudyn.cMath as cMath
import numpy as np
import scipy.sparse as sparse
import copy

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('ffrfParametricStiffeningRotorTest: FAILED: ' + message)
        failed += 1

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the rotors along z: the mesh, the nodes of the bearing seats and the node of the unbalance
def DiskRotor():
    """a steel shaft with a disk, spring bearings at both ends"""
    fem = FEMmodel()
    sections = [(0, 0.04, 0.025, 'bearing0', 1), (0.04, 0.25, 0.025, 'shaft0', 1), (0.25, 0.265, 0.15, 'disk', 1),
                (0.265, 0.76, 0.025, 'shaft1', 2), (0.76, 0.8, 0.025, 'bearing1', 1)]
    fem.CreateRotorMesh([{'axialRange': [z0, z1], 'radius': r, 'name': name, 'axialDivisions': n} for (z0, z1, r, name, n) in sections],
                        circumferentialDivisions=8, radialDivisions=1, elementType='Hex20')
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7800., youngsModulus=2.1e11, poissonsRatio=0.3))
    seats = [fem.GetNodeSet(name + '.outer') for name in ['bearing0', 'bearing1']]
    return (fem, seats, fem.GetNodeAtPoint([0.15, 0, 0.265]))

(L, a, H) = (0.4, 0.05, 0.15) #the blade length, half the width of the hub, the height of the hub
def BladedRotor():
    """a soft hub with four blades (E = 1e6, rho = 1000), spring bearings at both faces of the hub"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[2*a, 2*a, H], divisions=[2, 2, 3], elementType='Hex20', transformation=exu.HT(translation=[-a, -a, 0]))
    for k in range(4):
        blade = FEMmodel()
        blade.CreateBlockMesh(size=[L, 2*a, H/3], divisions=[4, 2, 1], elementType='Hex20',
                              transformation=exu.HT(rotation=RotationMatrixZ(0.5*np.pi*k), translation=RotationMatrixZ(0.5*np.pi*k) @ [a, -a, H/3]))
        fem.Merge(blade, tolerance=1e-8)
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000., youngsModulus=1e6, poissonsRatio=0.3))
    seats = [fem.GetNodesInPlane([0, 0, z], [0, 0, 1]) for z in [0, H]]
    return (fem, seats, fem.GetNodeAtPoint([a + L, a, H/2]))

def Rotate(fem, R):
    """the mesh of fem turned by R, its modes turned with it, so that the reduced matrices and the parametric
    stiffening of fem stay"""
    turned = copy.deepcopy(fem)
    turned.Transform(exu.HT(rotation=R))
    turned.modeBasis = dict(fem.modeBasis, matrix=sparse.kron(sparse.eye(fem.NumberOfNodes()), R, format='csr') @ fem.modeBasis['matrix'])
    return turned

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Rotor(rotor, R0=np.eye(3), R1=np.eye(3), stiffening=None, userFunction=False, nodeType=exu.NodeType.RotationEulerParameters):
    """the rotor of the dict rotor (its mesh along z) on isotropic spring bearings with its unbalance, its frame tilted by
    R0 and its mesh by R1 in the body frame, spinning about the axis R0 R1 e_z with a nutation, the modes at the static
    state of the speed; stiffening: the fit about
    z of the rotor along z (None: none), as the parameters of the object, the body axis R1 e_z, or as a forceUserFunction;
    returns mbs and the object number"""
    R = R0 @ R1
    model = Rotate(rotor['fem'], R1)
    modes = model.modeBasis
    model.AddNodeMass(rotor['unbalanceNode'], rotor['unbalance']) #a new mass matrix clears the modes
    model.modeBasis = modes #the modes of the mesh without the unbalance
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    speed = rotor['speed']
    body = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=model, referenceRotationMatrix=R0, rigidBodyNodeType=nodeType,
                                            initialAngularVelocity=R @ [0.05*speed, 0, speed])['FFRFReducedOrderObjectDict']
    oBody = body['oFFRFreducedOrder']
    #the static centrifugal state of the speed as initial state of the modes, so that the blades start stretched
    mbs.SetNodeParameter(body['nGenericODE2'], 'initialCoordinates', rotor['stiffening']['reducedStaticStates'][:, -1])
    if stiffening is not None and not userFunction:
        mbs.SetObjectParameter(oBody, 'parametricStiffnessMatrices', np.vstack(stiffening['matrices'][1:]))
        mbs.SetObjectParameter(oBody, 'parametricStiffnessOffsets', stiffening['offsets'][1:])
        mbs.SetObjectParameter(oBody, 'parametricStiffnessReferenceSpeed', stiffening['referenceSpeed'])
        mbs.SetObjectParameter(oBody, 'parametricStiffnessAxis', R1 @ [0, 0, 1])
    if userFunction: #the same force in Python, for Tait-Bryan angles without a reference rotation
        axis = R1 @ [0, 0, 1]
        (matrices, offsets) = (stiffening['matrices'][1:], stiffening['offsets'][1:])
        def UFforce(mbs, t, itemNumber, q, q_t):
            p = (axis @ RotXYZ2GLocal(q[3:6]) @ q_t[3:6]/stiffening['referenceSpeed'])**2
            f = np.zeros(len(q))
            for (k, (K, offset)) in enumerate(zip(matrices, offsets)):
                f[6:] -= p**(k + 1)*(K @ q[6:] - offset)
            return f
        mbs.SetObjectParameter(oBody, 'forceUserFunction', UFforce)
    ground = mbs.AddObject(ObjectGround())
    for nodes in rotor['seats']:
        interface = model.GetInterface(nodes)
        mSeat = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=interface['nodes'],
                                                         weightingFactors=interface['weights']))
        mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=R0 @ interface['center']))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mSeat], stiffness=[rotor['bearingStiffness']]*3,
                                            damping=[1e-3*rotor['bearingStiffness']]*3))
    mbs.Assemble()
    return (mbs, oBody, body['nGenericODE2'])

def SimulationSettings(rotor, numberOfSteps=200):
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.endTime = rotor['endTime']*numberOfSteps/200
    simulationSettings.timeIntegration.newton.relativeTolerance = 1e-10
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    return simulationSettings

def Simulate(rotor, R0=np.eye(3), R1=np.eye(3), **kwargs):
    """the modal coordinates and the position of the node of the unbalance at the end, turned back by (R0 R1)^T"""
    (mbs, oBody, nModal) = Rotor(rotor, R0, R1, **kwargs)
    mbs.SolveDynamic(SimulationSettings(rotor))
    position = (R0 @ R1).T @ mbs.GetObjectOutputSuperElement(oBody, exu.OutputVariableType.Position, rotor['unbalanceNode'])
    return (mbs.GetNodeOutput(nModal, exu.OutputVariableType.Coordinates), position)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
(alpha, beta) = (30*np.pi/180, 20*np.pi/180)
Rtilt = RotationMatrixX(alpha) @ RotationMatrixY(beta)
rotors = {}
#the number of modes ends below a gap of the eigenfrequencies: a cut through a pair of equal eigenfrequencies keeps
#one vector of the pair, which the round-off of the eigensolver chooses (the pairs at 9.31 Hz of the bladed rotor)
for (name, Mesh, nModes, speed, unbalance, bearingStiffness, endTime) in [('disk rotor', DiskRotor, 10, 1500., 0.02, 1e7, 0.008),
                                                                          ('bladed rotor', BladedRotor, 11, 20., 0.1, 2e4, 0.6)]:
    (fem, seats, unbalanceNode) = Mesh()
    fem.ComputeEigenmodes(nModes, excludeRigidBodyModes=6) #free-free modes: the frame moves with the rotor
    femModes = copy.deepcopy(fem) #the modes before the static states are added, for (7)
    stiffening = fem.ComputeParametricStiffeningMatrices([speed/2, speed]) #inertia relief, the static states added
    rotor = {'fem': fem, 'seats': seats, 'unbalanceNode': unbalanceNode, 'unbalance': unbalance, 'speed': speed,
             'bearingStiffness': bearingStiffness, 'endTime': endTime, 'stiffening': stiffening, 'femModes': femModes}
    rotors[name] = rotor
    #(1), (2) the frame and the mesh tilted
    (q, position) = Simulate(rotor, stiffening=stiffening)
    (qFrame, positionFrame) = Simulate(rotor, R0=Rtilt, stiffening=stiffening)
    (qMesh, positionMesh) = Simulate(rotor, R1=Rtilt, stiffening=stiffening)
    scale = np.max(np.abs(q))
    tiltErrors = [np.max(np.abs(qFrame - q))/scale, np.max(np.abs(qMesh - q))/scale,
                  cMath.norm(positionFrame - position), cMath.norm(positionMesh - position)]
    #(4) without the stiffening
    (qLinear, _) = Simulate(rotor)
    effect = np.max(np.abs(qLinear - q))/scale
    exu.Print('ffrfParametricStiffeningRotorTest:', name, 'at', speed, 'rad/s, a basis of', fem.modeBasis['matrix'].shape[1],
              'modes; the tilted frame and the tilted mesh against the rotor along z', np.round(tiltErrors, 15),
              '; without the stiffening', effect)
    Check(max(tiltErrors) < 1e-8, name + ': the tilted rotor against the rotor along z ' + str(tiltErrors))
    Check(effect > 0.05, name + ': the effect of the stiffening ' + str(effect))
    rotor['position'] = position
    rotor['q'] = q

#(3) the parameters against the forceUserFunction of the fit, the bladed rotor with its mesh tilted, on Tait-Bryan angles
rotor = rotors['bladed rotor']
(qParameters, _) = Simulate(rotor, R1=Rtilt, stiffening=rotor['stiffening'], nodeType=exu.NodeType.RotationRxyz)
(qUser, _) = Simulate(rotor, R1=Rtilt, stiffening=rotor['stiffening'], nodeType=exu.NodeType.RotationRxyz, userFunction=True)
userFunctionError = np.max(np.abs(qUser - qParameters))/np.max(np.abs(qParameters))
exu.Print('ffrfParametricStiffeningRotorTest: the parameters against the forceUserFunction', userFunctionError)
Check(userFunctionError < 1e-9, 'the parameters against the forceUserFunction ' + str(userFunctionError))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the Jacobian of the stiffening against the numerical one: the bladed rotor with its mesh tilted, five steps
def NewtonJacobian(nodeType, stiffening, numericalJacobian):
    (mbs, oBody, _) = Rotor(rotor, R1=Rtilt, stiffening=stiffening, nodeType=nodeType)
    mbs.SetObjectParameter(oBody, 'numericalJacobian', numericalJacobian)
    mbs.Assemble()
    simulationSettings = SimulationSettings(rotor, 5)
    simulationSettings.timeIntegration.newton.useModifiedNewton = False
    solver = exu.MainSolverImplicitSecondOrder()
    solver.SolveSystem(mbs, simulationSettings)
    solver.ComputeNewtonJacobian(mbs, simulationSettings)
    return np.array(solver.GetSystemJacobian())
jacobianErrors = []
for nodeType in [exu.NodeType.RotationEulerParameters, exu.NodeType.RotationRxyz]:
    linearJacobian = NewtonJacobian(nodeType, None, False)
    stiffeningPart = NewtonJacobian(nodeType, rotor['stiffening'], True) - NewtonJacobian(nodeType, None, True) #numerical
    jacobianErrors.append(np.max(np.abs(NewtonJacobian(nodeType, rotor['stiffening'], False) - linearJacobian - stiffeningPart))
                          /np.max(np.abs(stiffeningPart)))
exu.Print('ffrfParametricStiffeningRotorTest: the stiffening part of the Jacobian, relative error against the numerical one', jacobianErrors)
Check(np.max(jacobianErrors) < 1e-5, 'the Jacobian of the stiffening ' + str(jacobianErrors))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the refusals: the geometric and the parametric stiffening together, in CreateFFRFReducedOrderObject and in the
#object, a reference speed of zero, an axis of another length, offsets without matrices
def Refused(Function, error):
    try:
        Function()
    except error:
        return True
    return False
Check(Refused(lambda: exu.SystemContainer().AddSystem().CreateFFRFReducedOrderObject(name=None, femInterface=rotor['fem'], geometricStiffening=True,
                                                                                      parametricStiffening=True), ValueError),
      'the geometric and the parametric stiffening together')
for (parameter, value) in [('parametricStiffnessReferenceSpeed', 0.), ('parametricStiffnessAxis', [0, 0, 2]),
                           ('parametricStiffnessMatrices', np.zeros((0, 0)))]:
    (mbs, oBody, _) = Rotor(rotor, stiffening=rotor['stiffening'])
    mbs.SetObjectParameter(oBody, parameter, value)
    Check(Refused(mbs.Assemble, exu.ExudynError), 'the parameter ' + parameter + ' = ' + str(value))
#the object refuses geometricStiffnessMatrices together with parametricStiffnessMatrices, which contain the same stiffening
(mbs, oBody, _) = Rotor(rotor, stiffening=rotor['stiffening'])
m = mbs.GetObject(oBody)['parametricStiffnessMatrices'].shape[1]
mbs.SetObjectParameter(oBody, 'geometricStiffnessMatrices', np.zeros((6*m, m)))
try:
    mbs.Assemble()
    Check(False, 'geometricStiffnessMatrices together with parametricStiffnessMatrices not refused')
except exu.ExudynError as error:
    Check('geometricStiffnessMatrices' in str(error) and 'parametricStiffnessMatrices' in str(error), 'the message ' + str(error))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(7) the signs of modes are arbitrary: the disk rotor with three modes flipped before the fit, the same motion
diskRotor = rotors['disk rotor']
signs = np.ones(diskRotor['femModes'].modeBasis['matrix'].shape[1])
signs[[0, 3, 7]] = -1.
femFlipped = diskRotor['femModes'] #not used before
femFlipped.modeBasis = dict(femFlipped.modeBasis, matrix=femFlipped.modeBasis['matrix']*signs)
flipped = dict(diskRotor, fem=femFlipped, stiffening=femFlipped.ComputeParametricStiffeningMatrices([diskRotor['speed']/2, diskRotor['speed']]))
(qFlipped, positionFlipped) = Simulate(flipped, stiffening=flipped['stiffening'])
signs = np.r_[signs, np.ones(len(qFlipped) - len(signs))] #the static states added after the modes
signErrors = [np.max(np.abs(qFlipped*signs - diskRotor['q']))/np.max(np.abs(diskRotor['q'])),
              cMath.norm(positionFlipped - diskRotor['position'])]
exu.Print('ffrfParametricStiffeningRotorTest: the disk rotor with three modes flipped, the modal coordinates and the position against', signErrors)
Check(max(signErrors) < 1e-10, 'the disk rotor with modes of the other sign ' + str(signErrors))

if not testIsActive: #the bladed rotor with its frame tilted
    (mbs, _, _) = Rotor(rotor, R0=Rtilt, stiffening=rotor['stiffening'])
    simulationSettings = SimulationSettings(rotor, 1000)
    simulationSettings.timeIntegration.endTime *= 4
    simulationSettings.solution.file.write = True
    mbs.SolveDynamic(simulationSettings)
    mbs.SolutionViewer()

position = rotors['bladed rotor']['position']
result = failed + cMath.norm(position[0:2]) - cMath.norm([a + L, a])
exu.Print('solution of ffrfParametricStiffeningRotorTest=', result)
exu.sys['testResult'] = result
