#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The reduced stiffness of a large centrifugal prestress fitted over the speed,
#           FEMmodel.ComputeParametricStiffeningMatrices, Kbar(p) = Kbar_0 + p Kbar_1 + p^2 Kbar_2, p = (Omega/Omega_ref)^2: a soft
#           blade of HEX20 clamped at its root, spinning about z up to a strain of 6 percent: (1) the nonlinear static
#           centrifugal state against the static solve of the solid elements with LoadDistributed of type FrameMotion;
#           (2) the Campbell diagram of the reduced blade in the turning frame (ComputeCampbellDiagram with reduced and
#           parametricStiffening), its global basis of the Hurty-Craig-Bampton modes of the linear stiffness and of the
#           tangents of three speeds (basisFunction) with the static states, against the full mesh with the tangent at
#           its static state at four speeds, where the linear stiffening of ComputeGeometricStiffeningMatrices is 18
#           percent low, and the polynomial of degree 3 through the three speeds closer; (3) a small prestress: Omega^2 Kbar_2 is negligible against Kbar_1, which is the geometric
#           stiffening matrix of the axis times Omega_ref^2; (4) one speed gives the secant of Holzinger et al., (K_T(Omega) - K)/Omega^2
#           projected on the basis; (5) the stiffness and the static offset of the fit in ObjectFFRFreducedOrder
#           (parametricStiffening=True of CreateFFRFReducedOrderObject): the steady motion has the static state of the full
#           mesh, the same as with the force of the fit in a forceUserFunction, linearized there the eigenvalues of the
#           diagram, saved and loaded with ObjectFFRFreducedOrderInterface; (6) the refusals and the clearing by
#           a new basis; (7) a free steel rotor with inertia relief against the full mesh at its nonlinear static
#           state, without spurious low frequencies of the rigid motions. The result is the number of failed checks
#           plus the frequencies of the reduced blade at the largest speed in Hz.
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
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
from exudyn.basicUtilities import OutputFilePath
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn.analysis import ComputeCampbellDiagramFromMatrices, ComputeSteadyMotion
import exudyn.cMath as cMath
import numpy as np
import scipy.sparse as sparse

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femParametricStiffeningTest: FAILED: ' + message)
        failed += 1

def Deviation(frequencies, reference):
    """the largest relative deviation of the frequencies from the reference, both sorted"""
    return np.max(np.abs(np.sort(frequencies)/np.sort(reference) - 1))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a soft blade along x, clamped at x = 0, spinning about z through its root (St. Venant-Kirchhoff)
(rho, E, nu) = (1000., 1e6, 0.3)
material = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)
(L, b, h) = (1.0, 0.1, 0.02)
def Blade():
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, b, h], divisions=[10, 2, 1], elementType='Hex20', transformation=exu.HT(translation=[0, -b/2, -h/2]))
    fem.ComputeMassAndStiffnessMatrices(material, enforceFullIntegration=True)
    return fem
blade = Blade()
root = blade.GetNodesInPlane([0, 0, 0], [1, 0, 0])
def BasisFunction(fem):
    fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(root)], 8, frame='firstInterface', computationMode=HCBstaticModeSelection.RBE2)
nC = blade.NumberOfCoordinates()
free = np.delete(np.arange(nC), [3*node + i for node in root for i in range(3)])

#the speeds up to rho Omega^2 L^2/E = 0.2, a strain of 6 percent at the root; three of them for the fit
speedMax = np.sqrt(0.2*E/(rho*L**2))
speeds = speedMax*np.arange(1, 5)/4
stiffening = blade.ComputeParametricStiffeningMatrices(speeds[1:], basisFunction=BasisFunction, numberOfModes=24,
                                                       enforceFullIntegration=True, degree=2) #support: the root clamped
blade.ComputeGeometricStiffeningMatrices(enforceFullIntegration=True) #the linear stiffening on the same basis
m = blade.modeBasis['matrix'].shape[1]
Check(stiffening['support'] == 0 and stiffening['matrices'].shape == (3, m, m) and m == 24 + stiffening['addedModes']
      and stiffening['referenceSpeed'] == speedMax and stiffening['offsets'].shape == (3, m),
      'the support and the size of the matrices: ' + str(stiffening['matrices'].shape))
exu.Print('femParametricStiffeningTest: a basis of', m, 'modes,', stiffening['addedModes'], 'of the static states; fit error',
          stiffening['fitError'])
Check(np.max(stiffening['fitError']) < 1e-3, 'the fit of the stiffening: ' + str(stiffening['fitError']))
referenceBlade = Blade()
BasisFunction(referenceBlade)
Check(len(blade.eigenValues) > 0 and np.allclose(blade.eigenValues, referenceBlade.eigenValues, rtol=1e-10, atol=0),
      'the eigenvalues of the reference stiffness kept with basisFunction')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the static state at the largest speed against the solid elements in the turning frame (FrameMotion)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oMesh, nodes] = CreateSolidFEM(mbs, blade, material, linearKinematics=False, enforceFullIntegration=True)
mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh)),
                            distributedLoadType=exu.DistributedLoadType.FrameMotion,
                            parameters=[0, 0, 0] + [0, 0, speedMax] + [0, 0, 0] + [0, 0, 0]))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for node in root:
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[node], coordinate=k))]))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.write = False
simulationSettings.staticSolver.numberOfLoadSteps = 5
simulationSettings.staticSolver.newton.relativeTolerance = 1e-12
mbs.SolveStatic(simulationSettings)
u0 = np.array([mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement) for node in nodes]).ravel()
stateError = np.max(np.abs(u0 - stiffening['staticStates'][:, -1]))/np.max(np.abs(u0))
exu.Print('femParametricStiffeningTest: the static state at', speedMax, 'rad/s, tip stretch', np.max(u0[0::3]), 'm, against FrameMotion',
          stateError)
Check(stateError < 1e-8 and 0.05 < np.max(u0[0::3]) < 0.08, 'the static state against FrameMotion: ' + str(stateError))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the Campbell diagram of the turning frame, the reduced blade with the fit, with the polynomial of degree 3 and with
#    the linear stiffening, against the full mesh with the tangent at its static state:
#    M q'' + 2 Omega X M q' + (K_T(u0) - Omega^2 M_perp) q = 0
nF = 6
[_, parametric] = blade.ComputeCampbellDiagram(speedMax/(2*np.pi), nF, 4, reduced=True, parametricStiffening=True, useCorotationalFrame=True)
[_, linear] = blade.ComputeCampbellDiagram(speedMax/(2*np.pi), nF, 4, reduced=True, geometricStiffening=True, useCorotationalFrame=True)
cubicBlade = Blade()
cubic = cubicBlade.ComputeParametricStiffeningMatrices(speeds[1:], basisFunction=BasisFunction, numberOfModes=24,
                                                       enforceFullIntegration=True, degree=3) #interpolates the three speeds
[_, cubicDiagram] = cubicBlade.ComputeCampbellDiagram(speedMax/(2*np.pi), nF, 4, reduced=True, parametricStiffening=True,
                                                      useCorotationalFrame=True)
staticStates = Blade()
staticStates.modeBasis = {'matrix': np.eye(nC)[:, free], 'type': 'free coordinates', 'frame': 'firstInterface', 'interfaceNodes': [root]}
speedBetween = 0.5*(speeds[1] + speeds[2]) #a speed between those of the fit, for (5)
states = staticStates.ComputeParametricStiffeningMatrices(np.r_[speeds, speedBetween], enforceFullIntegration=True)['staticStates']
M = blade.GetMassMatrix(sparse=True)
def Free(A):
    return sparse.csr_matrix(A)[free][:, free]
(Mperp, G) = (Free(sparse.kron(sparse.eye(nC//3), sparse.diags([1., 1., 0.])) @ M), Free(2*blade.GetGyroscopicMatrix(rotationAxis=2)))
(parametricErrors, linearErrors, cubicErrors) = ([], [], [])
for (k, speed) in enumerate(speeds):
    prestressed = Blade()
    prestressed.ComputeMassAndStiffnessMatrices(material, enforceFullIntegration=True, prestressState=states[:, k])
    full = ComputeCampbellDiagramFromMatrices(Free(M), Free(prestressed.GetStiffnessMatrix(sparse=True)), G, [speed], nF,
                                              trackModes=False, speedSquaredStiffnessMatrix=-Mperp)['frequenciesHz'][0]
    parametricErrors.append(Deviation(parametric[k + 1], full))
    linearErrors.append(Deviation(linear[k + 1], full))
    cubicErrors.append(Deviation(cubicDiagram[k + 1], full))
    exu.Print('femParametricStiffeningTest: at', round(speed, 3), 'rad/s the full mesh', np.round(full, 4), 'Hz; fit',
              round(parametricErrors[-1], 6), ', degree 3', round(cubicErrors[-1], 6), ', linear stiffening', round(linearErrors[-1], 4))
Check(max(parametricErrors) < 1e-3, 'the fitted stiffness against the full mesh: ' + str(parametricErrors))
Check(max(cubicErrors) < 2e-4 and np.max(cubic['fitError']) < 1e-12 and cubic['matrices'].shape == (4, m, m),
      'the polynomial of degree 3 against the full mesh: ' + str(cubicErrors))
Check(linearErrors[-1] > 0.1, 'the linear stiffening deviates at the largest speed: ' + str(linearErrors[-1]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a small prestress (speeds 1/100, strain 6e-6) on the basis of the Hurty-Craig-Bampton modes and the stretch:
#    p^2 Kbar_2 is 5e-6 of p Kbar_1 at the largest speed, which scales with the prestress, and Kbar_1/Omega_ref^2 is the
#    geometric stiffening matrix of the axis
small = Blade()
BasisFunction(small)
small.ComputeStaticResponseModes(small.GetInertiaLoadVectors()[:, 2], root)
[K0, K1, K2] = small.ComputeParametricStiffeningMatrices(speeds[1:]/100, enforceFullIntegration=True, degree=2)['matrices']
Check(small.parametricStiffening['addedModes'] == 0, 'the static states of a small prestress are in the span of the stretch')
Kz = small.ComputeGeometricStiffeningMatrices(enforceFullIntegration=True)['matrices'][2]
def Norm(A): #the Frobenius norm
    return cMath.norm(np.ravel(A))
(smallK1, smallK2) = (Norm(K1/small.parametricStiffening['referenceSpeed']**2 - Kz)/Norm(Kz), Norm(K2)/Norm(K1))
exu.Print('femParametricStiffeningTest: small prestress, Kbar_1 against the geometric stiffening matrix', smallK1,
          ', Kbar_2 against Kbar_1', smallK2)
Check(smallK1 < 1e-6 and smallK2 < 2e-5, 'a small prestress: ' + str([smallK1, smallK2]))
Check(Norm(K0 - small.modeBasis['matrix'].T @ small.GetStiffnessMatrix() @ small.modeBasis['matrix']) < 1e-10*Norm(K0),
      'Kbar_0 is the reduced stiffness') #8e-13: the products of the stiffness and the basis in another order

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) one speed: the secant of Holzinger et al., (Psi^T K_T(u0) Psi - Psi^T K Psi)/Omega^2 = Kbar_1/Omega_ref^2, Kbar_2 = 0
secant = blade.ComputeParametricStiffeningMatrices([speedMax], enforceFullIntegration=True)
Psi = blade.modeBasis['matrix']
prestressed = Blade()
prestressed.ComputeMassAndStiffnessMatrices(material, enforceFullIntegration=True, prestressState=secant['staticStates'][:, 0])
holzinger = Psi.T @ (prestressed.GetStiffnessMatrix(sparse=True) - blade.GetStiffnessMatrix(sparse=True)) @ Psi/speedMax**2
secantError = Norm(secant['matrices'][1]/speedMax**2 - holzinger)/Norm(holzinger)
exu.Print('femParametricStiffeningTest: one speed against the secant of Holzinger et al.', secantError)
Check(secantError < 1e-10 and np.all(secant['matrices'][2] == 0) and secant['addedModes'] == 0, 'the secant: ' + str(secantError))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) ObjectFFRFreducedOrder with the stiffness and the static offset of the fit, its parameters parametricStiffnessMatrices,
#    parametricStiffnessOffsets, parametricStiffnessReferenceSpeed and parametricStiffnessAxis by parametricStiffening=True:
#    the elastic force K q + (p Kbar_1 + p^2 Kbar_2) q - p f_1 - p^2 f_2, p = (Omega/Omega_ref)^2, Omega the spin of the
#    frame about z; its frame turning about z at a speed between those of the fit, held otherwise: the steady motion has
#    the static state of the full mesh (without the offset 4.4 percent low) and is that of the same force in a
#    forceUserFunction, linearized there the eigenvalues of the diagram of the turning frame
blade.parametricStiffening = stiffening #the fit of (2), for the same basis
speed = speedBetween
def SteadyBlade(userFunction):
    """the blade as ObjectFFRFreducedOrder turning about z at speed, its fit by the parameters or by a forceUserFunction;
    returns mbs, the steady motion computed"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    body = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=blade, rigidBodyNodeType=exu.NodeType.RotationRxyz,
                                            initialAngularVelocity=[0, 0, speed],
                                            parametricStiffening=not userFunction)['FFRFReducedOrderObjectDict']
    if userFunction:
        (K1, K2) = stiffening['matrices'][1:]
        (f1, f2) = stiffening['offsets'][1:]
        def UFforce(mbs, t, itemNumber, q, q_t):
            omegaZ = (RotXYZ2GLocal(q[3:6]) @ q_t[3:6])[2]
            f = np.zeros(len(q))
            p = (omegaZ/stiffening['referenceSpeed'])**2
            f[6:] = -(p*K1 + p**2*K2) @ q[6:] + p*f1 + p**2*f2
            return f
        mbs.SetObjectParameter(body['oFFRFreducedOrder'], 'forceUserFunction', UFforce)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(6):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=body['nRigidBody'], coordinate=k))],
                                           offset=speed if k == 5 else 0., velocityLevel=(k == 5)))
    mbs.Assemble()
    ComputeSteadyMotion(mbs)
    return (mbs, mbs.GetNodeOutput(body['nGenericODE2'], exu.OutputVariableType.Coordinates))
(mbs, qSteady) = SteadyBlade(False)
uSteady = blade.modeBasis['matrix'] @ qSteady
steadyError = cMath.norm(uSteady - states[:, -1])/cMath.norm(states[:, -1])
userFunctionError = cMath.norm(qSteady - SteadyBlade(True)[1])/cMath.norm(qSteady)
exu.Print('femParametricStiffeningTest: the steady motion of the object at', round(speed, 3), 'rad/s against the static state of the full mesh',
          steadyError, ', against the forceUserFunction', userFunctionError)
Check(steadyError < 1e-3, 'the steady motion of the object with the static offset: ' + str(steadyError))
Check(userFunctionError < 1e-10, 'the parameters against the forceUserFunction: ' + str(userFunctionError))
[values, _] = mbs.ComputeLinearizedMotion()
objectHz = np.sort(values.imag[values.imag > 1e-6*np.abs(values)])/(2*np.pi)
[_, diagram] = blade.ComputeCampbellDiagram(speed/(2*np.pi), nF, 1, reduced=True, parametricStiffening=True, useCorotationalFrame=True)
objectError = Deviation(diagram[-1], objectHz[:nF])
exu.Print('femParametricStiffeningTest: ObjectFFRFreducedOrder with the fit at', round(speed, 3), 'rad/s', np.round(objectHz[:nF], 4),
          'Hz, against the diagram', objectError)
Check(objectError < 1e-7, 'the object with the fit against the diagram: ' + str(objectError))
#the geometric and the parametric stiffening in the files of ObjectFFRFreducedOrderInterface: the body of the loaded
#interface has the parameters of the stiffening of the saved one; a file without them loads without stiffening
stiffeningParameters = {'geometricStiffening': ['geometricStiffnessMatrices'],
                        'parametricStiffening': ['parametricStiffnessMatrices', 'parametricStiffnessOffsets',
                                                 'parametricStiffnessReferenceSpeed', 'parametricStiffnessAxis']}
def StiffeningParameters(interface, stiffening):
    """the parameters of the stiffening of the ObjectFFRFreducedOrder of interface"""
    mbs = exu.SystemContainer().AddSystem()
    body = mbs.GetObject(interface.AddObjectFFRFreducedOrder(mbs, **{stiffening: True})['oFFRFreducedOrder'])
    return [np.asarray(body[name], dtype=float) for name in stiffeningParameters[stiffening]]
interface = ObjectFFRFreducedOrderInterface(blade)
endings = ['.npz', '.pkl']
try:
    import h5py #optional
    endings.append('.hdf5')
except ImportError:
    pass
for ending in endings:
    fileName = OutputFilePath('solution/testFEM', 'femParametricStiffeningTest' + ending)
    interface.SaveToFile(fileName)
    loaded = ObjectFFRFreducedOrderInterface()
    loaded.LoadFromFile(fileName)
    for stiffening in stiffeningParameters:
        Check(all(np.array_equal(a, b) for (a, b) in zip(StiffeningParameters(interface, stiffening), StiffeningParameters(loaded, stiffening))),
              'the ' + stiffening + ' of the interface loaded from ' + ending)
data = interface.GetDictionary()
for stiffening in stiffeningParameters:
    del data[stiffening]
loaded = ObjectFFRFreducedOrderInterface()
loaded.SetWithDictionary(data)
Check(loaded.geometricStiffening == {} and loaded.parametricStiffening == {}, 'a file without the stiffening')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the refusals; a new basis clears the matrices
def Refused(Function, message=''):
    try:
        Function()
    except ValueError as error:
        return message in str(error)
    return False
Check(Refused(lambda: blade.ComputeCampbellDiagram(1., 4, 1, parametricStiffening=True)), 'parametricStiffening without reduced')
Check(Refused(lambda: blade.ComputeCampbellDiagram(1., 4, 1, reduced=True, parametricStiffening=True, rotationAxis=0,
                                                   useCorotationalFrame=True), 'belong to the rotationAxis 2, not to the rotationAxis 0'),
      'the matrices of another axis')
#the Campbell diagram and AddObjectFFRFreducedOrder check the data alike: an axis other than 0, 1 or 2 is refused by both
fit = blade.parametricStiffening
blade.parametricStiffening = interface.parametricStiffening = dict(fit, rotationAxis=-1)
for Function in [lambda: interface.AddObjectFFRFreducedOrder(exu.SystemContainer().AddSystem(), parametricStiffening=True),
                 lambda: blade.ComputeCampbellDiagram(1., 4, 1, reduced=True, parametricStiffening=True, useCorotationalFrame=True)]:
    Check(Refused(Function, 'have the rotationAxis -1, which is not 0, 1 or 2'), 'the matrices with the rotationAxis -1')
blade.parametricStiffening = interface.parametricStiffening = fit
Check(Refused(lambda: blade.ComputeParametricStiffeningMatrices([0., 1.])), 'a speed of zero')
blade.modeBasis = dict(blade.modeBasis)
Check(blade.parametricStiffening == {} and Refused(lambda: blade.ComputeCampbellDiagram(1., 4, 1, reduced=True, parametricStiffening=True,
                                                                                       useCorotationalFrame=True)),
      'a new basis clears the matrices')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(7) the free steel rotor of femReducedCampbellTest.py at 1500 rad/s, inertia relief, its free-free modes with the
#    rigid motions and the inertia-relief mode: the diagram of the fixed frame against the full mesh with the tangent at
#    its nonlinear static state, without spurious low frequencies, as the rotations of the static states are in the basis
steel = MaterialSolidBasic(density=7800., youngsModulus=2.1e11, poissonsRatio=0.3)
sections = [(0, 0.04, 0.025, 'bearing0', 1), (0.04, 0.25, 0.025, 'shaft0', 1), (0.25, 0.265, 0.15, 'disk', 1),
            (0.265, 0.76, 0.025, 'shaft1', 2), (0.76, 0.8, 0.025, 'bearing1', 1)]
contour = [{'axialRange': [z0, z1], 'radius': r, 'name': name, 'axialDivisions': n} for (z0, z1, r, name, n) in sections]
def RotorMesh():
    fem = FEMmodel()
    fem.CreateRotorMesh(contour, circumferentialDivisions=8, radialDivisions=1, elementType='Hex20')
    return fem
rotor = RotorMesh()
rotor.ComputeMassAndStiffnessMatrices(steel)
rotor.ComputeEigenmodes(16, excludeRigidBodyModes=0) #frame none
rotor.ComputeInertiaReliefModes(rotor.GetInertiaLoadVectors(['omegaSquared'])[:, 2])
rotorSpeed = 1500.
rotorStiffening = rotor.ComputeParametricStiffeningMatrices([rotorSpeed/2, rotorSpeed])
uRotor = rotorStiffening['staticStates'][:, -1]
mean = rotor.GetRigidBodyDirections().T @ (rotor.GetMassMatrix(sparse=True) @ uRotor)
[_, rotorReduced] = rotor.ComputeCampbellDiagram(rotorSpeed/(2*np.pi), 6, 1, reduced=True, parametricStiffening=True)
fullRotor = RotorMesh()
fullRotor.ComputeMassAndStiffnessMatrices(steel, prestressState=uRotor)
[_, rotorFull] = fullRotor.ComputeCampbellDiagram(rotorSpeed/(2*np.pi), 6, 1, useSparseSolver=True)
rotorError = Deviation(rotorReduced[-1], rotorFull[-1])
exu.Print('femParametricStiffeningTest: the free rotor at', rotorSpeed, 'rad/s, the full mesh', np.round(rotorFull[-1], 3),
          'Hz; the reduced rotor', rotorError, '; R^T M u0', np.max(np.abs(mean)))
Check(rotorError < 2e-4 and min(rotorReduced[-1]) > 20 and np.max(np.abs(mean)) < 1e-12,
      'the free rotor against the full mesh: ' + str(rotorError))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(8) new matrices clear the modes and the stiffening computed from the former ones, assigned or recomputed
Check(rotor.modeBasis != {} and rotor.parametricStiffening != {}, 'the rotor with modes and stiffening')
rotor.ComputeMassAndStiffnessMatrices(steel)
Check(rotor.modeBasis == {} and rotor.parametricStiffening == {} and len(rotor.eigenValues) == 0,
      'recomputed matrices clear the modes and the stiffening')
rotor.ComputeEigenmodes(4, excludeRigidBodyModes=6)
rotor.stiffnessMatrix = 2*rotor.GetStiffnessMatrix(sparse=True)
Check(rotor.modeBasis == {} and len(rotor.eigenValues) == 0, 'an assigned stiffness matrix clears the modes')

result = failed + np.sum(parametric[-1])
exu.Print('solution of femParametricStiffeningTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #the static states by Newton's method to 1e-10
