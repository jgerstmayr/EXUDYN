#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerSuperElementCurve: the axis of a cantilever of tetrahedra (TET10, 2 m x 0.2 m x 0.2 m, clamped at
#           x = 0) as a curve, its samples embedded in the mesh by FEMinterface.CurveSamples with the exact straight
#           axis as reference curve:
#           (a) ObjectSolidFEM, bent by a tip force: the deflection of the curve against the Euler-Bernoulli beam,
#               F x^2 (3L - x)/(6 E I), the curve at the samples against the weighted mesh nodes, the Jacobians against
#               the velocities;
#           (b) the same mesh as ObjectFFRFreducedOrder with Hurty-Craig-Bampton modes, its frame fixed: the deflection of
#               the curve against (a);
#           (c) a mass point sliding along a curve on the top face of the reduced body under gravity, with
#               ObjectJointCurve: the constraints are kept;
#           (d) the reduced body flying, turning and vibrating freely: the Jacobians of the curve times the velocities
#               against its velocity and angular velocity, its derivative by s and the change of its curvature;
#           (e) the same mesh as ObjectGenericODE2, whose mesh nodes are nodes, so that each segment has the coordinates
#               of its samples only: the deflection under the tip force against (a), the Jacobians;
#           (f) the same mesh as ObjectFFRF, turned, moving and deformed: the Jacobians on the coordinates of the frame
#               and of the samples of the segment;
#           (g) a mass point sliding along a curve on the top face of the body of (e) under gravity, through the
#               segments, whose coordinates the joint takes after each switch: the constraints are kept.
#           The result is the number of passed checks plus the tip deflection of (a) in mm.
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
import exudyn.curves as curves
from exudyn.FEM import FEMinterface, ObjectFFRFreducedOrderInterface, ObjectFFRFinterface, HCBstaticModeSelection
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
L, a, E, nu, rho, F = 2., 0.2, 1e8, 0., 1000., -50.
Iy = a**4/12
axis = curves.CurveMatrix([curves.LineSegment([0, 0, 0], [L, 0, 0], normal=[0, 1, 0])])
sampleParameters = [L*i/10 for i in range(11)]

def Mesh():
    fem = FEMinterface()
    fem.CreateTetrahedralBlockMesh(size=[L, a, a], divisions=[10, 1, 1], meshOrder=2, position=[0, -a/2, -a/2])
    return fem

def Deflection(x):
    return F*x**2*(3*L - x)/(6*E*Iy)

#(a) ObjectSolidFEM, static
SC = exu.SystemContainer()
mbs = SC.AddSystem()
fem = Mesh()
positions = fem.GetNodePositionsAsArray()
material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
[oSolid, meshNodes] = CreateSolidFEM(mbs, fem, material)
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for (i, p) in enumerate(positions):
    if abs(p[0]) < 1e-10:
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=meshNodes[i], coordinate=k))],
                                               visualization=VCoordinateConstraint(show=False)))
tipNodes = [i for (i, p) in enumerate(positions) if abs(p[0] - L) < 1e-10]
mTip = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oSolid, meshNodeNumbers=tipNodes, weightingFactors=[1/len(tipNodes)]*len(tipNodes)))
mbs.AddLoad(LoadForceVector(markerNumber=mTip, loadVector=[0, F, 0]))
samples = fem.CurveSamples(axis, sampleParameters, numberOfNodes=6)
mCurve = mbs.AddMarker(MarkerSuperElementCurve(bodyNumber=oSolid, director=[0, 1, 0], **samples))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
settings.solution.file.write = False
mbs.SolveStatic(settings)
deflectionError, sampleError = 0., 0.
offset = 0
for (j, s) in enumerate(sampleParameters):
    p = mbs.GetMarkerCurveOutput(mCurve, s=s)['position'][0]
    deflectionError = max(deflectionError, abs(p[1] - Deflection(s)))
    count = samples['numberOfMeshNodes'][j]
    sample = sum(w*mbs.GetObjectOutputSuperElement(oSolid, exu.OutputVariableType.Position, meshNodeNumber=i)
                 for (i, w) in zip(samples['meshNodeNumbers'][offset:offset + count], samples['weightingFactors'][offset:offset + count]))
    offset += count
    sampleError = max(sampleError, cMath.norm(p - sample))
tipA = mbs.GetMarkerCurveOutput(mCurve, s=L)['position'][0][1]
exu.Print('(a) tip deflection', tipA, ', beam', Deflection(L), ', largest difference', deflectionError, ', curve at the samples', sampleError)
checks += [abs(tipA - Deflection(L)) < 0.03*abs(Deflection(L)), deflectionError < 0.03*abs(Deflection(L)), sampleError < 1e-3*abs(Deflection(L))]
SCa, mbsA = SC, mbs


#(b) the same mesh as ObjectFFRFreducedOrder: Hurty-Craig-Bampton modes with the clamped face (the frame) and the tip
#    face (6 static modes) as interfaces and 4 eigen modes; the frame fixed to the ground
def Reduced():
    fem = Mesh()
    SCm = exu.SystemContainer()
    mbsm = SCm.AddSystem()
    CreateSolidFEM(mbsm, fem, mbsm.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)))
    mbsm.Assemble()
    [M, K, D] = mbsm.ComputeLinearizedSystem(useSparseMatrices=True)
    fem.massMatrix = M
    fem.stiffnessMatrix = K
    positions = fem.GetNodePositionsAsArray()
    clamped = [i for (i, p) in enumerate(positions) if abs(p[0]) < 1e-10]
    tip = [i for (i, p) in enumerate(positions) if abs(p[0] - L) < 1e-10]
    fem.ComputeHurtyCraigBamptonModes(boundaryNodesList=[clamped, tip], nEigenModes=4, useSparseSolver=True,
                                      computationMode=HCBstaticModeSelection.RBE2)
    return fem, tip

femR, tipR = Reduced()
def ReducedModel(withMass, fixed=True, curve=axis):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    cms = ObjectFFRFreducedOrderInterface(femR)
    body = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0], gravity=[0, -9.81, 0] if withMass else [0, 0, 0])
    oBody = body['oFFRFreducedOrder']
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[L/2, -0.5, 0], normal=[0, 1, 0], size=4)])
    if fixed:
        mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                                        mbs.AddMarker(MarkerNodeRigid(nodeNumber=body['nRigidBody']))],
                                         constrainedAxes=[1, 1, 1, 1, 1, 1], visualization=VObjectJointGeneric(show=False)))
    mCurve = mbs.AddMarker(MarkerSuperElementCurve(bodyNumber=oBody, director=[0, 1, 0], **femR.CurveSamples(curve, sampleParameters, numberOfNodes=6)))
    return SC, mbs, oBody, mCurve

SC, mbs, oReduced, mCurveR = ReducedModel(False)
mTipR = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oReduced, meshNodeNumbers=tipR, weightingFactors=[1/len(tipR)]*len(tipR)))
mbs.AddLoad(LoadForceVector(markerNumber=mTipR, loadVector=[0, F, 0]))
mbs.Assemble()
mbs.SolveStatic(settings)
reducedError = 0.
for s in sampleParameters:
    reducedError = max(reducedError, cMath.norm(mbs.GetMarkerCurveOutput(mCurveR, s=s)['position'][0] - mbsA.GetMarkerCurveOutput(mCurve, s=s)['position'][0]))
tipB = mbs.GetMarkerCurveOutput(mCurveR, s=L)['position'][0][1]
exu.Print('(b) reduced order: tip deflection', tipB, ', largest difference to (a)', reducedError)
checks += [reducedError < 0.01*abs(tipA)]

#(c) a mass point slides along a curve on the top face of the reduced body under gravity: the constraints are kept
topLine = curves.CurveMatrix([curves.LineSegment([0, a/2, 0], [L, a/2, 0], normal=[0, 1, 0])])
SC, mbs, oReduced, mCurveR = ReducedModel(True, curve=topLine)
mbs.Assemble()
start = mbs.GetMarkerCurveOutput(mCurveR, s=0.2)
mass = mbs.CreateMassPoint(referencePosition=start['position'][0], initialVelocity=[2, 0, 0], mass=5, gravity=[0, -9.81, 0],
                           graphicsDataList=[graphics.Sphere(radius=0.06, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[-1, 0.2]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mCurveR], nodeNumber=nData))
mbs.Assemble()
def Dynamic(endTime, show):
    """the settings of a dynamic part; show: the solution kept in memory for the SolutionViewer"""
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = int(round(endTime*1000))
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    settings.timeIntegration.newton.relativeTolerance = 1e-10 #the drift is that of the Newton iteration
    settings.timeIntegration.newton.absoluteTolerance = 1e-12
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive and show #for the SolutionViewer
    settings.solution.file.writePeriod = 0.005
    return settings

mbs.SolveDynamic(Dynamic(0.5, True))
sC = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
driftC = np.max(np.abs(mbs.GetObjectOutput(joint, exu.OutputVariableType.ConstraintEquation)))
exu.Print('(c) the mass point at s =', sC, ', drift', driftC)
checks += [sC > 1., driftC < 1e-7]
SCc, mbsC = SC, mbs

#(d) the reduced body flying and turning freely, its modes vibrating: the Jacobians times the velocities against the
#    velocity and the angular velocity of the curve, the derivative of the position Jacobian by s and the curvature
#    Jacobian against differences
SC, mbs, oFree, mCurveF = ReducedModel(False, fixed=False)
nodeRigid = mbs.GetObjectParameter(oFree, 'nodeNumbers')[0]
nodeModal = mbs.GetObjectParameter(oFree, 'nodeNumbers')[1]
mbs.SetNodeParameter(nodeRigid, 'initialVelocities', [0.2, -0.1, 0.3, 0., 0.2, -0.1, 0.25]) #the Euler parameter rates normal to [1, 0, 0, 0]
nModes = len(mbs.GetNodeParameter(nodeModal, 'initialCoordinates'))
mbs.SetNodeParameter(nodeModal, 'initialCoordinates_t', [0.05*cMath.cos(k) for k in range(nModes)])
mbs.Assemble()
mbs.SolveDynamic(Dynamic(0.2, False))
def JacobianError(mbs, mCurve):
    """the Jacobians of the curve times the velocities of the system against its velocity and angular velocity, the
    derivative of the position Jacobian by s and the curvature Jacobian against differences; the Jacobians are in the
    columns of the coordinates of the segment; returns the error and the largest number of these coordinates"""
    systemData = mbs.systemData
    q0 = np.array(systemData.GetODE2Coordinates())
    v0 = np.array(systemData.GetODE2Coordinates_t())
    error, columns = 0., 0
    for s in [0.15, 0.9, 1.75]:
        curve = mbs.GetMarkerCurveOutput(mCurve, s=s, jacobians=True)
        v = v0[curve['coordinates']]
        columns = max(columns, len(curve['coordinates']))
        ds, eps = 1e-6, 1e-7
        vPlus = mbs.GetMarkerCurveOutput(mCurve, s=s+ds, segment=curve['segment'])['velocity']
        vMinus = mbs.GetMarkerCurveOutput(mCurve, s=s-ds, segment=curve['segment'])['velocity']
        systemData.SetODE2Coordinates(q0 + eps*v0)
        kappaPlus = mbs.GetMarkerCurveOutput(mCurve, s=s, segment=curve['segment'])['curvature']
        systemData.SetODE2Coordinates(q0 - eps*v0)
        kappaMinus = mbs.GetMarkerCurveOutput(mCurve, s=s, segment=curve['segment'])['curvature']
        systemData.SetODE2Coordinates(q0)
        error = max(error, cMath.norm(curve['positionJacobian'] @ v - curve['velocity']),
                    cMath.norm(curve['rotationJacobian'] @ v - curve['angularVelocity']),
                    cMath.norm(curve['positionJacobian_s'] @ v - (vPlus - vMinus)/(2*ds)),
                    cMath.norm(curve['curvatureJacobian'] @ v - (kappaPlus - kappaMinus)/(2*eps)))
    return error, columns

jacobianError, columnsD = JacobianError(mbs, mCurveF)
exu.Print('(d) free reduced body: |Jacobians times velocities - velocities, differences| =', jacobianError, ', coordinates', columnsD)
checks += [jacobianError < 1e-6, columnsD == mbs.systemData.ODE2Size()] #all coordinates of the reduced body

#(e) the same mesh as ObjectGenericODE2, linear, clamped at x = 0, under the tip force: the curve against (a); a
#    segment has the coordinates of the mesh nodes of its samples
def GenericModel(curve=axis):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    [oGeneric, nodes] = femR.CreateLinearFEMObjectGenericODE2(mbs)
    mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[L/2, -0.5, 0], normal=[0, 1, 0], size=4)])
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for (i, p) in enumerate(positions):
        if abs(p[0]) < 1e-10:
            for k in range(3):
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))],
                                                   visualization=VCoordinateConstraint(show=False)))
    mCurve = mbs.AddMarker(MarkerSuperElementCurve(bodyNumber=oGeneric, director=[0, 1, 0], **femR.CurveSamples(curve, sampleParameters, numberOfNodes=6)))
    return SC, mbs, oGeneric, mCurve

SC, mbs, oGeneric, mCurveE = GenericModel()
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oGeneric, meshNodeNumbers=tipNodes,
                                                                                  weightingFactors=[1/len(tipNodes)]*len(tipNodes))),
                            loadVector=[0, F, 0]))
mbs.Assemble()
mbs.SolveStatic(settings)
genericError = 0.
for s in sampleParameters:
    genericError = max(genericError, cMath.norm(mbs.GetMarkerCurveOutput(mCurveE, s=s)['position'][0] - mbsA.GetMarkerCurveOutput(mCurve, s=s)['position'][0]))
nE = mbs.systemData.ODE2Size()
mbs.systemData.SetODE2Coordinates_t([0.1*cMath.sin(0.7*k) for k in range(nE)])
jacobianErrorE, columnsE = JacobianError(mbs, mCurveE)
exu.Print('(e) ObjectGenericODE2: largest difference to (a)', genericError, ', Jacobians', jacobianErrorE, ', coordinates of a segment', columnsE, 'of', nE)
checks += [genericError < 0.01*abs(tipA), jacobianErrorE < 1e-6, columnsE < nE/4]

#(f) the same mesh as ObjectFFRF, the frame turned and moving, the mesh nodes displaced and moving: the Jacobians on the
#    coordinates of the frame and of the mesh nodes of the samples of a segment
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ffrf = ObjectFFRFinterface(femR).AddObjectFFRF(exu, mbs, positionRef=[0, 0, 0], initialVelocity=[0.2, -0.1, 0.3],
                                                initialAngularVelocity=[0.4, -0.2, 0.5], constrainRigidBodyMotion=False)
mCurveF = mbs.AddMarker(MarkerSuperElementCurve(bodyNumber=ffrf['oFFRF'], director=[0, 1, 0], **femR.CurveSamples(axis, sampleParameters, numberOfNodes=6)))
mbs.Assemble()
nF = mbs.systemData.ODE2Size()
q = np.array([1e-3*cMath.sin(1.3*k) for k in range(nF)])
iRigid = mbs.GetNodeODE2Index(ffrf['nRigidBody'])
angle, rotationAxis = 0.6, np.array([1, 2, 2])/3
q[iRigid:iRigid+7] = [0.1, -0.2, 0.3] + list(np.array([cMath.cos(angle/2)] + list(cMath.sin(angle/2)*rotationAxis)) - np.array([1, 0, 0, 0]))
mbs.systemData.SetODE2Coordinates(q)
v = np.array([0.05*cMath.cos(0.9*k) for k in range(nF)])
ep = np.array([1, 0, 0, 0]) + q[iRigid+3:iRigid+7]
v[iRigid+3:iRigid+7] -= (v[iRigid+3:iRigid+7] @ ep)*ep #the Euler parameter rates normal to the parameters
mbs.systemData.SetODE2Coordinates_t(v)
jacobianErrorF, columnsF = JacobianError(mbs, mCurveF)
exu.Print('(f) ObjectFFRF: Jacobians', jacobianErrorF, ', coordinates of a segment', columnsF, 'of', nF)
checks += [jacobianErrorF < 1e-6, columnsF < nF/4]

#(g) a mass point slides along the top face of the body of (e) under gravity, through the segments: the joint takes the
#    coordinates of each segment it enters, the constraints are kept
SC, mbs, oGeneric, mCurveE = GenericModel(curve=topLine)
mbs.Assemble()
start = mbs.GetMarkerCurveOutput(mCurveE, s=0.2)
mass = mbs.CreateMassPoint(referencePosition=start['position'][0], initialVelocity=[2, 0, 0], mass=5, gravity=[0, -9.81, 0],
                           graphicsDataList=[graphics.Sphere(radius=0.06, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[-1, 0.2]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mCurveE], nodeNumber=nData))
sDrift = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.ConstraintEquation))
sSegment = mbs.AddSensor(SensorNode(nodeNumber=nData, storeInternal=True, outputVariableType=exu.OutputVariableType.Coordinates))
mbs.Assemble()
dynamic = Dynamic(0.5, True)
dynamic.solution.sensors.writePeriod = dynamic.timeIntegration.endTime/dynamic.timeIntegration.numberOfSteps #every step
mbs.SolveDynamic(dynamic)
sG = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
drift = np.max(np.abs(mbs.GetSensorStoredData(sDrift)[1:, 1:4]), axis=1)
segments = mbs.GetSensorStoredData(sSegment)[:, 1] #the active segment
switched = segments[1:] != segments[:-1]
#a step that switches the segment is solved on the old segment, continued, and the output is that of the new one:
#their distance, of the jump of the third derivative of the curve, against the drift of the other steps
(driftSteps, driftSwitches) = (np.max(drift[~switched]), np.max(drift[switched]))
exu.Print('(g) the mass point on ObjectGenericODE2 at s =', sG, ', segment', segments[-1], ', drift', driftSteps,
          ', in the steps that switch the segment', driftSwitches)
checks += [sG > 1., segments[-1] >= 5, driftSteps < 1e-9, driftSwitches < 1e-5]
SCg, mbsG = SC, mbs

if not testIsActive:
    for (SCv, mbsv) in [(SCc, mbsC), (SCg, mbsG)]:
        SCv.visualizationSettings.markers.show = True
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(-tipA*1e3, 6))
exu.Print('checks', checks)
exu.Print('solution of markerSuperElementCurveTest=', u)
exu.sys['testResult'] = u
