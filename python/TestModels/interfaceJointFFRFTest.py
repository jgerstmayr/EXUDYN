#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJointInterface on MarkerSuperElementInterface: a C profile of Tet10, clamped at x = 0 and twisted by an
#           end moment, as one reduced body and cut at L/2 into two reduced bodies with the interface modes FlexibleIE
#           (fields of degree 3), joined by ObjectJointInterface or by ObjectConnectorInterfaceSpringDamper; the
#           clamped half reduced and joined to the loaded half as geometrically nonlinear ObjectSolidFEM; and a rigid
#           body joined to the end of the reduced half. Static: a small moment (linear range) and a large one (a twist
#           of about 0.3 rad), the joint against the one body, the multipliers against the moment; dynamic: a moment
#           step, the twist of the joined bodies against the one reduced body. The von Mises stresses inside both halves
#           (stress modes of the reduced bodies, the stresses of ObjectSolidFEM) against those of the one body. The
#           result is the sum of the twists and stresses over those of the one reduced body, of the dynamic difference
#           and of the torques over the moment, plus the number of failed checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMinterface, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath
from scipy import sparse

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('interfaceJointFFRFTest: FAILED: ' + message)
        failed += 1

(t, L, cells) = (0.05, 1.2, 24)       #wall thickness, length, cells along x
material = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
nEigenModes = 8                      #per reduced body
fields = 3                           #the degree of the interface fields of FlexibleIE
FlexibleIE = HCBstaticModeSelection.FlexibleIE
stressBodies = []                    #(body, fem) of the model at hand, for the stresses

def CProfile(length, cellsX, x0=0.):
    """a C profile along x, open towards +y: the web y in [0, t], z in [0, 4t], the flanges z in [0, t] and [3t, 4t],
    y in [0, 3t]; the block mesh of Tet10 without the cells of the opening"""
    fem = FEMinterface()
    fem.CreateTetrahedralBlockMesh(size=[length, 3*t, 4*t], divisions=[cellsX, 3, 4], meshOrder=2, position=[x0, 0, 0])
    elements = fem.elements[0]['Tet10']
    positions = fem.GetNodePositionsAsArray()
    centers = np.mean(positions[elements[:, :4]], axis=1)
    (j, k) = (np.floor(centers[:, 1]/t), np.floor(centers[:, 2]/t))
    elements = elements[(j == 0) | (k == 0) | (k == 3)]
    used = np.unique(elements)
    newIndex = -np.ones(len(positions), dtype=int)
    newIndex[used] = np.arange(len(used))
    fem.nodes = {'Position': positions[used]}
    fem.elements = [{'Name': 'C', 'Tet10': newIndex[elements]}]
    fem.surface = []
    fem.VolumeToSurfaceElements()
    return fem

def Clamped(fem):
    """the mass and stiffness matrices with the nodes at x = 0 on stiff springs to the frame, which is fixed"""
    fem.ComputeMassAndStiffnessMatrices(material)
    dofs = np.ravel([[3*i, 3*i + 1, 3*i + 2] for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])])
    springs = np.zeros(fem.stiffnessMatrix.shape[0])
    springs[dofs] = 1e4*material.youngsModulus*t
    fem.stiffnessMatrix = fem.stiffnessMatrix + sparse.diags(springs)

def EndMarker(mbs, body, fem, x, rotationMode=exu.MarkerRotationMode.Alternative):
    nodes = fem.GetNodesInPlane([x, 0, 0], [1, 0, 0])
    return mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body, meshNodeNumbers=nodes, rotationMode=rotationMode,
                                                 weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(nodes)))

def FixFrame(mbs, item):
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localPosition=[0, 0, 0]))
    mFrame = mbs.AddMarker(MarkerNodeRigid(nodeNumber=item['nRigidBody']))
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mGround, mFrame], constrainedAxes=[1]*6))

def InterfaceMarker(mbs, body, fem, nodes, rotationMode=exu.MarkerRotationMode.Alternative):
    interface = fem.GetInterface(nodes, fem.GetNodeWeightsFromSurfaceAreas(nodes), fields)
    return (mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=body, meshNodeNumbers=interface['nodes'], rotationMode=rotationMode,
                                                      weightingFactors=interface['weights'], interfaceFields=interface['fields'],
                                                      interfaceFieldCoefficients=interface['coefficients'], interfaceAxes=interface['axes'],
                                                      interfaceLength=interface['length'])), interface)

def TwistAngle(mbs, marker):
    R = np.array(mbs.GetMarkerOutput(marker, exu.OutputVariableType.RotationMatrix)).reshape(3, 3)
    return cMath.atan2(R[2, 1], R[1, 1])

def Settings(endTime=1, steps=4):
    settings = exu.SimulationSettings()
    settings.staticSolver.numberOfLoadSteps = steps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = 200
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.show.statistics = False
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive
    settings.solution.sensors.writePeriod = endTime/200
    return settings

def HalfA(mbs):
    """the clamped half, reduced with FlexibleIE at its cut"""
    femA = CProfile(L/2, cells//2)
    Clamped(femA)
    cutA = femA.GetNodesInPlane([L/2, 0, 0], [1, 0, 0])
    femA.ComputeHurtyCraigBamptonModes([cutA], nEigenModes, computationMode=FlexibleIE, excludeRigidBodyMotion=False,
                                       boundaryNodesWeights=[femA.GetNodeWeightsFromSurfaceAreas(cutA)], interfaceFields=fields)
    femA.ComputePostProcessingModes(material)
    bodyA = ObjectFFRFreducedOrderInterface(femA).AddObjectFFRFreducedOrder(mbs)
    FixFrame(mbs, bodyA)
    stressBodies.append((bodyA['oFFRFreducedOrder'], femA))
    return InterfaceMarker(mbs, bodyA['oFFRFreducedOrder'], femA, cutA)

def VonMisesInPlane(mbs, x):
    """the mean von Mises stress at the mesh nodes in the plane x of the bodies of stressBodies"""
    values = []
    for (body, fem) in stressBodies:
        for node in fem.GetNodesInPlane([x, 0, 0], [1, 0, 0]):
            (xx, yy, zz, yz, xz, xy) = mbs.GetObjectOutputSuperElement(body, exu.OutputVariableType.StressLocal, node)
            values.append(np.sqrt(0.5*((xx - yy)**2 + (yy - zz)**2 + (zz - xx)**2) + 3*(yz**2 + xz**2 + xy**2)))
    return np.mean(values)

#the one reduced body, or two reduced bodies joined at the cut ('joint' or 'springDamper'), or the reduced half joined
#to the half as ObjectSolidFEM ('solid'); the end marker carries the moment
def Model(moment, kind, dynamic=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oJoint = None
    stressBodies.clear()
    if kind == 'one':
        fem = CProfile(L, cells)
        Clamped(fem)
        end = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
        fem.ComputeHurtyCraigBamptonModes([end], nEigenModes, computationMode=FlexibleIE, excludeRigidBodyMotion=False,
                                          boundaryNodesWeights=[fem.GetNodeWeightsFromSurfaceAreas(end)], interfaceFields=fields)
        fem.ComputePostProcessingModes(material)
        body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)
        FixFrame(mbs, body)
        stressBodies.append((body['oFFRFreducedOrder'], fem))
        mEnd = EndMarker(mbs, body['oFFRFreducedOrder'], fem, L)
    else:
        (mA, _) = HalfA(mbs)
        femB = CProfile(L/2, cells//2, x0=L/2)
        (cutB, endB) = (femB.GetNodesInPlane([L/2, 0, 0], [1, 0, 0]), femB.GetNodesInPlane([L, 0, 0], [1, 0, 0]))
        if kind == 'solid':
            [oSolid, _] = CreateSolidFEM(mbs, femB, material)
            stressBodies.append((oSolid, femB))
            (mB, _) = InterfaceMarker(mbs, oSolid, femB, cutB, exu.MarkerRotationMode.BestFit)
            mEnd = EndMarker(mbs, oSolid, femB, L, exu.MarkerRotationMode.BestFit)
        else:
            femB.ComputeMassAndStiffnessMatrices(material)
            femB.ComputeHurtyCraigBamptonModes([cutB, endB], nEigenModes, computationMode=FlexibleIE, interfaceFields=fields,
                                               boundaryNodesWeights=[femB.GetNodeWeightsFromSurfaceAreas(cutB), femB.GetNodeWeightsFromSurfaceAreas(endB)])
            femB.ComputePostProcessingModes(material)
            bodyB = ObjectFFRFreducedOrderInterface(femB).AddObjectFFRFreducedOrder(mbs)
            stressBodies.append((bodyB['oFFRFreducedOrder'], femB))
            (mB, _) = InterfaceMarker(mbs, bodyB['oFFRFreducedOrder'], femB, cutB)
            mEnd = EndMarker(mbs, bodyB['oFFRFreducedOrder'], femB, L)
        if kind == 'springDamper':
            k = 1e3*material.youngsModulus*t
            mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[mA, mB], normalStiffness=k, tangentialStiffness=k))
        else:
            oJoint = mbs.AddObject(ObjectJointInterface(markerNumbers=[mA, mB]))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mEnd, loadVector=[moment, 0, 0]))
    mbs.Assemble()
    if not dynamic:
        mbs.SolveStatic(Settings(steps=10 if moment > 1e4 else 1))
        torque = mbs.GetObjectOutput(oJoint, exu.OutputVariableType.TorqueLocal) if oJoint is not None else None
        if not testIsActive and moment > 1e4 and kind != 'springDamper': #the twist of 0.3 rad, drawn as computed: the
            #deformationScaleFactor would scale the deformation of a reduced body relative to its frame, not the motion
            #of the frame, so the halves would appear shifted against each other at the cut
            SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
            SC.visualizationSettings.contour.outputVariableComponent = -1 #von Mises
            mbs.SolutionViewer()
        return (TwistAngle(mbs, mEnd), torque, [VonMisesInPlane(mbs, x) for x in [L/4, 3*L/4]])
    sensor = mbs.AddSensor(SensorMarker(markerNumber=mEnd, outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(endTime=0.02))
    return mbs.GetSensorStoredData(sensor)[:, 1]

#a rigid body joined to the end of the reduced half: the fields of the cut held at zero, so the half is stiffer than
#with a free end; the joint carries the moment applied to the rigid body
def RigidEnd(moment):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    (mA, interface) = HalfA(mbs)
    rigid = mbs.CreateRigidBody(inertia=InertiaCuboid(7850, [0.1, 3*t, 4*t]), referencePosition=interface['center'] + [0.05, 0, 0])
    mRigid = mbs.AddMarker(MarkerBodyRigid(bodyNumber=rigid, localPosition=[-0.05, 0, 0]))
    oJoint = mbs.AddObject(ObjectJointInterface(markerNumbers=[mA, mRigid]))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mRigid, loadVector=[moment, 0, 0]))
    mbs.Assemble()
    mbs.SolveStatic(Settings(steps=1))
    return (TwistAngle(mbs, mRigid), mbs.GetObjectOutput(oJoint, exu.OutputVariableType.TorqueLocal),
            mbs.GetObjectOutput(oJoint, exu.OutputVariableType.Coordinates))

results = {}
stresses = {}
torques = []
for moment in [1e3, 4e5]:
    (one, _, stressOne) = Model(moment, 'one')
    exu.Print('moment %.0e: the twist of the one reduced body %.6f, the von Mises stress at L/4 and 3L/4 %.4e, %.4e' % (moment, one, *stressOne))
    for kind in ['joint', 'springDamper', 'solid']:
        (twist, torque, stress) = Model(moment, kind)
        results[(moment, kind)] = twist/one
        stresses[(moment, kind)] = np.array(stress)/stressOne
        exu.Print('  %-14s twist over the one body %.5f, stresses over the one body %.5f, %.5f' % (kind, results[(moment, kind)], *stresses[(moment, kind)]))
        if torque is not None:
            torques.append(torque[0]/moment)
            #the torque of the rotation equations about x carries the moment; the fields take a little of it at large twist
            Check(abs(torque[0]/moment - 1) < 1e-3 and abs(torque[1]) + abs(torque[2]) < 1e-2*moment,
                  'the torque of the joint ' + kind + ' at the moment ' + str(moment) + ': ' + str(torque))

#the joint as the one body, as the stiff spring-damper, and with the nonlinear solid half
for moment in [1e3, 4e5]:
    Check(abs(results[(moment, 'joint')] - 1) < 0.01, 'the joined bodies against the one body, moment ' + str(moment))
    Check(abs(results[(moment, 'joint')]/results[(moment, 'springDamper')] - 1) < 2e-3, 'the joint against the stiff spring-damper, moment ' + str(moment))
    Check(abs(results[(moment, 'solid')] - 1) < 0.01, 'the reduced half joined to the solid half, moment ' + str(moment))
#the stresses inside both halves against those of the one body
for (moment, kind) in stresses:
    Check(np.max(np.abs(stresses[(moment, kind)] - 1)) < 0.01, 'the stresses of ' + kind + ', moment ' + str(moment))

#the rigid end: zero fields at the cut, the torque of the joint the moment
(twistRigid, torqueRigid, fieldsRigid) = RigidEnd(1e3)
twistHalf = 0.5*Model(1e3, 'one')[0] #the clamped half with a free cut, as part of the one body
exu.Print('rigid end: twist %.6e, half the one body %.6e, torque %s, largest field %.2e' % (twistRigid, twistHalf, torqueRigid, np.max(np.abs(fieldsRigid))))
Check(np.max(np.abs(fieldsRigid)) < 1e-10, 'the fields at the rigid end are zero')
Check(abs(torqueRigid[0]/1e3 - 1) < 1e-6, 'the torque of the joint at the rigid end')
Check(0.5 < twistRigid/twistHalf < 1., 'the rigid end stiffer than the free cut')

#dynamic: a moment step, the twist of the joined bodies against the one reduced body
twistOne = Model(1e3, 'one', dynamic=True)
difference = np.max(np.abs(Model(1e3, 'joint', dynamic=True) - twistOne))/np.max(np.abs(twistOne))
exu.Print('dynamic: the twist of the joined bodies differs from the one body by %.4f of its largest twist' % difference)
Check(difference < 0.1, 'the dynamic twist of the joined bodies')

exu.Print('failed checks:', failed)
u = sum(results.values()) + sum(np.sum(s) for s in stresses.values()) + difference + sum(torques) + twistRigid/twistHalf + failed
exu.Print('solution of interfaceJointFFRFTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-8 #stiff springs condition the solves
