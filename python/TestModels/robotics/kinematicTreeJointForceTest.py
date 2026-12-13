#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The force on a link of ObjectKinematicTree by SensorKinematicTree with Force, Torque, ForceLocal and
#           TorqueLocal:
#           (a) a tree of five links with revolute and prismatic joints and two branches, with gravity, joint forces,
#               linkForces and linkTorques, a LoadForceVector and a LoadTorqueVector on markers of two links and a
#               CartesianSpringDamper from the ground to a third, moves for 0.2 s; in its final state, with the
#               accelerations of the equations of motion, the joint reaction of every link (jointReaction=True) equals
#               the change of the momentum and the angular momentum of the link and its descendants less the external
#               forces on them (Newton-Euler), its component along the joint axis equals the joint force, and the
#               external force (jointReaction=False) equals the loads, the spring and the weight on the link;
#           (b) a link held horizontal at its end by an ObjectJointGeneric, in static equilibrium: its joint and the
#               constraint carry half of its weight each.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics

import numpy as np
from exudyn import cMath #the norm of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('kinematicTreeJointForceTest: FAILED: ' + message)
        testError += 1

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(a) a tree of five links
L = 0.4
links = [TreeLink(linkInertia=InertiaCuboid(800, [L, 0.06, 0.05]).Translated([L/2, 0.01, 0.]), jointType=exu.JointType.RevoluteZ,
                  jointHT=HTtranslate([0.1, 0.05, 0]) @ HTrotateY(0.3), parent=-1),
         TreeLink(linkInertia=InertiaCuboid(600, [L, 0.05, 0.04]).Translated([L/2, 0., 0.02]), jointType=exu.JointType.RevoluteX,
                  jointHT=HTtranslate([L, 0, 0]), parent=0),
         TreeLink(linkInertia=InertiaCuboid(500, [0.1, 0.05, 0.3]).Translated([0., 0., 0.15]), jointType=exu.JointType.PrismaticZ,
                  jointHT=HTtranslate([L, 0, 0]) @ HTrotateX(0.2), parent=1),
         TreeLink(linkInertia=InertiaCuboid(400, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.RevoluteY,
                  jointHT=HTtranslate([0, 0.1, 0]), parent=0),
         TreeLink(linkInertia=InertiaCuboid(300, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.PrismaticX,
                  jointHT=HTtranslate([0.2, 0, 0]), parent=3)]
axes = [[0, 0, 1], [1, 0, 0], [0, 0, 1], [0, 1, 0], [1, 0, 0]] #the joint axes in the frames of the links
revolute = [True, True, False, True, False]
n = len(links)
gravity = np.array([0, -9.81, 0])
jointForces = [1., -2., 3., 0.5, -1.]
linkForces = np.array([[2., -1., 0.5], [0., 3., -1.], [1., 0., 2.], [-2., 1., 0.], [0.5, 0.5, -3.]])
linkTorques = np.array([[0.1, 0., 0.3], [0., -0.2, 0.1], [0.3, 0.1, 0.], [0., 0., -0.4], [0.2, -0.1, 0.]])
(loadLink, loadPoint, load) = (1, [L, 0., 0.], np.array([3., 2., -1.]))
(torqueLink, torqueLoad) = (2, np.array([0.5, -0.3, 0.2]))
(springLink, springPoint, springAnchor, k) = (4, [0.2, 0., 0.], np.array([0.6, 0.5, 0.4]), 200.)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.3, -0.6, 0], normal=[0, 1, 0], size=2)])
tree = mbs.CreateKinematicTree(listOfTreeLinks=links, initialCoordinates=[0.3, -0.4, 0.05, 0.2, 0.01],
                               initialCoordinates_t=[1.5, -0.8, 0.2, 0.5, -0.1], gravity=gravity, jointForceVector=jointForces,
                               linkForces=linkForces.tolist(), linkTorques=linkTorques.tolist())
mLoad = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=loadLink, localHT=exu.HT(translation=loadPoint)))
mbs.AddLoad(LoadForceVector(markerNumber=mLoad, loadVector=load))
mTorque = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=torqueLink))
mbs.AddLoad(LoadTorqueVector(markerNumber=mTorque, loadVector=torqueLoad))
mSpring = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=springLink, localHT=exu.HT(translation=springPoint)))
mAnchor = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=springAnchor)))
mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[mAnchor, mSpring], stiffness=[k, k, k], damping=[0, 0, 0]))

#the sensors: the joint reaction and the external force, global and local
sensors = {}
for i in range(n):
    for reaction in [True, False]:
        for variable in ['Force', 'Torque', 'ForceLocal', 'TorqueLocal']:
            sensors[(i, reaction, variable)] = mbs.AddSensor(SensorKinematicTree(objectNumber=tree, linkNumber=i, jointReaction=reaction,
                outputVariableType=getattr(exu.OutputVariableType, variable), storeInternal=True, writeToFile=False))
pSensor = [0.1, 0.2, -0.05] #the torque about a point of the link
sPoint = mbs.AddSensor(SensorKinematicTree(objectNumber=tree, linkNumber=1, localPosition=pSensor,
                                           outputVariableType=exu.OutputVariableType.TorqueLocal, storeInternal=True, writeToFile=False))
#the kinematics of the links, by sensors
tp = mbs.GetObject(tree)
com = [np.array(tp['linkCOMs'][i]) for i in range(n)]
mass = [tp['linkMasses'][i] for i in range(n)]
inertia = [np.array(tp['linkInertiasCOM'][i]) for i in range(n)]
kinematics = {}
def AddKinematics(variable, i, localPosition=[0, 0, 0]):
    kinematics[(variable, i, tuple(localPosition))] = mbs.AddSensor(SensorKinematicTree(objectNumber=tree, linkNumber=i,
        localPosition=localPosition, outputVariableType=getattr(exu.OutputVariableType, variable), storeInternal=True, writeToFile=False))
def Output(variable, i, localPosition=[0, 0, 0]):
    return np.array(mbs.GetSensorValues(kinematics[(variable, i, tuple(localPosition))]))
for i in range(n):
    for variable in ['Position', 'RotationMatrix', 'AngularVelocityLocal', 'AngularAccelerationLocal']:
        AddKinematics(variable, i)
    AddKinematics('Position', i, com[i])
    AddKinematics('Acceleration', i, com[i])
AddKinematics('Position', loadLink, loadPoint)
AddKinematics('Position', springLink, springPoint)
mbs.Assemble()

settings = exu.SimulationSettings()
settings.timeIntegration.numberOfSteps = 200
settings.timeIntegration.endTime = 0.2
settings.timeIntegration.verboseMode = 0
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.RK44)

#the accelerations of the equations of motion in the final state
q = np.array(mbs.systemData.GetODE2Coordinates())
q_t = np.array(mbs.systemData.GetODE2Coordinates_t())
solver = exu.MainSolverImplicitSecondOrder()
solver.InitializeSolver(mbs, exu.SimulationSettings())
mbs.systemData.SetODE2Coordinates(q)
mbs.systemData.SetODE2Coordinates_t(q_t)
solver.ComputeMassMatrix(mbs)
solver.ComputeODE2RHS(mbs)
q_tt = np.linalg.solve(solver.GetSystemMassMatrix(), solver.GetSystemResidual()[0:n])
solver.FinalizeSolver(mbs, exu.SimulationSettings())
mbs.systemData.SetODE2Coordinates(q)
mbs.systemData.SetODE2Coordinates_t(q_t)
mbs.systemData.SetODE2Coordinates_tt(q_tt)

origin = [Output('Position', i) for i in range(n)]
A = [Output('RotationMatrix', i).reshape(3, 3) for i in range(n)]

#the external forces on each link: (force, point of action, torque), global
external = [[(linkForces[i], origin[i], linkTorques[i])] for i in range(n)]
external[loadLink].append((load, Output('Position', loadLink, loadPoint), np.zeros(3)))
external[torqueLink].append((np.zeros(3), origin[torqueLink], torqueLoad))
pSpring = Output('Position', springLink, springPoint)
external[springLink].append((-k*(pSpring - springAnchor), pSpring, np.zeros(3)))

def Wrench(i, point):
    """the inertial force and its torque about point of link i, less its weight and external forces (global)"""
    c = Output('Position', i, com[i])
    w = Output('AngularVelocityLocal', i)
    alpha = Output('AngularAccelerationLocal', i)
    f = mass[i]*(Output('Acceleration', i, com[i]) - gravity)
    t = np.cross(c - point, f) + A[i] @ (inertia[i] @ alpha + np.cross(w, inertia[i] @ w))
    for (force, p, torque) in external[i]:
        f = f - force
        t = t - np.cross(p - point, force) - torque
    return (f, t)

parents = [links[i].parent for i in range(n)]
SubtreeList = [[] for i in range(n)] #link i and its descendants: the links whose chain of parents reaches i
for i in range(n):
    for j in range(n):
        p = j
        while p != -1 and p != i:
            p = parents[p]
        if p == i:
            SubtreeList[i].append(j)

def Sensor(i, reaction, variable):
    return np.array(mbs.GetSensorValues(sensors[(i, reaction, variable)]))

errorReaction, errorAxis, errorExternal, errorLocal = 0., 0., 0., 0.
for i in range(n):
    f, t = np.zeros(3), np.zeros(3)
    for j in SubtreeList[i]:
        (fj, tj) = Wrench(j, origin[i])
        f += fj
        t += tj
    (F, T) = (Sensor(i, True, 'Force'), Sensor(i, True, 'Torque'))
    scale = max(1., cMath.norm(f), cMath.norm(t))
    errorReaction = max(errorReaction, cMath.norm(F - f)/scale, cMath.norm(T - t)/scale)
    errorLocal = max(errorLocal, cMath.norm(A[i].T @ F - Sensor(i, True, 'ForceLocal'))/scale,
                     cMath.norm(A[i].T @ T - Sensor(i, True, 'TorqueLocal'))/scale)
    #along the joint axis: the joint force
    axial = (Sensor(i, True, 'TorqueLocal') if revolute[i] else Sensor(i, True, 'ForceLocal')) @ axes[i]
    errorAxis = max(errorAxis, abs(axial - jointForces[i]))
    #the external force: the loads, the spring and the weight on the link
    (fe, te) = (mass[i]*gravity, np.cross(A[i] @ com[i], mass[i]*gravity))
    for (force, p, torque) in external[i]:
        fe = fe + force
        te = te + np.cross(p - origin[i], force) + torque
    errorExternal = max(errorExternal, cMath.norm(Sensor(i, False, 'Force') - fe), cMath.norm(Sensor(i, False, 'Torque') - te))
    errorLocal = max(errorLocal, cMath.norm(A[i].T @ Sensor(i, False, 'Force') - Sensor(i, False, 'ForceLocal')),
                     cMath.norm(A[i].T @ Sensor(i, False, 'Torque') - Sensor(i, False, 'TorqueLocal')))
#the torque about a point of the link
TLocal = Sensor(1, True, 'TorqueLocal') - np.cross(pSensor, Sensor(1, True, 'ForceLocal'))
errorLocal = max(errorLocal, cMath.norm(np.array(mbs.GetSensorValues(sPoint)) - TLocal))
exu.Print('(a) joint reactions against Newton-Euler', errorReaction, ', along the axes against the joint forces', errorAxis,
          ', external forces', errorExternal, ', local and about a point', errorLocal)
Check(errorReaction < 1e-12, 'the joint reactions against Newton-Euler: ' + str(errorReaction))
Check(errorAxis < 1e-12, 'the joint reactions along the axes against the joint forces: ' + str(errorAxis))
Check(errorExternal < 1e-12, 'the external forces: ' + str(errorExternal))
Check(errorLocal < 1e-12, 'the local forces and the torque about a point: ' + str(errorLocal))
reactionBase = Sensor(0, True, 'Force')

if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(b) a link held horizontal at its end by a constraint
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(m, g) = (2., 9.81)
oGround = mbs.CreateGround()
treeB = mbs.CreateKinematicTree(listOfTreeLinks=[TreeLink(linkInertia=InertiaCuboid(m/(L*0.05*0.05), [L, 0.05, 0.05]).Translated([L/2, 0, 0]),
                                                          jointType=exu.JointType.RevoluteZ, parent=-1)], gravity=[0, -g, 0])
mEnd = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=treeB, linkNumber=0, localHT=exu.HT(translation=[L, 0, 0])))
mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[L, 0, 0]))), mEnd],
                                 constrainedAxes=[0, 1, 0, 0, 0, 0]))
sJoint = mbs.AddSensor(SensorKinematicTree(objectNumber=treeB, linkNumber=0, outputVariableType=exu.OutputVariableType.Force, storeInternal=True))
sTorque = mbs.AddSensor(SensorKinematicTree(objectNumber=treeB, linkNumber=0, outputVariableType=exu.OutputVariableType.Torque, storeInternal=True))
sExternal = mbs.AddSensor(SensorKinematicTree(objectNumber=treeB, linkNumber=0, jointReaction=False,
                                              outputVariableType=exu.OutputVariableType.Force, storeInternal=True))
mbs.Assemble()
settingsStatic = exu.SimulationSettings()
settingsStatic.staticSolver.verboseMode = 0
mbs.SolveStatic(settingsStatic)
(FJoint, TJoint, FExternal) = (np.array(mbs.GetSensorValues(s)) for s in [sJoint, sTorque, sExternal])
exu.Print('(b) the joint carries', FJoint, ', torque', TJoint, ', external force', FExternal)
Check(cMath.norm(FJoint - [0, 0.5*m*g, 0]) < 1e-10, 'the joint carries half of the weight: ' + str(FJoint))
Check(cMath.norm(TJoint) < 1e-10, 'no torque in the revolute joint: ' + str(TJoint))
Check(cMath.norm(FExternal - [0, -0.5*m*g, 0]) < 1e-10, 'the weight and the constraint on the link: ' + str(FExternal))

u = float(np.sum(np.abs(reactionBase)) + FJoint[1]) + testError
exu.Print('solution of kinematicTreeJointForceTest=', u)
exu.sys['testResult'] = u
