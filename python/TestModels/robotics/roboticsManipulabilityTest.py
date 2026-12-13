#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The manipulability measures of exudyn.robotics.special against values computed without them, for an
#           anthropomorphic arm (three revolute joints, standard DH parameters) with point masses and a link inertia:
#           the velocity and force manipulability against the determinant of the Jacobian in closed form,
#           a2*a3*sin(q3)*(a2*cos(q2)+a3*cos(q2+q3)); the Jacobian of the tool and of the centers of mass by central
#           differences of Robot.LinkHT and Robot.COMHT; from them the Cartesian stiffness (J K^-1 J^T)^-1, the mass
#           matrix and the dynamic manipulability matrix J^-T M^T Tmax^-2 M J^-1 (square J); CalculateAllMeasures
#           gives the same values, and a singular joint stiffness matrix gives the matrix of singularWeight. The
#           result is the number of checks that pass plus the sum of the four measures.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.robotics import Robot, RobotLink, StdDH2HT
import exudyn.robotics.special as special
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

#anthropomorphic arm: [d, a, alpha] of the standard DH parameters, the joint angle theta is the joint coordinate
dhParameters = [[0.4, 0., 0.5*np.pi], [0., 0.5, 0.], [0., 0.4, 0.]]
masses = [2., 3., 1.5]
centersOfMass = [[0, -0.1, 0], [-0.25, 0, 0], [-0.2, 0, 0]]
inertia2 = np.diag([0.001, 0.02, 0.02])      #of link 2, about its center of mass in link coordinates
robot = Robot(gravity=[0, 0, -9.81])
for (i, (d, a, alpha)) in enumerate(dhParameters):
    robot.AddLink(RobotLink(mass=masses[i], COM=centersOfMass[i], inertia=inertia2 if i == 1 else np.zeros((3, 3)),
                            localHT=StdDH2HT([0, d, a, alpha])))

q = np.array([0.3, 0.5, -0.8])
jointStiffness = np.diag([1000., 2000., 500.])
maximumTorques = np.diag([100., 80., 40.])

def CentralDifferences(function, q, h=1e-6):
    """the Jacobian of function(q) by central differences"""
    columns = []
    for i in range(len(q)):
        dq = np.zeros(len(q))
        dq[i] = h
        columns += [(np.array(function(q + dq)) - np.array(function(q - dq)))/(2*h)]
    return np.array(columns).T

def ToolPosition(q):
    return robot.LinkHT(q)[-1].translation

def CenterOfMass(q, i):
    return robot.COMHT(robot.JointHT(q))[i].translation

J = CentralDifferences(ToolPosition, q)
(a2, a3) = (dhParameters[1][1], dhParameters[2][1])
determinant = a2*a3*cMath.sin(q[2])*(a2*cMath.cos(q[1]) + a3*cMath.cos(q[1] + q[2]))

#the mass matrix: the masses at the centers of mass, the inertia of link 2 rotating about the axes of joints 0 and 1
jointHT = robot.JointHT(q)
massMatrix = np.zeros((3, 3))
for i in range(3):
    Jcom = CentralDifferences(lambda qq: CenterOfMass(qq, i), q)
    massMatrix += masses[i]*Jcom.T @ Jcom
Jrotation = np.zeros((3, 3))
for j in range(2):
    Jrotation[:, j] = np.array(jointHT[j].rotation)[:, 2]  #the z-axis of the joint, global
A2 = np.array(robot.LinkHT(q)[1].rotation)
massMatrix += Jrotation.T @ (A2 @ inertia2 @ A2.T) @ Jrotation

cartesianStiffness = np.linalg.inv(J @ np.linalg.inv(jointStiffness) @ J.T)
Jinverse = np.linalg.inv(J)
Tinverse = np.linalg.inv(maximumTorques)
dynamicMatrix = Jinverse.T @ massMatrix.T @ Tinverse @ Tinverse @ massMatrix @ Jinverse

checks = []
mv = special.VelocityManipulability(robot, jointHT, 'trans')
mf = special.ForceManipulability(robot, jointHT, 'trans')
(mst, mstMatrix) = special.StiffnessManipulability(robot, jointStiffness, jointHT, 'trans')
MM = special.MassMatrix(robot, jointHT, special.JointJacobian(robot, jointHT, robot.LinkHT(q)))
(ma, maMatrix) = special.DynamicManipulability(robot, jointHT, MM, maximumTorques, 'trans')

checks += [abs(mv - abs(determinant)) < 1e-12, abs(mf - 1/abs(determinant)) < 1e-10]
checks += [np.max(np.abs(mstMatrix - cartesianStiffness)) < 1e-4*np.max(np.abs(cartesianStiffness)),
           abs(mst - min(np.linalg.eigvalsh(cartesianStiffness))) < 1e-6*mst]
checks += [np.max(np.abs(MM - massMatrix)) < 1e-8]
checks += [np.max(np.abs(maMatrix - dynamicMatrix)) < 1e-8*np.max(np.abs(dynamicMatrix)),
           abs(ma - min(np.linalg.eigvalsh(0.5*(dynamicMatrix + dynamicMatrix.T)))) < 1e-8*ma]
exu.Print('manipulability: velocity', mv, ', force', mf, ', stiffness', mst, ', dynamic', ma)

#CalculateAllMeasures: the same values
robotDictionary = {'jointStiffnessMatrix': jointStiffness, 'joinTorqueMaxMatrix': maximumTorques}
[mvAll, mfAll, mstAll, mstMatrixAll, maAll, maMatrixAll] = special.CalculateAllMeasures(robot, robotDictionary, q, 'trans', [1, 1, 1, 1])
checks += [abs(mvAll - mv) < 1e-14, abs(mfAll - mf) < 1e-12, abs(mstAll - mst) < 1e-9, abs(maAll - ma) < 1e-14]

#a singular joint stiffness: the Cartesian stiffness matrix of singularWeight
(mstSingular, mstMatrixSingular) = special.StiffnessManipulability(robot, np.zeros((3, 3)), jointHT, 'trans', singularWeight=1000)
checks += [np.max(np.abs(mstMatrixSingular - 1000*np.ones((3, 3)))) == 0]

u = sum(checks) + mv + mf + mst + ma
exu.Print('checks:', checks)
exu.Print('solution of roboticsManipulabilityTest=', u)
exu.sys['testResult'] = u
