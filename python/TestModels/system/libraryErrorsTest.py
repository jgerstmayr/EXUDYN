#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The errors and warnings of the Python library: functions raise a ValueError where the result would be
#           wrong (SetSolutionState with a row out of range, RigidBodyInertia.Rotated with the center of mass not at
#           the origin, FEMmodel.AddNodeMass with several node types, ComputeHurtyCraigBamptonModes with interfaces
#           whose weights do not fit their nodes, Robot.Jacobian with more transformations
#           than links) and warn through exudyn.diagnostics otherwise; RigidBodyInertia warns once about the
#           triangle inequality, graphics.SolidOfRevolution draws for nTiles < 2, Generatrix2Polynomial warns for a
#           roll that is not convex and not for the mecanum roll.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel
from exudyn.robotics import Robot, RobotLink
from exudyn.robotics.mobile import Generatrix2Polynomial, GeneratrixRoll
import numpy as np

diag = exu.diagnostics
warnings = diag.warnings
printToConsole = exu.config.printToConsole
exu.config.printToConsole = False #the warnings of this test are expected

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('libraryErrorsTest: FAILED:', text)

def Raises(function, text):
    try:
        function()
        Check(False, text + ' did not raise')
    except ValueError:
        pass

def Count(event):
    return warnings.counts.get(event, 0)

diag.Reset()

#RigidBodyInertia: one warning per inertia violating the triangle inequality
RigidBodyInertia(mass=1, inertiaTensor=np.diag([1, 1, 3]))
Check(Count('rigidBody.inertiaTriangleInequality') == 1, 'the triangle inequality warned once: ' + str(warnings.counts))

#RigidBodyInertia.Rotated with the center of mass not at the origin
inertia = InertiaCuboid(density=1000, sideLengths=[1, 0.1, 0.1]).Translated([0.5, 0, 0])
Raises(lambda: inertia.Rotated(np.eye(3)), 'RigidBodyInertia.Rotated with com != 0')

#SetSolutionState with a row out of range
Raises(lambda: SetSolutionState(None, {'nRows': 2}, 5), 'SetSolutionState with a row out of range')

#FEMmodel.AddNodeMass with several node types
fem = FEMmodel()
fem.nodes = {'Position': np.zeros((2, 3)), 'RigidBodyRxyz': np.zeros((1, 6))}
Raises(lambda: fem.AddNodeMass(0, 1.), 'FEMmodel.AddNodeMass with two node types')

#ComputeHurtyCraigBamptonModes: interfaces whose weights do not fit their nodes, or without nodes
import scipy.sparse
fem = FEMmodel()
fem.nodes = {'Position': np.zeros((2, 3))}
fem.massMatrix = scipy.sparse.eye(6, format='csr')
fem.stiffnessMatrix = scipy.sparse.eye(6, format='csr')
Raises(lambda: fem.ComputeHurtyCraigBamptonModes(interfaces=[{'nodes': [0], 'weights': [1., 0.5]}, [1]], nEigenModes=1),
       'ComputeHurtyCraigBamptonModes with two weights for one node')
Raises(lambda: fem.ComputeHurtyCraigBamptonModes(interfaces=[{'weights': [1.]}, [1]], nEigenModes=1),
       'ComputeHurtyCraigBamptonModes with an interface without nodes')

#Robot.Jacobian with more transformations than links
robot = Robot()
robot.AddLink(RobotLink(mass=1, COM=[0.1, 0, 0], inertia=np.eye(3)*0.01, localHT=HTtranslate([0.2, 0, 0])))
Raises(lambda: robot.Jacobian([HT0(), HT0()]), 'Robot.Jacobian with 2 transformations for 1 link')

#SolidOfRevolution: nTiles < 2 is set to 2, at least two curved elements around
contour = [[0, 0], [0, 0.1], [1, 0.1], [1, 0]]
nTriangles = []
for nTiles in [1, 2]:
    data = graphics.SolidOfRevolution(pAxis=[0, 0, 0], vAxis=[1, 0, 0], contour=contour, nTiles=nTiles)
    nTriangles += [len(data['triangles6'])//6]
Check(Count('graphics.nTilesTooSmall') == 1, 'nTiles=1 warned, nTiles=2 not: ' + str(warnings.counts))
Check(nTriangles[0] == nTriangles[1] and nTriangles[0] > 0, 'triangles drawn for nTiles 1 and 2: ' + str(nTriangles))

#Generatrix2Polynomial: the mecanum roll is convex; a roll thinner in the middle is not
r = 0.1
param = {'r': r, 'lRoll': 0.05, 'nRolls': 8, 'delta': np.pi/4, 'rRoll': 0.25*r}
param['dRoll'] = param['r'] - param['rRoll']
Generatrix2Polynomial(param, GeneratrixRoll, tol=1e-8)
Check(Count('robotics.polynomialFitInaccurate') + Count('robotics.rollNotConvex') == 0, 'the mecanum roll is convex: ' + str(warnings.counts))
def GeneratrixConcave(u, param):
    x = u*param['lRoll']
    return x, 0.02 + x**2
Generatrix2Polynomial(param, GeneratrixConcave, tol=1e-8)
Check(Count('robotics.rollNotConvex') == 1, 'a roll thinner in the middle warns: ' + str(warnings.counts))

nWarnings = warnings.numberOfEvents
diag.Reset()
exu.config.printToConsole = printToConsole

exu.Print('libraryErrorsTest: errors', errors, ', warnings', nWarnings)
exu.sys['testResult'] = errors + nWarnings
