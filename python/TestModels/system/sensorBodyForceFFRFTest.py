#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The forces on an FFRF body and on a superelement by SensorBody: Force and Torque of the reference frame, and
#           ForceCoordinates, the generalized forces on all coordinates of the body, selected by forceSources
#           (1 connectors, 2 constraints, 4 loads, 8 GeneralContact):
#           (a) a reduced (CMS) flexible beam, ObjectFFRFreducedOrder, clamped at its left face under gravity, at rest by
#               the static solver: the force of the clamp the weight, all forces and torques 0, the torque of gravity the
#               weight at the center of mass;
#           (b) the beam free, a force on its tip node: Force the load, Torque its moment about the reference point, the
#               modal part of ForceCoordinates the mode shapes of the node times the load;
#           (c) a linear solid block, ObjectGenericODE2, a force on one mesh node: ForceCoordinates the load on the three
#               coordinates of the node and 0 elsewhere;
#           (d) a mass point on a node of the block: refused.
#           The result is the number of passed checks plus the force of the clamp of (a).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-02
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
OVT = exu.OutputVariableType
(g, L, a, nModes) = (9.81, 1., 0.1, 4)

#the beam of length L along x, cross section 2a x 2a, the midpoint of its left face at the origin
fem = FEMmodel()
fem.LoadFromFile(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'netgenTestMesh'), mode='NPZ')
nodesLeft = fem.GetNodesInPlane([0, 0, 0], [-1, 0, 0])
weightsLeft = fem.GetNodeWeightsFromSurfaceAreas(nodesLeft)
nTip = fem.GetNodeAtPoint([L, -a, -a])
#the dense solver, as the sparse one starts from a random vector
fem.ComputeHurtyCraigBamptonModes(interfaces=[fem.GetInterface(nodesLeft, weightsLeft)], nEigenModes=nModes, useSparseSolver=False, computationMode=HCBstaticModeSelection.RBE2)

def Beam(mbs, gravity):
    cms = ObjectFFRFreducedOrderInterface(fem)
    oBeam = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0], gravity=gravity, color=[0.1, 0.9, 0.1, 1.])['oFFRFreducedOrder']
    return (cms, oBeam)

#(a) the beam clamped at its left face, at rest under gravity
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(cms, oBeam) = Beam(mbs, [0, -g, 0])
m = cms.totalMass
mLeft = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBeam, meshNodeNumbers=np.array(nodesLeft), weightingFactors=weightsLeft))
mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround())), mLeft], constrainedAxes=[1]*6))
sensors = {name: mbs.AddSensor(SensorBody(bodyNumber=oBeam, outputVariableType=ovt, forceSources=sources)) for (name, ovt, sources) in
           [('Fclamp', OVT.Force, 2), ('Fgravity', OVT.Force, 4), ('F', OVT.Force, 15), ('T', OVT.Torque, 15), ('Tgravity', OVT.Torque, 4),
            ('FL', OVT.ForceLocal, 2)]}
mbs.Assemble()
staticSettings = exu.SimulationSettings()
staticSettings.solution.file.write = False
staticSettings.staticSolver.newton.relativeTolerance = 1e-12
staticSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveStatic(staticSettings)
if not testIsActive: mbs.SolutionViewer() #the beam bent by gravity
S = {name: mbs.GetSensorValues(s) for (name, s) in sensors.items()}
exu.Print('(a) the clamped beam: the clamp', S['Fclamp'], ', gravity', S['Fgravity'], ', all', S['F'], S['T'], ', torque of gravity', S['Tgravity'])
weight = np.array([0, m*g, 0])
checks += [cMath.norm(S['Fclamp'] - weight) < 1e-8*m*g, cMath.norm(S['Fgravity'] + weight) < 1e-10*m*g, cMath.norm(S['F']) < 1e-8*m*g,
           cMath.norm(S['T']) < 1e-8*m*g*L, cMath.norm(S['Tgravity'] - np.cross(cms.chiU, -weight)) < 1e-2*m*g*L,
           cMath.norm(S['FL'] - S['Fclamp']) < 1e-4*m*g] #the reference frame rotates only by the small deformation
forceClamp = S['Fclamp'][1]

#(b) the beam free, a force on its tip node, at the start of the motion
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(cms, oBeam) = Beam(mbs, [0, 0, 0])
f = np.array([1., 2., 3.])
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBeam, meshNodeNumbers=[nTip], weightingFactors=[1])),
                            loadVector=list(f)))
sForce = mbs.AddSensor(SensorBody(bodyNumber=oBeam, outputVariableType=OVT.Force))
sTorque = mbs.AddSensor(SensorBody(bodyNumber=oBeam, outputVariableType=OVT.Torque))
sCoordinates = mbs.AddSensor(SensorBody(bodyNumber=oBeam, outputVariableType=OVT.ForceCoordinates))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.timeIntegration.endTime = 1e-6
settings.timeIntegration.numberOfSteps = 1
settings.timeIntegration.verboseMode = 0
settings.solution.file.write = False
mbs.SolveDynamic(settings)
(force, torque, Q) = (mbs.GetSensorValues(sForce), mbs.GetSensorValues(sTorque), mbs.GetSensorValues(sCoordinates))
xTip = fem.GetNodePositionsAsArray()[nTip]
modal = cms.modeBasis[3*nTip:3*nTip + 3, :].T @ f
exu.Print('(b) the free beam: Force', force, ', Torque', torque, 'against', np.cross(xTip, f), ', modal forces', Q[-nModes:], 'against', modal)
checks += [cMath.norm(force - f) < 1e-8, cMath.norm(torque - np.cross(xTip, f)) < 1e-6, cMath.norm(Q[-nModes:] - modal) < 1e-6*cMath.norm(modal),
           len(Q) == mbs.GetNodeOutput(mbs.GetObject(oBeam)['nodeNumbers'][0], OVT.Coordinates).size + nModes]

#(c) a linear solid block, a force on one mesh node
SC = exu.SystemContainer()
mbs = SC.AddSystem()
femBlock = FEMmodel()
femBlock.CreateBlockMesh(size=[0.4, 0.1, 0.1], divisions=[4, 1, 1])
femBlock.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e9, poissonsRatio=0.3))
[oBlock, nodes] = femBlock.CreateLinearFEMObjectGenericODE2(mbs)
k = 5
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBlock, meshNodeNumbers=[k], weightingFactors=[1])),
                            loadVector=list(f)))
sCoordinates = mbs.AddSensor(SensorBody(bodyNumber=oBlock, outputVariableType=OVT.ForceCoordinates))
mbs.Assemble()
mbs.SolveDynamic(settings)
Q = mbs.GetSensorValues(sCoordinates)
expected = np.zeros(len(Q))
expected[3*k:3*k + 3] = f
exu.Print('(c) the block: the generalized forces at node', k, Q[3*k:3*k + 3], ', elsewhere', cMath.norm(Q - expected))
checks += [cMath.norm(Q - expected) < 1e-12]

#(d) a mass point on a node of the block: the forces on the block cannot be separated, refused
mbs.AddObject(MassPoint(nodeNumber=nodes[0], mass=1))
try:
    mbs.Assemble()
    checks += [False]
except exu.ExudynError as error:
    exu.Print('(d) refused:', str(error).split('\n')[0][:150])
    checks += ['cannot be separated' in str(error)]

u = sum(checks) + forceClamp
exu.Print('checks:', checks)
exu.Print('solution of sensorBodyForceFFRFTest=', u)
exu.sys['testResult'] = u
