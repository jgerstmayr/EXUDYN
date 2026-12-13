#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerSuperElementInterface on ObjectGenericODE2: a block of Tet10, clamped at x = 0 and loaded at its end
#           by a transverse force and an axial force, as one linear ObjectGenericODE2 (FEMmodel.
#           CreateLinearFEMObjectGenericODE2) and cut at L/2 into two, joined at the cut by ObjectJointInterface and by a
#           stiff ObjectConnectorInterfaceSpringDamper on interface markers with polynomial fields of degree 2. The
#           amplitudes of the marker are the weighted projections of the nodal displacements relative to the best-fit
#           rigid motion; the joined blocks bend and stretch as the one block.
#           The result is the sum of the end displacements of the joined blocks over those of the one block plus the
#           number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('interfaceGenericODE2Test: FAILED: ' + message)
        failed += 1

(L, h) = (1., 0.2)
material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
(forceZ, forceX) = (-20., 200.)  #the end loads, small displacements
fieldDegree = 2

def Block(x0, length, cells):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[length, h, h], divisions=[cells, 2, 2], elementType='Tet10', transformation=exu.HT(translation=[x0, -0.5*h, -0.5*h]))
    fem.ComputeMassAndStiffnessMatrices(material)
    return fem

def AddBlock(mbs, fem):
    [oBody, nodes] = fem.CreateLinearFEMObjectGenericODE2(mbs)
    return oBody

def Clamp(mbs, fem, oBody):
    """the nodes at x = 0 on stiff springs to the ground"""
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.CreateGround(), localPosition=[0,0,0]))
    for i in fem.GetNodesInPlane([0,0,0], [1,0,0]):
        mNode = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=[i], weightingFactors=[1]))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], offset=fem.GetNodePositionsAsArray()[i],
                                            stiffness=[1e4*material.youngsModulus*h]*3))

def LoadEnd(mbs, fem, oBody):
    nodes = fem.GetNodesInPlane([L,0,0], [1,0,0])
    mEnd = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=nodes,
                                                    weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(nodes)))
    mbs.AddLoad(LoadForceVector(markerNumber=mEnd, loadVector=[forceX, 0, forceZ]))
    return mEnd

def Interface(mbs, fem, oBody, x):
    nodes = fem.GetNodesInPlane([x,0,0], [1,0,0])
    interface = fem.GetInterface(nodes, fem.GetNodeWeightsFromSurfaceAreas(nodes), fieldDegree)
    marker = mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=oBody, meshNodeNumbers=interface['nodes'],
                                                       weightingFactors=interface['weights'], rotationMode=exu.MarkerRotationMode.BestFit,
                                                       interfaceFields=interface['fields'], interfaceFieldCoefficients=interface['coefficients'],
                                                       interfaceAxes=interface['axes'], interfaceLength=interface['length']))
    return (marker, interface)

def EndDisplacement(cut):
    """the displacement of the end of the block, one block or two joined by 'joint' or 'springDamper'"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if cut is None:
        fem = Block(0, L, 8)
        oBody = AddBlock(mbs, fem)
        Clamp(mbs, fem, oBody)
        mEnd = LoadEnd(mbs, fem, oBody)
        data = None
    else:
        (femA, femB) = (Block(0, L/2, 4), Block(L/2, L/2, 4))
        (oA, oB) = (AddBlock(mbs, femA), AddBlock(mbs, femB))
        Clamp(mbs, femA, oA)
        mEnd = LoadEnd(mbs, femB, oB)
        (mA, interfaceA) = Interface(mbs, femA, oA, L/2)
        (mB, interfaceB) = Interface(mbs, femB, oB, L/2)
        if cut == 'joint':
            mbs.AddObject(ObjectJointInterface(markerNumbers=[mA, mB]))
        else:
            k = 1e3*material.youngsModulus
            mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[mA, mB], normalStiffness=k, tangentialStiffness=k))
        data = (mbs, femA, mA, interfaceA)
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(settings)
    displacement = mbs.GetMarkerOutput(mEnd, exu.OutputVariableType.Position) - np.array([L, 0, 0])
    return (displacement, data)

(uOne, _) = EndDisplacement(None)
(uJoint, (mbs, femA, mA, interfaceA)) = EndDisplacement('joint')
(uSpringDamper, _) = EndDisplacement('springDamper')
exu.Print('end displacement: one block', uOne, ', joint', uJoint, ', spring-damper', uSpringDamper)

#the joined blocks as the one block; the cut changes the discretization of the stiffness only weakly
for (u, name) in [(uJoint, 'joint'), (uSpringDamper, 'spring-damper')]:
    Check(abs(u[2]/uOne[2] - 1) < 0.02, name + ': the bending deflection differs from the one block by ' + str(u[2]/uOne[2] - 1))
    Check(abs(u[0]/uOne[0] - 1) < 0.02, name + ': the elongation differs from the one block by ' + str(u[0]/uOne[0] - 1))
Check(np.max(np.abs(uJoint - uSpringDamper)) < 1e-3*np.max(np.abs(uOne)), 'the joint and the stiff layer differ')

#the amplitudes of the marker are the weighted projections of the nodal displacements relative to the best-fit rigid
#motion of the interface, R^T (x_i - x_mean) - (X_i - X_mean), with the rotation R of the marker; the second-order part
#of the rotation of the cut, about phi^2 r, is of the size of the amplitudes, so a projection of the displacements alone differs
amplitudes = np.array(mbs.GetMarkerOutput(mA, exu.OutputVariableType.Coordinates))
nodes = interfaceA['nodes']
nodeNumbersA = mbs.GetObject(mbs.GetMarker(mA)['bodyNumber'])['nodeNumbers'] #the nodes of the ObjectGenericODE2 of block A
w = np.array(interfaceA['weights'])
reference = femA.GetNodePositionsAsArray()[nodes]
current = np.array([mbs.GetNodeOutput(nodeNumbersA[n], exu.OutputVariableType.Position) for n in nodes])
R = np.array(mbs.GetMarkerOutput(mA, exu.OutputVariableType.RotationMatrix)).reshape(3,3)
relative = (current - w @ current) @ R - (reference - w @ reference) #row i: R^T (x_i - x_mean) - (X_i - X_mean)
projection = interfaceA['fields'].T @ (np.repeat(w, 3)*relative.flatten())
exu.Print('the amplitudes of the cut', amplitudes, ', the projection of the displacements', projection)
Check(np.max(np.abs(amplitudes)) > 1e-3*np.max(np.abs(uOne)), 'the fields are not loaded')
Check(np.max(np.abs(amplitudes - projection)) < 1e-10*np.max(np.abs(amplitudes)), 'the amplitudes are not the projection')

#on ObjectGenericODE2, rotationMode BestFit is required, as the body has no frame
SC = exu.SystemContainer()
mbs2 = SC.AddSystem()
try:
    oBody = AddBlock(mbs2, femA)
    mbs2.AddMarker(MarkerSuperElementInterface(bodyNumber=oBody, meshNodeNumbers=nodes, weightingFactors=interfaceA['weights'],
                                               interfaceFields=interfaceA['fields'])) #the default rotationMode Alternative
    mbs2.Assemble()
    Check(False, 'rotationMode Alternative on ObjectGenericODE2 was accepted')
except exu.ModelError:
    pass

u = uJoint[2]/uOne[2] + uSpringDamper[2]/uOne[2] + uJoint[0]/uOne[0] + failed
exu.Print('solution of interfaceGenericODE2Test=', u)
exu.sys['testResult'] = u
