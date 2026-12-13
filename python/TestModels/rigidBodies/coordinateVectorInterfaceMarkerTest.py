#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectConnectorCoordinateVector on a marker whose Jacobian is not the identity: a reduced block (FlexibleIE
#           modes with the stretch and shear fields) is held at its interface by a layer, and a coordinate vector
#           constraint keeps the field amplitudes of the MarkerSuperElementInterface at zero, under a tip load. The
#           amplitudes are the values of the marker, its Jacobian maps them to the modal coordinates of the body. The
#           constraint is given by the scaling matrix, by a constraintUserFunction with a jacobianUserFunction, and by
#           a constraintUserFunction alone (central differences): the derivatives by the amplitudes are multiplied by
#           the Jacobian of the marker (#3815), so the three agree. The result is the tip position plus the number
#           of failed checks.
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
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('coordinateVectorInterfaceMarkerTest: FAILED: ' + message)
        failed += 1

fields = ['stretch', 'shear']

def Block(variant, show=False):
    """the block clamped by the layer at x = 0, the field amplitudes of its interface constrained to zero by the
    variant 'matrix', 'jacobian' or 'differences'; returns the tip position and the amplitudes"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.2, 0.1], divisions=[4, 2, 1])
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3))
    ends = [fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
    fem.ComputeHurtyCraigBamptonModes(ends, 2, computationMode=HCBstaticModeSelection.FlexibleIE, interfaceFields=fields)
    oBody = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)['oFFRFreducedOrder']
    interface = fem.GetInterface(ends[0], fem.GetNodeWeightsFromSurfaceAreas(ends[0]), fields)
    mInterface = mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=oBody, meshNodeNumbers=interface['nodes'],
                               weightingFactors=interface['weights'], interfaceFields=interface['fields'],
                               interfaceFieldCoefficients=interface['coefficients'], interfaceAxes=interface['axes'],
                               interfaceLength=interface['length']))
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localHT=exu.HT(translation=interface['center'])))
    mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[mGround, mInterface], normalStiffness=1e7, tangentialStiffness=1e7))

    nFields = interface['fields'].shape[1]
    mGroundCoordinates = mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=mbs.AddNode(NodePointGround())))
    if variant == 'matrix': #c = 0 - X0 q_m0
        mbs.AddObject(ObjectConnectorCoordinateVector(markerNumbers=[mInterface, mGroundCoordinates], scalingMarker0=np.eye(nFields)))
    else:
        def UFconstraint(mbs, t, itemNumber, q, q_t, velocityLevel):
            return -np.array(q_t if velocityLevel else q)
        def UFjacobian(mbs, t, itemNumber, q, q_t, velocityLevel):
            return -np.eye(nFields) #by the amplitudes, the values of the marker
        mbs.AddObject(ObjectConnectorCoordinateVector(markerNumbers=[mInterface, mGroundCoordinates], scalingMarker0=np.zeros((nFields, 1)),
                      constraintUserFunction=UFconstraint, jacobianUserFunction=UFjacobian if variant == 'jacobian' else 0))

    tip = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    mTip = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=tip, weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(tip)))
    mbs.AddLoad(LoadForceVector(markerNumber=mTip, loadVector=[10, 0, 2]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    mbs.SolveStatic(settings)
    if not testIsActive and show:
        SC.visualizationSettings.bodies.deformationScaleFactor = 20
        mbs.SolutionViewer()
    return (np.array(mbs.GetMarkerOutput(mTip, exu.OutputVariableType.Position)),
            np.array(mbs.GetMarkerOutput(mInterface, exu.OutputVariableType.Coordinates)))

(tipMatrix, amplitudesMatrix) = Block('matrix', show=True)
(tipJacobian, amplitudesJacobian) = Block('jacobian')
(tipDifferences, amplitudesDifferences) = Block('differences')
exu.Print('the tip with the scaling matrix', tipMatrix, ', with the jacobianUserFunction', tipJacobian,
          ', by differences', tipDifferences, ', the amplitudes', amplitudesMatrix, amplitudesJacobian, amplitudesDifferences)
Check(cMath.norm(tipJacobian - tipMatrix) < 1e-12, 'the jacobianUserFunction against the scaling matrix')
Check(cMath.norm(tipDifferences - tipMatrix) < 1e-10, 'the central differences against the scaling matrix')
Check(max(np.abs(amplitudesMatrix).max(), np.abs(amplitudesJacobian).max(), np.abs(amplitudesDifferences).max()) < 1e-12,
      'the amplitudes held at zero')
Check(tipMatrix[0] > 1 + 1e-6, 'the block is stretched by the tip load')

exu.Print('failed checks:', failed)
u = sum(tipMatrix) + failed
exu.Print('solution of coordinateVectorInterfaceMarkerTest=', u)
exu.sys['testResult'] = u
