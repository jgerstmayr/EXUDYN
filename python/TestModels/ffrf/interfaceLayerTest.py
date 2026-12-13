#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectConnectorInterfaceSpringDamper as a layer integrated over the interface: two rigid bodies joined by a
#           layer at four points of a square, statically against the resultant formulas (axial, shear, torsion,
#           bending); a bilinear layer by the tractionUserFunction - soft in tension, so that the gap side gives way -
#           against its closed-form solution under a preload and a moment; a reduced block joined to the ground at its
#           interface, the default points (the nodes) against the same points given and against InterfaceQuadrature on
#           the rectangle of the section, and the coefficients of the
#           fields of GetInterface against the fields at the nodes. The result is the sum of the ratios to the
#           formulas plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection, InterfaceQuadrature
from exudyn.materials import RectangularSection
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('interfaceLayerTest: FAILED: ' + message)
        failed += 1

(kn, kt, h) = (1e8, 4e7, 0.1)          #the stiffnesses of the whole layer, the half side of the square of points
points = [[-h, -h], [h, -h], [h, h], [-h, h]]
A = RotationMatrixY(0.5*pi)            #the axes of the markers: e1 = -z, e2 = y, the normal x

#two rigid bodies, body 0 on the ground, body 1 loaded at its marker by a force and a torque, both in the frame of the
#markers (e1, e2, n); the static relative displacement and rotation in that frame
def RigidPair(force, torque, tractionUserFunction=0):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    b0 = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2, 0.2, 0.2]), referencePosition=[0, 0, 0])
    b1 = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2, 0.2, 0.2]), referencePosition=[0.2, 0, 0])
    mbs.CreateGenericJoint(itemNumbers=[mbs.CreateGround(), b0], position=[0, 0, 0])
    m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b0, localHT=exu.HT(rotation=A, translation=[0.1, 0, 0])))
    m1 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=b1, localHT=exu.HT(rotation=A, translation=[-0.1, 0, 0])))
    oLayer = mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[m0, m1], normalStiffness=kn, tangentialStiffness=kt,
                           integrationPoints=points, integrationWeights=[0.25]*4, tractionUserFunction=tractionUserFunction))
    mbs.AddLoad(LoadForceVector(markerNumber=m1, loadVector=A @ np.array(force)))
    mbs.AddLoad(LoadTorqueVector(markerNumber=m1, loadVector=A @ np.array(torque)))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.numberOfLoadSteps = 10
    mbs.SolveStatic(settings)
    return (mbs.GetObjectOutput(oLayer, exu.OutputVariableType.DisplacementLocal), mbs.GetObjectOutput(oLayer, exu.OutputVariableType.Rotation),
            mbs.GetObjectOutput(oLayer, exu.OutputVariableType.ForceLocal))

#the resultants of the four points of weight 1/4: axial kn, shear kt, torsion kt 2 h^2, bending kn h^2
ratios = []
(F, M) = (100., 1.)
for (name, force, torque, component, formula) in [('axial', [0, 0, F], [0, 0, 0], 'd2', F/kn), ('shear', [F, 0, 0], [0, 0, 0], 'd0', F/kt),
                                                  ('torsion', [0, 0, 0], [0, 0, M], 'r2', M/(kt*2*h**2)), ('bending', [0, 0, 0], [M, 0, 0], 'r0', M/(kn*h**2))]:
    (d, r, f) = RigidPair(force, torque)
    value = (d if component[0] == 'd' else r)[int(component[1])]
    ratios.append(value/formula)
    exu.Print('%-8s %.10e, formula %.10e, the force of the layer %s' % (name, value, formula, f))
    Check(abs(value/formula - 1) < 1e-6, 'the ' + name + ' stiffness of the layer')
    Check(cMath.norm(np.array(f) - force) < 1e-6*F, 'the resultant force of the layer against the load, ' + name)

#a bilinear layer, a tenth of the stiffness in tension, under a preload P and a moment M about e1: the row at v = +h
#opens (delta+ > 0), the row at v = -h stays closed; with the rows of the weights 1/2,
#A = 0.1 kn delta+ = M/h - P, B = kn delta- = -P - M/h, the rotation (delta+ - delta-)/(2 h)
def Bilinear(mbs, t, itemNumber, pointIndex, u, v, displacement, velocity):
    factor = 0.1 if displacement[2] > 0 else 1.
    return [kt*displacement[0], kt*displacement[1], factor*kn*displacement[2]]
(P, M) = (1e3, 2*1e3*h)
(_, r, _) = RigidPair([0, 0, -P], [M, 0, 0], tractionUserFunction=Bilinear)
(deltaPlus, deltaMinus) = ((M/h - P)/(0.1*kn), -(P + M/h)/kn)
rotationFormula = (deltaPlus - deltaMinus)/(2*h)
exu.Print('bilinear: the rotation %.10e, formula %.10e, linear %.10e' % (r[0], rotationFormula, M/(kn*h**2)))
ratios.append(r[0]/rotationFormula)
Check(abs(r[0]/rotationFormula - 1) < 1e-3, 'the rotation of the bilinear layer') #small rotation: the formula is linear in it

#a reduced block, its interface at x = 0 joined to the ground by the layer: the nodes as points by default, the same
#points given, and the points of InterfaceQuadrature on the rectangle of the section; the coefficients of the fields
#against the fields at the nodes
def Block(points):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.2, 0.1], divisions=[4, 2, 1])
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3))
    ends = [fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
    fem.ComputeHurtyCraigBamptonModes(ends, 2, computationMode=HCBstaticModeSelection.FlexibleIE, interfaceFields=['stretch', 'shear'])
    body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)
    interface = fem.GetInterface(ends[0], fem.GetNodeWeightsFromSurfaceAreas(ends[0]), ['stretch', 'shear'])
    mInterface = mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=interface['nodes'],
                               weightingFactors=interface['weights'], interfaceFields=interface['fields'],
                               interfaceFieldCoefficients=interface['coefficients'], interfaceAxes=interface['axes'],
                               interfaceLength=interface['length']))
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localHT=exu.HT(translation=interface['center'])))
    pointData = {}
    if points == 'given':
        pointData = {'integrationPoints': interface['uv'], 'integrationWeights': interface['weights']}
    elif points == 'section': #e1 of the interface along y, the longer side
        pointData = InterfaceQuadrature(RectangularSection(0.2, 0.1), interface, order=2, subdivisions=2)
    mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[mGround, mInterface], normalStiffness=1e7, tangentialStiffness=1e7, **pointData))
    tip = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    mTip = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=tip,
                                                 weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(tip)))
    mbs.AddLoad(LoadForceVector(markerNumber=mTip, loadVector=[10, 0, 2]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    mbs.SolveStatic(settings)
    if not testIsActive and points == 'nodes':
        SC.visualizationSettings.bodies.deformationScaleFactor = 20
        mbs.SolutionViewer()
    #the polynomials at the nodes of the plane interface are the fields
    (u, v) = (interface['uv'][:, 0], interface['uv'][:, 1])
    degree = 2
    monomials = np.column_stack([u**a*v**(e - a) for e in range(degree + 1) for a in range(e, -1, -1)])
    k = interface['fields'].shape[1]
    fieldsFromCoefficients = (monomials @ interface['coefficients'].T).reshape(len(u), k, 3).transpose(0, 2, 1).reshape(3*len(u), k)
    return (np.array(mbs.GetMarkerOutput(mTip, exu.OutputVariableType.Position)),
            np.max(np.abs(fieldsFromCoefficients - interface['fields'])))

(tipNodes, fitError) = Block('nodes')
(tipGiven, _) = Block('given')
(tipSection, _) = Block('section')
exu.Print('block: the tip at the nodes', tipNodes, ', with the points given', tipGiven, ', on the section', tipSection, ', the fit of the fields', fitError)
#the nodes of the 3 x 2 grid of the face all lie at z = +-h/2: their weights have three times the second moment of the
#rectangle about y, so the layer on the section bends more under the transverse tip load
Check(tipSection[2] - 0.05 > tipNodes[2] - 0.05, 'the layer on the section softer in bending than on the nodes')
quadrature = InterfaceQuadrature(RectangularSection(0.2, 0.1), {'length': 1.}, order=2, subdivisions=2)
(s, w) = (quadrature['integrationPoints'], quadrature['integrationWeights'])
Check(abs(sum(w) - 1) < 1e-14 and abs(sum(w*s[:, 0]**2) - 0.2**2/12) < 1e-14 and abs(sum(w*s[:, 1]**2) - 0.1**2/12) < 1e-14,
      'the weights of the rectangle: the sum 1, the second moments over the area')
Check(cMath.norm(tipNodes - tipGiven) < 1e-12, 'the nodes as default points')
Check(fitError < 1e-12, 'the coefficients reproduce the fields of the plane interface')
Check(tipNodes[0] > 1 + 1e-6, 'the block is stretched by the tip load')

exu.Print('failed checks:', failed)
u = sum(ratios) + tipNodes[0] + 100*(tipSection[2] - 0.05) + failed
exu.Print('solution of interfaceLayerTest=', u)
exu.sys['testResult'] = u
