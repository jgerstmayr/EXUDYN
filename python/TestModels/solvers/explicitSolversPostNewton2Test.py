#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Items with a PostNewton step under the explicit solvers, continuing explicitSolversPostNewtonTest.py: after
#           each explicit step the post-Newton step updates the contact states, repeats the step when the error is above
#           discontinuous.iterationTolerance, and with DOPRI5 reduces the step to the recommended one. Each model is
#           taken from a test model of the implicit solver and compared with it at a small step:
#           (a) ObjectContactConvexRoll, a spinning roll dropped onto the ground (ConvexContactTest.py);
#           (b) ObjectContactFrictionCircleCable2D, a roll with a torque on a clamped cable (ANCFcontactFrictionTest.py,
#               without the axial damping, whose stability limit is far below any useful explicit step);
#           (c) a sliding joint, an algebraic constraint, is refused;
#           (d) the history of the solids, J2 plasticity and Maxwell viscoelasticity, in a cube of TET4 pulled by
#               prescribed coordinates (solidFEMPlasticityTest.py, solidViscoelasticMaxwellTest.py): the history and the
#               reaction force of the eliminated constraints;
#           (e) the rotation counter of MarkerBodiesRelativeRotationCoordinate on a body spinning against a torsional
#               spring over more than a turn, against the exact angle.
#           Run alone, it shows model (a) of the DOPRI5 run in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('explicitSolversPostNewton2Test: FAILED:', text)

implicit = exu.DynamicSolverType.GeneralizedAlpha
RK44 = exu.DynamicSolverType.RK44
DOPRI5 = exu.DynamicSolverType.DOPRI5

def Solve(mbs, solverType, endTime, numberOfSteps, show=False, **implicitSettings):
    s = exu.SimulationSettings()
    s.timeIntegration.endTime = endTime
    s.timeIntegration.numberOfSteps = numberOfSteps
    s.timeIntegration.verboseMode = 0
    s.timeIntegration.newton.useModifiedNewton = False
    s.timeIntegration.automaticStepSize = True #DOPRI5 only
    for (key, value) in implicitSettings.items():
        setattr(s.timeIntegration.generalizedAlpha, key, value)
    s.solution.file.write = False
    s.solution.storeInternal = show #for the SolutionViewer
    s.solution.file.writePeriod = 0.001
    mbs.SolveDynamic(s, solverType=solverType)

#(a) ObjectContactConvexRoll
def ConvexRoll(solverType, numberOfSteps, show=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=0.5)])
    poly = [-3.6, 0, 1.65e-02] #the hull of the roll
    length = 0.1
    x = np.linspace(-length/2, length/2, 51)
    contour = [[-length/2, 0]] + [[xi, np.polyval(poly, xi)] for xi in x] + [[length/2, 0]]
    rotation = RotationMatrixY(np.pi/16)
    roll = mbs.CreateRigidBody(inertia=InertiaCylinder(density=7800, length=length, outerRadius=3e-3, axis=0),
                               referencePosition=[0, 0, poly[-1]*1.2], referenceRotationMatrix=rotation,
                               initialAngularVelocity=rotation @ np.array([-1000, 0, 0]), gravity=[0, 0, -9.81],
                               graphicsDataList=[graphics.SolidOfRevolution([0, 0, 0], [1, 0, 0], contour, graphics.color.lightred,
                                                                            alternatingColor=graphics.color.blue, nTiles=32)])
    nRoll = mbs.GetObject(roll)['nodeNumber']
    mbs.AddObject(ObjectContactConvexRoll(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                                         mbs.AddMarker(MarkerNodeRigid(nodeNumber=nRoll))],
                  nodeNumber=mbs.AddNode(NodeGenericData(initialCoordinates=[0, 0, 0], numberOfDataCoordinates=3)),
                  contactStiffness=1e3, contactDamping=1, dynamicFriction=0.9, staticFrictionOffset=0, viscousFriction=0,
                  exponentialDecayStatic=1e-3, frictionProportionalZone=1e-4, rollLength=length, coefficientsHull=poly))
    mbs.Assemble()
    Solve(mbs, solverType, 0.05, numberOfSteps, show=show, spectralRadius=0.7)
    if show:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    return mbs.GetNodeOutput(nRoll, exu.OutputVariableType.Displacement)[0:2] #the position on the ground

xImplicit = ConvexRoll(implicit, 10000)
for (solverType, n) in [(RK44, 10000), (DOPRI5, 100)]:
    x = ConvexRoll(solverType, n, show=(solverType == DOPRI5 and not testIsActive))
    Check(cMath.norm(x - xImplicit) < 1e-3*cMath.norm(xImplicit), '(a) ' + str(solverType) + ': ' + str(x) + ' against ' + str(xImplicit))
exu.Print('(a) ConvexRoll: implicit', xImplicit, ', DOPRI5', x)

#(b) ObjectContactFrictionCircleCable2D
def CableRoll(solverType, numberOfSteps):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround()
    L, nElements = 2., 8
    EA, EI, rhoA = 2.07e11*1e-4*0.1, 2.07e11*1e-8/12, 7800*1e-4
    lElem = L/nElements
    nodes = [mbs.AddNode(Point2DS1(referenceCoordinates=[i*lElem, 0, 1, 0])) for i in range(nElements + 1)]
    cables = [mbs.AddObject(Cable2D(length=lElem, massPerLength=rhoA, bendingStiffness=EI, axialStiffness=EA,
                                    nodeNumbers=[nodes[i], nodes[i + 1]])) for i in range(nElements)]
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for coordinate in [0, 1, 3]:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=coordinate))]))
    for (i, node) in enumerate(nodes):
        weight = 0.5 if i in [0, nElements] else 1
        mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=[0, -40*rhoA*weight*lElem, 0]))
    #the roll below the cable, held by springs, driven by a torque
    nRoll = mbs.AddNode(Rigid2D(referenceCoordinates=[0.75*L, -0.5, 0]))
    roll = mbs.AddObject(RigidBody2D(nodeNumber=nRoll, mass=1, inertia=0.001))
    mRoll = mbs.AddMarker(MarkerBodyRigid(bodyNumber=roll))
    mbs.AddLoad(Torque(markerNumber=mRoll, loadVector=[0, 0, -0.1]))
    for coordinate in range(2):
        mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nRoll, coordinate=coordinate))],
                                             stiffness=100, damping=5))
    nSegments = 8
    for cable in cables:
        mbs.AddObject(ObjectContactFrictionCircleCable2D(markerNumbers=[mRoll, mbs.AddMarker(MarkerBodyCable2DShape(bodyNumber=cable, numberOfSegments=nSegments))],
                      nodeNumber=mbs.AddNode(NodeGenericData(initialCoordinates=[0.1]*nSegments + [0]*(2*nSegments), numberOfDataCoordinates=3*nSegments)),
                      numberOfContactSegments=nSegments, contactStiffness=1e3, contactDamping=40, frictionVelocityPenalty=10,
                      frictionCoefficient=2, useSegmentNormals=False, circleRadius=0.3))
    mbs.Assemble()
    Solve(mbs, solverType, 0.15, numberOfSteps, spectralRadius=1.)
    return mbs.GetNodeOutput(nRoll, exu.OutputVariableType.Coordinates) #x, y, angle of the roll

qImplicit = CableRoll(implicit, 3000)
for (solverType, n) in [(RK44, 9000), (DOPRI5, 300)]:
    q = CableRoll(solverType, n)
    Check(cMath.norm(q - qImplicit) < 1e-3*cMath.norm(qImplicit), '(b) ' + str(solverType) + ': ' + str(q) + ' against ' + str(qImplicit))
exu.Print('(b) FrictionCircleCable2D: implicit', qImplicit, ', DOPRI5', q)

#(c) a sliding joint is an algebraic constraint, which the explicit solvers cannot eliminate
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nodes = [mbs.AddNode(Point2DS1(referenceCoordinates=[i*0.5, 0, 1, 0])) for i in range(3)]
cables = [mbs.AddObject(Cable2D(length=0.5, massPerLength=0.1, bendingStiffness=10, axialStiffness=1e4, nodeNumbers=[nodes[i], nodes[i + 1]])) for i in range(2)]
nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=[0.25, 0]))
mPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.AddObject(MassPoint2D(nodeNumber=nPoint, mass=0.1))))
cableMarkers = [mbs.AddMarker(MarkerBodyCable2DCoordinates(bodyNumber=c)) for c in cables]
mbs.AddObject(ObjectJointSliding2D(markerNumbers=[mPoint, cableMarkers[0]], slidingMarkerNumbers=cableMarkers, slidingMarkerOffsets=[0, 0.5],
                                   nodeNumber=mbs.AddNode(NodeGenericData(initialCoordinates=[0, 0.25], numberOfDataCoordinates=2)),
                                   useClassicalFormulation=False))
mbs.Assemble()
refused = False
try:
    Solve(mbs, RK44, 0.01, 10)
except exu.ModelError as e:
    refused = 'cannot be solved' in str(e)
Check(refused, '(c) the sliding joint is refused by the explicit solvers')

#(d) the history of the solid elements, J2 plasticity and Maxwell viscoelasticity (solidFEMPlasticityTest.py,
#solidViscoelasticMaxwellTest.py): a cube of TET4 on symmetry conditions, its face x = 1 pulled by CoordinateConstraints
#along a smooth ramp; the free nodes are coupled with the prescribed ones by the consistent mass matrix, so that the
#prescribed acceleration enters their equations, and the reaction force follows from the rows of the prescribed ones
def Ramp(t, T):
    """a ramp from 0 to 1 in [0, T] with zero velocity at both ends, and its derivative"""
    if t >= T:
        return 1., 0.
    return t/T - cMath.sin(2*np.pi*t/T)/(2*np.pi), (1 - cMath.cos(2*np.pi*t/T))/T

def Cube(solverType, numberOfSteps, plastic):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if plastic:
        law = {'plasticity': LawPlasticityJ2(yieldStress=10., hardeningModulus=100.)}
        strain, T = 0.03, 1. #pulled until the end
    else:
        law = {'viscoelasticity': LawViscoelasticMaxwell(shearModuli=[200., 100.], relaxationTimes=[0.1, 1.])}
        strain, T = 0.01, 0.2 #pulled, then held and relaxing
    material = mbs.AddMaterial(MaterialSolidBasic(density=100., youngsModulus=1000., poissonsRatio=0.3, **law))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType='Tet4')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=True)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(3):
        for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    loaded = [mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=0))],
                                                 offsetUserFunction=lambda mbs, t, itemNumber, offset: strain*Ramp(t, T)[0],
                                                 offsetUserFunction_t=lambda mbs, t, itemNumber, offset: strain*Ramp(t, T)[1]))
              for i in fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
    mbs.Assemble()
    #the multipliers of the implicit solver need some numerical damping: with spectralRadius 1 they carry an undamped
    #oscillation of the prescribed coordinates
    Solve(mbs, solverType, 1., numberOfSteps, spectralRadius=0.8)
    force = -sum(mbs.GetObjectOutput(c, exu.OutputVariableType.Force) for c in loaded) #Force acts on the ground (marker 0)
    history = mbs.GetNodeOutput(mbs.GetObject(oMesh)['dataNodeNumbers'][0], exu.OutputVariableType.Coordinates)
    return force, history

cubeImplicit = []
for plastic in [True, False]:
    (fImplicit, hImplicit) = Cube(implicit, 500, plastic)
    cubeImplicit.append(fImplicit)
    for (solverType, n, tolerance) in [(RK44, 500, 2e-3), (DOPRI5, 100, 2e-2)]: #the history is updated once per step, of first order
        (f, h) = Cube(solverType, n, plastic)
        text = '(d) ' + ('plasticity ' if plastic else 'viscoelasticity ') + str(solverType)
        Check(abs(f - fImplicit) < tolerance*abs(fImplicit), text + ': the reaction ' + str(f) + ' against ' + str(fImplicit))
        Check(cMath.norm(h - hImplicit) < tolerance*cMath.norm(hImplicit), text + ': the history ' + str(h) + ' against ' + str(hImplicit))
    exu.Print('(d)', 'plasticity' if plastic else 'viscoelasticity', ': the reaction, implicit', fImplicit, ', DOPRI5', f)

#(e) the rotation counter of MarkerBodiesRelativeRotationCoordinate continues the angle beyond +-pi in its data node;
#a body spinning about z against a torsional spring, phi = omega0/Omega sin(Omega t), over more than one turn
J, kSpring, omega0, tCounter = 0.5, 2., 20., 0.75
Omega = np.sqrt(kSpring/J)
phiExact = omega0/Omega*cMath.sin(Omega*tCounter)
def Counter(solverType, numberOfSteps):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    body = mbs.CreateRigidBody(inertia=RigidBodyInertia(mass=1, inertiaTensor=np.diag([J, J, J])), initialAngularVelocity=[0, 0, omega0])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0]))
    mRelative = mbs.AddMarker(MarkerBodiesRelativeRotationCoordinate(bodyNumbers=[oGround, body], axis0=[0, 0, 1], nodeNumber=nData))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mRelative], stiffness=kSpring))
    mbs.Assemble()
    Solve(mbs, solverType, tCounter, numberOfSteps)
    return mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates) #one coordinate: a float

for (solverType, n) in [(RK44, 1000), (DOPRI5, 20)]:
    phi = Counter(solverType, n)
    Check(abs(phi - phiExact) < 1e-6*phiExact, '(e) ' + str(solverType) + ': the angle ' + str(phi) + ' against ' + str(phiExact))
exu.Print('(e) the rotation counter: DOPRI5', phi, ', exact', phiExact)

exu.Print('explicitSolversPostNewton2Test: errors', errors)
exu.sys['testResult'] = (errors + round(float(np.sum(xImplicit)), 8) + round(float(np.sum(qImplicit)), 8)
                         + round(float(sum(cubeImplicit)), 6))
