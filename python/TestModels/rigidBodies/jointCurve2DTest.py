#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJointCurve2D, a point or a 2D body guided along a curve in the plane:
#           (a) a mass point hanging on a pinned ANCF cable under gravity, moving along it: on MarkerBeamCurve with
#               elementShape=True, the curve of the cable itself, against ObjectJointSliding2D on the cable markers; on
#               the B-spline of the nodes the motion differs more;
#           (b) a 2D rigid body in a valley of ObjectBeamGeometricallyExact2D elements, a half circle clamped at both
#               ends, with its rotation locked to the tangent (constrainRotation): the analytic Jacobian of the
#               algebraic equations against central differences at a moving state, then the motion through the
#               segments, the body turned with the tangent, the drift small;
#           (c) a mass point driven along a circle of MarkerRigidCurve by a prescribed curve parameter;
#           (d) constrainRotation on a position marker is refused.
#           The result is the number of passed checks plus the curve parameter of (b) at the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn.beams import GenerateBeamElementsAlongLine
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
viewers = [] #the systems shown after the run, without testIsActive

checks = []
g = 9.81

def Settings(tEnd, steps, show=False):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.generalizedAlpha.checkInitialConstraints = False #ObjectJointSliding2D has no velocity level
    settings.solution.file.write = False
    settings.solution.storeInternal = show and not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = 0.01
    return settings

#(a) a mass point on a pinned cable under gravity, moving along it
def CableSlider(joint, tEnd=0.5, steps=1000):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    L, nElements = 2., 24
    cable = ObjectANCFCable2D(massPerLength=1., bendingStiffness=1., bendingDamping=0.02, axialStiffness=1e4, axialDamping=200.)
    ancf = GenerateBeamElementsAlongLine(mbs=mbs, positionStart=[0, 0, 0], positionEnd=[L, 0, 0], numberOfElements=nElements,
                                         beamTemplate=cable, gravity=[0, -g, 0],
                                         groundConstraintsStart=[1, 1, 0, 0], groundConstraintsEnd=[1, 1, 0, 0])
    s0 = 0.3*L
    mass = mbs.CreateMassPoint(referencePosition=[s0, 0, 0], initialVelocity=[1., 0, 0], mass=0.5, gravity=[0, -g, 0], create2D=True,
                               graphicsDataList=[graphics.Sphere(radius=0.03, color=graphics.color.red)])
    mMass = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass))
    first = int(s0/(L/nElements)) #the element of s0, for ObjectJointSliding2D
    nData = mbs.AddNode(NodeGenericData(initialCoordinates=[first if joint == 'sliding' else -1, s0], numberOfDataCoordinates=2))
    if joint == 'sliding':
        markers = [mbs.AddMarker(MarkerBodyCable2DCoordinates(bodyNumber=e)) for e in ancf['elements']]
        oJoint = mbs.AddObject(ObjectJointSliding2D(markerNumbers=[mMass, markers[first]], slidingMarkerNumbers=markers,
                                                    slidingMarkerOffsets=[L/nElements*i for i in range(nElements)], nodeNumber=nData))
    else:
        mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=ancf['elements'], elementShape=(joint == 'elements')))
        oJoint = mbs.AddObject(ObjectJointCurve2D(markerNumbers=[mMass, mCurve], nodeNumber=nData))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(tEnd, steps, show=(joint == 'elements')))
    return (SC, mbs, mbs.GetObjectOutput(oJoint, exu.OutputVariableType.SlidingCoordinate),
            np.array(mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position)))

SCa, mbsA, sElements, pElements = CableSlider('elements')
_, _, sSliding, pSliding = CableSlider('sliding')
_, _, sSpline, pSpline = CableSlider('spline')
exu.Print('(a) the curve parameter at 0.5 s: the curve of the elements', sElements, ', ObjectJointSliding2D', sSliding,
          ', the B-spline', sSpline, '; the positions differ by', cMath.norm(pElements - pSliding), 'and', cMath.norm(pSpline - pSliding))
checks += [abs(sElements - sSliding) < 1e-6, cMath.norm(pElements - pSliding) < 1e-6, abs(sSpline - sSliding) > 10*abs(sElements - sSliding)]
viewers.append((SCa, mbsA))

#(b) a 2D rigid body in a valley of 2D geometrically exact beams, its rotation locked to the tangent
R, nElements = 1., 8
def Valley(tEnd, steps, show=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard([0, 0.5*R, -0.1], size=3)])
    thetas = np.linspace(-0.5*np.pi, 0.5*np.pi, nElements + 1) #the angle from the bottom, the angle of the tangent
    nodes = [mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[R*cMath.sin(theta), R*(1 - cMath.cos(theta)), theta])) for theta in thetas]
    elements = [mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=[nodes[i], nodes[i+1]], length=R*np.pi/nElements,
                massPerLength=2., crossSectionInertia=1e-3, bendingStiffness=1e3,
                axialStiffness=1e6, shearStiffness=1e6,
                visualization=VObjectBeamGeometricallyExact2D(drawHeight=0.04))) for i in range(nElements)]
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for node in [nodes[0], nodes[-1]]:
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))]))
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
    s0 = 0.4
    theta0 = s0/R - 0.5*np.pi
    nBody = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[R*cMath.sin(theta0), R*(1 - cMath.cos(theta0)), theta0]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nBody, mass=1., inertia=0.01,
                         visualization=VObjectRigidBody2D(graphicsData=[graphics.Brick(size=[0.2, 0.06, 0.06], color=graphics.color.orange)])))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    mbs.AddLoad(LoadForceVector(markerNumber=mBody, loadVector=[0, -g, 0]))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[-1, s0]))
    joint = mbs.AddObject(ObjectJointCurve2D(markerNumbers=[mBody, mCurve], nodeNumber=nData, constrainRotation=True))
    sensor = mbs.AddSensor(SensorObject(objectNumber=joint, outputVariableType=exu.OutputVariableType.SlidingCoordinate, storeInternal=True))
    mbs.Assemble()
    settings = Settings(tEnd, steps, show)
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    mbs.SolveDynamic(settings)
    return SC, mbs, settings, joint, body, mCurve, sensor

def JacobianError(mbs, settings, joint):
    """the analytic Jacobian of the algebraic equations of joint against central differences, at the current state"""
    systemData = mbs.systemData
    for (Get, Set) in [(systemData.GetODE2Coordinates, systemData.SetODE2Coordinates), (systemData.GetODE2Coordinates_t, systemData.SetODE2Coordinates_t),
                       (systemData.GetAECoordinates, systemData.SetAECoordinates), (systemData.GetDataCoordinates, systemData.SetDataCoordinates)]:
        Set(Get(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    systemData.SetAECoordinates(systemData.GetAECoordinates(exu.ConfigurationType.Initial)) #InitializeSolver sets them to zero
    (nODE2, nAE) = (solver.GetODE2size(), solver.GetAEsize())
    nSystem = nODE2 + solver.GetODE1size() + nAE
    solver.SetSystemJacobian(np.zeros((nSystem, nSystem)))
    solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=0.)
    J = np.array(solver.GetSystemJacobian())
    rows = list(systemData.GetObjectLTGAE(joint))
    analytical = np.hstack([J[nODE2:, :nODE2], J[nODE2:, nODE2:]])[np.array(rows), :]
    q0 = np.array(systemData.GetODE2Coordinates())
    z0 = np.array(systemData.GetAECoordinates())
    def AlgebraicEquations(q, z):
        systemData.SetODE2Coordinates(q)
        systemData.SetAECoordinates(z)
        solver.ComputeAlgebraicEquations(mbs)
        return np.array(solver.GetSystemResidual())[nODE2:][rows].copy()
    eps = 1e-6
    differences = np.zeros((len(rows), nODE2 + nAE))
    for j in range(nODE2 + nAE):
        (dq, dz) = (np.zeros(nODE2), np.zeros(nAE))
        if j < nODE2: dq[j] = eps
        else: dz[j - nODE2] = eps
        differences[:, j] = (AlgebraicEquations(q0 + dq, z0 + dz) - AlgebraicEquations(q0 - dq, z0 - dz))/(2*eps)
    AlgebraicEquations(q0, z0)
    solver.FinalizeSolver(mbs, settings)
    return np.max(np.abs(analytical - differences)), np.max(np.abs(z0[rows][1:]))

_, mbsB, settingsB, jointB, bodyB, _, _ = Valley(0.1, 100)
jacobianError, multipliers = JacobianError(mbsB, settingsB, jointB)
SCb, mbsB, settingsB, jointB, bodyB, mCurveB, sensorB = Valley(1.5, 1500, show=True)
sValley = mbsB.GetObjectOutput(jointB, exu.OutputVariableType.SlidingCoordinate)
sMax = np.max(mbsB.GetSensorStoredData(sensorB)[:, 1]) #through the bottom of the valley at s = pi R/2
drift = np.max(np.abs(mbsB.GetObjectOutput(jointB, exu.OutputVariableType.ConstraintEquation)))
#the body turned with the tangent: its angle against the angle of the tangent of the curve at s, and against its start
nodeB = mbsB.GetObject(bodyB)['nodeNumber']
angle = (mbsB.GetNodeOutput(nodeB, exu.OutputVariableType.Coordinates)[2] +
         mbsB.GetNodeOutput(nodeB, exu.OutputVariableType.Coordinates, exu.ConfigurationType.Reference)[2])
tangent = mbsB.GetMarkerCurveOutput(mCurveB, s=sValley)['frame'][:, 0]
angleError = abs(angle - cMath.atan2(tangent[1], tangent[0]))
turned = abs(angle - (0.4/R - 0.5*np.pi))
exu.Print('(b) |Jacobian - central differences|', jacobianError, ', multipliers', multipliers, '; the largest s', sMax,
          ', after 1.5 s: s =', sValley, ', drift', drift, ', the angle of the body against the tangent', angleError, ', turned by', turned)
#the drift is the error of the constraints within the Newton tolerance (relative 1e-8 of an initial residual of 2e3 to 2e4)
checks += [jacobianError < 1e-6, multipliers > 1e-3, drift < 1e-5, sMax > 0.5*R*np.pi + 0.3, angleError < 1e-6, turned > 0.1]
viewers.append((SCb, mbsB))

#(c) a mass point driven along a circle of MarkerRigidCurve with the curve parameter 2 t
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround()
def UFcurveCoordinate(mbs, t, itemNumber):
    return 2*t
segments = curves.CurveMatrix([curves.ArcSegment([1, 0, 0], [0, 1, 0], [-1, 0, 0], 1, 2*np.pi)])
mCircle = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=segments))
mass = mbs.CreateMassPoint(referencePosition=[1, 0, 0], initialVelocity=[0, 2, 0], mass=1, create2D=True)
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
jointC = mbs.AddObject(ObjectJointCurve2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mCircle], nodeNumber=nData,
                                          curveCoordinateUserFunction=UFcurveCoordinate))
mbs.Assemble()
mbs.SolveDynamic(Settings(1., 500))
position = np.array(mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position))
force = np.array(mbs.GetObjectOutput(jointC, exu.OutputVariableType.Force))
exactPosition = np.array([cMath.cos(2.), cMath.sin(2.), 0])
exu.Print('(c) prescribed s: position error', cMath.norm(position - exactPosition), ', the force', force, '(centripetal: |f| = 4)')
checks += [cMath.norm(position - exactPosition) < 1e-6, abs(cMath.norm(force) - 4.) < 1e-3]

#(d) constrainRotation on a position marker is refused
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround()
mCircle = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=segments))
mass = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=1, create2D=True)
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
mbs.AddObject(ObjectJointCurve2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mCircle], nodeNumber=nData,
                                 constrainRotation=True))
refused = False
try:
    mbs.Assemble()
except Exception as error:
    refused = 'with constrainRotation, marker m0 must be a rigid marker' in str(error)
exu.Print('(d) constrainRotation on a position marker refused:', refused)
checks += [refused]

if not testIsActive:
    for (SCv, mbsv) in viewers:
        SCv.visualizationSettings.markers.show = True
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        SCv.visualizationSettings.connectors.show = False
        SCv.visualizationSettings.loads.show = False
        mbsv.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(sValley, 6))
exu.Print('solution of jointCurve2DTest=', u)
exu.sys['testResult'] = u
