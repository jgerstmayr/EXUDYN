#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  port of supplementary/testfilesMultithreading/beltDriveReevingSystem.py (Exudyn paper, V1.6.0):
#           belt drive, two pulleys, belt of 480 ANCF cable elements with ObjectContactFrictionCircleCable2D,
#           static pre-tension, then TrapezoidalIndex2 with modified Newton and discontinuous iterations;
#           graphics and the plotting part are removed
#
# Paper:    Table 'tab_resultsBeltDrive', regular multithreading, range checks (exudynFast=False),
#           tEnd=0.5 s, 5000 steps; table from the run with displayComputationTime=False;
#           threads 1,2,4,6,8,10,12,14,28 (+20 in the file); V1.6.0: static solver 10 steps / 44 Newton
#           iterations, support force -799.247331555258; dynamic 1 thread: 43016 Newton iterations, 325 Jacobians
#
# Usage:    python paperBeltDrive.py --threads 1,2,4 [--tEnd 0.5] [--quick]
#
# Study:    the performance section of
#           J. Gerstmayr, Exudyn - a C++-based Python package for flexible multibody systems, Multibody System
#           Dynamics 60, 533-561 (2024), https://doi.org/10.1007/s11044-023-09937-1
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys, os, argparse
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paperCommon as pc

parser = argparse.ArgumentParser(description='Exudyn paper: belt drive')
parser.add_argument('--tEnd', type=float, default=0.5, help='end time of the dynamic simulation (paper: 0.5 s, step 1e-4)')
parser.add_argument('--elements', type=int, default=2*8*30, help='number of ANCF elements (paper: 480)')
parser.add_argument('--computationTime', type=int, default=0, help='show.computationTime (paper table: 0)')
args = pc.ParseArguments(parser, 'paperBeltDrive')

import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.beams import CreateReevingCurve, PointsAndSlopes2ANCFCable2D
from math import sin, cos, pi, sqrt

SC = exu.SystemContainer()
mbs = SC.AddSystem()

tEnd = args.tEnd
if args.quick:
    tEnd = 0.0196 #196 steps; V1.6.0 printed at STEP196: Nit/step = 4.27041, jac/step = 0.0153061

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the belt: the improved belt of the paper (pre-stretched, soft in bending, a bristle-like friction)
gVec = [0,-9.81,0]       # gravity
Emodulus = 1e7           # Young's modulus of ANCF element in N/m^2
b = 0.08                 # width of rectangular ANCF element in m
hc = 1e-4                # height of the belt for the contact offset and the drawing in m
hStiff = 0.01            # height of the belt for the stiffness in m
rhoBeam = 1036.          # density of ANCF element in kg/m^3
A = b*hStiff             # cross sectional area of ANCF element in m^2
I = (b*hStiff**3)/12     # second moment of area of ANCF element in m^4
EI = Emodulus*I*0.02     # bending stiffness, reduced
EA = Emodulus*A
rhoA = rhoBeam*A
dEA = 1                  # axial damping
preStretch = -0.05       # reference axial strain: the belt is pre-stretched by 5%

stepSize = 1e-4
discontinuousIterations = 3

tAccStart = 0.05         # the left pulley is accelerated by a velocity constraint
tAccEnd = 0.6
omegaFinal = 12

dryFriction = 0.5
nSegments = 2            # contact segments per ANCF element
nANCFnodes = args.elements

wheelMass = 50
wheelInertia = 0.25
rotationDampingWheels = 2

radiusPulley = 0.09995
positionPulley2x = 0.1*pi

circleList = [[[0,0], radiusPulley,'L'],
              [[positionPulley2x,0], radiusPulley,'L']]

reevingDict = CreateReevingCurve(circleList, drawingLinesPerCircle = 64,
                                radialOffset=0.5*hc, closedCurve=True,
                                numberOfANCFnodes=nANCFnodes, graphicsNodeSize= 0.01)
elementCurvatures = []

oGround=mbs.AddObject(ObjectGround(referencePosition= [0,0,0], visualization=VObjectGround(show=False)))
nGround = mbs.AddNode(NodePointGround())
mCoordinateGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))

cableTemplate = Cable2D(massPerLength = rhoA,
                        bendingStiffness = EI,
                        axialStiffness = EA,
                        axialDamping = dEA,
                        referenceAxialStrain = preStretch,
                        useReducedOrderIntegration = 2,
                        strainIsRelativeToReference = False,
                        visualization=VCable2D(drawHeight=hc))

ancf = PointsAndSlopes2ANCFCable2D(mbs, reevingDict['ancfPointsSlopes'],
                                   reevingDict['elementLengths'],
                                   cableTemplate, massProportionalLoad=gVec,
                                   fixedConstraintsNode0=[1,0,0,0], #released after the static solution
                                   elementCurvatures  = elementCurvatures,
                                   firstNodeIsLastNode=True, graphicsSizeConstraints=0.01)

#the contact parameters per contact segment
lElem = reevingDict['totalLength'] / nANCFnodes
cFact = b*lElem/nSegments
massSegment = rhoA*lElem/nSegments
contactStiffness = 1e8*cFact*40
contactDamping = 2000*cFact*40
frictionVelocityPenalty = sqrt(1e8*cFact*massSegment)*10
frictionStiffness = 1e8*cFact*50

#sensors as in the paper (they are evaluated at sensors.writePeriod = 1 s)
sMidVel = []
sAxialForce = []
sCable0Pos = []
ancfNodes = ancf[0]
ancfObjects = ancf[1]
for i,obj in enumerate(ancfObjects):
    lElemI = reevingDict['elementLengths'][i]
    sAxialForce += [mbs.AddSensor(SensorBody(bodyNumber = obj, storeInternal=True, localPosition=[0.*lElemI,0,0],
                                             outputVariableType=exu.OutputVariableType.ForceLocal))]
    sAxialForce += [mbs.AddSensor(SensorBody(bodyNumber = obj, storeInternal=True, localPosition=[0.5*lElemI,0,0],
                                             outputVariableType=exu.OutputVariableType.ForceLocal))]
    sMidVel += [mbs.AddSensor(SensorBody(bodyNumber = obj, storeInternal=True, localPosition=[0.5*lElemI,0,0],
                                         outputVariableType=exu.OutputVariableType.VelocityLocal))]
    sCable0Pos += [mbs.AddSensor(SensorBody(bodyNumber = obj, storeInternal=True, localPosition=[0.*lElemI,0,0],
                                            outputVariableType=exu.OutputVariableType.Position))]

contactObjects = [[],[]]
gContact = mbs.AddGeneralContact()
gContact.verboseMode = 1
gContact.frictionProportionalZone = 0.005
gContact.ancfCableUseExactMethod = False
gContact.ancfCableNumberOfContactSegments = nSegments
gContact.SetSearchTreeCellSize(numberOfCells=[16,16,1])

sWheelRot = []
nMassList = []
wheelSprings = []
for i, wheel in enumerate(circleList):
    p = [wheel[0][0], wheel[0][1], 0]
    r = wheel[1]
    pRef = [p[0], p[1], 0]
    v0 = np.array([0,0,0])
    nMass = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=pRef, initialVelocities=v0))
    nMassList += [nMass]
    oMass = mbs.AddObject(ObjectRigidBody2D(mass=wheelMass, inertia=wheelInertia, nodeNumber=nMass))
    mNode = mbs.AddMarker(MarkerNodeRigid(nodeNumber=nMass))
    mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=p), visualization = VMarkerBodyRigid(show = False)))

    mCoordinateWheelX = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=0))
    mCoordinateWheelY = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=1))
    constraintX = mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinateGround, mCoordinateWheelX],
                                                     visualization=VCoordinateConstraint(show = False)))
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinateGround, mCoordinateWheelY],
                                       visualization=VCoordinateConstraint(show = False)))
    if i==0:
        constraintPulleyLeftX = constraintX

    sWheelRot += [mbs.AddSensor(SensorNode(nodeNumber=nMass, storeInternal=True,
                                           outputVariableType=exu.OutputVariableType.AngularVelocity))]

    def UFvelocityDrive(mbs, t, itemNumber, lOffset): #time derivative of UFoffset
        if t < tAccStart:
            v = 0
        if t >= tAccStart and t < tAccEnd:
            v = omegaFinal/(tAccEnd-tAccStart)*(t-tAccStart)
        elif t >= tAccEnd:
            v = omegaFinal
        return v

    if i == 0: #the driven pulley
        mCoordinateWheel = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=2))
        velControl = mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinateGround, mCoordinateWheel],
                                                        velocityLevel=True, offsetUserFunction_t= UFvelocityDrive,
                                                        visualization=VCoordinateConstraint(show = False)))
    else: #the pulley with a damper and a load torque (from 1 s, after the end time of the paper)
        mCoordinateWheel = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=2))
        mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mCoordinateGround, mCoordinateWheel],
                                             damping = rotationDampingWheels,
                                             visualization=VCoordinateSpringDamper(show = False)))
        def UFforce(mbs, t, load):
            return -25.*(SmoothStep(t, 1., 1.5, 0., 1.) - SmoothStep(t, 3.5, 4., 0., 1.))
        mbs.AddLoad(LoadCoordinate(markerNumber=mCoordinateWheel, load = 0, loadUserFunction = UFforce))

    #the pulley fixed for the static solution
    mCoordinateWheel = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=2))
    wheelSprings += [mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinateGround, mCoordinateWheel],
                                                        visualization=VCoordinateConstraint(show = False)))]

    gContact.AddSphereWithMarker(mNode, radius=r, contactStiffness=contactStiffness,
                                 contactDamping=contactDamping, frictionMaterialIndex=0)

    cableList = ancf[1]
    mCircleBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oMass))
    for k in range(len(cableList)):
        initialGapList = [0.1]*nSegments + [-2]*(nSegments) + [0]*(nSegments)
        mCable = mbs.AddMarker(MarkerBodyCable2DShape(bodyNumber=cableList[k],
                                                      numberOfSegments = nSegments, verticalOffset=-hc/2))
        nodeDataContactCable = mbs.AddNode(NodeGenericData(initialCoordinates=initialGapList,
                                                           numberOfDataCoordinates=nSegments*(1+2) ))
        co = mbs.AddObject(ObjectContactFrictionCircleCable2D(markerNumbers=[mCircleBody, mCable], nodeNumber = nodeDataContactCable,
                                                              numberOfContactSegments=nSegments,
                                                              contactStiffness = contactStiffness,
                                                              contactDamping=contactDamping,
                                                              frictionVelocityPenalty = frictionVelocityPenalty,
                                                              frictionStiffness = frictionStiffness,
                                                              frictionCoefficient=dryFriction,
                                                              circleRadius = r,
                                                              visualization=VObjectContactFrictionCircleCable2D(showContactCircle=False)))
        contactObjects[i] += [co]

frictionMatrix = np.zeros((2,2))
frictionMatrix[0,0]=dryFriction
gContact.SetFrictionPairings(frictionMatrix)

sContactDisp = [[],[]]
sContactForce = [[],[]]
for i in range(len(contactObjects)):
    for obj in contactObjects[i]:
        sContactForce[i] += [mbs.AddSensor(SensorObject(objectNumber = obj, storeInternal=True,
                                                        outputVariableType=exu.OutputVariableType.ForceLocal))]
        sContactDisp[i] += [mbs.AddSensor(SensorObject(objectNumber = obj, storeInternal=True,
                                                       outputVariableType=exu.OutputVariableType.Coordinates))]

mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.write = False
simulationSettings.solution.file.writePeriod = 0.002
simulationSettings.solution.sensors.writePeriod = 1
simulationSettings.show.computationTime = bool(args.computationTime)
simulationSettings.show.statistics = False
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
simulationSettings.timeIntegration.stepInformation= 255
simulationSettings.timeIntegration.verboseMode = args.verbose
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.discontinuous.iterationTolerance = 1e-3
simulationSettings.timeIntegration.discontinuous.maxIterations = discontinuousIterations

simulationSettings.staticSolver.adaptiveStep = False
simulationSettings.staticSolver.loadStepGeometric = True
simulationSettings.staticSolver.loadStepGeometricRange=1e4
simulationSettings.staticSolver.numberOfLoadSteps = 10
simulationSettings.staticSolver.stabilizerODE2term = 1e5
simulationSettings.staticSolver.newton.relativeTolerance = 1e-6
simulationSettings.staticSolver.newton.absoluteTolerance = 1e-6

if __name__ == '__main__':
    print('Exudyn', exu.config.Version(True), '| belt drive', nANCFnodes, 'elements | tEnd', tEnd, '| threads',
          args.threadsList, '| fast module', bool(sys.exudynFast), flush=True)
    runs = []
    pc.WriteResults(args, exu, 'BeltDrive', runs)

    #precompute static equilibrium (pre-tension), serial, as in the paper
    mbs.SetObjectParameter(velControl, 'activeConnector', False)
    for i in range(len(contactObjects)):
        for obj in contactObjects[i]:
            mbs.SetObjectParameter(obj, 'frictionCoefficient', 0.)
            mbs.SetObjectParameter(obj, 'frictionStiffness', 1e-8)
    import time
    t0 = time.perf_counter()
    mbs.SolveStatic(simulationSettings, updateInitialValues=True)
    staticSolver = mbs.sys['staticSolver']
    static = {'wallTime': time.perf_counter()-t0, 'timerTotal': staticSolver.timer.total,
              'newtonIterations': int(staticSolver.it.newtonStepsCount), 'newtonJacobians': int(staticSolver.it.newtonJacobiCount)}
    supportLeftX = mbs.GetObjectOutput(constraintPulleyLeftX, variableType=exu.OutputVariableType.Force)
    static['supportForceLeftX'] = float(supportLeftX)
    static['supportForceLeftX_V160'] = -799.247331555258
    static['beltPreTension'] = preStretch*EA
    print('static: support force x left pulley =', supportLeftX, '(V1.6.0: -799.247331555258), Newton', static['newtonIterations'], flush=True)

    for i in range(len(contactObjects)):
        for obj in contactObjects[i]:
            mbs.SetObjectParameter(obj, 'frictionCoefficient', dryFriction)
            mbs.SetObjectParameter(obj, 'frictionStiffness', frictionStiffness)
    for coordinateConstraint in ancf[4]:
        mbs.SetObjectParameter(coordinateConstraint, 'activeConnector', False)
    mbs.SetObjectParameter(velControl, 'activeConnector', True)
    for csd in wheelSprings:
        mbs.SetObjectParameter(csd, 'activeConnector', False)

    extra = {'static': static}
    for nt in args.threadsList:
        for rep in range(args.repeat):
            pc.SetThreads(simulationSettings, nt, args)
            r = pc.TimedSolve(mbs, simulationSettings, solverType=exu.DynamicSolverType.TrapezoidalIndex2)
            omega = [float(mbs.GetNodeOutput(n, exu.OutputVariableType.AngularVelocity)[2]) for n in nMassList]
            r.update({'size': nANCFnodes, 'threads': nt, 'repetition': rep, 'tEnd': tEnd,
                      'checkValues': {'pulleyAngularVelocities': omega}, 'system': pc.SystemSize(mbs)})
            runs.append(r)
            pc.PrintRun(r)
            pc.WriteResults(args, exu, 'BeltDrive', runs, extra)
    print('results written to', args.out)
