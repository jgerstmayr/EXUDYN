#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Three contact objects, one drop: a ball of radius r falls onto the ground with the same
#           linear penalty law (contact stiffness k, damping d). ObjectContactCoordinate sees it as
#           one coordinate, ObjectContactSphereSphere as a hit on a large ground sphere,
#           ObjectContactSphereTriangle as a hit on a ground triangle - the motion is the same, so the
#           three give the same height z(t) (#2749), a cross-check of three implementations.
#           Measured: all three agree to 1e-12 over the whole drop - they recommend the same step
#           size where the contact begins and where it ends (#2109); the deepest point 0.0963898
#           against 0.0963927 of an independent RK4 integration of the same law.
#           The same for a nonlinear law with the impact model of Gonthier et al. / Carvalho-Martins,
#           which ObjectContactCoordinate has since #2750.
#           A fourth case is GeneralContact, a sphere on a ground triangle, implicit (#1848): its
#           stiffnesses act in series and its dampings in parallel, so each gets 2k and d/2. Without
#           damping it agrees with the others to 1e-15; with damping it releases the ball earlier and
#           it rebounds higher, because its implicit solver keeps a contact only while the contact
#           force presses - the contact objects, and GeneralContact with an explicit solver, keep it
#           while the ball penetrates and let the damping pull: identical until the release, then a
#           rebound to 0.1391 instead of 0.1352. With keepContactWhilePenetrating = True (#2848) it does
#           what the contact objects do, the fifth case: identical until the release, a rebound to 0.13511
#           instead of 0.13523, and both converge to 0.1351859 with smaller steps (equal to 2e-15 with
#           80000 steps) - they differ only in the step where the contact ends.
#           Then a ball that slides with friction (#1947): ObjectContactSphereTriangle and
#           GeneralContact, implicit, against the rigid-body solution - the ball rolls after
#           t = 2 v0/(7 mu g) with 5/7 of its initial velocity. Measured: both to 3e-7 while it
#           slides, to 6e-4 when it rolls (the regularized friction and the penetration).
#           Run directly, the SolutionViewer shows the ball sliding on the triangle of ObjectContactSphereTriangle,
#           whose edges show it spin up until it rolls.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

r = 0.1         #radius of the ball
m = 1           #mass
k = 1e5         #contact stiffness
d = 100         #contact damping
g = 9.81
z0 = 0.2        #initial height of the center: falls 0.1 before contact
tEnd = 0.3      #one contact and the rebound
nSteps = 20000


trianglePoints = [[-1, -1, 0], [2, -1, 0], [0, 2, 0]]    #the ground triangle, around the path of the sliding ball


def Drop(kind, law, z0=z0, vx=0, mu=0, frictionProportionalZone=1e-3, sensorType=exu.OutputVariableType.Position,
         component=3, show=False):
    """a component of a sensor of the ball over time - the height of its center by default -, for one of the four
    contact cases, a contact law (a dict of the law's parameters), and a ball that starts at height z0 with the
    velocity vx and slides with the friction coefficient mu; show=True shows the solution in the SolutionViewer,
    if the model is run directly"""
    nImpact = 1 if law.get('impactModel', 0) != 0 else 0
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[graphics.CheckerBoard(point=[0.5, 0.5, -0.003], size=3, nTiles=12)]))) #the plane z = 0
    if kind == 'coordinate':
        #the coordinate is the height; gap = q - offset
        node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialCoordinates=[z0]))
        mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=m))
        mBall = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1+nImpact, initialCoordinates=[z0 - r]+[0]*nImpact))
        mbs.AddObject(ObjectContactCoordinate(markerNumbers=[mGround, mBall], nodeNumber=nData,
                                              offset=r, **law))
        mbs.AddLoad(LoadCoordinate(markerNumber=mBall, load=-m*g))
        sensor = mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Coordinates,
                                          storeInternal=True, writeToFile=False))
        component = 1
    else:
        node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.1, 0.1, z0] + eulerParameters0,
                                           initialVelocities=[vx, 0, 0, 0, 0, 0, 0]))
        ball = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=m,
                                             inertia=InertiaSphere(mass=m, radius=r).GetInertia6D(),
                                             visualization=VObjectRigidBody(graphicsData=[graphics.Sphere(radius=r, color=graphics.color.orange, nTiles=16, addEdges=True)])))
        mBall = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ball))
        mbs.AddLoad(LoadForceVector(markerNumber=mBall, loadVector=[0, 0, -m*g]))
        friction = {'dynamicFriction': mu, 'frictionProportionalZone': frictionProportionalZone} if mu != 0 else {}
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0, 0, 0, 0]))
        if kind in ['general', 'generalPenetrating']:
            #the linear law only; stiffnesses in series, dampings in parallel
            gContact = mbs.AddGeneralContact()
            gContact.keepContactWhilePenetrating = (kind == 'generalPenetrating')
            gContact.frictionProportionalZone = frictionProportionalZone
            gContact.SetFrictionPairings(mu*np.eye(1))
            gContact.SetSearchTreeCellSize(numberOfCells=[1, 1, 1])
            gContact.AddTrianglesRigidBodyBased(rigidBodyMarkerIndex=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                                contactStiffness=2*law['contactStiffness'],
                                                contactDamping=0.5*law['contactDamping'], frictionMaterialIndex=0,
                                                pointList=trianglePoints, triangleList=[[0, 1, 2]])
            gContact.AddSphereWithMarker(mbs.AddMarker(MarkerNodeRigid(nodeNumber=node)), radius=r,
                                         contactStiffness=2*law['contactStiffness'],
                                         contactDamping=0.5*law['contactDamping'], frictionMaterialIndex=0)
        elif kind == 'sphere':
            R = 1   #a ground sphere whose top is at z=0, right below the ball
            mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0.1, 0.1, -R])))
            mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[mGround, mBall], nodeNumber=nData,
                                                    spheresRadii=[R, r], **law, **friction))
        else:
            #the sphere is marker 0, the triangle marker 1
            mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
            mbs.AddObject(ObjectContactSphereTriangle(markerNumbers=[mBall, mGround], nodeNumber=nData, sphereRadius=r,
                                                      trianglePoints=exu.Vector3DList(trianglePoints),
                                                      visualization=VObjectContactSphereTriangle(show=True), **law, **friction))
            SC.visualizationSettings.contact.show.triangles = True
        sensor = mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=sensorType,
                                          storeInternal=True, writeToFile=False))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.newton.useModifiedNewton = False #Just for the test; modified Newton is usually faster
    simulationSettings.timeIntegration.numberOfSteps = nSteps
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.sensors.writePeriod = tEnd/nSteps
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive and show #for the SolutionViewer
    mbs.SolveDynamic(simulationSettings)
    if not testIsActive and show:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    data = mbs.GetSensorStoredData(sensor)
    #on one time grid: the adaptive step control puts the sensor times of the release step at different places
    return np.interp(np.linspace(0, tEnd, nSteps+1), data[:, 0], data[:, component])


#the linear law, and a nonlinear law with the impact model of Gonthier et al. / Carvalho-Martins (#2750)
laws = {'linear': {'contactStiffness': k, 'contactDamping': d},
        'impact': {'contactStiffness': k, 'contactDamping': 0, 'contactStiffnessExponent': 1.5,
                   'impactModel': 2, 'restitutionCoefficient': 0.5}}
t = np.linspace(0, tEnd, nSteps+1)
testResult = 0
for (lawName, law) in laws.items():
    kinds = ['coordinate', 'sphere', 'triangle'] + (['general', 'generalPenetrating'] if lawName == 'linear' else [])
    z = dict((kind, Drop(kind, law)) for kind in kinds)
    release = np.argmax((t > 0.14) & (z['coordinate'] > r))    #the ball leaves the ground again
    exu.Print(lawName + ':')
    exu.Print('  deepest point   :', z['coordinate'].min(), z['sphere'].min(), z['triangle'].min())
    exu.Print('  sphere-triangle :', np.abs(z['sphere'] - z['triangle']).max())
    if 'general' in z:
        exu.Print('  GeneralContact  : until release', np.abs(z['general'][:release] - z['sphere'][:release]).max(),
                  ', rebound to', z['general'][release:].max(), 'instead of', z['sphere'][release:].max())
        exu.Print('  GeneralContact, keepContactWhilePenetrating: until release',
                  np.abs(z['generalPenetrating'][:release] - z['sphere'][:release]).max(), ', rebound to',
                  z['generalPenetrating'][release:].max(), ', largest difference', np.abs(z['generalPenetrating'] - z['sphere']).max())
    exu.Print('  until release   :', np.abs(z['coordinate'][:release] - z['sphere'][:release]).max())
    exu.Print('  after release   :', np.abs(z['coordinate'] - z['sphere']).max())
    #the ratio of the velocities leaving and hitting the ground, from the rebound height; gravity acts during the contact
    exu.Print('  rebound ratio   :', np.sqrt(2*g*(z['sphere'][release:].max() - r))/np.sqrt(2*g*(z0 - r)))
    #the deepest points of the three and the heights at the end - moves if any of the three changes
    testResult += sum(z[kind].min() + z[kind][-1] for kind in z)

#sliding with friction: the ball starts on the ground with the velocity v0 and no rotation; it slides until
#t = 2 v0/(7 mu g) and then rolls with 5/7 v0
v0 = 1
mu = 0.2
tRoll = 2*v0/(7*mu*g)
zRest = r - m*g/k       #the static penetration
for kind in ['triangle', 'general']:
    vx = Drop(kind, laws['linear'], z0=zRest, vx=v0, mu=mu, sensorType=exu.OutputVariableType.Velocity, component=1,
              show=(kind == 'triangle'))
    iHalf = np.argmax(t >= 0.5*tRoll)
    exu.Print(kind + ': velocity while sliding', vx[iHalf], 'instead of', v0 - mu*g*t[iHalf],
              ', when rolling', vx[-1], 'instead of', 5/7*v0)
    testResult += vx[iHalf] + vx[-1]

exu.Print('solution of contactComparisonTest=', testResult)
exu.sys['testResult'] = testResult
