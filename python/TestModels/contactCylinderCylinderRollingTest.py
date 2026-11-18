#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Rolling resistance and the bristle stiffness of ObjectContactCylinderCylinder (#3548), and the bristle of
#           ObjectContactConvexConvex (#3549), generalized-alpha. A solid cylinder (radius r = 0.1) lies on a fixed
#           cylinder (radius R = 0.3), parallel axes, or inside a hollow one; a GenericJoint leaves it the vertical
#           motion and the rotation about its axis, so that it spins in place without sliding friction and only the
#           rolling resistance acts, with the effective radius r* = r R/(r + R), r R/(R - r) inside. (1) Dry: the
#           angular velocity decreases linearly by mu_r r* m g/J. (2) Viscous: it decays exponentially with the rate
#           mu_rv r*^2 m g/J. (3) Dry inside the hollow cylinder. (4) The bristle: the cylinder on the fixed one, free,
#           pushed along its axis by a force below the limit, settles at F/(n k_t) with its n contact points in contact
#           and stays; above the limit it slides with the Coulomb force. (5) ConvexConvex: a cube on a fixed
#           box, pushed below the limit, settles at F/(4 k_t) on its four corners, creeps without the bristle; above
#           the limit it slides; without a load and with the data node starting apart it comes to rest (#3573). (6) The
#           sizes of the data nodes, and a wrong size refused. The result is the number of failed checks plus the angular
#           velocity of (1).
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-18
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the exponential of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the spinning cylinder

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactCylinderCylinderRollingTest: FAILED: ' + message)
        failed += 1

g, m, r, L = 9.81, 1., 0.1, 0.2
R = 0.3 #the fixed cylinder
k, d = 1e6, 2e3 #normal contact, of each contact point
mu, vZone = 0.5, 1e-3

def Settings(endTime, h=1e-3):
    s = exu.SimulationSettings()
    s.solution.file.write = False
    s.timeIntegration.verboseMode = 0
    s.timeIntegration.endTime = endTime
    s.timeIntegration.numberOfSteps = int(endTime/h)
    s.timeIntegration.newton.useModifiedNewton = True
    return s

def Cylinder(hollow=False, spinning=False, angularVelocity=0., force=None, **contactParameters):
    """a solid cylinder with its axis along y on top of a fixed cylinder, or inside a hollow one; spinning: held by a
    GenericJoint, free only in z and about its axis, and without sliding friction"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    inertia = InertiaCylinder(density=m/(np.pi*r**2*L), length=L, outerRadius=r, axis=1)
    body = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0, 0, r - m*g/(2*k)], initialAngularVelocity=[0, angularVelocity, 0],
                               gravity=[0, 0, -g], graphicsDataList=[graphics.Cylinder(pAxis=[0, -0.5*L, 0], vAxis=[0, L, 0], radius=r,
                                                                     color=graphics.color.orange, nTiles=32, addEdges=True)])
    oGround = mbs.CreateGround(graphicsDataList=[graphics.Cylinder(pAxis=[0, -2, R] if hollow else [0, -2, -R], vAxis=[0, 4, 0],
                                                                   radius=R, color=[0.6, 0.6, 0.6, 0.3 if hollow else 1.], nTiles=64),
                                                 graphics.CheckerBoard(point=[0, 0, (0 if hollow else -2*R) - 0.004], size=4, nTiles=16)]) #below the fixed cylinder
    contact = mbs.CreateCylinderCylinderContact(itemNumbers=[body, oGround], localAxis0=[0, 1, 0],
                                                localPosition1=[0, 0, R] if hollow else [0, 0, -R], localAxis1=[0, 1, 0],
                                                cylindersRadii=[r, R], cylindersLengths=[L, 10.], isHollowCylinder1=hollow,
                                                contactStiffness=k, contactDamping=d, frictionProportionalZone=vZone,
                                                **({'dynamicFriction': 0. if spinning else mu} | contactParameters))
    #the two ends of the line contact in contact from the start, gap < 0 in their blocks - those of the first rim and of the
    #second inside the hollow cylinder -, so that the first step does not start apart
    nData = mbs.GetObject(contact)['nodeNumber']
    nBlocks = 8 if hollow else 4
    blockSize = mbs.GetNode(nData)['numberOfDataCoordinates']//nBlocks
    data = np.zeros((nBlocks, blockSize))
    data[:, 0] = 1.
    data[[0, 3] if hollow else [0, 1], 0] = -1e-6
    mbs.SetNodeParameter(nData, 'initialCoordinates', list(data.flatten()))
    if spinning:
        mbs.CreateGenericJoint(itemNumbers=[oGround, body], position=[0, 0, r - m*g/(2*k)], constrainedAxes=[1, 1, 0, 1, 0, 1])
    if force is not None: #at the height of the contact, so that the friction does not tip the cylinder
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, -r])), loadVector=force))
    mbs.Assemble()
    return SC, mbs, body, contact

J = 0.5*m*r**2 #about the axis
omega0 = 10.

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) dry rolling resistance
muR = 0.05
rEff = r*R/(r + R)
SC, mbs, body, contact = Cylinder(spinning=True, angularVelocity=omega0, rollingFriction=muR)
mbs.SolveDynamic(Settings(0.5))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[1]
expected = omega0 - muR*rEff*m*g/J*0.5
exu.Print('(1) dry rolling: angular velocity after 0.5 s', omega1, ', expected', expected)
Check(abs(omega1 - expected) < 1e-3*omega0, 'dry rolling resistance: ' + str(omega1) + ' instead of ' + str(expected))
result = omega1

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) viscous rolling resistance
muRv = 0.5
SC, mbs, body, contact = Cylinder(spinning=True, angularVelocity=omega0, rollingViscousFriction=muRv)
mbs.SolveDynamic(Settings(0.5))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[1]
expected = omega0*cMath.exp(-muRv*rEff**2*m*g/J*0.5)
exu.Print('(2) viscous rolling: angular velocity after 0.5 s', omega1, ', expected', expected)
Check(abs(omega1 - expected) < 1e-3*omega0, 'viscous rolling resistance: ' + str(omega1) + ' instead of ' + str(expected))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) dry, inside the hollow cylinder
rEffHollow = r*R/(R - r)
SC, mbs, body, contact = Cylinder(hollow=True, spinning=True, angularVelocity=omega0, rollingFriction=muR)
mbs.SolveDynamic(Settings(0.5))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[1]
expected = omega0 - muR*rEffHollow*m*g/J*0.5
exu.Print('(3) dry rolling inside the hollow cylinder: angular velocity after 0.5 s', omega1, ', expected', expected)
Check(abs(omega1 - expected) < 1e-3*omega0, 'dry rolling resistance, hollow: ' + str(omega1) + ' instead of ' + str(expected))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the bristle: the cylinder pushed along its axis, below and above the limit
kT, dT = 1e4, 50.
def Pushed(force, **contactParameters):
    SC, mbs, body, contact = Cylinder(force=[0, force, 0], **contactParameters)
    settings = Settings(1.)
    settings.timeIntegration.newton.useModifiedNewton = False #the middle point of the line contact grazes at gap 0
    mbs.SolveDynamic(settings)
    nData = mbs.GetObject(contact)['nodeNumber']
    gaps = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0::7]
    return mbs.GetObjectOutputBody(body, exu.OutputVariableType.Displacement, [0, 0, 0])[1], \
           mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[1], int(np.sum(np.array(gaps) < 0))

F = 0.4*mu*m*g
(u, v, n) = Pushed(F, frictionStiffness=kT, frictionDamping=dT)
exu.Print('(4) stick with the bristle: displacement', u, ', expected', F/(n*kT), 'with', n, 'points in contact, velocity', v)
Check(n >= 2 and abs(u - F/(n*kT)) < 2e-2*F/(n*kT) and abs(v) < 1e-8, 'the stick of the bristle: ' + str((u, v, n)))
F = 1.5*mu*m*g
(u, v, n) = Pushed(F, frictionStiffness=kT, frictionDamping=dT)
expected = (F - mu*m*g)/m*1.
exu.Print('    slip with the bristle: velocity after 1 s', v, ', expected', expected)
Check(abs(v - expected) < 1e-2*expected, 'the slip with the bristle: ' + str(v))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) ConvexConvex: a cube on a fixed box
def Box(size):
    points = [[sx*size[0]/2, sy*size[1]/2, sz*size[2]/2] for sz in [-1, 1] for sy in [-1, 1] for sx in [-1, 1]]
    triangles = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
                 [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]]
    return points, triangles

a = 0.2 #the edge of the cube
def CubePushed(force, startApart=False, **contactParameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=m/a**3, sideLengths=[a]*3), referencePosition=[0, 0, 0.5*a - m*g/(4*k)],
                               gravity=[0, 0, -g], graphicsDataList=[graphics.Brick(size=[a]*3, color=graphics.color.steelblue)])
    oGround = mbs.CreateGround(graphicsDataList=[graphics.Brick(centerPoint=[0, 0, -0.1], size=[6, 6, 0.2], color=graphics.color.grey)])
    (p0, t0) = Box([a]*3)
    (p1, t1) = Box([6, 6, 0.2])
    contact = mbs.CreateConvexConvexContact(itemNumbers=[body, oGround], points0=p0, triangles0=t0, points1=p1, triangles1=t1,
                                            localPosition1=[0, 0, -0.1], contactStiffness=k, contactDamping=d,
                                            dynamicFriction=mu, frictionProportionalZone=vZone, **contactParameters)
    if not startApart: #the four lower corners in contact from the start, the first blocks; else all apart, as created
        nData = mbs.GetObject(contact)['nodeNumber']
        blockSize = mbs.GetNode(nData)['numberOfDataCoordinates']//8
        mbs.SetNodeParameter(nData, 'initialCoordinates', ([-1e-6] + [0]*(blockSize - 1))*4 + ([1] + [0]*(blockSize - 1))*4)
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, -0.5*a])), loadVector=[force, 0, 0]))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(1.))
    return SC, mbs, contact, mbs.GetObjectOutputBody(body, exu.OutputVariableType.Displacement, [0, 0, 0])[0], \
           mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[0]

F = 0.4*mu*m*g
SC, mbs, contact, u, v = CubePushed(F, frictionStiffness=kT, frictionDamping=dT)
exu.Print('(5) cube, stick with the bristle: displacement', u, ', expected', F/(4*kT), ', velocity', v)
Check(abs(u - F/(4*kT)) < 2e-2*F/(4*kT) and abs(v) < 1e-8, 'the stick of the cube: ' + str((u, v)))
SC, mbs, contact, u, v = CubePushed(F)
creep = F*vZone/(mu*m*g)
exu.Print('    without the bristle: creep velocity', v, ', expected', creep)
Check(abs(v - creep) < 1e-2*creep, 'the creep of the cube without the bristle: ' + str(v))
F = 1.5*mu*m*g
SC, mbs, contact, u, v = CubePushed(F, frictionStiffness=kT, frictionDamping=dT)
expected = (F - mu*m*g)/m*1.
exu.Print('    slip with the bristle: velocity after 1 s', v, ', expected', expected)
Check(abs(v - expected) < 1e-2*expected, 'the slip of the cube: ' + str(v))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the sizes of the data nodes
for (parameters, size) in [({}, 12), ({'rollingFriction': 0.1}, 12), ({'contactPlasticityRatio': 0.5}, 16),
                           ({'frictionStiffness': kT}, 28), ({'frictionStiffness': kT, 'contactPlasticityRatio': 0.5}, 32),
                           ({'frictionStiffness': kT, 'hollow': True}, 56)]:
    SC, mbs, body, contact = Cylinder(**parameters)
    nData = mbs.GetObject(contact)['nodeNumber']
    Check(mbs.GetNode(nData)['numberOfDataCoordinates'] == size, 'CreateCylinderCylinderContact sizes the data node for ' + str(parameters))
    hollow = parameters.pop('hollow', False)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=m, radius=r), referencePosition=[0, 0, r])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.AddObject(ObjectGround()), localPosition=[0, 0, 0]))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0]))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=size + 1, initialCoordinates=[0]*(size + 1)))
    mbs.AddObject(ObjectContactCylinderCylinder(markerNumbers=[mBody, mGround], nodeNumber=nData, cylindersRadii=[r, 1.],
                  cylindersLengths=[L, L], isHollowCylinder1=hollow, contactStiffness=k, dynamicFriction=mu, **parameters))
    message = ''
    try:
        mbs.Assemble()
    except Exception as e:
        message = str(e)
    Check('must have ' + str(size) + ' coordinates' in message, 'a wrong data size refused for ' + str(parameters) + ': ' + message)
#the cube at rest without a load, the data node apart at the start as created: it settles and stays (#3573)
for parameters in [{}, {'frictionStiffness': kT, 'frictionDamping': dT}]:
    SC, mbs, contact, u, v = CubePushed(0., startApart=True, **parameters)
    exu.Print('    cube at rest, data apart at the start', parameters, ': displacement', u, ', velocity', v)
    Check(abs(u) < 1e-10 and abs(v) < 1e-8, 'the cube at rest, data apart at the start, ' + str(parameters) + ': ' + str((u, v)))
Check(mbs.GetNode(mbs.GetObject(contact)['nodeNumber'])['numberOfDataCoordinates'] == 56, 'CreateConvexConvexContact sizes the data node')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if not testIsActive: #run alone: the cylinder spinning to rest
    SC, mbs, body, contact = Cylinder(spinning=True, angularVelocity=omega0, rollingFriction=muR)
    settings = Settings(3.)
    settings.solution.file.write = True
    settings.solution.file.writePeriod = 0.01
    mbs.SolveDynamic(settings)
    SC.visualizationSettings.view0.scene.drawWorldBasis = True
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

exu.Print('contactCylinderCylinderRollingTest: failed checks =', failed)
exu.sys['testResult'] = failed + result
exu.Print('contactCylinderCylinderRollingTest result =', exu.sys['testResult'])
