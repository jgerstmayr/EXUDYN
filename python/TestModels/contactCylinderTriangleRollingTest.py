#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Rolling resistance and the bristle stiffness of ObjectContactCylinderTriangle (#3546), a solid cylinder on
#           the infinite plane of a ground triangle, generalized-alpha. (1) Dry rolling resistance: a cylinder rolling
#           on its side with 1 m/s decelerates by 2/3 mu_r g. (2) Viscous rolling resistance: the velocity decays
#           exponentially with the rate 2/3 mu_rv g. (3) A cylinder standing on its cap and spinning about its axis
#           keeps its angular velocity: no drilling resistance. (4) The bristle stiffness: the lying cylinder pushed
#           along its axis by a force below the limit settles at F/(2 k_t), two contact points, and stays; without it
#           the cylinder creeps; (5) above the limit it slides with the Coulomb force. (6) The size of the data node:
#           12, 16 with the plastic overlap, 28 with the bristle, 32 with both; a wrong size is refused;
#           CreateCylinderTriangleContact sizes it. The result is the number of failed checks plus the velocity of (1).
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

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the rolling cylinder

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactCylinderTriangleRollingTest: FAILED: ' + message)
        failed += 1

g, m, r, L = 9.81, 1., 0.1, 0.2
k, d = 1e6, 2e3 #normal contact, of each contact point
mu, vZone = 0.5, 1e-3
triangle = [[-10, -10, 0], [10, -10, 0], [-10, 10, 0]]

def Settings(endTime, h=1e-3):
    s = exu.SimulationSettings()
    s.solution.file.write = False
    s.timeIntegration.verboseMode = 0
    s.timeIntegration.endTime = endTime
    s.timeIntegration.numberOfSteps = int(endTime/h)
    s.timeIntegration.newton.useModifiedNewton = True
    return s

def Cylinder(standing=False, velocity=[0, 0, 0], angularVelocity=[0, 0, 0], force=None, **contactParameters):
    """a solid cylinder on the plane z = 0: lying with its axis along y, or standing; the contact by
    CreateCylinderTriangleContact"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    axis = 2 if standing else 1
    inertia = InertiaCylinder(density=m/(np.pi*r**2*L), length=L, outerRadius=r, axis=axis)
    z0 = (0.5*L - m*g/(3*k)) if standing else (r - m*g/(2*k)) #at rest on three or two points
    body = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0, 0, z0], initialVelocity=velocity,
                               initialAngularVelocity=angularVelocity, gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Cylinder(pAxis=[0, 0, -0.5*L] if standing else [0, -0.5*L, 0],
                                                                   vAxis=[0, 0, L] if standing else [0, L, 0], radius=r,
                                                                   color=graphics.color.orange, nTiles=32, addEdges=True)])
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=4)])
    contact = mbs.CreateCylinderTriangleContact(itemNumbers=[body, oGround], localAxis0=[0, 0, 1] if standing else [0, 1, 0],
                                                cylinderRadius=r, cylinderLength=L, trianglePoints=triangle, infinitePlane=True,
                                                contactStiffness=k, contactDamping=d, frictionProportionalZone=vZone,
                                                **({'dynamicFriction': mu} | contactParameters))
    if force is not None:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0])), loadVector=force))
    mbs.Assemble()
    return SC, mbs, body, contact

J = 0.5*m*r**2 #about the axis
v0 = 1.

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) dry rolling resistance
muR = 0.05
SC, mbs, body, contact = Cylinder(velocity=[v0, 0, 0], angularVelocity=[0, v0/r, 0], rollingFriction=muR)
mbs.SolveDynamic(Settings(1.))
v1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[0]
expected = v0 - 2/3*muR*g*1.
exu.Print('(1) dry rolling: velocity after 1 s', v1, ', expected', expected)
Check(abs(v1 - expected) < 2e-3, 'dry rolling resistance: ' + str(v1) + ' instead of ' + str(expected))
torque = mbs.GetObjectOutput(contact, exu.OutputVariableType.Torque)
exu.Print('    the output Torque', torque)
result = v1

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) viscous rolling resistance
muRv = 0.5
SC, mbs, body, contact = Cylinder(velocity=[v0, 0, 0], angularVelocity=[0, v0/r, 0], rollingViscousFriction=muRv)
mbs.SolveDynamic(Settings(1.))
v1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[0]
expected = v0*cMath.exp(-muRv*r**2*m*g/(J + m*r**2)*1.)
exu.Print('(2) viscous rolling: velocity after 1 s', v1, ', expected', expected)
Check(abs(v1 - expected) < 2e-3, 'viscous rolling resistance: ' + str(v1) + ' instead of ' + str(expected))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a standing cylinder spinning about its axis, without sliding friction: no drilling resistance
omega0 = 10.
SC, mbs, body, contact = Cylinder(standing=True, angularVelocity=[0, 0, omega0], rollingFriction=muR, dynamicFriction=0.)
mbs.SolveDynamic(Settings(0.4))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[2]
exu.Print('(3) standing and spinning: angular velocity after 0.4 s', omega1, ', expected', omega0)
Check(abs(omega1 - omega0) < 1e-5, 'no rolling torque on the cap: ' + str(omega1)) #dry rolling would stop it within 0.1 s

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4), (5) the lying cylinder pushed along its axis, below and above the limit, with and without bristle stiffness
kT, dT = 1e4, 50.
def Pushed(force, **contactParameters):
    SC, mbs, body, contact = Cylinder(force=[0, force, 0], **contactParameters)
    mbs.SolveDynamic(Settings(1.))
    return mbs.GetObjectOutputBody(body, exu.OutputVariableType.Displacement, [0, 0, 0])[1], \
           mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[1]

F = 0.4*mu*m*g
(u, v) = Pushed(F, frictionStiffness=kT, frictionDamping=dT)
exu.Print('(4) stick with the bristle: displacement', u, ', expected', F/(2*kT), ', velocity', v)
#the bristle slips a little in the first steps, while the normal forces of the two points settle
Check(abs(u - F/(2*kT)) < 2e-2*F/(2*kT) and abs(v) < 1e-8, 'the stick of the bristle: ' + str((u, v)))
(u, v) = Pushed(F)
creep = F*vZone/(mu*m*g)
exu.Print('    without the bristle: creep velocity', v, ', expected', creep)
Check(abs(v - creep) < 1e-2*creep, 'the creep without the bristle: ' + str(v))
F = 1.5*mu*m*g
(u, v) = Pushed(F, frictionStiffness=kT, frictionDamping=dT)
expected = (F - mu*m*g)/m*1.
exu.Print('(5) slip with the bristle: velocity after 1 s', v, ', expected', expected)
Check(abs(v - expected) < 1e-2*expected, 'the slip with the bristle: ' + str(v))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the size of the data node
for (parameters, size) in [({}, 12), ({'rollingFriction': 0.1}, 12), ({'contactPlasticityRatio': 0.5}, 16),
                           ({'frictionStiffness': kT}, 28), ({'frictionStiffness': kT, 'contactPlasticityRatio': 0.5}, 32)]:
    SC, mbs, body, contact = Cylinder(**parameters)
    nData = mbs.GetObject(contact)['nodeNumber']
    Check(mbs.GetNode(nData)['numberOfDataCoordinates'] == size, 'CreateCylinderTriangleContact sizes the data node for ' + str(parameters))
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=m, radius=r), referencePosition=[0, 0, r])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.AddObject(ObjectGround()), localPosition=[0, 0, 0]))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0]))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=size + 1, initialCoordinates=[0]*(size + 1)))
    mbs.AddObject(ObjectContactCylinderTriangle(markerNumbers=[mBody, mGround], nodeNumber=nData, cylinderRadius=r, cylinderLength=L,
                  trianglePoints=exu.Vector3DList(triangle), infinitePlane=True, contactStiffness=k, dynamicFriction=mu, **parameters))
    message = ''
    try:
        mbs.Assemble()
    except Exception as e:
        message = str(e)
    Check('must have ' + str(size) + ' coordinates' in message, 'a wrong data size refused for ' + str(parameters) + ': ' + message)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if not testIsActive: #run alone: the cylinder rolling to rest
    SC, mbs, body, contact = Cylinder(velocity=[v0, 0, 0], angularVelocity=[0, v0/r, 0], rollingFriction=muR)
    settings = Settings(3.)
    settings.solution.storeInternal = True #for the SolutionViewer
    settings.solution.file.writePeriod = 0.01
    mbs.SolveDynamic(settings)
    SC.visualizationSettings.view0.scene.drawWorldBasis = True
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

exu.Print('contactCylinderTriangleRollingTest: failed checks =', failed)
exu.sys['testResult'] = failed + result
exu.Print('contactCylinderTriangleRollingTest result =', exu.sys['testResult'])
