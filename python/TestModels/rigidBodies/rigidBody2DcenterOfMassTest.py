#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  mbs.CreateRigidBody(create2D=True) with a center of mass away from the reference point (#3816): a
#           pendulum of a brick whose center of mass lies at [0.5, 0.2, 0] from the joint, as a planar body
#           (ObjectRigidBody2D with centerOfMass, joined by CreateGenericJoint with the planar axes constrained) and as
#           a 3D body with a generic joint that leaves the rotation about z free; the positions of a point of the body
#           agree to the time integration error. A center of mass out of the plane is refused; and the joints of 3D
#           bodies between planar items - CreateRevoluteJoint, CreatePrismaticJoint, CreateSphericalJoint with a
#           constrained z-axis - are refused with the planar alternatives, since their out-of-plane constraints would
#           make the Jacobian singular (#3817). The result is the x-position of the point of the planar body
#           plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('rigidBody2DcenterOfMassTest: FAILED: ' + message)
        failed += 1

inertia = InertiaCuboid(1000, [1, 0.1, 0.1]).Translated([0.5, 0.2, 0])

def Pendulum(planar, show=False):
    """the pendulum about the origin; returns the position of the body point [1, 0, 0] after 1 s"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -0.5, -0.1], size=3)])
    oBody = mbs.CreateRigidBody(inertia=inertia, gravity=[0, -9.81, 0], create2D=planar,
                                graphicsDataList=[graphics.Brick(centerPoint=[0.5, 0.2, 0], size=[1, 0.1, 0.1], color=graphics.color.orange)])
    mbs.CreateGenericJoint(itemNumbers=[oGround, oBody], position=[0, 0, 0],
                           constrainedAxes=[1, 1, 0, 0, 0, 0] if planar else [1, 1, 1, 1, 1, 0])
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 1000
    settings.timeIntegration.endTime = 1
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive and show
    mbs.SolveDynamic(settings)
    if not testIsActive and show:
        SC.visualizationSettings.view0.scene.drawWorldBasis = True
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    return np.array(mbs.GetObjectOutputBody(oBody, exu.OutputVariableType.Position, [1, 0, 0]))

pointPlanar = Pendulum(True, show=True)
point3D = Pendulum(False)
exu.Print('the point of the planar body', pointPlanar, ', of the 3D body', point3D)
Check(cMath.norm(pointPlanar - point3D) < 1e-5, 'the planar body with its center of mass against the 3D body')
Check(cMath.norm(pointPlanar - [1, 0, 0]) > 0.1, 'the pendulum moves')

#the errors: a center of mass out of the plane, and the joints of 3D bodies between planar items
def Message(function):
    try:
        function()
    except ValueError as error:
        return str(error)
    return ''

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oPlanar = mbs.CreateRigidBody(inertia=inertia, create2D=True)
oPoint = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=1, create2D=True)
oBody3D = mbs.CreateRigidBody(inertia=inertia, referencePosition=[2, 0, 0])
if not exu.__useExudynFast: #the fast module does not check arguments
    messages = {'center of mass': Message(lambda: mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [1, 0.1, 0.1]).Translated([0, 0, 0.1]), create2D=True)),
                'revolute': Message(lambda: mbs.CreateRevoluteJoint(itemNumbers=[oGround, oPlanar], position=[0, 0, 0], axis=[0, 0, 1])),
                'prismatic': Message(lambda: mbs.CreatePrismaticJoint(itemNumbers=[oPlanar, oPoint], position=[1, 0, 0], axis=[1, 0, 0])),
                'spherical': Message(lambda: mbs.CreateSphericalJoint(itemNumbers=[oPlanar, oPoint], position=[1, 0, 0]))}
    for (case, message) in messages.items():
        exu.Print(case + ':', message)
    Check('plane of motion' in messages['center of mass'], 'a center of mass out of the plane')
    Check('ObjectJointRevolute2D' in messages['revolute'] and 'constrainedAxes=[1,1,0,0,0,0]' in messages['revolute'], 'the revolute joint of planar bodies')
    Check('ObjectJointPrismatic2D' in messages['prismatic'], 'the prismatic joint of planar bodies')
    Check('constrainedAxes=[1,1,0]' in messages['spherical'], 'the spherical joint of planar bodies')
    #allowed: a spherical joint free in z, and a revolute joint between 3D bodies
    Check(Message(lambda: mbs.CreateSphericalJoint(itemNumbers=[oPlanar, oPoint], position=[1, 0, 0], constrainedAxes=[1, 1, 0])) == '', 'the planar spherical joint')
    Check(Message(lambda: mbs.CreateRevoluteJoint(itemNumbers=[oGround, oBody3D], position=[2, 0, 0], axis=[0, 0, 1])) == '', 'the revolute joint of a 3D body')

exu.Print('failed checks:', failed)
u = pointPlanar[0] + failed
exu.Print('solution of rigidBody2DcenterOfMassTest=', u)
exu.sys['testResult'] = u
