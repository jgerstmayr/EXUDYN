#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The drawing of ObjectMass1D with a referenceRotation: a mass moving along the axis of its reference
#           rotation, the z-axis, carries a long thin brick along its local x-axis; the drawn brick, read with
#           SC.renderer.GetGraphicsData, lies along the global z-axis and is moved by the coordinate of the node.
#           The result is the drawn extent of the brick along z plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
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
        failed += 1
        exu.Print('mass1DDrawingTest: FAILED:', message)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

(length, offset) = (2., 0.5) #the brick along local x; the coordinate of the node
rotation = RotationMatrixY(-0.5*np.pi) #local x along global z
node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialCoordinates=[offset]))
mbs.AddObject(Mass1D(nodeNumber=node, mass=1., referencePosition=[1., 2., 3.], referenceRotation=rotation,
                     visualization=VMass1D(graphicsData=[graphics.Brick(size=[length, 0.1, 0.1])])))
mbs.Assemble()

triangles = SC.renderer.GetGraphicsData()['triangles']
points = np.array(triangles['points']).reshape(-1, 3)
extent = np.max(points, axis=0) - np.min(points, axis=0)
center = 0.5*(np.max(points, axis=0) + np.min(points, axis=0))
exu.Print('mass1DDrawingTest: the drawn extent', extent, ', the center', center)
Check(abs(extent[2] - length) < 1e-6 and extent[0] < 0.2, 'the brick along the global z-axis: ' + str(extent))
position = mbs.GetObjectOutputBody(0, exu.OutputVariableType.Position, [0, 0, 0])
Check(cMath.norm(center - position) < 1e-6, 'the brick at the position of the mass ' + str(position) + ': ' + str(center))

u = extent[2] + failed
exu.Print('solution of mass1DDrawingTest=', u)
exu.sys['testResult'] = u
