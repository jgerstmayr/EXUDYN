#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D share the gap and the forces: an ANCF
#           cable cantilever falls onto a fixed circle and comes to rest on it, once with the frictionless contact and
#           once with the friction contact without friction and damping, both with an offset of the contact (the half
#           thickness of the cable). At rest the two agree (to 1e-6; contact switching lets round-off grow on the way), and
#           with the offset the cable rests higher by about the offset than without it. Run directly, the SolutionViewer shows the frictionless one.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.beams import GenerateBeamElementsAlongLine
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

nSegments = 4
circleRadius = 0.1
def Run(friction, offset):
    """the cantilever onto the circle; the vertical position of the tip at the end and the system"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[graphics.CheckerBoard(point=[0.5, -0.2, -0.01], size=1.6,
                                                                                                         size2=1.2, nTiles=16, nTiles2=12)])))
    cable = ObjectANCFCable2D(massPerLength=1, bendingStiffness=10, axialStiffness=1e4, bendingDamping=1, axialDamping=10)
    beamInfo = GenerateBeamElementsAlongLine(mbs, positionStart=[0, 0, 0], positionEnd=[1, 0, 0], numberOfElements=4, beamTemplate=cable,
                                             gravity=[0, -9.81, 0], groundConstraintsStart=[1, 1, 0, 1])
    mCircle = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0.8, -0.12, 0])))
    for e in beamInfo['elements']:
        mShape = mbs.AddMarker(MarkerBodyCable2DShape(bodyNumber=e, numberOfSegments=nSegments))
        if friction:
            nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3*nSegments, initialCoordinates=[0.1]*nSegments + [0]*2*nSegments))
            mbs.AddObject(ObjectContactFrictionCircleCable2D(markerNumbers=[mCircle, mShape], nodeNumber=nData, numberOfContactSegments=nSegments,
                                                             circleRadius=circleRadius, offset=offset, contactStiffness=1e4))
        else:
            nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=nSegments, initialCoordinates=[0.1]*nSegments))
            mbs.AddObject(ObjectContactCircleCable2D(markerNumbers=[mCircle, mShape], nodeNumber=nData, numberOfContactSegments=nSegments,
                                                     circleRadius=circleRadius, offset=offset, contactStiffness=1e4))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 2.
    settings.timeIntegration.numberOfSteps = 2000
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = 0.01
    mbs.SolveDynamic(settings)
    tip = mbs.GetNodeOutput(beamInfo['nodes'][3], exu.OutputVariableType.Position) #at x=0.75, near the top of the circle
    return (tip[1], SC, mbs)

offset = 0.02
(yFrictionless, SC, mbs) = Run(False, offset)
(yFriction, *rest) = Run(True, offset)
(yNoOffset, *rest) = Run(False, 0.)
exu.Print('the node over the circle: frictionless', yFrictionless, ', friction contact', yFriction, ', without offset', yNoOffset)
checks = [abs(yFriction - yFrictionless) < 1e-6, abs((yFrictionless - yNoOffset)/offset - 1) < 0.2]
exu.Print('checks', checks)

u = sum(checks) + yFrictionless
exu.Print('solution of contactCircleCable2DTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    SC.renderer.Start()
    mbs.SolutionViewer()
    SC.renderer.Stop()
