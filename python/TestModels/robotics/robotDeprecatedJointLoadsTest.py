#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The joint loads of Robot.CreateRedundantCoordinateMBS, deprecated in 1.13 and removed (#3361): the model
#           has no loads on the joints, and the removed arguments createJointTorqueLoads and jointLoadUserFunctionList
#           raise a TypeError; Robot.SetControl actuates the joints. The result is the number of loads and the sum of
#           the checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.robotics.models import ManipulatorPuma560, LinkDict2Robot

testIsActive = exu.sys.get('testIsActive', False)

def NumberOfLoads(**arguments):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.AddObject(ObjectGround())))
    robotDict = LinkDict2Robot(ManipulatorPuma560()).CreateRedundantCoordinateMBS(mbs, baseMarker=baseMarker, **arguments)
    return mbs.systemData.NumberOfLoads(), robotDict

(without, robotDict) = NumberOfLoads()
checks = ['jointTorque0List' not in robotDict, len(robotDict['unitTorque0List']) == 6]
for removed in [{'createJointTorqueLoads': True}, {'jointLoadUserFunctionList': [lambda mbs, t, load: load]*6}]:
    try:
        NumberOfLoads(**removed)
        checks.append(False)
    except TypeError:
        checks.append(True)

u = sum(checks) + without
exu.Print('loads', without, ', checks:', checks)
exu.Print('solution of robotDeprecatedJointLoadsTest=', u)
exu.sys['testResult'] = u #4: no loads, 4 checks
