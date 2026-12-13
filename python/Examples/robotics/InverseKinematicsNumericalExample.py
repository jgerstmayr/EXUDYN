#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The numerical inverse kinematics of the UR5 of exudyn.robotics.models: KinematicChain.InverseKinematicsNumerical
#           (Levenberg-Marquardt) finds the joint coordinates of a tool pose, starting from another configuration;
#           the analytic inverse kinematics of the UR geometry gives all solutions of the same pose.
#
# Author:   Peter Manzel (Original implementation); Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2019-07-15
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.robotics.models import ManipulatorUR5, LinkDict2Robot
import numpy as np

robot = LinkDict2Robot(ManipulatorUR5())
chain = robot.GetKinematicChain()

#the target pose is the one of a known configuration, so it is reachable; the solver starts from another one
qTarget = [0.2, -0.9, -0.8, -0.7, 0.6, 1.4]
HTtarget = chain.ToolHT(qTarget)
q0 = [0, -np.pi/4, -np.pi/4, -np.pi/4, np.pi/4, np.pi/2]
(q, success, iterations) = chain.InverseKinematicsNumerical(HTtarget, q0)
exu.Print('success = {} after {} iterations\nq = {} rad'.format(success, iterations, None if q is None else np.round(q, 3)))
if success:
    exu.Print('the error of the tool position:', np.linalg.norm(np.array(chain.ToolHT(q).translation) - HTtarget.translation))

#the analytic inverse kinematics: all configurations of the same pose
for qa in robot.InverseKinematicsAnalytic(HTtarget, qReference=qTarget):
    exu.Print('analytic solution:', np.round(qa, 3))
