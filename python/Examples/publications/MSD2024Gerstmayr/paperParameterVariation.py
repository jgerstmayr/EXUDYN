#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  port of supplementary/testfilesMultithreading/parameterVariationTests.py (Exudyn paper, V1.6.0)
#           to the current API: mass-spring-damper chain ('msd'), Puma560 robots with redundant
#           coordinates ('robots', generalized-alpha) and robots as KinematicTree ('robotsKT', RK44);
#           the model physics is that of the paper; graphics, plots and ParameterVariation are removed
#           (the paper ran the variation serially, useMultiProcessing=False)
#
# Paper:    msd:      masses 1..10000, 100000 steps, tEnd=100 s, generalized-alpha (rho=1), modified Newton,
#                     dense below 20 masses, EigenSparse from 20; threads 1,4,8,12,14; sys.exudynFast=True
#           robots:   robots 1..500, 1000 steps, tEnd=1 s, generalized-alpha (rho=1), EigenSparse
#           robotsKT: robots 1..500, 1000 steps, tEnd=1 s, RK44, computeMassMatrixInversePerBody
#
# Usage:    python paperParameterVariation.py --case msd --sizes 1,10,100 --threads 1,4 [--fast] [--quick]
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

parser = argparse.ArgumentParser(description='Exudyn paper: mass-spring-dampers and robots')
parser.add_argument('--case', type=str, default='msd', choices=['msd', 'robots', 'robotsKT'])
parser.add_argument('--sizes', type=str, default='', help='masses or robots, comma separated; default: the paper list')
parser.add_argument('--stepFactor', type=float, default=1.,
                    help='factor on the number of steps AND the end time (step size kept); paper: 1')
args = pc.ParseArguments(parser, 'paperParameterVariation_' + parser.parse_known_args()[0].case)

import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface, rigidBodyUtilities, basicUtilities
from exudyn.robotics import Robot, RobotBase, RobotTool, RobotLink, VRobotBase, VRobotTool, VRobotLink, StdDH2HT
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration
from exudyn.robotics.models import ManipulatorPuma560
from math import sqrt, pi

paperSizes = {'msd': [1,2,5,10,20,50,100,200,500,1000,2000,10000],
              'robots': [1,2,5,10,20,50,100,200,500],
              'robotsKT': [1,2,5,10,20,50,100,200,500]}

SC = exu.SystemContainer()
mbs = SC.AddSystem()

def SetParallel(simulationSettings, numberOfThreads):
    pc.SetThreads(simulationSettings, numberOfThreads, args)
    #the paper sets all lower limits to 1: "needed to activate multithreading for all sizes"
    simulationSettings.parallel.multithreadedLowerLimitResiduals = 1
    simulationSettings.parallel.multithreadedLowerLimitMassMatrices = 1
    simulationSettings.parallel.multithreadedLowerLimitJacobians = 1
    simulationSettings.parallel.multithreadedLowerLimitLoads = 1

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def MassSpringDamper(N, numberOfThreads, stepFactor):
    """1D chain of N mass-spring-dampers, the first spring fixed to ground, load 10 N on the last mass"""
    mbs.Reset()
    lSpring = 0.2
    spring = 800    #stiffness
    mass = 1
    damper = 2

    nGround = mbs.AddNode(NodePointGround(referenceCoordinates=[0,0,0]))
    mbs.AddObject(ObjectGround())
    groundMarker = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    prevMarker = groundMarker
    for i in range(N):
        node = mbs.AddNode(Node1D(referenceCoordinates=[lSpring*(1+i)], initialCoordinates=[0.], initialVelocities=[0.]))
        mbs.AddObject(Mass1D(nodeNumber=node, mass=mass, referencePosition=[0,0,0]))
        nodeMarker = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
        mbs.AddObject(CoordinateSpringDamper(markerNumbers=[prevMarker, nodeMarker], stiffness=spring, damping=damper))
        prevMarker = nodeMarker
    mbs.AddLoad(LoadCoordinate(markerNumber=nodeMarker, load=10))
    mbs.Assemble()

    ff = 100 #paper: 100 = accurate (100000 steps, 100 s)
    steps = int(1000*ff*stepFactor)
    tEnd = 1*ff*stepFactor

    simulationSettings = exu.SimulationSettings()
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = 1
    simulationSettings.timeIntegration.numberOfSteps = steps
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    simulationSettings.timeIntegration.verboseMode = args.verbose
    simulationSettings.show.computationTime = True #paper: displayComputationTime=True (no effect with the fast module)
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no damping
    if N >= 20:
        simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    SetParallel(simulationSettings, numberOfThreads)

    res = pc.TimedSolve(mbs, simulationSettings)
    res['checkValues'] = {'lastMassDisplacement': float(np.atleast_1d(mbs.GetNodeOutput(N, exu.OutputVariableType.Coordinates))[0]),
                          'staticReference': N*10/spring}
    res['system'] = pc.SystemSize(mbs)
    return res

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Robots(N, numberOfThreads, useKinematicTree, stepFactor):
    """N uncoupled Puma560 robots driven by PD controllers (spring-dampers) along constant-acceleration trajectories"""
    mbs.Reset()
    gravity = [0,0,-9.81]
    dist = 1.4
    Nx = int(sqrt(N))

    mbs.AddObject(ObjectGround())

    robotDef = ManipulatorPuma560() #get dictionary that defines kinematics
    robotDef['links'][0]['inertia'] = np.diag([1e-4,0.35,1e-4]) #as in the paper
    #the inertia of link 2 of ManipulatorPuma560 changed after V1.6.0 (Izz 0.0125 -> 0.025); the V1.6.0 value keeps the paper's model
    robotDef['links'][2]['inertia'] = np.diag([0.066, 0.086, 0.0125])
    fc = 0.5
    Pcontrol = fc*np.array([40000, 40000, 40000, 100, 100, 10])
    Dcontrol = fc*np.array([400,   400,   100,   1,   1,   0.1])

    oKTrobotList = []
    q0list = []
    robotDicts = []
    for iRobot in range(N):
        xOff = (iRobot%Nx) * dist
        yOff = int(iRobot/Nx)*dist
        pBase = np.array([xOff,yOff,0.4])

        robot = Robot(gravity=gravity,
                      base = RobotBase(HT=HTtranslate(pBase), visualization=VRobotBase(graphicsData=[])),
                      tool = RobotTool(HT=HTtranslate([0,0,0]), visualization=VRobotTool(graphicsData=[])),
                      referenceConfiguration = []) #referenceConfiguration created with 0s automatically
        for cnt, link in enumerate(robotDef['links']):
            robot.AddLink(RobotLink(mass=link['mass'], COM=link['COM'], inertia=link['inertia'],
                                    localHT=StdDH2HT(link['stdDH']),
                                    PDcontrol=(Pcontrol[cnt], Dcontrol[cnt]),
                                    visualization=VRobotLink(showCOM=False, showMBSjoint=False)))

        vOff = 0*np.array([0,0,0,0,0,0])
        q0 = [       0, 0.5*pi, 0.8*pi,0,0,0]
        q1 = [-0.35*pi, 0.5*pi, 1.5*pi,0,0,0] #absolute angles, controlled
        q2 = [-0.35*pi,   1*pi, 1.0*pi,0,0,0]
        q3 = [-0.35*pi,0.25*pi,1.25*pi,0,0,0]
        robot.referenceConfiguration = vOff+q0

        robotTrajectory = Trajectory(initialCoordinates=q0, initialTime=0.)
        robotTrajectory.Add(ProfileConstantAcceleration(q1,0.5))
        robotTrajectory.Add(ProfileConstantAcceleration(q2,0.5))
        robotTrajectory.Add(ProfileConstantAcceleration(q3,0.5))

        q0list += [vOff]
        if useKinematicTree:
            robotDict = robot.CreateKinematicTree(mbs)
            oKTrobot = robotDict['objectKinematicTree']
            oKTrobotList += [oKTrobot]
            mbs.SetObjectParameter(oKTrobot, 'jointPositionOffsetVector', vOff+q0)
        else:
            objectGroundBase = mbs.AddObject(ObjectGround(referencePosition=HT2translation(robot.GetBaseHT())))
            baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGroundBase))
            robotDict = robot.CreateRedundantCoordinateMBS(mbs, baseMarker=baseMarker) #paper: createJointTorqueLoads=False (now the default)
            robotDicts += [robotDict]
            torsionalSDlist = robotDict['springDamperList']
            for k in range(len(vOff)):
                mbs.SetObjectParameter(torsionalSDlist[k], 'offset', q0[k]+vOff[k])

    def PreStepUF(mbs, t):
        if int(t*1000)%10 != 0: return True #reduce Python part (as in the paper)
        [u,v,a] = robotTrajectory.Evaluate(t)
        if useKinematicTree:
            for i, oKTrobot in enumerate(oKTrobotList):
                mbs.SetObjectParameter(oKTrobot, 'jointPositionOffsetVector', list(u+q0list[i]))
                mbs.SetObjectParameter(oKTrobot, 'jointVelocityOffsetVector', v)
        else:
            for i in range(len(q0list)):
                vOff = q0list[i]
                torsionalSDlist = robotDicts[i]['springDamperList']
                for k in range(len(vOff)):
                    tsd = torsionalSDlist[k]
                    mbs.SetObjectParameter(tsd, 'offset', u[k]+vOff[k])
                    mbs.SetObjectParameter(tsd, 'velocityOffset', v[k])
        return True

    mbs.SetPreStepUserFunction(PreStepUF)
    mbs.Assemble()

    ff = 10 #paper: 10 (1000 steps, 1 s)
    steps = int(100*ff*stepFactor)
    tEnd = 0.1*ff*stepFactor

    simulationSettings = exu.SimulationSettings()
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = 1
    simulationSettings.timeIntegration.numberOfSteps = steps
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    simulationSettings.timeIntegration.verboseMode = args.verbose
    simulationSettings.show.computationTime = True
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no damping
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse #always sparse
    SetParallel(simulationSettings, numberOfThreads)

    if useKinematicTree:
        simulationSettings.timeIntegration.explicit.computeMassMatrixInversePerBody = True
        simulationSettings.timeIntegration.explicit.computeEndOfStepAccelerations = False
        res = pc.TimedSolve(mbs, simulationSettings, solverType=exu.DynamicSolverType.RK44)
        q = mbs.GetNodeOutput(robotDict['nodeGeneric'], exu.OutputVariableType.Coordinates) #last robot
        #the node coordinates of the KinematicTree are relative to robot.referenceConfiguration (q0); add it for the absolute angles
        qLast = [float(x) for x in np.array(q) + np.array(robot.referenceConfiguration)]
    else:
        res = pc.TimedSolve(mbs, simulationSettings)
        qLast = [float(mbs.GetObjectOutput(tsd, exu.OutputVariableType.Rotation)) for tsd in robotDicts[-1]['springDamperList']]
    [u,v,a] = robotTrajectory.Evaluate(tEnd)
    res['checkValues'] = {'jointAnglesLastRobot': qLast, 'trajectoryAtEnd': [float(x) for x in u]}
    res['system'] = pc.SystemSize(mbs)
    return res

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if __name__ == '__main__':
    sizes = pc.IntList(args.sizes) if args.sizes else paperSizes[args.case]
    stepFactor = args.stepFactor
    if args.quick:
        sizes = sizes[:2] if args.sizes else [1, 20]
        stepFactor = 0.01 if args.case == 'msd' else 0.05 #1000 steps (msd) / 50 steps (robots)
    experiment = {'msd': 'MassSpringDampers', 'robots': 'Robots (redundant coordinates)',
                  'robotsKT': 'Robots (KinematicTree)'}[args.case]
    print('Exudyn', exu.config.Version(True), '| case', args.case, '| sizes', sizes, '| threads', args.threadsList,
          '| fast module', bool(sys.exudynFast), flush=True)
    runs = []
    pc.WriteResults(args, exu, experiment, runs)
    for nt in args.threadsList:
        for size in sizes:
            for rep in range(args.repeat):
                if args.case == 'msd':
                    r = MassSpringDamper(size, nt, stepFactor)
                else:
                    r = Robots(size, nt, args.case == 'robotsKT', stepFactor)
                r.update({'size': size, 'threads': nt, 'repetition': rep, 'stepFactor': stepFactor})
                runs.append(r)
                pc.PrintRun(r)
                pc.WriteResults(args, exu, experiment, runs)
    print('results written to', args.out)
