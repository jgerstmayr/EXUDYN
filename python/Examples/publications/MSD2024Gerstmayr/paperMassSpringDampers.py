#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  the chain of mass-spring-dampers of the Exudyn paper, ported from
#           supplementary/testfilesMultithreading/parameterVariationTests.py (V1.6.0) to the current API: a 1D chain,
#           the first spring fixed to ground, a load of 10 N on the last mass; the variation runs serially (the paper:
#           useMultiProcessing=False), graphics and plots are removed
#
# Paper:    masses 1..10000, 100000 steps, tEnd=100 s, generalized-alpha (rho=1), modified Newton, dense below 20
#           masses, EigenSparse from 20; threads 1,4,8,12,14; sys.exudynFast=True
#
# Usage:    python paperMassSpringDampers.py --sizes 1,10,100 --threads 1,4 [--stepFactor 0.1] [--fast] [--quick]
#
# Study:    the performance section of
#           J. Gerstmayr, Exudyn - a C++-based Python package for flexible multibody systems, Multibody System
#           Dynamics 60, 533-561 (2024), https://doi.org/10.1007/s11044-023-09937-1
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-12-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys, os, argparse
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paperCommon as pc

parser = argparse.ArgumentParser(description='Exudyn paper: a chain of mass-spring-dampers')
parser.add_argument('--sizes', type=str, default='', help='numbers of masses, comma separated; default: the paper list')
parser.add_argument('--stepFactor', type=float, default=1.,
                    help='factor on the number of steps AND the end time (step size kept); paper: 1')
args = pc.ParseArguments(parser, 'paperMassSpringDampers')

import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface, rigidBodyUtilities, basicUtilities

paperSizes = [1,2,5,10,20,50,100,200,500,1000,2000,10000]

SC = exu.SystemContainer()
mbs = SC.AddSystem()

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

    simulationSettings = exu.SimulationSettings()
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = 1
    simulationSettings.timeIntegration.numberOfSteps = int(100000*stepFactor) #paper: 100000 steps, 100 s
    simulationSettings.timeIntegration.endTime = 100*stepFactor
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    simulationSettings.timeIntegration.verboseMode = args.verbose
    simulationSettings.show.computationTime = True #paper: displayComputationTime=True (no effect with the fast module)
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no damping
    if N >= 20:
        simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    pc.SetThreads(simulationSettings, numberOfThreads, args)
    pc.SetLowerLimits(simulationSettings)

    res = pc.TimedSolve(mbs, simulationSettings)
    res['checkValues'] = {'lastMassDisplacement': float(np.atleast_1d(mbs.GetNodeOutput(N, exu.OutputVariableType.Coordinates))[0]),
                          'staticReference': N*10/spring}
    res['system'] = pc.SystemSize(mbs)
    return res

if __name__ == '__main__':
    sizes = pc.IntList(args.sizes) if args.sizes else paperSizes
    stepFactor = args.stepFactor
    if args.quick:
        sizes = sizes[:2] if args.sizes else [1, 20]
        stepFactor = 0.01 #1000 steps
    print('Exudyn', exu.config.Version(True), '| masses', sizes, '| threads', args.threadsList,
          '| fast module', bool(sys.exudynFast), flush=True)
    runs = []
    pc.WriteResults(args, exu, 'MassSpringDampers', runs)
    for nt in args.threadsList:
        for size in sizes:
            for rep in range(args.repeat):
                r = MassSpringDamper(size, nt, stepFactor)
                r.update({'size': size, 'threads': nt, 'repetition': rep, 'stepFactor': stepFactor})
                runs.append(r)
                pc.PrintRun(r)
                pc.WriteResults(args, exu, 'MassSpringDampers', runs)
    print('results written to', args.out)
