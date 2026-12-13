#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  port of supplementary/supercomputer/particlesSiloMT.py (Exudyn paper, V1.5.118.dev1 on LEO5):
#           spherical rigid particles (rotation vector nodes) falling into a silo of triangles, GeneralContact
#           with friction, explicit Euler, h=1e-4; graphics removed
#
# Paper:    Table 'tab_resultsParticlesSilo': 100000 particles, tEnd=2 s (20000 steps), search tree 24^3=13824 cells,
#           2x32-core Xeon 8358, threads 1..64 (1 thread: 7142 s); the regular module (the fast one failed to load);
#           the slurm log gives tCPU at intermediate steps, e.g. 1 thread: 196 s at step 1007, 396 s at step 2007
#
# Usage:    python paperParticlesSilo.py --particles 100000 --tEnd 0.1 --threads 1,2,4 [--quick]
#           sizes below 32000 particles use the smaller geometry branch of the paper script (row=16, ss=16)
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

import sys, os, argparse, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paperCommon as pc

parser = argparse.ArgumentParser(description='Exudyn paper: particles in a silo')
parser.add_argument('--particles', type=int, default=100000, help='number of particles (paper: 100000)')
parser.add_argument('--tEnd', type=float, default=0.1, help='end time (paper: 2 s = 20000 steps)')
parser.add_argument('--computationTime', type=int, default=1, help='show.computationTime (paper: 1)')
args = pc.ParseArguments(parser, 'paperParticlesSilo')

import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.graphicsDataUtilities import RefineMesh

nMasses = args.particles
tEnd = args.tEnd
if args.quick:
    nMasses = 2000
    tEnd = 0.002 #20 steps

tStart = time.perf_counter()
SC = exu.SystemContainer()
mbs = SC.AddSystem()

nGround = mbs.AddNode(NodePointGround(referenceCoordinates=[0,0,0]))
np.random.seed(1) #always get same results

useRigidBody = True
L = 1
row = 8*2
a = L*0.5*0.5
h= 0.0001
m = 0.05
ss=16
holeRad = 3*a
if nMasses >= 4000*8:
    a*=0.4
    row=40
    ss = 24
    holeRad *= 1.4

radius = 0.5*a
t = 0.5*a
k = 8e4*2
d = 0.001*k*4*0.5*0.2
frictionCoeff = 0.5

gContact = mbs.AddGeneralContact()
gContact.verboseMode = 1
gContact.SetFrictionPairings(frictionCoeff*np.eye(1))
gContact.SetSearchTreeCellSize(numberOfCells=[ss,ss,ss])
gContact.resetSearchTreeInterval = 1000

#ground: floor and four walls
LL=6*L
p0 = np.array([0,0,-0.5*t])
color4wall = [0.6,0.6,0.6,0.5]
addNormals = False
hw=10*a
gFloor = graphics.Brick(p0,[LL,LL,t],graphics.color.steelblue,addNormals)
gFloor = graphics.MergeTriangleLists(gFloor, graphics.Brick(p0+[-0.5*LL,0,0.5*hw],[t,LL,hw],color4wall,addNormals))
gFloor = graphics.MergeTriangleLists(gFloor, graphics.Brick(p0+[ 0.5*LL,0,0.5*hw],[t,LL,hw],color4wall,addNormals))
gFloor = graphics.MergeTriangleLists(gFloor, graphics.Brick(p0+[0,-0.5*LL,0.5*hw],[LL,t,hw],color4wall,addNormals))
gFloor = graphics.MergeTriangleLists(gFloor, graphics.Brick(p0+[0, 0.5*LL,0.5*hw],[LL,t,hw],color4wall,addNormals))

nGround = mbs.AddNode(NodePointGround(referenceCoordinates=[0,0,0] ))
mGround = mbs.AddMarker(MarkerNodeRigid(nodeNumber=nGround))

[meshPoints, meshTrigs] = graphics.ToPointsAndTrigs(gFloor)
gContact.AddTrianglesRigidBodyBased(rigidBodyMarkerIndex=mGround, contactStiffness=k, contactDamping=d, frictionMaterialIndex=0,
                                    pointList=meshPoints,  triangleList=meshTrigs)

for i in range(nMasses):
    iz = int(i/(row*row))
    ix = i%row
    iy = int(i/row)%row
    if iz % 2 == 1:
        ix+=0.5
        iy+=0.5
    offz = 5*L+0.5*a+iz*a*0.74
    offx = -0.6*a-row*0.5*a + (ix+1)*a
    offy = -0.6*a-row*0.5*a + (iy+1)*a

    valueRand = np.random.random(1)[0]
    rFact = 0.2 #random part
    gRad = radius*(1-rFact+rFact*valueRand)
    v0 = [0,0,-2]
    pRef = [offx,offy,offz]

    RBinertia = InertiaSphere(m, radius)
    dictMass = mbs.CreateRigidBody(inertia=RBinertia, nodeType=exu.NodeType.RotationRotationVector,
                                   referencePosition=pRef, initialVelocity=v0,
                                   returnDict=True, show=False)
    nMass = dictMass['nodeNumber']
    mThis = mbs.AddMarker(MarkerNodeRigid(nodeNumber=nMass))
    mbs.AddLoad(Force(markerNumber=mThis, loadVector= [0,0,-m*9.81]))
    gContact.AddSphereWithMarker(mThis, radius=gRad, contactStiffness=k, contactDamping=d, frictionMaterialIndex=0)

def SolidOfRevolutionV160(pAxis, vAxis, contour, nTiles):
    """points and triangles of GraphicsDataSolidOfRevolution of V1.6.0 (2 triangles per tile); the current
    graphics.SolidOfRevolution covers the same surface with twice the triangles, which changes the contact search"""
    p0 = np.array(pAxis, dtype=float)
    [v,n1,n2] = ComputeOrthonormalBasisVectors(vAxis)
    points = []
    for j in range(len(contour)-1):
        pc0 = np.array(contour[j])
        pc1 = np.array(contour[j+1])
        points0 = []
        points1 = []
        for i in range(nTiles):
            phi = i*2*np.pi/nTiles
            points0 += [p0 + pc0[1]*np.sin(phi)*n1 + pc0[1]*np.cos(phi)*n2 + pc0[0]*v]
            points1 += [p0 + pc1[1]*np.sin(phi)*n1 + pc1[1]*np.cos(phi)*n2 + pc1[0]*v]
        points += points0 + points1
    triangles = []
    n = nTiles
    for j in range(len(contour)-1):
        k = j*2*n
        for i in range(nTiles):
            if i < nTiles-1:
                triangles += [np.array([i+k,n+i+k+1,n+i+k]), np.array([i+k,i+1+k,n+i+k+1])]
            else:
                triangles += [np.array([i+k,n+k,n+i+k]), np.array([i+k,k,n+k])]
    return [points, triangles]

#silo
SR = 3.1*L
SH = 2*L
SH2 = 1*L #hole
SR2 = holeRad
ST = 0.25*L
contour=np.array([[0,SR2],[0,SR2+ST],[SH2-ST,SR2+ST],[2*SH2-ST,SR+ST],[2*SH2+SH,SR+ST],
                  [2*SH2+SH,SR],[2*SH2,SR],[SH2,SR2],[0,SR2]])
contour = list(contour)
contour.reverse()
[meshPoints, meshTrigs] = SolidOfRevolutionV160(pAxis=[0,0,3*L], vAxis=[0,0,1], contour=contour, nTiles = 32)
[meshPoints, meshTrigs] = RefineMesh(meshPoints, meshTrigs) #smaller triangles for the search tree
[meshPoints, meshTrigs] = RefineMesh(meshPoints, meshTrigs)
nMeshPoints = len(meshPoints) #V1.5.118: 5120
gContact.AddTrianglesRigidBodyBased(rigidBodyMarkerIndex=mGround, contactStiffness=k, contactDamping=d, frictionMaterialIndex=0,
                                    pointList=meshPoints,  triangleList=meshTrigs)
oGround=mbs.AddObject(ObjectGround(referencePosition= [0,0,0]))

mbs.Assemble()
tCreate = time.perf_counter() - tStart

simulationSettings = exu.SimulationSettings()
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.stepInformation += 32 #CPU time spent
simulationSettings.show.computationTime = bool(args.computationTime)
simulationSettings.timeIntegration.verboseMode = args.verbose
simulationSettings.timeIntegration.explicit.computeMassMatrixInversePerBody = True
simulationSettings.timeIntegration.explicit.computeEndOfStepAccelerations = False
simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/h))
simulationSettings.timeIntegration.endTime = tEnd

if __name__ == '__main__':
    print('Exudyn', exu.config.Version(True), '| particles', nMasses, '| search tree', ss**3, '| mesh points', nMeshPoints,
          '| steps', simulationSettings.timeIntegration.numberOfSteps, '| threads', args.threadsList,
          '| fast module', bool(sys.exudynFast), '| model created in %.1f s' % tCreate, flush=True)
    runs = []
    extra = {'modelCreationTime': tCreate, 'searchTreeCells': ss**3, 'meshPoints': nMeshPoints,
             'particleNodeType': mbs.GetNode(nMass)['nodeType']}
    print('particle node type:', extra['particleNodeType'])
    pc.WriteResults(args, exu, 'ParticlesSilo', runs, extra)
    for nt in args.threadsList:
        for rep in range(args.repeat):
            pc.SetThreads(simulationSettings, nt, args)
            mbs.Assemble() #as in the paper: every run starts from the initial state
            r = pc.TimedSolve(mbs, simulationSettings, solverType=exu.DynamicSolverType.ExplicitEuler)
            zMin = float(np.min(mbs.systemData.GetODE2Coordinates()[2::6]))
            r.update({'size': nMasses, 'threads': nt, 'repetition': rep, 'tEnd': tEnd,
                      'checkValues': {'lowestParticleZdisplacement': zMin}, 'system': pc.SystemSize(mbs)})
            runs.append(r)
            pc.PrintRun(r)
            pc.WriteResults(args, exu, 'ParticlesSilo', runs, extra)
    print('results written to', args.out)
