#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  port of supplementary/testfilesMultithreading/PARTS_ATEs_moving_graphics.py (Exudyn paper, V1.6.0):
#           cellular robot PARTS, planar rigid bodies, revolute and prismatic joints, implicit Newmark (index 2),
#           modified Newton, EigenSparse; the graphics are removed (they do not enter the equations)
#
# Paper:    Table 'tab_PARTS', micro-threading, range checks (exudynFast=False), show computation time on:
#           small = 4x2 tiles (16 triangles, 288 rigid bodies, 1641 unknowns), 2000 steps, tEnd=20 s
#           large = 4x4 tiles (32 triangles, 576 rigid bodies, 3281 unknowns), 1000 steps, tEnd=20 s
#           threads 1,4,8,10,12; V1.6.0: 11661 Newton iterations and 2 Jacobians for the small system
#
# Usage:    python paperPARTS.py --size small --threads 1,4,8 [--quick]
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

parser = argparse.ArgumentParser(description='Exudyn paper: PARTS cellular robot')
parser.add_argument('--size', type=str, default='small', help='small (4x2), large (4x4) or both: small,large')
parser.add_argument('--stepFactor', type=float, default=1., help='factor on steps and end time (step size kept)')
parser.add_argument('--computationTime', type=int, default=1, help='show.computationTime (paper: 1)')
args = pc.ParseArguments(parser, 'paperPARTS')

import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities

L1 = 38e-3
L2 = 29e-3
L3 = 8e-3
L4 = 10e-3
psi = np.arctan(L3/L1) #11.9 deg
CE = L3/np.sin(psi)    #38.8e-3

def RotZVec(angleRad, vec):
    Rz = np.array([[np.cos(angleRad),-np.sin(angleRad)],
                   [np.sin(angleRad), np.cos(angleRad)]])
    return np.dot(Rz, np.array(vec))

def centreM(vec1, vec2):
    return (vec1+vec2)/2

def CreateModel(mbs, nx, ny):
    def SixBarLinkage(P00, theta, alphaMean):
        massRigid = 1e0
        inertiaRigid = 3.3e1
        P01=[0,0]
        P1=[L1,0]
        P2=[L1+L2,0]
        P3=[L1,L3]
        P4=[L1+L2,L3]
        P5=[L1+CE*np.cos(alphaMean-psi),L3+CE*np.sin(alphaMean-psi)]
        P6=[L1+L2+CE*np.cos(alphaMean-psi),L3+CE*np.sin(alphaMean-psi)]
        P7=[L1+CE*np.cos(alphaMean-psi)+L2*np.cos(alphaMean),L3+CE*np.sin(alphaMean-psi)+L2*np.sin(alphaMean)]
        P8=[CE*np.cos(alphaMean-psi),CE*np.sin(alphaMean-psi)]
        P9=[CE*np.cos(alphaMean-psi)+L2*np.cos(alphaMean),CE*np.sin(alphaMean-psi)+L2*np.sin(alphaMean)]
        P10=[L1*np.cos(alphaMean),L1*np.sin(alphaMean)]
        P11=[(L1+L2)*np.cos(alphaMean),(L1+L2)*np.sin(alphaMean)]
        PList=[P01,P1,P2,P3,P4,P5,P6,P7,P8,P9,P10,P11]

        P53=list(np.array(PList[3])-np.array(PList[5]))
        P56=list(np.array(PList[6])-np.array(PList[5]))
        P57=list(np.array(PList[7])-np.array(PList[5]))
        P58=list(np.array(PList[8])-np.array(PList[5]))

        pT=[]
        for x in range(len(PList)):
            pT+=[list(RotZVec(theta,np.array(PList[x]))+P00)]

        M0=list(centreM(np.array(pT[4]), np.array(pT[3])))
        M2=list(centreM(np.array(pT[6]), np.array(pT[4])))
        M5=list(centreM(np.array(pT[7]), np.array(pT[9])))
        M7=list(centreM(np.array(pT[9]), np.array(pT[8])))

        def Body(refCoords):
            n = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=refCoords, initialVelocities=[0.,0.,0.]))
            o = mbs.AddObject(ObjectRigidBody2D(mass=massRigid, inertia=inertiaRigid, nodeNumber=n))
            return n, o

        nRigid0, oRigid0 = Body(M0+[theta])
        mR01 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid0, localPosition=[-L2/2,0.,0.]))
        mR02 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid0, localPosition=[L2/2,0.,0.]))

        nRigid1, oRigid1 = Body(pT[5]+[0.+theta])
        mR1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid1, localPosition=P53+[0.]))
        mR2 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid1, localPosition=P57+[0.]))
        mR15 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid1, localPosition=[0.,0.,0.]))

        nRigid2, oRigid2 = Body(M2+[alphaMean-psi+theta])
        mR3 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid2, localPosition=[-CE/2,0.,0]))
        mR4 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid2, localPosition=[CE/2,0.,0]))

        nRigid5, oRigid5 = Body(M5+[psi+theta])
        mR9 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid5, localPosition=[-CE/2,0.,0]))
        mR10 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid5, localPosition=[CE/2,0.,0]))

        nRigid6, oRigid6 = Body(pT[5]+[0.+theta])
        mR11 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid6, localPosition=P58+[0.]))
        mR12 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid6, localPosition=P56+[0.]))
        mR65 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid6, localPosition=[0.,0.,0.]))

        nRigid7, oRigid7 = Body(M7+[alphaMean+theta])
        mR13 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid7, localPosition=[-L2/2,0.,0.]))
        mR14 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid7, localPosition=[L2/2,0.,0.]))

        mC1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid0, localPosition=[-L2/2-L4,-L3,0.]))
        mC2 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid7, localPosition=[-L2/2-L4,L3,0.]))

        mP02 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oRigid0, localHT=exu.HT(translation=[L2/2,0.,0.])))
        mP14 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oRigid7, localHT=exu.HT(translation=[L2/2,0.,0.])))

        for mm in [[mR01,mR1],[mR02,mR3],[mR10,mR2],[mR14,mR9],[mR13,mR11],[mR15,mR65],[mR4,mR12]]:
            mbs.AddObject(RevoluteJoint2D(markerNumbers=mm, visualization=VRevoluteJoint2D(show=False)))

        return {"markersForPrismaticJoints":[mP02,mP14],"markersForConnectors":[mC1,mC2],
                "markers":[mR1,mR3,mR9,mR01,mR02],"coordinatePoints":pT,"objects":[oRigid0,oRigid7],"nodes":[nRigid0,nRigid7]}

    def ATC(A,B,C):
        AB=(np.array(B)-np.array(A))
        offsetAngle=np.arctan2(AB[1],AB[0])
        a=np.linalg.norm(np.array(C)-np.array(B))
        b=np.linalg.norm(np.array(C)-np.array(A))
        c=np.linalg.norm(np.array(B)-np.array(A))
        alpha=np.arccos((np.square(b)+np.square(c)-np.square(a))/(2*b*c))
        beta=np.arccos((np.square(a)+np.square(c)-np.square(b))/(2*a*c))
        gamma=np.arccos((np.square(a)+np.square(b)-np.square(c))/(2*a*b))

        s1=SixBarLinkage(A,offsetAngle,alpha)
        s2=SixBarLinkage(B,np.pi-beta+offsetAngle,beta)
        s3=SixBarLinkage(C,-(beta+gamma)+offsetAngle,gamma)

        mFC=[s1["markersForConnectors"][0],s2["markersForConnectors"][1],s2["markersForConnectors"][0],
             s3["markersForConnectors"][1],s3["markersForConnectors"][0],s1["markersForConnectors"][1]]
        mFPJ=[s1["markersForPrismaticJoints"][0],s2["markersForPrismaticJoints"][1],s2["markersForPrismaticJoints"][0],
              s3["markersForPrismaticJoints"][1],s3["markersForPrismaticJoints"][0],s1["markersForPrismaticJoints"][1]]

        for mm in [[mFPJ[0],mFPJ[1]],[mFPJ[2],mFPJ[3]],[mFPJ[5],mFPJ[4]]]:
            mbs.AddObject(PrismaticJoint2D(markerNumbers=mm,axisMarker0=[1.,0.,0.],normalMarker1=[0.,-1.,0.],
                                           constrainRotation=True, visualization=VPrismaticJoint2D(show=False)))
        La=a-2*L1-2*L2
        Lb=b-2*L1-2*L2
        Lc=c-2*L1-2*L2
        mbs.AddObject(SpringDamper(markerNumbers = [mFPJ[0],mFPJ[1]], stiffness = 1e5, damping=10e2, referenceLength=Lc, visualization=VSpringDamper(show=False)))
        mbs.AddObject(SpringDamper(markerNumbers = [mFPJ[2],mFPJ[3]], stiffness = 1e5, damping=10e2, referenceLength=La, visualization=VSpringDamper(show=False)))
        mbs.AddObject(SpringDamper(markerNumbers = [mFPJ[4],mFPJ[5]], stiffness = 1e5, damping=10e2, referenceLength=Lb, visualization=VSpringDamper(show=False)))

        points=[s1["coordinatePoints"][0],s1["coordinatePoints"][3],s1["coordinatePoints"][4]]
        nodes=[s1["nodes"][0],s1["nodes"][1],s2["nodes"][1],s3["nodes"][1]]
        return {"markersForConnectors":mFC,"markersForPrismaticJoints":mFPJ,"coordinatePoints":points,"nodes":nodes}

    kk=[1e8,1e8,0]
    dd=[1e2,1e2,0]
    def CSD(m0, m1):
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[m0,m1],stiffness=kk,damping=dd, visualization=VCartesianSpringDamper(show=False)))

    topCon=[]
    bottomCon=[]
    for y in range(ny):
        for x in range(nx):
            A=[0.229*(x),0.229*(y)]
            B=[0.229*(x+1),0.229*(y)]
            C=[0.229*(x+1),0.229*(y+1)]
            D=[0.229*(x),0.229*(y+1)]
            n1=ATC(A,B,C)
            n2=ATC(A,C,D)
            CSD(n1["markersForConnectors"][5],n2["markersForConnectors"][0])
            CSD(n1["markersForConnectors"][4],n2["markersForConnectors"][1])
            if x == 0 and y == 0:
                nFirstATE=n1
            if x == 0:
                topCon+=[n2["markersForConnectors"][3]]
                topCon+=[n2["markersForConnectors"][2]]
                bottomCon+=[n1["markersForConnectors"][0]]
                bottomCon+=[n1["markersForConnectors"][1]]
            if x > 0 and x < nx:
                c21=n2["markersForConnectors"][5]
                c22=n2["markersForConnectors"][4]
                CSD(c11alt,c21)
                CSD(c12alt,c22)
                topCon+=[n2["markersForConnectors"][3]]
                topCon+=[n2["markersForConnectors"][2]]
                bottomCon+=[n1["markersForConnectors"][0]]
                bottomCon+=[n1["markersForConnectors"][1]]
            c11alt=n1["markersForConnectors"][2]
            c12alt=n1["markersForConnectors"][3]
        if y > 0 and y < ny:
            for i in range(len(topCon)-(nx*2)):
                CSD(topCon[i],bottomCon[i+(nx*2)])

    n1=nFirstATE
    P0=n1["coordinatePoints"][0]

    def userLoad(mbs, t, loadVector):
        f=0.0001+0.05*(1-np.cos((t/5)*np.pi)) #use small initial value for solver
        if t>5:
            f = 0.1
        return [f*loadVector[0], f*loadVector[1], f*loadVector[2]]

    fL = 1e3*10
    mbs.AddLoad(Force(markerNumber = topCon[15], loadVector=[2*fL,-0.5*fL,0], loadVectorUserFunction = userLoad, visualization=VForce(show=False)))
    mbs.AddLoad(Force(markerNumber = bottomCon[7], loadVector=[1*fL,-0.5*fL,0], loadVectorUserFunction = userLoad, visualization=VForce(show=False)))

    mbs.AddObject(ObjectGround())
    nGround=mbs.AddNode(NodePointGround(referenceCoordinates=P0+[0], visualization=VNodePointGround(show=False)))
    nRidgid0=n1["nodes"][0]
    mCoordinateGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    mCoordinateRigid0y = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nRidgid0, coordinate=1))
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinateGround,mCoordinateRigid0y], offset = 0, visualization=VCoordinateConstraint(show=False)))
    nRidgid7=n1["nodes"][1]
    for c in range(3): #markers without constraint, as in the paper (they do not change the equations)
        mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nRidgid7, coordinate=c))

    #constrain all rigid body nodes with xref=0.008 (left side)
    nn = mbs.systemData.NumberOfNodes()
    for i in range(nn):
        n0 = mbs.GetNode(i)
        if n0['nodeType'] in ['RigidBody2D', 'NodeRigidBody2D']:
            if np.round(n0['referenceCoordinates'][0],3) == 0.008:
                mCC = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=i, coordinate=0))
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinateGround,mCC], visualization=VCoordinateConstraint(show=False)))
                mCC = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=i, coordinate=1))
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinateGround,mCC], visualization=VCoordinateConstraint(show=False)))
    mbs.Assemble()

    cntRevolute = 0
    cntRigid2D = 0
    for i in range(mbs.systemData.NumberOfObjects()):
        t = mbs.GetObject(i)['objectType']
        if t in ['JointRevolute2D', 'ObjectJointRevolute2D']: cntRevolute += 1
        if t in ['RigidBody2D', 'ObjectRigidBody2D']: cntRigid2D += 1
    return cntRevolute, cntRigid2D

if __name__ == '__main__':
    sizes = pc.StrList(args.size)
    stepFactor = args.stepFactor
    if args.quick:
        sizes = ['small']
        stepFactor = 0.05 #100 steps, 1 s
    print('Exudyn', exu.config.Version(True), '| PARTS', sizes, '| threads', args.threadsList,
          '| fast module', bool(sys.exudynFast), flush=True)
    runs = []
    pc.WriteResults(args, exu, 'PARTS', runs)
    for size in sizes:
        nx, ny = {'small': (4,2), 'large': (4,4)}[size]
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        cntRevolute, cntRigid2D = CreateModel(mbs, nx, ny)
        numberOfSteps = 2000 if ny == 2 else 1000
        endTime = 20
        print('size', size, ': revolute joints', cntRevolute, ', rigid bodies', cntRigid2D,
              ', ODE2', mbs.systemData.ODE2Size(), ', AE', mbs.systemData.AEsize(), flush=True)
        for nt in args.threadsList:
            for rep in range(args.repeat):
                simulationSettings = exu.SimulationSettings()
                simulationSettings.timeIntegration.numberOfSteps = int(numberOfSteps*stepFactor)
                simulationSettings.timeIntegration.endTime = endTime*stepFactor
                simulationSettings.timeIntegration.newton.relativeTolerance = 1e-8
                simulationSettings.timeIntegration.newton.absoluteTolerance = 1e-8
                simulationSettings.timeIntegration.verboseMode = args.verbose
                simulationSettings.timeIntegration.generalizedAlpha.useNewmark = True
                simulationSettings.timeIntegration.generalizedAlpha.useIndex2Constraints = True
                simulationSettings.timeIntegration.newton.useModifiedNewton = True
                simulationSettings.timeIntegration.newton.numericalDifferentiation.minimumCoordinateSize = 1
                simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
                simulationSettings.timeIntegration.adaptiveStep = False
                simulationSettings.show.computationTime = bool(args.computationTime)
                simulationSettings.solution.file.write = False
                simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
                simulationSettings.show.statistics = False
                pc.SetThreads(simulationSettings, nt, args)

                r = pc.TimedSolve(mbs, simulationSettings)
                nLast = mbs.systemData.NumberOfNodes()-1
                uy = mbs.GetNodeOutput(nLast-1, exu.OutputVariableType.Position)[1]
                r.update({'size': size, 'threads': nt, 'repetition': rep, 'stepFactor': stepFactor,
                          'checkValues': {'uyNodeLastMinus1': float(uy), 'nRevolute': cntRevolute, 'nRigid2D': cntRigid2D},
                          'system': pc.SystemSize(mbs)})
                runs.append(r)
                pc.PrintRun(r)
                pc.WriteResults(args, exu, 'PARTS', runs)
    print('results written to', args.out)
