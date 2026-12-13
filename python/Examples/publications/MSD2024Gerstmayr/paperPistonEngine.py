#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  port of supplementary/testfilesMultithreading/NGsolvePistonEngine_i9.py (Exudyn paper, V1.6.0):
#           18-piston engine, 37 flexible bodies (ObjectFFRFreducedOrder, free-free eigenmodes from NGsolve),
#           joints as CartesianSpringDamper, generalized-alpha (rho=0.5), modified Newton, EigenSparse
#
# Paper:    Table 'tab_resultsPistonEngine', regular multithreading, Exudyn 1.6.0 with AVX2 and range checks:
#           meshSize=0.01, meshOrder=2 (368391 unreduced coordinates), crank 20 modes, conrod/piston 8 modes,
#           h=2.5e-5, tEnd=0.05 s (2000 steps); threads 1,2,4,6,8,10,12,14 -> 76.7 ... 17.8 s;
#           preprocessing 72 s (meshing, modes, stress modes), of which 38.8 s eigenmodes
#           the parameter variation of 100 joint stiffnesses with multiprocessing (1010 s / 855 s) is not ported
#
# Usage:    python paperPistonEngine.py --prepare                 (meshing and modes once, stored in femData/)
#           python paperPistonEngine.py --threads 1,2,4 [--quick] (simulation with the stored FEM data)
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

parser = argparse.ArgumentParser(description='Exudyn paper: 18-piston engine with flexible bodies')
parser.add_argument('--prepare', action='store_true', help='create meshes, eigenmodes (and stress modes) and store them; needs ngsolve')
parser.add_argument('--meshSize', type=float, default=0.01, help='NETGEN maxh (paper: 0.01)')
parser.add_argument('--meshOrder', type=int, default=2, help='FE order (paper: 2)')
parser.add_argument('--stressModes', type=int, default=1, help='with --prepare: compute stress modes as in the paper (1/0); not needed for the timing')
parser.add_argument('--ngThreads', type=int, default=1, help='with --prepare: threads of NGsolve (ngsolve.SetNumThreads)')
parser.add_argument('--tEnd', type=float, default=0.05, help='end time (paper: 0.05 s, h=2.5e-5)')
args = pc.ParseArguments(parser, 'paperPistonEngine' + ('_prepare' if parser.parse_known_args()[0].prepare else ''))

import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface

meshSize = args.meshSize
meshOrder = args.meshOrder
tEnd = args.tEnd
if args.quick:
    meshSize = 0.02 #62724 FE coordinates with order 1
    meshOrder = 1
    tEnd = 20*2.5e-5 #20 steps

femDir = os.path.join(pc.baseDir, 'femData')
os.makedirs(femDir, exist_ok=True)
femFileName = os.path.join(femDir, 'pistonEngine_h{}_o{}'.format(meshSize, meshOrder))

#++++++++++++++++++++++++++++++++++++
#geometry parameters (paper)
b1 = 0.012; r1 = 0.012; dk = 0.015; bk = 0.032
l3 = 0.030; l4 = 0.040; lk = 0.030; bm = 0.065
dBevel = dk*0.5
r0 = 0.012; d0 = 0.020; d1 = 0.012
db = 0.002; rdb0 = r0+db; rdb1 = r1+db
bc = 0.024; dc = 0.012; lc = 0.080
r1o= r1+0.006; r2 = 0.008; r2o= r2+0.006
cylOffZ=0.010; cylR = 0.008
angC = 4*np.pi/180
dpb = r2o-0.000; r2p = r2o+0.004; lp = 0.034; bp = 0.050
lpAxis = dc+2*db; lOffCut = 0.011
lTotal = db+dk+db+b1+db+dk+db+d1
eps = 5e-4

crankConfig = [0,np.pi*2./3.,2.*np.pi*2./3.,2.*np.pi*2./3.,np.pi*2./3.,0] #6-piston
crankConfig = crankConfig*3 #18 pistons
nPistons = len(crankConfig)

def RotationMatrixZnp(angleRad):
    return np.array([[np.cos(angleRad),-np.sin(angleRad), 0],
                     [np.sin(angleRad), np.cos(angleRad), 0],
                     [0, 0, 1]])

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def CreateFEMdata():
    """meshing with NETGEN and modes with NGsolve, as createMesh=True of the paper script; returns timings"""
    import ngsolve
    from ngsolve import Mesh
    from netgen.csg import CSGeometry, Cylinder, Plane, Pnt, Vec, OrthoBrick, Cone, Sphere
    ngsolve.SetNumThreads(args.ngThreads)
    timing = {}
    t0 = time.perf_counter()

    def VAdd(v0, v1): return [v0[i]+v1[i] for i in range(len(v0))]
    def VSub(v0, v1): return [v0[i]-v1[i] for i in range(len(v0))]
    def Normalize(v):
        f = 1./sum(x**2 for x in v)**0.5
        return [f*x for x in v]

    pLB = [0 ,0,-d0]; p0B = [0 ,0,0]; p1B = [0 ,0,db]
    p21B =[lk,0,db+dk]; p31B = [lk,0,db+dk+db]; p41B = [lk,0,db+dk+db+b1]; p51B =[lk,0,db+dk+db+b1+db]
    p6B = [0 ,0,db+dk+db+b1+db+dk]; p7B = [0 ,0,db+dk+db+b1+db+dk+db]; p8B = [0 ,0,lTotal]

    def CSGcylinder(p0,p1,r):
        v = Normalize(VSub(p1,p0))
        return Cylinder(Pnt(p0[0],p0[1],p0[2]), Pnt(p1[0],p1[1],p1[2]), r) * Plane(Pnt(p0[0],p0[1],p0[2]), Vec(-v[0],-v[1],-v[2])) * Plane(Pnt(p1[0],p1[1],p1[2]), Vec(v[0],v[1],v[2]))
    def CSGcube(pCenter,size):
        s2 = [0.5*size[0],0.5*size[1],0.5*size[2]]
        p0 = VSub(pCenter,s2); p1 = VAdd(pCenter,s2)
        return OrthoBrick(Pnt(p0[0],p0[1],p0[2]),Pnt(p1[0],p1[1],p1[2]))
    def TransformCrank(p, zOff, zRot):
        return VAdd(RotationMatrixZnp(zRot) @ p,[0,0,zOff])
    def CSGcubeXY(pCenter,sizeX,sizeY,ex,ey):
        pl1 = Plane(Pnt(pCenter[0]-0.5*sizeX*ex[0],pCenter[1]-0.5*sizeX*ex[1],0),Vec(-ex[0],-ex[1],-ex[2]))
        pl2 = Plane(Pnt(pCenter[0]+0.5*sizeX*ex[0],pCenter[1]+0.5*sizeX*ex[1],0),Vec( ex[0], ex[1], ex[2]))
        pl3 = Plane(Pnt(pCenter[0]-0.5*sizeY*ey[0],pCenter[1]-0.5*sizeY*ey[1],0),Vec(-ey[0],-ey[1],-ey[2]))
        pl4 = Plane(Pnt(pCenter[0]+0.5*sizeY*ey[0],pCenter[1]+0.5*sizeY*ey[1],0),Vec( ey[0], ey[1], ey[2]))
        return pl1*pl2*pl3*pl4
    def GetCrankFace(zOff, zRot, side=1):
        ex = RotationMatrixZnp(zRot) @ [1,0,0]
        ey = RotationMatrixZnp(zRot) @ [0,1,0]
        pLeft = [0,0,zOff]; pRight = [0,0,zOff+dk]; pMid = [0,0,zOff+0.5*dk]
        pcLeft=VAdd(pLeft,lk*ex); pcRight=VAdd(pRight,lk*ex)
        f=0.5**0.5
        cyl1pl = Plane(Pnt(pcLeft[0],pcLeft[1],pcLeft[2]+0.5*dk-side*dk),Vec(f*ex[0],f*ex[1],f*ex[2]-side*f))
        cyl1 = Cylinder(Pnt(pcLeft[0],pcLeft[1],pcLeft[2]-1), Pnt(pcRight[0],pcRight[1],pcRight[2]+1), 0.5*bk)*cyl1pl
        cone2 = Cone(Pnt(pcLeft[0],pcLeft[1],pcLeft[2]-side*dBevel+0.5*dk), Pnt(pcLeft[0],pcLeft[1],pcLeft[2]+side*dBevel+0.5*dk), lk+l4-1.5*dBevel, lk+l4-0.5*dBevel)
        cube1 = CSGcubeXY(VAdd(pMid,0.49*l3*ex),1.02*l3,bk,ex,ey)
        cube2 = CSGcubeXY(VAdd(pMid,-0.5*l4*ex),1.0*l4,bm,ex,ey)*cone2
        pc3a = VAdd(pLeft,0.*l3*ex+(0.5*bk+0.4*l3)*ey)
        cyl3a = Cylinder(Pnt(pc3a[0],pc3a[1],pc3a[2]-1), Pnt(pc3a[0],pc3a[1],pc3a[2]+1), 0.42*l3)
        pc3b = VAdd(pLeft,0.*l3*ex+(-0.5*bk-0.4*l3)*ey)
        cyl3b = Cylinder(Pnt(pc3b[0],pc3b[1],pc3b[2]-1), Pnt(pc3b[0],pc3b[1],pc3b[2]+1), 0.42*l3)
        return ((cube1+cube2+cyl1)-(cyl3a+cyl3b))*Plane(Pnt(0,0,pLeft[2]),Vec(0,0,-1))*Plane(Pnt(0,0,pRight[2]),Vec(0,0,1))
    def GenerateCrank(zOff, zRot):
        pL = TransformCrank(pLB,zOff, zRot); p0 = TransformCrank(p0B,zOff, zRot); p1 = TransformCrank(p1B,zOff, zRot)
        p21 = TransformCrank(p21B,zOff, zRot); p31 = TransformCrank(p31B,zOff, zRot)
        p41 = TransformCrank(p41B,zOff, zRot); p51 = TransformCrank(p51B,zOff, zRot)
        p6 = TransformCrank(p6B,zOff, zRot); p7 = TransformCrank(p7B,zOff, zRot); p8 = TransformCrank(p8B,zOff, zRot)
        crank0 = CSGcylinder(pL,[p0[0],p0[1],p0[2]+eps],r0)
        crank1 = CSGcylinder(p0,[p1[0],p1[1],p1[2]+eps],rdb0)
        crank3 = CSGcylinder([p21[0],p21[1],p21[2]-eps],p31,rdb1)
        crank7 = CSGcylinder(p31,p41,r1)
        crank8 = CSGcylinder(p41,[p51[0],p51[1],p51[2]+eps],rdb1)
        crank9 = CSGcylinder([p6[0],p6[1],p6[2]-eps],p7,rdb0)
        crank10 = CSGcylinder([p7[0],p7[1],p7[2]-eps],p8,r0)
        if zOff==0:
            crank1 = crank1+crank0
        return crank1+GetCrankFace(db+zOff,zRot,1)+crank3+crank7+crank8+GetCrankFace(db+2*db+dk+b1+zOff,zRot,-1)+crank10+crank9
    def GenerateConrod(zOff):
        ey0 = RotationMatrixZnp(-angC)@[0,1,0]; ey1 = RotationMatrixZnp(angC)@[0,-1,0]
        pl1 = Plane(Pnt(0, 0.5*bc,0),Vec(ey0[0],ey0[1],ey0[2]))
        pl2 = Plane(Pnt(0,-0.5*bc,0),Vec(ey1[0],ey1[1],ey1[2]))
        pl3 = Plane(Pnt(-0.5*lc,0,0),Vec(-1,0,0)); pl4 = Plane(Pnt( 0.5*lc,0,0),Vec( 1,0,0))
        pl5 = Plane(Pnt( 0,0,-0.5*dc+zOff),Vec( 0,0,-1)); pl6 = Plane(Pnt( 0,0, 0.5*dc+zOff),Vec( 0,0, 1))
        cylC1 = Cylinder(Pnt(-0.5*lc,0,-1), Pnt(-0.5*lc,0,1), r1)
        cylC1o = Sphere(Pnt(-0.5*lc,0,zOff), r1o)
        cylC2 = Cylinder(Pnt( 0.5*lc,0,-1), Pnt( 0.5*lc,0,1), r2)
        cylC2o = Sphere(Pnt(0.5*lc,0,zOff), r2o)
        cylSideA = (Cylinder(Pnt(-0.5*lc+r1o,0,cylOffZ+zOff), Pnt(0.5*lc-r2o,0,cylOffZ+zOff), cylR)*
                    Plane(Pnt(-0.5*lc+r1o-0.002,0,0),Vec(-1,0,0))*Plane(Pnt( 0.5*lc-r2o+0.002,0,0),Vec( 1,0,0)))
        cylSideB = (Cylinder(Pnt(-0.5*lc+r1o,0,-cylOffZ+zOff), Pnt(0.5*lc-r2o,0,-cylOffZ+zOff), cylR)*
                    Plane(Pnt(-0.5*lc+r1o-0.002,0,0),Vec(-1,0,0))*Plane(Pnt( 0.5*lc-r2o+0.002,0,0),Vec( 1,0,0)))
        return ((pl1*pl2*pl3*pl4+cylC1o+cylC2o)-cylC1-cylC2)*pl5*pl6-cylSideA-cylSideB
    def GeneratePiston(zOff):
        p0 = [-dpb,0,zOff]; p1 = [-dpb+lp,0,zOff]
        cylPo   = CSGcylinder(p0, p1, 0.5*bp)
        cylPaxis= CSGcylinder([0,0,-0.5*lpAxis-eps+zOff], [0,0, 0.5*lpAxis+eps+zOff], r2)
        cylPaxis0= CSGcylinder([0,0,-0.5*lpAxis-eps+zOff], [0,0,-0.5*lpAxis+db+zOff], r2+db)
        cylPaxis1= CSGcylinder([0,0, 0.5*lpAxis-db+zOff], [0,0, 0.5*lpAxis+eps+zOff], r2+db)
        cylPin  = CSGcylinder([0,0,-0.5*lpAxis+zOff], [0,0, 0.5*lpAxis+zOff], r2p)
        box = CSGcube([-0.5*dpb,0,zOff], [dpb,2*(r2p)-0.002,lpAxis-0.000])
        cylCut  = CSGcylinder([-(l4+l3+lOffCut),0,-bp+zOff], [-(l4+l3+lOffCut),0, bp+zOff], l4+l3)
        return (cylPo-box-cylCut-cylPin)+cylPaxis+cylPaxis0+cylPaxis1

    crank = GenerateCrank(0, crankConfig[0])
    zPos = lTotal
    for i in range(len(crankConfig)-1):
        crank += GenerateCrank(zPos, crankConfig[i+1])
        zPos += lTotal

    geoCrank = CSGeometry(); geoCrank.Add(crank)
    geoConrod = CSGeometry(); geoConrod.Add(GenerateConrod(0))
    geoPiston = CSGeometry(); geoPiston.Add(GeneratePiston(0))
    meshCrank = Mesh(geoCrank.GenerateMesh(maxh=meshSize)); meshCrank.Curve(1)
    meshConrod = Mesh(geoConrod.GenerateMesh(maxh=meshSize)); meshConrod.Curve(1)
    meshPiston = Mesh(geoPiston.GenerateMesh(maxh=meshSize+0.001*0)); meshPiston.Curve(1)
    timing['meshing'] = time.perf_counter()-t0

    density = 7850
    youngsModulus = 2.1e11 *1e-1
    poissonsRatio = 0.3
    mat = MaterialSolidBasic(youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, density=density)
    varType = exu.OutputVariableType.StressLocal
    totalFEcoordinates = 0
    timing['eigenmodes'] = 0.
    timing['stressModes'] = 0.
    for name, mesh, nModes, maxIt, count in [('Crank', meshCrank, 20, 20, 1), ('Conrod', meshConrod, 8, 40, nPistons),
                                             ('Piston', meshPiston, 8, 40, nPistons)]:
        fem = FEMmodel()
        [bfM, bfK, fes] = fem.ImportMeshFromNGsolve(mesh, density, youngsModulus, poissonsRatio, verbose=False, meshOrder=meshOrder)
        t1 = time.perf_counter()
        fem.ComputeEigenmodes(nEigenModes=nModes, excludeRigidBodyModes=6, backend='ngsolve')
        timing['eigenmodes'] += time.perf_counter()-t1
        print(name, ': FE coordinates', fem.NumberOfCoordinates(), ', eigenfrequencies (Hz)', np.round(fem.GetEigenFrequenciesHz()[0:4],1), flush=True)
        totalFEcoordinates += count*fem.NumberOfCoordinates()
        if args.stressModes:
            t1 = time.perf_counter()
            fem.ComputePostProcessingModes(material=mat, outputVariableType=varType, backend='ngsolve')
            timing['stressModes'] += time.perf_counter()-t1
        fem.SaveToFile(femFileName+name)
    timing['total'] = time.perf_counter()-t0
    timing['totalFEcoordinates'] = totalFEcoordinates
    return timing

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def CreateModel(femCrank, femConrod, femPiston, k=1e6):
    d = k*0.002
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fRotorStart = 20
    cmsCrank = ObjectFFRFreducedOrderInterface(femCrank)
    objFFRFcrank = cmsCrank.AddObjectFFRFreducedOrder(mbs, positionRef=[0,0,0], initialVelocity=[0,0,0],
                                                      initialAngularVelocity=[0,0,1*fRotorStart*2*np.pi], color=[0.1,0.9,0.1,1.])
    objFFRFconrodList=[]; objFFRFpistonList=[]
    pkList = []; ppList = []; zOffsetList = []
    for iCrank in range(len(crankConfig)):
        zOffset = db+dk+db + lTotal*iCrank
        zOffsetList.append(zOffset)
        phi = crankConfig[iCrank]
        pK = np.array([lk*np.cos(phi),lk*np.sin(phi),0])
        alpha=np.arcsin(pK[1]/lc)
        pC = pK + np.array([0.5*lc*np.cos(alpha),-0.5*lc*np.sin(alpha),0])
        pP = pK + np.array([lc*np.cos(alpha),-lc*np.sin(alpha),0])
        pkList.append(pK); ppList.append(pP)
        pRef = pC + [0,0,zOffset+0.5*b1]
        cmsConrod = ObjectFFRFreducedOrderInterface(femConrod)
        objFFRFconrodList.append(cmsConrod.AddObjectFFRFreducedOrder(mbs, positionRef=pRef, rotationMatrixRef=RotationMatrixZnp(-alpha),
                                                                     initialVelocity=[0,0,0], initialAngularVelocity=[0,0,0], color=[0.1,0.9,0.1,1.]))
        cmsPiston = ObjectFFRFreducedOrderInterface(femPiston)
        objFFRFpistonList.append(cmsPiston.AddObjectFFRFreducedOrder(mbs, positionRef=pP+[0,0,zOffset+0.5*b1],
                                                                     initialVelocity=[0,0,0], initialAngularVelocity=[0,0,0], color=[0.1,0.9,0.1,1.]))

    genMarkerPos = [[0,0,-d0],[0,0,lTotal*nPistons]]
    genMarkerR   = [r0,r0]
    genMarkerFEM = [femCrank,femCrank]
    genMarkerObject = [objFFRFcrank,objFFRFcrank]
    for iCrank in range(len(crankConfig)):
        genMarkerPos += [pkList[iCrank]+[0,0,zOffsetList[iCrank]],pkList[iCrank]+[0,0,zOffsetList[iCrank]+b1],
                        [-0.5*lc,0,-0.5*dc],[-0.5*lc,0, 0.5*dc],[0.5*lc,0,-0.5*dc],[0.5*lc,0, 0.5*dc],
                        [0,0,-0.5*dc],[0,0,0.5*dc], [-dpb,0,0],[lp-dpb,0,0]]
        genMarkerR   += [r1,r1, r1,r1,r2,r2, r2,r2,0.5*bp,0.5*bp]
        genMarkerFEM += [femCrank,femCrank, femConrod,femConrod,femConrod,femConrod, femPiston,femPiston,femPiston,femPiston]
        genMarkerObject += [objFFRFcrank,objFFRFcrank,
                           objFFRFconrodList[iCrank],objFFRFconrodList[iCrank],objFFRFconrodList[iCrank],objFFRFconrodList[iCrank],
                           objFFRFpistonList[iCrank],objFFRFpistonList[iCrank],objFFRFpistonList[iCrank],objFFRFpistonList[iCrank]]
    markerList = []
    for i in range(len(genMarkerPos)):
        p = genMarkerPos[i]
        if p[2] != 0:
            nodeList= genMarkerFEM[i].GetNodesOnCircle(p, [0,0,1], genMarkerR[i])
        else:
            nodeList= genMarkerFEM[i].GetNodesOnCircle(p, [1,0,0], genMarkerR[i])
        weights = np.array((1./len(nodeList))*np.ones(len(nodeList)))
        markerList += [mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=genMarkerObject[i]['oFFRFreducedOrder'],
                                                                meshNodeNumbers=np.array(nodeList), weightingFactors=weights))]
    oGround = mbs.AddObject(ObjectGround(referencePosition= [0,0,0]))
    mGroundPosLeft = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=genMarkerPos[0]))
    mGroundPosRight = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=genMarkerPos[1]))
    def CSD(m0, m1, kk, dd):
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[m0, m1], stiffness=kk, damping=dd))
    CSD(mGroundPosLeft, markerList[0], [k,k,k], [d,d,d])
    CSD(mGroundPosRight, markerList[1], [k,k,k], [d,d,d])
    nMarkerPerPiston = 10
    for iCrank in range(len(crankConfig)):
        mOff = nMarkerPerPiston*iCrank
        CSD(markerList[mOff+2], markerList[mOff+4], [k,k,k], [d,d,d])
        CSD(markerList[mOff+3], markerList[mOff+5], [k,k,k], [d,d,d])
        CSD(markerList[mOff+6], markerList[mOff+8], [k,k,k], [d,d,d])
        CSD(markerList[mOff+7], markerList[mOff+9], [k,k,k], [d,d,d])
        mGroundPosPiston = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[ppList[iCrank][0],0,zOffsetList[iCrank]+0.5*b1]))
        CSD(mGroundPosPiston, markerList[mOff+10], [0,k,k], [0,d,d])
        CSD(mGroundPosPiston, markerList[mOff+11], [0,k,k], [0,d,d])
    mbs.Assemble()
    return SC, mbs, objFFRFcrank

if __name__ == '__main__':
    print('Exudyn', exu.config.Version(True), '| piston engine, meshSize', meshSize, 'order', meshOrder,
          '| fast module', bool(sys.exudynFast), flush=True)
    files = [femFileName+name+'.npz' for name in ['Crank','Conrod','Piston']]
    prepare = args.prepare or not all(os.path.exists(f) for f in files) #without stored data: prepare first
    extra = {}
    if prepare:
        timing = CreateFEMdata()
        print('preprocessing (s):', {k: round(v,2) for k,v in timing.items()}, flush=True)
        extra['preprocessing'] = timing
        if args.prepare:
            pc.WriteResults(args, exu, 'PistonEngine preprocessing', [], extra)
            print('results written to', args.out)
            sys.exit(0)

    t0 = time.perf_counter()
    femCrank = FEMmodel(); femCrank.LoadFromFile(femFileName+'Crank')
    femConrod = FEMmodel(); femConrod.LoadFromFile(femFileName+'Conrod')
    femPiston = FEMmodel(); femPiston.LoadFromFile(femFileName+'Piston')
    extra['loadFEMdataTime'] = time.perf_counter()-t0
    extra['totalFEcoordinates'] = femCrank.NumberOfCoordinates() + nPistons*(femConrod.NumberOfCoordinates()+femPiston.NumberOfCoordinates())
    print('FEM data loaded in %.2f s; total unreduced FE coordinates %d (paper: 368391)' % (extra['loadFEMdataTime'], extra['totalFEcoordinates']), flush=True)

    runs = []
    pc.WriteResults(args, exu, 'PistonEngine', runs, extra)
    h = 0.05e-3*0.5
    for nt in args.threadsList:
        for rep in range(args.repeat):
            SC, mbs, objFFRFcrank = CreateModel(femCrank, femConrod, femPiston) #as the paper: a new model per run
            simulationSettings = exu.SimulationSettings()
            simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/h))
            simulationSettings.timeIntegration.endTime = tEnd
            simulationSettings.solution.file.writePeriod = h
            simulationSettings.solution.file.write = False
            simulationSettings.timeIntegration.newton.useModifiedNewton = True
            simulationSettings.solution.sensors.writePeriod = h*100
            simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.5
            simulationSettings.show.statistics = False
            simulationSettings.show.computationTime = True #paper: displayComputationTime=True
            simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
            simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = False
            simulationSettings.timeIntegration.verboseMode = args.verbose
            pc.SetThreads(simulationSettings, nt, args)
            r = pc.TimedSolve(mbs, simulationSettings)
            nodeCrank = objFFRFcrank['nRigidBody']
            omega = mbs.GetNodeOutput(nodeCrank, exu.OutputVariableType.AngularVelocity)
            r.update({'size': meshSize, 'meshOrder': meshOrder, 'threads': nt, 'repetition': rep, 'tEnd': tEnd,
                      'checkValues': {'crankAngularVelocityZ': float(omega[2])}, 'system': pc.SystemSize(mbs)})
            runs.append(r)
            pc.PrintRun(r)
            pc.WriteResults(args, exu, 'PistonEngine', runs, extra)
    print('results written to', args.out)
