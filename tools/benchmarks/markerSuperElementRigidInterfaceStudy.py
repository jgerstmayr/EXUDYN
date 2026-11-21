#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Details:  The study of MarkerSuperElementRigid on the interfaces of ObjectFFRFreducedOrder bodies (#3611, revision2026c
#           step RG22.2.2): the standard (0), the alternative (1) and the best-fit rotation (2, from the modal matrices
#           of #3612; '2n' from the mesh nodes, for the cost; rotationMode 0, 1, 2; the results of the design note named
#           the alternative with the transposed tangent operator '1t', which is the alternative approach since #3613) at
#           eight levels of deformation on six setups, against meshes of nonlinear tetrahedra (ObjectSolidFEM) cut like
#           the reduced model, with the same joints: on best-fit markers (RBE3), or on a light rigid body that holds
#           each node of the interface by a spherical joint (RBE2); the report is docs/dev/design/markerSuperElementRigid.md:
#           - beam:      a square beam of two boxes, flat rectangular interfaces, GenericJoint, RBE3 modes;
#           - beamRBE2:  the same with RBE2 modes;
#           - tube:      a circular tube of two segments, flat annular interfaces (not rectangular), RBE3;
#           - Lshape:    an L of two square legs, the out-of-plane tip force bends and twists both, RBE3;
#           - hinge:     two plates with an eye each, lapped and connected by a revolute joint on the cylindrical
#                        surfaces of the eyes; the out-of-plane tip force puts a bending torque through the joint, RBE3;
#           - hingeRBE2: the same with RBE2 modes.
#           The tip force and torque (a couple of forces, conservative) rise within a tenth of the first period; the
#           level is the linear static tip rotation they would give (0.01 to 1 rad); measured: the tip against the
#           reference over two periods, the amplitude over 100 periods, the time and the Newton iterations.
#           Run: python tools/benchmarks/markerSuperElementRigidInterfaceStudy.py run <setup> [<outputFolder> [<levels> [<cases>]]]
#                (levels and cases comma separated, e.g. 0.1,0.3 and reference,1t; each run of a subset in its own file)
#                python tools/benchmarks/markerSuperElementRigidInterfaceStudy.py report [<outputFolder>]
#           Environment: STUDY_THREADS (the reference), STUDY_REFERENCE (cut, continuous), STUDY_REFERENCE_MARKER (the
#           mode of the RBE3 markers of the reference), STUDY_LOAD (couple, torque).
#           Needs NGsolve (tube, hinge) and scipy.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMinterface, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
from exudyn import cMath
import numpy as np
import json
import os
import sys
import time

(E, nu, rho) = (1e7, 0.3, 1000.)
G = E/(2*(1 + nu))
levels = [0.01, 0.03, 0.1, 0.2, 0.3, 0.5, 0.7, 1.0] #linear static tip rotation of the load, rad
variants = ['0', '1', '2', '2n']                     #rotationMode; 2n: the best fit without precomputeMarkerModes
stepsPerPeriod = 100
spectralRadius = 0.8
periodsReference = 2
periodsReduced = 100
periodsCost = 10                                     #the variant 2n, for the cost only
nEigenModes = 8
torsionRatio = 0.375                                 #the twist of the torque against the bending rotation of the force
referenceKind = os.environ.get('STUDY_REFERENCE', 'cut') #'cut': the reference meshes are the parts; 'continuous': one mesh
referenceMarkerMode = int(os.environ.get('STUDY_REFERENCE_MARKER', '2')) #the marker of the RBE3 interfaces of the reference
rigidSize = 0.05                                     #the cube of the light rigid body of an RBE2 interface of the reference
#the tip torque: 'couple' of two forces of constant direction at the markers tipA, tipB (conservative, so that the amplitude
#over 100 periods measures the stability), or 'torque', a LoadTorqueVector of constant direction (not conservative in 3D)
tipLoad = os.environ.get('STUDY_LOAD', 'couple')
coupleArm = 0.1                                      #the distance of the forces of the couple from the tip marker

def Couple(setup):
    """the offsets of tipA and tipB from the tip marker and the force at tipA (-force at tipB) of the couple of the torque"""
    T = np.array(setup['torque'], dtype=float)
    if np.linalg.norm(T) == 0:
        return None
    t = T/np.linalg.norm(T)
    n1 = np.cross(t, [0, 1, 0] if abs(t[1]) < 0.9 else [1, 0, 0])
    n1 /= np.linalg.norm(n1)
    n2 = np.cross(t, n1) #n1 x n2 = t
    offset = np.array(setup['offsets'].get('tip', [0, 0, 0]))
    return (list(offset + 0.5*coupleArm*n1), list(offset - 0.5*coupleArm*n1), np.linalg.norm(T)/coupleArm*n2)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#meshes and node sets
def BlockMesh(box, cellSize, keepBoxes=None):
    """a TET10 mesh of the box [x0, x1, y0, y1, z0, z1]; with keepBoxes only the cells inside one of them"""
    fem = FEMinterface()
    size = [box[1] - box[0], box[3] - box[2], box[5] - box[4]]
    fem.CreateTetrahedralBlockMesh(size=size, divisions=[int(round(s/cellSize)) for s in size], meshOrder=2,
                                   position=[box[0], box[2], box[4]])
    if keepBoxes is not None:
        nodes = fem.nodes['Position']
        elements = fem.elements[0]['Tet10']
        centers = nodes[elements[:, :4]].mean(axis=1)
        inside = np.zeros(len(elements), dtype=bool)
        for b in keepBoxes:
            inside |= np.all((centers >= np.array(b[0::2])) & (centers <= np.array(b[1::2])), axis=1)
        elements = elements[inside]
        used = np.unique(elements)
        newIndex = -np.ones(len(nodes), dtype=int)
        newIndex[used] = np.arange(len(used))
        fem.nodes = {'Position': nodes[used]}
        fem.elements = [{'Name': 'block', 'Tet10': newIndex[elements]}]
        fem.VolumeToSurfaceElements()
    return fem

def NGsolveMesh(shape, maxh):
    import ngsolve as ngs
    from netgen.occ import OCCGeometry
    mesh = ngs.Mesh(OCCGeometry(shape).GenerateMesh(maxh=maxh))
    fem = FEMinterface()
    fem.ImportMeshFromNGsolve(mesh, density=rho, youngsModulus=E, poissonsRatio=nu, meshOrder=2)
    return fem

def NodeSet(fem, condition):
    """the nodes of fem where condition(positions) is True, with weights from the surface areas"""
    nodes = list(np.nonzero(condition(fem.nodes['Position']))[0])
    if len(nodes) < 3:
        raise ValueError('a node set has fewer than 3 nodes')
    return (nodes, list(fem.GetNodeWeightsFromSurfaceAreas(nodes)))

def Plane(axis, value, tol=1e-6, **bounds):
    """the nodes with coordinate axis equal to value, within the bounds (x=(a, b), ...)"""
    def Condition(p):
        result = np.abs(p[:, axis] - value) < tol
        for (name, (a, b)) in bounds.items():
            k = 'xyz'.index(name)
            result &= (p[:, k] >= a - tol) & (p[:, k] <= b + tol)
        return result
    return Condition

def CylinderSurface(center, radius, zRange, tol=1e-4):
    """the nodes on the cylinder of axis z through center"""
    def Condition(p):
        r = np.sqrt((p[:, 0] - center[0])**2 + (p[:, 1] - center[1])**2)
        return (np.abs(r - radius) < tol*max(1., radius)) & (p[:, 2] >= zRange[0] - 1e-6) & (p[:, 2] <= zRange[1] + 1e-6)
    return Condition

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the setups: the reduced parts and the reference bodies, each a mesh with its interfaces; the joints between the
#interfaces; the interfaces 'clamp' and 'tip'; offsets of interfaces; the load of 1 rad and the period
def Setup(name):
    s = {'name': name, 'rbe': 'RBE2' if name.endswith('RBE2') else 'RBE3', 'offsets': {}}
    if name in ['beam', 'beamRBE2']:
        (L, h, cell) = (2., 0.2, 0.1)
        boxes = [[0, 1, -h/2, h/2, -h/2, h/2], [1, 2, -h/2, h/2, -h/2, h/2]]
        def Faces(fem, names):
            conditions = {'clamp': Plane(0, 0.), 'j1': Plane(0, 1.), 'tip': Plane(0, 2.)}
            return {n: NodeSet(fem, conditions[n]) for n in names}
        parts = []
        for (box, names) in zip(boxes, [['clamp', 'j1'], ['j1', 'tip']]):
            fem = BlockMesh(box, cell)
            parts.append({'fem': fem, 'interfaces': Faces(fem, names)})
        fem = BlockMesh([0, 2, -h/2, h/2, -h/2, h/2], cell)
        s['reference'] = [{'fem': fem, 'interfaces': Faces(fem, ['clamp', 'tip'])}]
        s['joints'] = [(('j1', 0), ('j1', 1), [1]*6)]
        EI, GJ = E*h**4/12, G*0.1406*h**4
        s['force'] = [0, 2*EI/L**2, 0]
        s['torque'] = [torsionRatio*GJ/L, 0, 0]
        s['period'] = 2*np.pi/(1.875**2*np.sqrt(EI/(rho*h**2*L**4)))
    elif name == 'tube':
        from netgen.occ import Cylinder, Pnt, X
        (L, ro, ri, maxh) = (2., 0.1, 0.06, 0.04)
        def Tube(x0, x1):
            return Cylinder(Pnt(x0, 0, 0), X, r=ro, h=x1 - x0) - Cylinder(Pnt(x0, 0, 0), X, r=ri, h=x1 - x0)
        planes = {'clamp': 0., 'j1': 1., 'tip': 2.}
        parts = []
        for ((x0, x1), names) in zip([(0, 1), (1, 2)], [['clamp', 'j1'], ['j1', 'tip']]):
            fem = NGsolveMesh(Tube(x0, x1), maxh)
            parts.append({'fem': fem, 'interfaces': {n: NodeSet(fem, Plane(0, planes[n])) for n in names}})
        fem = NGsolveMesh(Tube(0, 2), maxh)
        s['reference'] = [{'fem': fem, 'interfaces': {n: NodeSet(fem, Plane(0, planes[n])) for n in ['clamp', 'tip']}}]
        s['joints'] = [(('j1', 0), ('j1', 1), [1]*6)]
        I = np.pi/4*(ro**4 - ri**4)
        EI, GJ = E*I, G*2*I
        s['force'] = [0, 2*EI/L**2, 0]
        s['torque'] = [torsionRatio*GJ/L, 0, 0]
        s['period'] = 2*np.pi/(1.875**2*np.sqrt(EI/(rho*np.pi*(ro**2 - ri**2)*L**4)))
    elif name == 'Lshape':
        (L1, L2, h, cell) = (1.2, 1.2, 0.2, 0.1)
        boxes = [[0., L1, -h/2, h/2, -h/2, h/2], [L1 - h, L1, h/2, h/2 + L2, -h/2, h/2]]
        def Faces(fem, names):
            conditions = {'clamp': Plane(0, 0.), 'j1': Plane(1, h/2, x=(L1 - h, L1)), 'tip': Plane(1, h/2 + L2)}
            return {n: NodeSet(fem, conditions[n]) for n in names}
        parts = []
        for (box, names) in zip(boxes, [['clamp', 'j1'], ['j1', 'tip']]):
            fem = BlockMesh(box, cell)
            parts.append({'fem': fem, 'interfaces': Faces(fem, names)})
        fem = BlockMesh([0, L1, -h/2, h/2 + L2, -h/2, h/2], cell, boxes)
        s['reference'] = [{'fem': fem, 'interfaces': Faces(fem, ['clamp', 'tip'])}]
        s['joints'] = [(('j1', 0), ('j1', 1), [1]*6)]
        EI, GJ = E*h**4/12, G*0.1406*h**4
        s['force'] = [0, 0, 1/(L2**2/(2*EI) + L1*L2/GJ + L1**2/(2*EI))]
        s['torque'] = [0, 0, 0]
        s['period'] = 2*np.pi/(1.875**2*np.sqrt(EI/(rho*h**2*(L1 + L2)**4)))
    elif name in ['hinge', 'hingeRBE2']:
        from netgen.occ import Box, Cylinder, Pnt, Z
        (La, Lb, b, t, c, rh, maxh) = (1., 1., 0.2, 0.1, 0.1, 0.04, 0.06)
        xe = La - c #the axis of the eyes
        plateA = Box(Pnt(0, -b/2, 0), Pnt(La, b/2, t)) - Cylinder(Pnt(xe, 0, -t), Z, r=rh, h=3*t)
        plateB = Box(Pnt(La - 2*c, -b/2, t), Pnt(La - 2*c + Lb, b/2, 2*t)) - Cylinder(Pnt(xe, 0, 0), Z, r=rh, h=3*t)
        bodies = []
        for (shape, names) in zip([plateA, plateB], [['clamp', 'eyeA'], ['eyeB', 'tip']]):
            fem = NGsolveMesh(shape, maxh)
            sets = {'clamp': lambda f: NodeSet(f, Plane(0, 0.)), 'eyeA': lambda f: NodeSet(f, CylinderSurface([xe, 0], rh, (0, t))),
                    'eyeB': lambda f: NodeSet(f, CylinderSurface([xe, 0], rh, (t, 2*t))), 'tip': lambda f: NodeSet(f, Plane(0, La - 2*c + Lb))}
            bodies.append({'fem': fem, 'interfaces': {n: sets[n](fem) for n in names}})
        parts = bodies
        s['reference'] = bodies #two meshes of tetrahedra, the same joint
        s['offsets'] = {'eyeA': [0, 0, t/2], 'eyeB': [0, 0, -t/2]} #the joint between the plates
        s['joints'] = [(('eyeA', 0), ('eyeB', 1), [1, 1, 1, 1, 1, 0])]
        s['referenceJoints'] = [(('eyeA', 0), ('eyeB', 1), [1, 1, 1, 1, 1, 0])]
        s['hingeStiffness'] = 3*E*t*b**3/12/Lb #the in-plane bending stiffness of plate B as a cantilever
        EI = E*b*t**3/12
        GJ = G*b*t**3/3*(1 - 0.63*t/b)
        s['force'] = [0, 0, 1/((Lb - c)**2/(2*EI) + (Lb - c)*La/EI)]
        s['torque'] = [torsionRatio*GJ/(La + Lb - 2*c), 0, 0]
        s['period'] = 2*np.pi/(1.875**2*np.sqrt(EI/(rho*b*t*(La + Lb - 2*c)**4)))
    else:
        raise ValueError('unknown setup ' + name)
    s['parts'] = parts
    s.setdefault('referenceJoints', [])
    if referenceKind == 'cut': #the reference meshes are the parts, coupled like the reduced model
        s['reference'] = parts
        s['referenceJoints'] = s['joints']
    return s

def MassStiffness(fem):
    """the linear mass and stiffness matrices of the mesh, from an ObjectSolidFEM in its reference configuration"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    fem.CreateSolidFEM(mbs, material)
    mbs.Assemble()
    [M, K, D] = mbs.ComputeLinearizedSystem(useSparseMatrices=True)
    fem.massMatrix = M
    fem.stiffnessMatrix = K

def PrepareReduced(setup):
    """the HCB modes of each part, with RBE2 or RBE3 interfaces"""
    for part in setup['parts']:
        fem = part['fem']
        MassStiffness(fem)
        names = list(part['interfaces'])
        mode = HCBstaticModeSelection.RBE2 if setup['rbe'] == 'RBE2' else HCBstaticModeSelection.RBE3
        fem.ComputeHurtyCraigBamptonModes(boundaryNodesList=[part['interfaces'][n][0] for n in names], nEigenModes=nEigenModes,
                                          useSparseSolver=True, computationMode=mode,
                                          boundaryNodesWeights=[part['interfaces'][n][1] for n in names])
        part['cms'] = ObjectFFRFreducedOrderInterface(fem)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Settings(setup, tEnd, threads=1):
    stepSize = setup['period']/stepsPerPeriod
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = max(1, int(round(tEnd/stepSize)))
    settings.timeIntegration.generalizedAlpha.spectralRadius = spectralRadius
    settings.timeIntegration.generalizedAlpha.computeInitialAccelerations = False
    settings.timeIntegration.generalizedAlpha.checkInitialConstraints = False #the eyes of the hinge meet to 4e-6 m
    settings.timeIntegration.newton.relativeTolerance = 1e-8
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.sensors.writePeriod = stepSize
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.parallel.numberOfThreads = threads #the assembly of the tetrahedra
    return settings

def Build(setup, level, bodies, markerOf, joints):
    """ground clamp, joints, the load on the tip and its sensors; markerOf(name, index) gives the marker"""
    mbs = setup['mbs']
    oGround = mbs.AddObject(ObjectGround())
    (clampNodes, clampWeights) = [b for b in bodies if 'clamp' in b['interfaces']][0]['interfaces']['clamp']
    clampFem = [b for b in bodies if 'clamp' in b['interfaces']][0]['fem']
    clampCenter = list(np.array(clampWeights) @ clampFem.nodes['Position'][clampNodes])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localPosition=clampCenter))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, markerOf('clamp')], constrainedAxes=[1]*6))
    for ((nameA, iA), (nameB, iB), axes) in joints:
        mbs.AddObject(GenericJoint(markerNumbers=[markerOf(nameA, iA), markerOf(nameB, iB)], constrainedAxes=axes))
        if axes[5] == 0: #a torsional spring about the axis of the revolute joint, so that the plates do not swing freely in the plane
            mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[markerOf(nameA, iA), markerOf(nameB, iB)],
                                                               stiffness=setup['hingeStiffness']))
    period = setup['period']
    rampTime = 0.1*period
    def LoadRamp(mbs, t, load):
        factor = 1. if t >= rampTime else 0.5*(1 - cMath.cos(np.pi*t/rampTime))
        return list(factor*np.array(load))
    mTip = markerOf('tip')
    mbs.AddLoad(LoadForceVector(markerNumber=mTip, loadVector=list(level*np.array(setup['force'])), loadVectorUserFunction=LoadRamp))
    if tipLoad == 'torque':
        mbs.AddLoad(LoadTorqueVector(markerNumber=mTip, loadVector=list(level*np.array(setup['torque'])), loadVectorUserFunction=LoadRamp))
    elif Couple(setup) is not None:
        force = Couple(setup)[2]
        for (name, sign) in [('tipA', 1), ('tipB', -1)]:
            mbs.AddLoad(LoadForceVector(markerNumber=markerOf(name), loadVector=list(sign*level*force), loadVectorUserFunction=LoadRamp))
    return [mbs.AddSensor(SensorMarker(markerNumber=mTip, outputVariableType=v, storeInternal=True))
            for v in [exu.OutputVariableType.Position, exu.OutputVariableType.RotationMatrix]]

def Solve(setup, mbs, sensors, tEnd, threads=1):
    mbs.Assemble()
    settings = Settings(setup, tEnd, threads)
    timer = time.time()
    failed = None
    try:
        mbs.SolveDynamic(settings, storeSolver=True)
    except exu.SolverError:
        failed = mbs.systemData.GetTime()
    cpu = time.time() - timer
    it = mbs.sys['dynamicSolver'].it
    steps = max(1, int(round(mbs.systemData.GetTime()/(setup['period']/stepsPerPeriod))))
    stats = {'cpu': cpu, 'failed': failed, 'newtonPerStep': it.newtonStepsCount/steps, 'jacobiansPerStep': it.newtonJacobiCount/steps,
             'steps': steps}
    return stats, [mbs.GetSensorStoredData(s) for s in sensors]

def RunReference(setup, level, neoHooke=False):
    """the reference of TET10 meshes; MaterialSolidBasic (Saint Venant-Kirchhoff), or MaterialSolidNeoHooke with the same
    E and nu, for the levels at which Saint Venant-Kirchhoff loses stability in compression"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    setup['mbs'] = mbs
    if neoHooke:
        material = mbs.AddMaterial(MaterialSolidNeoHooke(density=rho, youngsModulus=E, poissonsRatio=nu))
    else:
        material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    markers = {}
    for (i, body) in enumerate(setup['reference']):
        [oMesh, nodes] = body['fem'].CreateSolidFEM(mbs, material)
        positions = body['fem'].nodes['Position']
        for (n, (meshNodes, weights)) in body['interfaces'].items():
            offset = setup['offsets'].get(n, [0, 0, 0])
            if setup['rbe'] == 'RBE2':
                #RBE2: a light rigid body, each node of the interface on it by a spherical joint
                center = np.array(weights) @ positions[meshNodes]
                oRigid = mbs.CreateRigidBody(inertia=InertiaCuboid(rho, [rigidSize]*3), referencePosition=list(center))
                for k in meshNodes:
                    mNode = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k]))
                    mRigid = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid, localPosition=list(positions[k] - center)))
                    mbs.AddObject(SphericalJoint(markerNumbers=[mNode, mRigid], visualization=VSphericalJoint(show=False)))
                markers[(n, i)] = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oRigid, localPosition=offset))
                if n == 'tip' and Couple(setup) is not None:
                    for (name, o) in zip(['tipA', 'tipB'], Couple(setup)[:2]):
                        markers[(name, i)] = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oRigid, localPosition=o))
            else:
                markers[(n, i)] = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oMesh, meshNodeNumbers=meshNodes, weightingFactors=weights,
                                                                       localHT=HTtranslate(offset), rotationMode=referenceMarkerMode))
                if n == 'tip' and Couple(setup) is not None:
                    for (name, o) in zip(['tipA', 'tipB'], Couple(setup)[:2]):
                        markers[(name, i)] = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oMesh, meshNodeNumbers=meshNodes, weightingFactors=weights,
                                                                                  localHT=HTtranslate(o), rotationMode=referenceMarkerMode))
    def MarkerOf(name, index=None):
        return [m for ((n, i), m) in markers.items() if n == name and (index is None or i == index)][0]
    sensors = Build(setup, level, setup['reference'], MarkerOf, setup['referenceJoints'])
    return Solve(setup, mbs, sensors, periodsReference*setup['period'], int(os.environ.get('STUDY_THREADS', '1')))

def RunReduced(setup, level, variant, tEnd):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    setup['mbs'] = mbs
    mode = int(variant[0])
    markers = {}
    for (i, part) in enumerate(setup['parts']):
        oBody = part['cms'].AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0])['oFFRFreducedOrder']
        if variant == '2n':
            mbs.SetObjectParameter(oBody, 'precomputeMarkerModes', False)
        for (n, (meshNodes, weights)) in part['interfaces'].items():
            markers[(n, i)] = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=meshNodes, weightingFactors=weights,
                                                                   localHT=HTtranslate(setup['offsets'].get(n, [0, 0, 0])), rotationMode=mode))
            if n == 'tip' and Couple(setup) is not None:
                for (name, o) in zip(['tipA', 'tipB'], Couple(setup)[:2]):
                    markers[(name, i)] = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=meshNodes, weightingFactors=weights,
                                                                              localHT=HTtranslate(o), rotationMode=mode))
    def MarkerOf(name, index=None):
        return [m for ((n, i), m) in markers.items() if n == name and (index is None or i == index)][0]
    sensors = Build(setup, level, setup['parts'], MarkerOf, setup['joints'])
    return Solve(setup, mbs, sensors, tEnd)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Run(name, folder, tag='', cases=None):
    os.makedirs(folder, exist_ok=True)
    timer = time.time()
    setup = Setup(name)
    PrepareReduced(setup)
    info = {'period': setup['period'], 'referenceNodes': [len(b['fem'].nodes['Position']) for b in setup['reference']],
            'modes': [p['cms'].nModes for p in setup['parts']],
            'interfaceNodes': {n: len(v[0]) for p in setup['parts'] for (n, v) in p['interfaces'].items()}}
    print(name, 'prepared in', round(time.time() - timer, 1), 's:', info, flush=True)
    results = {'info': info, 'runs': {}}
    for level in levels:
        for case in (cases if cases is not None else ['reference'] + variants):
            variant = case
            if case == 'reference':
                (stats, data) = RunReference(setup, level)
                if stats['failed'] is not None: #below a principal stretch of 1/sqrt(3) Saint Venant-Kirchhoff is unstable (#3615)
                    print(name, level, 'reference failed at', round(stats['failed']/setup['period'], 2), 'periods; Neo-Hooke', flush=True)
                    (stats, data) = RunReference(setup, level, neoHooke=True)
                    stats['material'] = 'NeoHooke'

            else:
                (stats, data) = RunReduced(setup, level, variant, (periodsCost if variant == '2n' else periodsReduced)*setup['period'])
            key = name + '_' + str(level) + '_' + case
            np.savez_compressed(os.path.join(folder, key + '.npz'), position=data[0], rotation=data[1])
            results['runs'][key] = stats
            print(key, {k: (round(v, 3) if isinstance(v, float) else v) for (k, v) in stats.items()}, flush=True)
            json.dump(results, open(os.path.join(folder, name + tag + '.json'), 'w'), indent=1)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def RotationAngles(rotations, R0=None):
    """the angles of the rotations (rows of 9 values) relative to R0, or to the first"""
    R0 = np.array(rotations[0] if R0 is None else R0).reshape(3, 3)
    return np.array([cMath.acos(float(np.clip(0.5*(np.trace(R0.T @ np.array(r).reshape(3, 3)) - 1), -1, 1))) for r in rotations])

def Evaluate(folder, name, level, variant, period):
    ref = np.load(os.path.join(folder, name + '_' + str(level) + '_reference.npz'))
    red = np.load(os.path.join(folder, name + '_' + str(level) + '_' + variant + '.npz'))
    (pRef, RRef, p, R) = (ref['position'][:, 1:], ref['rotation'][:, 1:], red['position'][:, 1:], red['rotation'][:, 1:])
    n = min(len(pRef), len(p))
    nPeriod = stepsPerPeriod + 1
    amplitudeRef = np.max(np.linalg.norm(pRef - pRef[0], axis=1))
    rotationRef = np.max(RotationAngles(RRef))
    difference = np.linalg.norm(p[:n] - pRef[:n], axis=1)
    angleDifference = np.array([RotationAngles([R[k]], RRef[k])[0] for k in range(n)])
    amplitude = np.linalg.norm(p - p[0], axis=1)
    m = min(nPeriod, len(amplitude)//2)
    return {'amplitudeRef': amplitudeRef, 'rotationRef': rotationRef,
            'error1': difference[:min(n, nPeriod)].max()/amplitudeRef, 'error2': difference.max()/amplitudeRef,
            'rotationError2': angleDifference.max()/max(rotationRef, 1e-12),
            'amplitudeRatio': amplitude[-m:].max()/max(amplitude[:m].max(), 1e-12) if len(amplitude) > 2*nPeriod else None,
            'periodsDone': len(p)/stepsPerPeriod}

def Report(folder):
    files = [f for f in sorted(os.listdir(folder)) if f.endswith('.json')]
    names = sorted(set(f[:-5].split('@')[0] for f in files)) #name@levels.json: a run of a subset of the levels
    for name in names:
        results = {'runs': {}}
        for f in files:
            if f[:-5].split('@')[0] == name:
                part = json.load(open(os.path.join(folder, f)))
                results['info'] = part['info']
                results['runs'].update(part['runs'])
        period = results['info']['period']
        info = results['info']
        print('\n**' + name + '**: period %.3f s, reference nodes %s, modes %s, interface nodes %s\n' % (info['period'],
              ' + '.join(str(n) for n in info['referenceNodes']), ' + '.join(str(n) for n in info['modes']),
              ', '.join(n + ' ' + str(v) for (n, v) in info['interfaceNodes'].items())))
        shown = [v for v in variants if v != '2n' and any(k.endswith('_' + v) for k in results['runs'])]
        cost = [v for v in variants if any(k.endswith('_' + v) for k in results['runs'])]
        head = ' / '.join(shown)
        print('| level | tip rotation of the reference | error 2 periods: %s | first period: %s | amplitude after 100 periods: %s | time (s): ref / %s | Newton per step: ref / %s |'
              % (head, head, head, ' / '.join(cost), head))
        print('|---|---|---|---|---|---|---|')
        for level in levels:
            keys = {v: name + '_' + str(level) + '_' + v for v in ['reference'] + cost}
            if not all(k in results['runs'] for k in keys.values()):
                continue
            stats = {v: results['runs'][k] for (v, k) in keys.items()}
            ev = {v: Evaluate(folder, name, level, v, period) for v in shown}
            def Failed(v, text):
                return text + (' (failed at ' + str(round(stats[v]['failed']/period, 1)) + ' T)' if stats[v]['failed'] is not None else '')
            neoHooke = ' (NH)' if stats['reference'].get('material', '') == 'NeoHooke' else ''
            print('| %g%s | %.3f | %s | %s | %s | %s | %s |' % (level, neoHooke, ev[shown[0]]['rotationRef'],
                  ' / '.join(Failed(v, '%.3f' % ev[v]['error2']) for v in shown),
                  ' / '.join('%.3f' % ev[v]['error1'] for v in shown),
                  ' / '.join(('%.3f' % ev[v]['amplitudeRatio']) if ev[v]['amplitudeRatio'] is not None else '-' for v in shown),
                  ' / '.join('%.1f' % stats[v]['cpu'] for v in ['reference'] + cost),
                  ' / '.join('%.2f' % stats[v]['newtonPerStep'] for v in ['reference'] + shown)))

if __name__ == '__main__':
    folder = sys.argv[3] if len(sys.argv) > 3 else (sys.argv[2] if sys.argv[1] == 'report' and len(sys.argv) > 2 else 'markerStudy')
    if sys.argv[1] == 'run':
        if len(sys.argv) > 5: #a subset of the levels and of the cases (reference, variants)
            levels = [float(v) for v in sys.argv[4].split(',')]
            Run(sys.argv[2], folder, '@' + sys.argv[4] + '#' + sys.argv[5].replace(',', '_'), sys.argv[5].split(','))
        elif len(sys.argv) > 4: #a subset of the levels
            levels = [float(v) for v in sys.argv[4].split(',')]
            Run(sys.argv[2], folder, '@' + sys.argv[4])
        else:
            Run(sys.argv[2], folder)
    else:
        Report(folder)
