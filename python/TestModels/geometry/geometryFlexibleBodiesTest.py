#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry and exudyn.FEM on netgen: FEMmodel.MeshFromGeometry - the tetrahedra of a part, its named
#           faces as node and surface sets, its solid as element set, the exact cylinder in metaData['geometry'],
#           GetInterface by the name of a set; the flexible body types of CreateMultibodyModel: a cantilever with a
#           face of the role 'fixed', as reduced body ('ffrf') and as nonlinear finite elements ('fem'), bent by
#           gravity against the beam theory, the ffrf body also in the bending stress of its stress modes; a pendulum of three parts - a fixed base with a pin, an arm hanging on
#           the pin with clearance (ffrf, revolute joint on the interface of its bore) and a link bonded below the arm
#           (fem, fixed joint on the interfaces of the touching faces), with a named face 'tip' of the role 'RBE3' -
#           swings under gravity as the rigid model of the same description does; a shaft (fem) in a bearing and in
#           a hub (ffrf) with an interface of each joint on its one cylindrical face; a stepped shaft whose Tet10
#           netgen inverts at the shoulders, straightened by MeshFromGeometry. The result is the sum of the
#           coordinates of the tip at the end plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np
import netgen.occ #noqa: F401 - needs netgen; the test suite skips the model without it
import exudyn.geometry as eg
from exudyn.FEM import FEMmodel
from exudyn.itemInterface import MaterialSolidBasic, SensorMarker, SensorBody

testIsActive = exu.sys.get('testIsActive', False)   #True only while a runner runs this file
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('geometryFlexibleBodiesTest: FAILED: ' + message)
        failed += 1

def Near(a, b, tol=1e-9):
    return np.max(np.abs(np.array(a, dtype=float) - np.array(b, dtype=float))) <= tol*max(1., np.max(np.abs(b)))

(rho, E, nu, g) = (7850., 2.1e11, 0.3, 9.81)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mesh of a part with a bore
(L, h, rBore) = (0.2, 0.02, 0.004)
beam = eg.Box([0, -h/2, -h/2], [L, h/2, h/2], name='beam') - eg.Cylinder([0.18, 0, -h/2], [0, 0, 1], rBore, h)
beam.Faces(normal=[-1, 0, 0]).Expect(1).Name('clamped')
beam.Faces(surfaceType='cylinder').Expect(1).Name('bore')
fem = FEMmodel()
fem.MeshFromGeometry(beam, maxMeshSize=0.008, order=2, localMaxMeshSize={'bore': 0.003})
Check([s['Name'] for s in fem.nodeSets] == ['bore', 'clamped'] and [s['Name'] for s in fem.surfaceSets] == ['bore', 'clamped']
      and [s['Name'] for s in fem.elementSets] == ['beam'], 'the sets by the names of the faces and the solid')
Check(fem.CheckMesh() and list(fem.elements[0]) == ['Name', 'Tet10'], 'a valid Tet10 mesh')
positions = fem.GetNodePositionsAsArray()
p = positions[fem.GetNodeSet('bore')]
Check(Near(np.linalg.norm(p[:, :2] - [0.18, 0], axis=1), rBore*np.ones(len(p)), 1e-12), 'the nodes of the bore on the exact cylinder')
Check(Near(positions[fem.GetNodeSet('clamped'), 0], np.zeros(len(fem.GetNodeSet('clamped'))), 1e-14), 'the clamped nodes at x = 0')
faceNodes = fem.GetSolidElementFaceNodes(fem.GetSurfaceSet('clamped'))
Check(set(np.unique(faceNodes)) == set(fem.GetNodeSet('clamped')), 'the surface set has the faces of the node set')
entity = fem.metaData['geometry']['entities']['bore']
Check(entity['surfaceType'] == 'cylinder' and Near(entity['axis'], [0, 0, 1]) and Near(entity['radius'], rBore) and
      Near(entity['axisPoint'][:2], [0.18, 0]), 'the exact cylinder in metaData: ' + str(entity))
Check(beam.Faces(name='bore').Ids() == [entity['ids'][0]] and beam.Faces(name='clamped').Expect(1) is not None,
      'the names of the geometry kept after meshing')
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
mass = beam.MassProperties(rho).mass
Check(abs(fem.massMatrix.sum()/3/mass - 1) < 1e-5, 'the mass of the curved Tet10 mesh: ' + str(fem.massMatrix.sum()/3/mass - 1))
interface = fem.GetInterface('clamped')
reference = fem.GetInterface(fem.GetNodeSet('clamped'), fem.nodeSets[1]['NodeWeights'])
Check(Near(interface['projector'], reference['projector'], 1e-14) and Near(interface['center'], [0, 0, 0], 1e-14),
      'GetInterface by the name of a node set')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a stepped shaft of three fused cylinders with 1 mm shoulders: the mid nodes of netgen on the cylinders invert some
#Tet10 in the thin layer of a shoulder; MeshFromGeometry gives them straight edges and warns
(rShaft, LShaft) = (0.0125, 0.05)
shaft = (eg.Cylinder([0, 0, 0], [0, 1, 0], rShaft, 0.2*LShaft) + eg.Cylinder([0, 0.2*LShaft, 0], [0, 1, 0], rShaft + 0.001, 0.6*LShaft)
         + eg.Cylinder([0, 0.8*LShaft, 0], [0, 1, 0], rShaft, 0.2*LShaft))
shaft.Solids().Name('shaft')
straightened = exu.diagnostics.warnings.counts.get('FEM.meshElementsStraightened', 0)
femShaft = FEMmodel()
femShaft.MeshFromGeometry(shaft, maxMeshSize=0.01, order=2)
straightened = exu.diagnostics.warnings.counts.get('FEM.meshElementsStraightened', 0) - straightened
Check(straightened == 1 and femShaft.CheckMesh(), 'the inverted Tet10 of the shaft straightened, with a warning: '
      + str(straightened) + ' warnings')
femShaft.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
massShaft = shaft.MassProperties(rho).mass
#the straight edges of 12 of the 365 elements on the cylinders lose 0.26 % of the mass; without them the mass matrix
#raises (an element inverted at an integration point)
Check(abs(femShaft.massMatrix.sum()/3/massShaft - 1) < 5e-3, 'the mass of the shaft: ' + str(femShaft.massMatrix.sum()/3/massShaft - 1))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a cantilever clamped at a face of the role 'fixed', bent by gravity: ffrf and fem against the beam theory
(Lc, hc) = (0.3, 0.02)
def Cantilever(bodyType):
    geo = eg.Box([0, -hc/2, -hc/2], [Lc, hc/2, hc/2], name='cantilever')
    desc = eg.ModelDescription(geo)
    desc.SetPart('cantilever', bodyType=bodyType, options={'maxMeshSize': 0.01})
    desc.SetFace(geo.Faces(normal=[-1, 0, 0]).Expect(1), name='clamped', role='fixed')
    desc.SetFace(geo.Faces(normal=[1, 0, 0]).Expect(1), name='end', role='load')
    desc.SetFace(geo.Faces(normal=[0, 0, 1]).Expect(1), color='red') #drawn in red, no role
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    model = eg.CreateMultibodyModel(mbs, geo, description=desc, gravity=[0, 0, -g])
    exu.Print(model['text'])
    body = model['bodies'][0]
    #the faces of the mesh on the top face drawn in red, the others in the color of the part
    o = body['objectNumber']
    (trigs, faceColors) = (np.array(mbs.GetObjectParameter(o, 'VtriangleMesh')), np.array(mbs.GetObjectParameter(o, 'VfaceColors')))
    red = np.all(np.isclose(faceColors[:, :3], [0.90, 0.25, 0.25]), axis=1)
    onTop = np.all(np.isclose(body['fem'].GetNodePositionsAsArray()[trigs[:, :3], 2], hc/2), axis=1)
    Check(len(faceColors) == len(trigs) and np.array_equal(red, onTop) and np.sum(red) > 0,
          bodyType + ': the faces of the mesh on the face colored in the description drawn in its color')
    sEnd = mbs.AddSensor(SensorMarker(markerNumber=body['markers']['end'], outputVariableType=exu.OutputVariableType.Position,
                                      storeInternal=True))
    mbs.Assemble()
    sim = exu.SimulationSettings()
    sim.staticSolver.verboseMode = 0
    sim.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(sim)
    stress = None
    if bodyType == 'ffrf': #the stress xx of the stress modes in the top fiber at the middle of the length
        positions = body['fem'].GetNodePositionsAsArray()
        nodes = np.where((np.abs(positions[:, 0] - Lc/2) < 1e-6) & (np.abs(positions[:, 2] - hc/2) < 1e-6))[0]
        stress = np.mean([mbs.GetObjectOutputSuperElement(body['objectNumber'], exu.OutputVariableType.StressLocal, int(n))[0]
                          for n in nodes])
    return (model, mbs.GetSensorValues(sEnd), stress)

wBeam = rho*hc**2*g*Lc**4/(8*E*hc**4/12) #the deflection of the end by Euler-Bernoulli
deflections = []
for bodyType in ('ffrf', 'fem'):
    (model, pEnd, stress) = Cantilever(bodyType)
    body = model['bodies'][0]
    Check(body['bodyType'] == bodyType and list(body['markers']) == (['clamped', 'end'] if bodyType == 'ffrf' else ['end']),
          bodyType + ': the interfaces ' + str(list(body['markers'])))
    deflections.append(-pEnd[2])
    exu.Print(bodyType + ': deflection of the end', -pEnd[2], 'against the beam theory', wBeam)
    Check(abs(-pEnd[2]/wBeam - 1) < 0.03, bodyType + ': the deflection of the cantilever within 3 percent of the beam '
          'theory: ' + str(-pEnd[2]/wBeam))
    if stress is not None:
        stressBeam = rho*hc**2*g*(Lc/2)**2/2/(hc**3/6) #the bending stress of the top fiber at the middle
        exu.Print('ffrf: stress xx at the middle of the top', stress, 'against the beam theory', stressBeam)
        Check(abs(stress/stressBeam - 1) < 0.05, 'ffrf: the stress of the stress modes within 5 percent of the beam '
              'theory: ' + str(stress/stressBeam))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a face in two joints: a shaft (fem) in a bearing block and in a hub (ffrf) tied to it; each interface has the nodes
#of the shaft inside the face it touches
zAxis = [0, 0, 1]
block = eg.Box([-0.03, -0.03, -0.02], [0.03, 0.03, 0.02], name='block') - eg.Cylinder([0, 0, -0.02], zAxis, 0.0102, 0.04)
shaft = eg.Cylinder([0, 0, -0.02], zAxis, 0.01, 0.1, name='shaft')
hub = eg.Cylinder([0, 0, 0.05], zAxis, 0.03, 0.02, name='hub') - eg.Cylinder([0, 0, 0.05], zAxis, 0.01, 0.02)
machine = eg.Assembly([block, shaft, hub], name='machine')
desc = eg.ModelDescription(machine, pairOptions={'clearance': 0.0005})
desc.SetPart('block', bodyType='ground')
desc.SetPart('shaft', bodyType='fem', options={'maxMeshSize': 0.006})
desc.SetPart('hub', bodyType='ffrf', options={'maxMeshSize': 0.008, 'nModes': 4})
model = eg.CreateMultibodyModel(exu.SystemContainer().AddSystem(), machine, description=desc)
exu.Print(model['text'])
shaftBody = next(b for b in model['bodies'] if b['name'] == 'shaft')
ranges = {}
for x in shaftBody['interfaces']:
    z = shaftBody['fem'].GetNodePositionsAsArray()[x['nodes'], 2]
    ranges[x['name']] = [float(min(z)), float(max(z))]
touched = {'shaft_6': [-0.02, 0.02], 'shaft_6-2': [0.05, 0.07]} #the z-range of the block and of the hub
Check(sorted(ranges) == sorted(touched) and
      all(abs(ranges[n][i] - touched[n][i]) < 0.001 for n in touched for i in range(2)) and
      [j['type'] for j in model['joints']] == ['revolute', 'fixed'],
      'the interfaces of the shaft where it touches the block and the hub: ' + str(ranges))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a pendulum: base (fixed) with a pin, arm (ffrf) on the pin, link (fem) bonded below the arm
(r, c) = (0.005, 0.0002) #the radius of the pin, the radial clearance of the bore of the arm
xAxis = [1, 0, 0]
base = eg.Box([-0.04, -0.02, -0.02], [-0.02, 0.02, 0.02], name='base') + eg.Cylinder([-0.03, 0, 0], xAxis, r, 0.045)
arm = eg.Box([0, -0.01, -0.15], [0.01, 0.01, 0.01], name='arm') - eg.Cylinder([0, 0, 0], xAxis, r + c, 0.01)
link = eg.Box([0, -0.01, -0.22], [0.01, 0.01, -0.15], name='link')
asm = eg.Assembly([base, arm, link], name='flexiblePendulum')

def Pendulum(flexible):
    """the model of the description, with the arm 'ffrf' and the link 'fem' if flexible, and the sensor of the tip"""
    desc = eg.ModelDescription(asm, pairOptions={'clearance': 0.0005})
    desc.SetPart('base', bodyType='ground')
    tip = asm.Faces(normal=[0, 0, -1], ofSolids=asm.Solids(name='link')).Expect(1)
    desc.SetFace(tip, name='tip', role='RBE3')
    if flexible:
        desc.SetPart('arm', bodyType='ffrf', options={'nModes': 6, 'maxMeshSize': 0.01})
        desc.SetPart('link', bodyType='fem', options={'maxMeshSize': 0.01, 'nModes': 6}) #nModes of 'ffrf' ignored
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    model = eg.CreateMultibodyModel(mbs, asm, description=desc, gravity=[0, -g, 0])
    exu.Print(model['text'])
    link = next(b for b in model['bodies'] if 'link' in b['name'].split('+')) #with the arm one body if rigid
    if flexible:
        sTip = mbs.AddSensor(SensorMarker(markerNumber=link['markers']['tip'],
                                          outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    else:
        pLocal = tip.Center() - np.array(mbs.GetObjectOutputBody(link['objectNumber'], exu.OutputVariableType.Position,
                                                                 [0, 0, 0], exu.ConfigurationType.Reference))
        sTip = mbs.AddSensor(SensorBody(bodyNumber=link['objectNumber'], localPosition=list(pLocal),
                                        outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    return (desc, model, SC, mbs, sTip)

(desc, model, SC, mbs, sTip) = Pendulum(True)
Check(desc.BodiesText().split('\n')[0] == '2 bodies, 2 joints, 1 parts fixed' and
      desc.BodiesText().split('\n')[1:] == ['body 0: arm (ffrf)', 'body 1: link (fem)'], 'the bodies before building:\n' +
      desc.BodiesText())
bodies = {b['name']: b for b in model['bodies']}
names = [b['name'] for b in model['bodies']]
joints = [(j['type'], sorted('ground' if i < 0 else names[i] for i in j['bodies'])) for j in model['joints']]
Check(joints == [('revolute', ['arm', 'ground']), ('fixed', ['arm', 'link'])],
      'a revolute joint of the arm on the pin, a fixed joint of the arm and the link: ' + str(joints))
Check(bodies['arm']['bodyType'] == 'ffrf' and len(bodies['arm']['markers']) == 2 and
      bodies['link']['bodyType'] == 'fem' and 'tip' in bodies['link']['markers'] and len(bodies['link']['markers']) == 2,
      'the interfaces: ' + str({n: list(b['markers']) for (n, b) in bodies.items()}))
Check(Near(bodies['arm']['mass'], asm.MassProperties(rho, solids=asm.Solids(name='arm')).mass), 'the mass of the arm')
Check(bodies['arm']['fem'].modeBasis['type'] == 'HCBmodes' and bodies['arm']['fem'].modeBasis['matrix'].shape[1] == 6 + 6,
      'the HCB modes of the arm: the static modes of its second interface and 6 eigenmodes')

def Swing(mbs, sTip, endTime=0.2):
    mbs.Assemble()
    sim = exu.SimulationSettings()
    sim.timeIntegration.endTime = endTime
    sim.timeIntegration.numberOfSteps = 200
    sim.timeIntegration.verboseMode = 0
    sim.timeIntegration.newton.useModifiedNewton = True
    sim.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    sim.solution.file.write = not testIsActive
    mbs.SolveDynamic(sim)
    return (mbs.GetSensorValues(sTip), mbs.GetSensorStoredData(sTip))

(pTip, tipData) = Swing(mbs, sTip)
(descRigid, modelRigid, SCrigid, mbsRigid, sTipRigid) = Pendulum(False)
(pTipRigid, tipDataRigid) = Swing(mbsRigid, sTipRigid)
exu.Print('tip at the end', pTip, ', rigid', pTipRigid)
travel = exu.cMath.norm(tipDataRigid[-1, 1:] - tipDataRigid[0, 1:])
difference = np.max(np.linalg.norm(tipData[:, 1:] - tipDataRigid[:, 1:], axis=1))
exu.Print('the tip moved', travel, 'm; largest difference of the flexible and the rigid model', difference, 'm')
Check(travel > 0.01 and difference < 0.01*travel, 'the flexible pendulum swings as the rigid one: ' + str(difference/travel))

if not testIsActive:
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = float(np.sum(pTip)) + failed
exu.Print('solution of geometryFlexibleBodiesTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-7 #the mesh of another netgen version: 6.2.2607 against 6.2.2608 changes u by 5e-9
