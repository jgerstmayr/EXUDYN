#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry on netgen.occ: the model description of an assembly (ModelDescription) - the materials
#           (the standard ones and one added), the parts with body type and material, a named face with a role, a
#           coupling set on a part pair - as JSON and back (the source of the geometry relative to the JSON file, read
#           from there by Load without a geometry), as the lines of a script run on a copy, and built by
#           CreateMultibodyModel(description=...) into the same model as with the arguments density and ground; an
#           unknown option of a flexible part and an unknown material refused; the queries as data
#           (Selection.QueryArgs, Geometry.Select) for every face and solid; the scene of the viewer with the
#           description: a hidden face, a transparent part, the explosion by face, the face at a point; the pendulum
#           swings; the markers of the faces with a role on a rigid body and on the ground, each part drawn
#           in its color and a face in the color set in the description. Run as a script, it opens the GeometryViewer
#           with the description. The result is the sum of the coordinates of the bob at the end plus the number of
#           failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import json
import exudyn as exu
import numpy as np
import netgen.occ #noqa: F401 - needs netgen; the test suite skips the model without it
import exudyn.geometry as eg
from exudyn.itemInterface import SensorBody

testIsActive = exu.sys.get('testIsActive', False)   #True only while a runner runs this file
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('geometryModelDescriptionTest: FAILED: ' + message)
        failed += 1

def Near(a, b, tol=1e-9):
    return np.max(np.abs(np.array(a, dtype=float) - np.array(b, dtype=float))) <= tol*max(1., np.max(np.abs(b)))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the assembly of geometryMultibodyTest: a shaft in two bearing blocks, an arm with a pin, a link, a bob
r, c = 0.01, 0.0002
xAxis = [1, 0, 0]
def Assembly():
    def Block(x0, name):
        return eg.Box([x0, -0.02, -0.02], [x0 + 0.02, 0.02, 0.02], name=name) - eg.Cylinder([x0, 0, 0], xAxis, r + c, 0.02)
    shaft = eg.Cylinder([-0.07, 0, 0], xAxis, r, 0.14, name='shaft')
    arm = eg.Box([-0.01, -0.015, -0.15], [0.01, 0.015, 0.015], name='arm') - eg.Cylinder([-0.01, 0, 0], xAxis, r, 0.02)
    pin = eg.Cylinder([0.01, 0, -0.13], xAxis, 0.005, 0.035, name='pin')
    link = (eg.Box([0.02, -0.01, -0.27], [0.04, 0.01, -0.12], name='link') - eg.Cylinder([0.02, 0, -0.13], xAxis, 0.005 + c, 0.02)
            - eg.Sphere([0.03, 0, -0.27], 0.0081))
    bob = eg.Sphere([0.03, 0, -0.27], 0.008, name='bob') + eg.Cylinder([0.03, 0, -0.27], [0, 0, -1], 0.003, 0.06)
    return eg.Assembly([Block(-0.06, 'baseLeft'), Block(0.04, 'baseRight'), shaft, arm, pin, link, bob], name='pendulum')
asm = Assembly()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the queries as data: every face and solid found again
for kind in ('face', 'solid'):
    entities = asm.Faces() if kind == 'face' else asm.Solids()
    found = [asm.Select(e.QueryArgs()).Ids() for e in entities]
    Check(found == [[i] for i in entities.Ids()], 'every ' + kind + ' found again by its query as data')
    Check(all(e.Query('geo') == e.Query('geo') for e in entities), 'the query text')
Check(asm.Solids(name='shaft').Faces().Solids().Names() == ['shaft'] and
      len(asm.Solids(name='arm').Faces()) == len(asm.Faces(ofSolids=asm.Solids(name='arm'))),
      'the faces of solids and the solids of faces')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the description
desc = eg.ModelDescription(asm, pairOptions={'clearance': 0.0005})
Check([p['name'] for p in desc.parts] == ['baseLeft', 'baseRight', 'shaft', 'arm', 'pin', 'link', 'bob'], 'the parts')
desc.SetPart('base*', bodyType='ground')
desc.AddMaterial('bronze', density=2000., youngsModulus=1e11, poissonsRatio=0.34) #a light one, for the test
desc.SetPart('bob', material='bronze', color='red')
desc.SetPart('baseRight', material='Aluminium') #a ground part: the model the same
Check(desc.PartDensity('bob') == 2000. and desc.PartDensity('baseRight') == 2700. and desc.PartDensity('arm') == 7850. and
      list(desc.Materials())[-1] == 'bronze' and 'ABS' in desc.Materials(), 'the materials of the parts')
mItem = desc.MaterialItem('bronze')
Check(dict(mItem)['density'] == 2000. and dict(mItem)['youngsModulus'] == 1e11 and dict(mItem)['poissonsRatio'] == 0.34,
      'the material item of a material')
for (call, text) in [(lambda: desc.SetPart('bob', material='Unobtainium'), 'Unobtainium'),
                     (lambda: desc.AddMaterial('Steel', density=1., youngsModulus=1., poissonsRatio=0.), 'standard'),
                     (lambda: desc.AddMaterial('foam', density=30.), 'youngsModulus')]:
    try:
        call()
        Check(False, 'refused: ' + text)
    except ValueError as e:
        Check(text in str(e), 'refused with ' + text + ': ' + str(e))
bore = asm.Faces(surfaceType='cylinder', radius=r + c, ofSolids=asm.Solids(name='baseLeft')).Expect(1)
desc.SetFace(bore, name='boreLeft', role='RBE3')
Check(desc.BodiesText().split('\n')[0] == '3 bodies, 3 joints, 2 parts fixed', 'the bodies before building: ' +
      desc.BodiesText().split('\n')[0])

#JSON and back, on a geometry built again
d = desc.ToDict()
asm2 = Assembly()
desc2 = eg.ModelDescription.FromDict(json.loads(json.dumps(d)), asm2)
Check(desc2.ToDict() == d and desc2.newParts == [], 'the description read again from JSON')
Check(d['materials'] == {'bronze': {'density': 2000., 'youngsModulus': 1e11, 'poissonsRatio': 0.34}} and
      [p.get('material') for p in d['parts']] == [None, 'Aluminium', None, None, None, None, 'bronze'],
      'the added material and the material of the parts in the dict, the default material not written')
#the materials given to the constructor, as items or dicts, and another default material
from exudyn.materials import StandardMaterial
descABS = eg.ModelDescription(asm, material='ABS', materials={'alu': StandardMaterial('Aluminium'),
                                                              'soft': {'density': 900., 'youngsModulus': 1e6, 'poissonsRatio': 0.45}})
descABS.SetPart('bob', material='soft')
Check(descABS.PartDensity('arm') == 1050. and descABS.MaterialValues('alu')['youngsModulus'] == 70e9 and
      eg.ModelDescription.FromDict(descABS.ToDict(), asm).ToDict() == descABS.ToDict(), 'the materials of the constructor')
namespace = {'geo': asm, 'eg': eg}
exec(descABS.Script(), namespace)
Check(namespace['desc'].ToDict() == descABS.ToDict(), 'the script of another default material:\n' + descABS.Script())
Check(asm2.Faces(name='boreLeft').Ids() == [] and desc2.FaceName(bore.Ids()[0]) == 'boreLeft',
      'the face is named in the description, not in the geometry')

#the lines of the script run on a copy
namespace = {'geo': asm2, 'eg': eg}
exec(desc.Script(), namespace)
Check(namespace['desc'].ToDict() == d, 'the script makes the same description:\n' + desc.Script())

#the JSON file with the source of the geometry relative to it: read again with the geometry from its source
import os
from exudyn.basicUtilities import OutputFilePath
stepFile = OutputFilePath('solution/geometryModelDescriptionTest.step')
os.makedirs(os.path.join(os.path.dirname(stepFile), 'descriptions'), exist_ok=True)
asm.SaveSTEP(stepFile)
asmStep = eg.ImportSTEP(stepFile)
descStep = eg.ModelDescription(asmStep, pairOptions={'clearance': 0.0005})
descStep.SetPart(descStep.parts[-1]['name'], material='Aluminium')
for (jsonFile, source) in [(OutputFilePath('solution/geometryModelDescriptionTest.json'), 'geometryModelDescriptionTest.step'),
                           (OutputFilePath('solution/descriptions/geometryModelDescriptionTest.json'),
                            '../geometryModelDescriptionTest.step')]:
    descStep.Save(jsonFile)
    with open(jsonFile, encoding='utf-8') as f:
        Check(json.load(f)['geometry']['source'] == source, 'the source relative to the JSON file: ' + source)
    descRead = eg.ModelDescription.Load(jsonFile)
    Check(descRead.ToDict()['parts'] == descStep.ToDict()['parts'] and len(descRead.geometry.Faces()) == len(asmStep.Faces()),
          'the description read with the geometry from its source beside the JSON file')
dMissing = descStep.ToDict()
dMissing['geometry']['source'] = 'missing.step'
with open(jsonFile, 'w', encoding='utf-8') as f:
    json.dump(dMissing, f)
try:
    eg.ModelDescription.Load(jsonFile)
    Check(False, 'a missing source refused')
except FileNotFoundError as e:
    Check('missing.step' in str(e) and 'give the geometry' in str(e), 'a missing source refused: ' + str(e))

#a coupling on a part pair, no coupling ('none'); an unknown option of a flexible part is refused
desc3 = eg.ModelDescription(asm, pairOptions={'clearance': 0.0005})
desc3.SetPart('base*', bodyType='ground')
desc3.SetCoupling('contact', parts=['link', 'bob'])
Check(desc3.BodiesText().split('\n')[0] == '3 bodies, 2 joints, 2 parts fixed', 'the bob in contact only')
Check(eg.ModelDescription.FromDict(desc3.ToDict(), asm).couplings == desc3.couplings and
      desc3.ToDict()['couplings'] == [{'parts': ['link', 'bob'], 'coupling': 'contact'}], 'the coupling of the part pair')
desc3.SetCoupling('none', parts=['link', 'bob'])
modelNone = eg.CreateMultibodyModel(exu.SystemContainer().AddSystem(), asm, description=desc3)
Check(len(modelNone['joints']) == 2 and not any(k in desc3.PartPairs()[tuple(sorted([desc3.PartIndex('link'), desc3.PartIndex('bob')]))]
                                          for (k, reason) in modelNone['skipped']), 'no coupling: no joint and not skipped')
desc3.SetPart('link', bodyType='ffrf', options={'modes': 4})
try:
    eg.CreateMultibodyModel(exu.SystemContainer().AddSystem(), asm, description=desc3)
    Check(False, 'the unknown option refused')
except ValueError as e:
    Check("'link'" in str(e) and 'modes' in str(e) and 'nModes' in str(e), 'the unknown option refused with the name '
          'of the part and the options: ' + str(e))
desc3.SetPart('link', options={'youngsModulus': 1e9})
try:
    eg.CreateMultibodyModel(exu.SystemContainer().AddSystem(), asm, description=desc3)
    Check(False, 'youngsModulus as option refused')
except ValueError as e:
    Check('material' in str(e), 'youngsModulus as option refused, pointing to the material: ' + str(e))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the model from the description, the same as from the arguments
SC = exu.SystemContainer()
mbs = SC.AddSystem()
gravity = [0, -9.81, 0]
pinEnd = asm.Faces(surfaceType='plane', normal=[1, 0, 0], ofSolids=asm.Solids(name='pin')).Expect(1)
desc.SetFace(pinEnd, name='pinEnd', role='load', color='gold') #a load face on a rigid body of three parts, drawn in gold
model = eg.CreateMultibodyModel(mbs, asm, description=desc, gravity=gravity)
exu.Print(model['text'])
#the markers of the faces with a role on rigid bodies and the ground, at the centers of the faces
iArmBody = [b['name'] for b in model['bodies']].index('arm+shaft+pin')
Check(list(model['bodies'][iArmBody]['markers']) == ['pinEnd'] and list(model['ground']['markers']) == ['boreLeft'] and
      all(b['markers'] == {} for (i, b) in enumerate(model['bodies']) if i != iArmBody), 'the markers of the faces with a role')
def DrawnColors(objectNumber):
    colors = np.concatenate([np.array(g['colors'], dtype=float).reshape(-1, 4) for g in
                             mbs.GetObject(objectNumber, addGraphicsData=True)['VgraphicsData'] if 'colors' in g])
    return {tuple(float(x) for x in np.round(c[:3], 3)) for c in colors} - {(0.1, 0.1, 0.1)} #without the edges
def PartColors(names):
    return {tuple(float(x) for x in np.round(desc.parts[desc.PartIndex(n)]['color'], 3)) for n in names}
Check(DrawnColors(model['ground']['objectNumber']) == PartColors(['baseLeft', 'baseRight']) and
      DrawnColors(model['bodies'][iArmBody]['objectNumber']) == PartColors(['arm', 'shaft', 'pin']) | {(0.9, 0.7, 0.15)},
      'each part drawn in its color: the ground of two parts, the body of three with the face colored in gold')
mbsRef = exu.SystemContainer().AddSystem()
modelRef = eg.CreateMultibodyModel(mbsRef, asm, density={'bob': 2000., '*': 7850.}, pairs=desc.pairs, ground='base*',
                                   gravity=gravity)
Check(sorted(b['name'] for b in model['bodies']) == ['arm+shaft+pin', 'bob', 'link'], 'the bodies named by their parts: ' +
      str([b['name'] for b in model['bodies']]))
Check(Near([b['mass'] for b in model['bodies']], [b['mass'] for b in modelRef['bodies']]) and
      [(j['type'], j['bodies']) for j in model['joints']] == [(j['type'], j['bodies']) for j in modelRef['joints']],
      'the same bodies and joints as with density and ground')
iBob = [b['name'] for b in model['bodies']].index('bob')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the scene of the viewer with the description
scene = eg.GeometryScene(None, description=desc)
Check(scene.parts[0] is desc.parts[0], 'the parts of the scene are those of the description')
iShaft = desc.PartIndex('shaft')
nShaft = len(scene._drawn[iShaft][1])
top = asm.Faces(surfaceType='cylinder', radius=r, ofSolids=asm.Solids(name='shaft')).Expect(1).Ids()[0]
scene.FaceSettings(iShaft, top)['show'] = False
desc.SetPart('bob', transparent=False)
scene.options['explode'] = 0.5
scene.options['explodeBy'] = 'face'
scene.Update()
Check(len(scene._drawn[iShaft][1]) < nShaft, 'the hidden face is not drawn')
iArm = desc.PartIndex('arm')
colors = scene._Graphics(iArm)[0]['colors']
Check(Near(colors[3], scene.options['transparency']), 'the parts transparent by default')
Check(Near(scene._Graphics(desc.PartIndex('bob'))[0]['colors'][3], 1.), 'the part set not transparent')
pinEnd = asm.Faces(surfaceType='plane', normal=[1, 0, 0], ofSolids=asm.Solids(name='pin')).Expect(1)
iPin = desc.PartIndex('pin')
p = scene.parts[iPin]
shift = 0.5*(p['center'] - scene.center) + 0.5*(pinEnd.Center() - p['center'])
Check(scene.FaceAt(iPin, pinEnd.Center() + shift) == pinEnd.Ids()[0], 'the face at the point, shifted by the explosion')
Check(desc.ToDict()['faces']['boreLeft']['role'] == 'RBE3' and
      desc.ToDict()['faces'][desc.FaceName(top)].get('show') is False, 'the face settings in the description')

if not testIsActive:
    #run as a script: the viewer with the description
    eg.GeometryViewer(asm, description=desc)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the pendulum swings
oBob = model['bodies'][iBob]['objectNumber']
sBob = mbs.AddSensor(SensorBody(bodyNumber=oBob, outputVariableType=exu.OutputVariableType.Position,
                                storeInternal=True))
mbs.Assemble()
for (marker, face) in [(model['bodies'][iArmBody]['markers']['pinEnd'], pinEnd), (model['ground']['markers']['boreLeft'], bore)]:
    Check(Near(mbs.GetMarkerOutput(marker, exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Initial),
               face.Center()), 'the marker at the center of its face')
sim = exu.SimulationSettings()
sim.timeIntegration.endTime = 0.2
sim.timeIntegration.numberOfSteps = 200
sim.timeIntegration.verboseMode = 0
mbs.SolveDynamic(sim)
pos = mbs.GetSensorValues(sBob)
exu.Print('bob at', pos)
Check(abs(pos[1]) > 1e-4, 'the pendulum swings')

exu.Print('failed checks:', failed)
u = float(np.sum(pos)) + failed
exu.Print('solution of geometryModelDescriptionTest=', u)
exu.sys['testResult'] = u
