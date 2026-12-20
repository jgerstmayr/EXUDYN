#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  SC.renderer.GetDiagnosis, the renderer diagnosis that CTRL+F2 shows in the status line: a scene of a
#           ground with a brick, two spheres, lines, a circle and a text, and three rigid bodies with the same brick,
#           drawn as instances of one mesh; the triangles and lines counted without a window, checked against the
#           elements of SC.renderer.GetGraphicsData and the tiling of the spheres and the circle, with the faces,
#           the edges and the lines switched; the lines of the status line; the setting window.showRendererDiagnosis
#           of a view, which CTRL+F2 switches, as 'shown' and through the dictionary of the settings; a wrong view refused.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('rendererDiagnosisTest: ' + message)
        testError += 1

brick = graphics.Brick(size=[0.4, 0.2, 0.2], color=graphics.color.steelblue)
groundGraphics = [graphics.Brick(centerPoint=[0, 0, -0.1], size=[4, 2, 0.1], color=graphics.color.grey),
                  graphics.Spheres(points=[[-1.5, 0.5, 0.2], [1.5, 0.5, 0.2]], radii=0.15, colors=graphics.color.red, nTiles=4),
                  graphics.Lines([[-2, -1, 0], [2, -1, 0], [2, 1, 0]], color=graphics.color.black),
                  graphics.Circle(point=[0, 0.7, 0], radius=0.2, color=graphics.color.green),
                  graphics.Text(point=[-2, 1, 0.2], text='diagnosis', color=graphics.color.black)]
oGround = mbs.CreateGround(graphicsDataList=groundGraphics)
for i in range(3):
    mbs.CreateRigidBody(referencePosition=[-1 + i, 0, 0.3], inertia=InertiaCuboid(1000, [0.4, 0.2, 0.2]),
                        graphicsDataList=[brick])
mbs.Assemble()

v = SC.visualizationSettings
v.nodes.show = False
v.general.circleTiling = 16
scene = v.view0.scene

#the oracle: the elements GetGraphicsData gives (the instances among the triangles), the spheres at their tiling
gd = SC.renderer.GetGraphicsData()
nTriangles = len(gd['triangles']['items'])
nLines = len(gd['lines']['items'])
hidden = np.array(gd['triangles']['hiddenEdges'], dtype=int)
nEdges = int(sum(3 - bin(h & 7).count('1') for h in hidden)) #the edges of the faces that are drawn
trianglesPerSphere = 4*4**2 #nTiles=4: 2^2 tiles along the half circle, two triangles per tile
nSpheres = len(gd['spheres']['items'])

d = SC.renderer.GetDiagnosis()
Check(nSpheres == 2, 'two spheres expected, not ' + str(nSpheres))
Check(d['spheres'] == 2 and d['sphereTriangles'] == 2*trianglesPerSphere, 'the spheres: ' + str((d['spheres'], d['sphereTriangles'])))
Check(d['instances'] == 3 + 1, 'three bodies and the ground drawn as instances, not ' + str(d['instances']))
Check(d['instanceTriangles'] == 3*12 + 12, 'the triangles of the instances: ' + str(d['instanceTriangles']))
Check(d['triangles'] == nTriangles + 2*trianglesPerSphere, 'the triangles: ' + str(d['triangles']) + ' against ' + str(nTriangles))
Check(d['lines'] == nLines + 16, 'the lines (with the 16 segments of the circle): ' + str(d['lines']) + ' against ' + str(nLines))
Check(d['texts'] == 1, 'one text, not ' + str(d['texts']))
Check(not d['shown'] and d['drawingMode'] == 'no render window' and d['framesPerSecond'] == 0, 'without a window: ' + str(d))
lines = d['text'].split('\n')
Check(len(lines) == 3 and lines[0] == 'renderer: no render window' and lines[1].startswith('frames/s: 0.0'), 'the text: ' + d['text'])
Check(lines[2] == 'scene: ' + str(d['triangles']) + ' triangles (instances 48, spheres 128), ' + str(d['lines']) + ' lines, 1 texts, 4 instances',
      'the scene line: ' + lines[2])
exu.Print(d['text'])

#the edges of the faces: the edges of every triangle that are not hidden (graphics.Brick hides none)
scene.showFaceEdges = True
dEdges = SC.renderer.GetDiagnosis()
Check(dEdges['lines'] == d['lines'] + nEdges, 'the face edges: ' + str(dEdges['lines'] - d['lines']) + ' against ' + str(nEdges))
Check(nEdges == 4*12*3, 'the 12 triangles of a brick have all their 3 edges drawn: ' + str(nEdges))

#without faces: no triangles, the spheres drawn as points (3 lines each); without lines: the lines and the circle stay
scene.showFaceEdges = False
scene.showFaces = False
dNoFaces = SC.renderer.GetDiagnosis()
Check(dNoFaces['triangles'] == 0 and dNoFaces['lines'] == d['lines'] + 2*3, 'without faces: ' + str((dNoFaces['triangles'], dNoFaces['lines'])))
scene.showFaces = True
scene.showLines = False
dNoLines = SC.renderer.GetDiagnosis()
Check(dNoLines['lines'] == 16 and dNoLines['triangles'] == d['triangles'], 'without lines, the circle only: ' + str(dNoLines['lines']))
scene.showLines = True

#the setting of the view: shown in the status line of view0 only, the same counts without a window
Check(v.view0.window.showRendererDiagnosis == False, 'the setting is off by default')
v.view0.window.showRendererDiagnosis = True
dShown = SC.renderer.GetDiagnosis()
Check(v.view0.window.showRendererDiagnosis == True and dShown['shown'], 'the setting of view0 is shown: ' + str(dShown['shown']))
Check(not SC.renderer.GetDiagnosis(viewID=1)['shown'], 'the setting of view1 stays off')
Check(dShown['triangles'] == d['triangles'] and dShown['lines'] == d['lines'] and dShown['text'] == d['text'],
      'the setting changes no count: ' + dShown['text'])
settingsDict = v.GetDictionary()
Check(settingsDict['view0']['window']['showRendererDiagnosis'] == True, 'the setting in the dictionary of the settings')
v.view0.window.showRendererDiagnosis = False
v.SetDictionary(settingsDict) #as stored settings restore it
Check(v.view0.window.showRendererDiagnosis == True and SC.renderer.GetDiagnosis()['shown'], 'the setting restored from the dictionary')
v.view0.window.showRendererDiagnosis = False
Check(not SC.renderer.GetDiagnosis()['shown'], 'the setting switched off')

try:
    SC.renderer.GetDiagnosis(viewID=4)
    Check(False, 'a wrong view is not refused')
except IndexError:
    pass

u = d['triangles'] + d['lines'] + dEdges['lines'] + testError
exu.Print('solution of rendererDiagnosisTest=', u)

exu.sys['testResult'] = u

if not testIsActive: #the scene with the diagnosis in the status line; CTRL+F2 switches it (on macOS CTRL and the icon mouse coordinates)
    v.view0.window.showRendererDiagnosis = True
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    exu.Print(SC.renderer.GetDiagnosis()['text'])
    SC.renderer.Stop()
