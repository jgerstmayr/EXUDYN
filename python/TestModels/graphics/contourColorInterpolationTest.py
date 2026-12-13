#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Contour colors interpolated by value (#3539): a rigid body drawn as a quad from x=-1 to x=1 of two
#           triangles, the contour of the position component x; the value of each triangle spans the whole range.
#           SC.renderer.GetGraphicsData() returns the colors of the vertices, contourColor0 and contourColor4 with
#           contour.alphaTransparency; the raytracer interpolates the value and draws the colors of the color bar
#           between the vertices: cyan at a quarter of the quad, green at its middle, yellow at three quarters.
#           The 6-node triangles with a contour color are split at least openGL.advanced.curvedTriangleContourMinTiling
#           times per edge (#3540): a flat cube of TET10, the velocity 1 in x at the mid-side nodes and 0 at the
#           corners, is red in the middle of a face with the default 4, and blue with 1, as one flat triangle; no pixel
#           of the face has contourColorMax, which round-off at the end of the range gave before (#3541).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('contourColorInterpolationTest: ' + message)
        testError += 1

SC = exu.SystemContainer()
mbs = SC.AddSystem()
quad = graphics.Quad([[-1, -0.5, 0], [1, -0.5, 0], [1, 0.5, 0], [-1, 0.5, 0]], color=graphics.color.grey)
mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [2, 1, 0.1]), referencePosition=[0, 0, 0], gravity=[0, 0, 0],
                    graphicsDataList=[quad])
mbs.Assemble()

v = SC.visualizationSettings
size = 200
v.view0.window.renderWindowSize = [size, size]
v.view0.window.showComputationInfo = False
v.view0.scene.drawWorldBasis = False
v.view0.scene.drawCoordinateSystem = 0
v.view0.scene.showFaceEdges = False
v.nodes.show = False
v.contour.outputVariable = exu.OutputVariableType.Position
v.contour.outputVariableComponent = 0
v.contour.advanced.showColorBar = False

#the colors at the vertices: the ends of the color bar, with the transparency of the contour
v.contour.alphaTransparency = 0.5
colors = SC.renderer.GetGraphicsData()['triangles']['colors']
points = SC.renderer.GetGraphicsData()['triangles']['points']
color0 = np.array(v.contour.advanced.contourColor0[0:3])
color4 = np.array(v.contour.advanced.contourColor4[0:3])
result = 0.
for (trianglePoints, triangleColors) in zip(points, colors):
    for (point, color) in zip(trianglePoints, triangleColors):
        Check(np.allclose(color[0:3], color0 if point[0] < 0 else color4), 'vertex color ' + str(color))
        Check(color[3] == 0.5, 'vertex alpha ' + str(color[3]))
        result += float(np.sum(color))

#the raytracer between the vertices: the colors of the color bar, not the mean of blue and red
v.contour.alphaTransparency = 1
SC.renderer.ZoomAll()
image = SC.renderer.RedrawAndGetImage(useRaytracer=True)[:, :, :3].astype(int)
row = image[image.shape[0]//2]
columns = np.where(np.any(row != 255, axis=1))[0] #the quad, on the white background
x0, x1 = columns[0], columns[-1]
def Pixel(fraction):
    return row[int(round(x0 + fraction*(x1 - x0)))]
cyan, green, yellow = Pixel(0.25), Pixel(0.5), Pixel(0.75)
exu.Print('pixels at 1/4, 1/2, 3/4:', cyan, green, yellow)
Check(cyan[1] > 2*cyan[0] and cyan[2] > 2*cyan[0], 'cyan at a quarter')
Check(green[1] > 2*green[0] and green[1] > 2*green[2], 'green in the middle')
Check(yellow[0] > 2*yellow[2] and yellow[1] > 2*yellow[2], 'yellow at three quarters')

#a cube of TET10 with a quadratic velocity field: the minimum tiling of the 6-node triangles with contour colors
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
SC2 = exu.SystemContainer()
mbs2 = SC2.AddSystem()
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType='Tet10')
[oBlock, blockNodes] = CreateSolidFEM(mbs2, fem, mbs2.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e6, poissonsRatio=0.3)))
for n in blockNodes: #the mid-side nodes move, the corners do not
    p = mbs2.GetNodeParameter(n, 'referenceCoordinates')
    isCorner = all(abs(x) < 1e-12 or abs(x - 1) < 1e-12 for x in p)
    mbs2.SetNodeParameter(n, 'initialVelocities', [0 if isCorner else 1, 0, 0])
mbs2.Assemble()
v2 = SC2.visualizationSettings
v2.view0.window.renderWindowSize = [size, size]
v2.view0.window.showComputationInfo = False
v2.view0.scene.drawWorldBasis = False
v2.view0.scene.drawCoordinateSystem = 0
v2.view0.scene.showMeshEdges = False
v2.nodes.show = False
v2.contour.outputVariable = exu.OutputVariableType.Velocity
v2.contour.outputVariableComponent = 0
v2.contour.advanced.showColorBar = False
for minTiling in [1, 4]:
    v2.openGL.advanced.curvedTriangleContourMinTiling = minTiling
    SC2.renderer.ZoomAll()
    blockImage = SC2.renderer.RedrawAndGetImage(useRaytracer=True)[:, :, :3].astype(int)
    middle = blockImage[size//2, size//2]
    exu.Print('curvedTriangleContourMinTiling', minTiling, ': middle of the face', middle)
    #the value 1 interpolated between vertices with the value 1 is not above the range by round-off (#3541)
    face = blockImage[size//4:3*size//4, size//4:3*size//4]
    Check(not np.any(np.all(face >= 250, axis=2)), 'no pixel of contourColorMax inside the face')
    if minTiling == 1:
        Check(middle[2] > 2*middle[0], 'blue with minimum tiling 1')
    else:
        Check(middle[0] > 2*middle[2], 'red with minimum tiling 4')

if not testIsActive:
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()

exu.Print('contourColorInterpolationTest result=', result + testError)
exu.sys['testResult'] = result + testError
