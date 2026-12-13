#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Details:  exudyn.robotics.urdfImport.LoadURDFgraphics and AddURDFgraphics (#3263) on a URDF, STL files and a Collada
#           file written here: the binary and the text STL reader, package:// file names, the origin and scale of a
#           visual, the material color, the orientation of a closed mesh outward, the graphics put on the links of a
#           Robot; the Collada mesh with its unit, node transformation and material colors, a mirroring scale
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics
from exudyn.robotics import Robot, RobotLink
from exudyn.robotics.urdfImport import LoadURDFgraphics, AddURDFgraphics
from exudyn.graphics import _ReadSTL

def _WriteSTL(fileName, graphicsData, binary):
    """a closed brick as STL, its triangles counterclockwise seen from outside, as graphics.Brick and STL files (#3275)"""
    points = np.array(graphicsData['points']).reshape((-1, 3))
    triangles = np.array(graphicsData['triangles']).reshape((-1, 3))
    corners = points[triangles]
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    if binary:
        records = np.zeros(len(corners), dtype=np.dtype([('normal', '<f4', 3), ('points', '<f4', (3, 3)), ('attribute', '<u2')]))
        (records['normal'], records['points']) = (normals, corners)
        with open(fileName, 'wb') as file:
            file.write(b'\0'*80 + np.uint32(len(corners)).tobytes() + records.tobytes())
    else:
        with open(fileName, 'w') as file:
            file.write('solid brick\n')
            for (n, c) in zip(normals, corners):
                file.write('facet normal %g %g %g\n outer loop\n' % tuple(n) + ''.join(' vertex %.9g %.9g %.9g\n' % tuple(p) for p in c)
                           + ' endloop\nendfacet\n')
            file.write('endsolid brick\n')

def _Files(directory):
    """a package with a URDF of two links, a binary and a text STL"""
    brick = graphics.Brick(size=[0.2, 0.1, 0.05])
    os.makedirs(os.path.join(directory, 'testRobot', 'urdf'))
    os.makedirs(os.path.join(directory, 'testRobot', 'meshes'))
    _WriteSTL(os.path.join(directory, 'testRobot', 'meshes', 'a.stl'), brick, True)
    _WriteSTL(os.path.join(directory, 'testRobot', 'meshes', 'b.stl'), brick, False)
    urdfFile = os.path.join(directory, 'testRobot', 'urdf', 'test.urdf')
    with open(urdfFile, 'w') as file:
        file.write("""<robot name="test">
  <material name="red"><color rgba="1 0 0 1"/></material>
  <link name="l1"><visual><origin xyz="0 0 1"/><geometry><mesh filename="package://testRobot/meshes/a.stl" scale="2 2 2"/></geometry>
    <material name="red"/></visual></link>
  <link name="l2"><visual><origin rpy="0 0 1.5707963267948966"/><geometry><mesh filename="package://testRobot/meshes/b.stl"/></geometry></visual></link>
</robot>""")
    return urdfFile

def testTheSTLreaderReadsBinaryAndText(tmp_path):
    urdfFile = _Files(str(tmp_path))
    (a, b) = [_ReadSTL(os.path.join(os.path.dirname(os.path.dirname(urdfFile)), 'meshes', name))[0] for name in ['a.stl', 'b.stl']]
    assert a.shape == (12, 3, 3) and np.max(np.abs(a - b)) < 1e-7

def testTheMeshesHaveTheOriginScaleColorAndOrientation(tmp_path):
    urdfFile = _Files(str(tmp_path))
    linkGraphics = LoadURDFgraphics(urdfFile, smoothNormals=False)
    points1 = np.array(linkGraphics['l1'][0]['points']).reshape((-1, 3))
    points2 = np.array(linkGraphics['l2'][0]['points']).reshape((-1, 3))
    assert np.allclose(points1.max(axis=0), [0.2, 0.1, 1.05]) and np.allclose(points1.min(axis=0), [-0.2, -0.1, 0.95])
    assert np.allclose(points2.max(axis=0), [0.05, 0.1, 0.025]) #rotated by 90 degrees about z
    assert list(np.array(linkGraphics['l1'][0]['colors']).flatten()[0:4]) == [1, 0, 0, 1]
    for name in ['l1', 'l2']: #outward, as graphics.Brick
        report = graphics.OrientTriangles(linkGraphics[name][0], returnReport=True)[1]
        assert report['flipped'] == 0 and report['invertedComponents'] == 0
    inverted = LoadURDFgraphics(urdfFile, invertTriangles=True, orientTriangles=False, smoothNormals=False)
    assert graphics.OrientTriangles(inverted['l1'][0], returnReport=True)[1]['invertedComponents'] == 1
    assert 'normals' in LoadURDFgraphics(urdfFile)['l1'][0] #smoothened

def testAddURDFgraphicsPutsTheMeshesOnTheLinks(tmp_path):
    urdfFile = _Files(str(tmp_path))
    robot = Robot()
    for i in range(2):
        robot.AddLink(RobotLink(mass=1, COM=[0, 0, 0], inertia=np.eye(3)*0.01, jointType='Rz', preHT=exu.HT(translation=[0, 0, 0.5])))
    AddURDFgraphics(robot, urdfFile, ['l1', 'l2'], baseLinkName='l2')
    assert len(robot.links[0].visualization.graphicsData) == 1 and not robot.links[0].visualization.showCOM
    assert len(robot.base.visualization.graphicsData) == 1
    try:
        AddURDFgraphics(robot, urdfFile, ['l1', 'l3'])
        assert False
    except ValueError:
        pass

#a Collada file in centimeters: a square of two triangles at the height 5 (a node matrix), one with a red material,
#one with a material without a color
_collada = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="centimeter" meter="0.01"/><up_axis>Z_UP</up_axis></asset>
  <library_effects>
    <effect id="red-fx"><profile_COMMON><technique sid="common"><phong>
      <diffuse><color>1 0 0 1</color></diffuse></phong></technique></profile_COMMON></effect>
    <effect id="plain-fx"><profile_COMMON><technique sid="common"><phong/></technique></profile_COMMON></effect>
  </library_effects>
  <library_materials>
    <material id="red"><instance_effect url="#red-fx"/></material>
    <material id="plain"><instance_effect url="#plain-fx"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="square"><mesh>
      <source id="square-pos"><float_array id="square-pos-array" count="12">0 0 0 10 0 0 10 10 0 0 10 0</float_array>
        <technique_common><accessor source="#square-pos-array" count="4" stride="3"/></technique_common></source>
      <vertices id="square-vtx"><input semantic="POSITION" source="#square-pos"/></vertices>
      <triangles material="redSymbol" count="1"><input semantic="VERTEX" source="#square-vtx" offset="0"/><p>0 1 2</p></triangles>
      <polylist material="plainSymbol" count="1"><input semantic="VERTEX" source="#square-vtx" offset="0"/><vcount>3</vcount><p>0 2 3</p></polylist>
    </mesh></geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="scene"><node id="n"><matrix>1 0 0 0 0 1 0 0 0 0 1 5 0 0 0 1</matrix>
      <instance_geometry url="#square"><bind_material><technique_common>
        <instance_material symbol="redSymbol" target="#red"/><instance_material symbol="plainSymbol" target="#plain"/>
      </technique_common></bind_material></instance_geometry></node></visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""

def _ColladaURDF(directory):
    """a URDF with the Collada file as mesh of two links, scaled and moved, and mirrored"""
    os.makedirs(os.path.join(directory, 'urdf'))
    with open(os.path.join(directory, 'square.dae'), 'w') as file:
        file.write(_collada)
    urdfFile = os.path.join(directory, 'urdf', 'test.urdf')
    with open(urdfFile, 'w') as file:
        file.write("""<robot name="test">
  <link name="l1"><visual><origin xyz="1 0 0"/><geometry><mesh filename="../square.dae" scale="2 2 2"/></geometry>
    <material name="green"><color rgba="0 1 0 1"/></material></visual></link>
  <link name="l2"><visual><geometry><mesh filename="../square.dae" scale="1 1 -1"/></geometry></visual></link>
</robot>""")
    return urdfFile

def _Triangles(gData):
    """the corners, the normals at the corners and the colors at the corners of the triangles"""
    triangles = np.array(gData['triangles']).reshape((-1, 3))
    return [np.array(gData[key]).reshape((-1, n))[triangles] for (key, n) in [('points', 3), ('normals', 3), ('colors', 4)]]

def testTheColladaMeshesHaveUnitTransformationsScaleAndColors(tmp_path):
    urdfFile = _ColladaURDF(str(tmp_path))
    linkGraphics = LoadURDFgraphics(urdfFile)
    (corners, normals, colors) = _Triangles(linkGraphics['l1'][0])
    assert np.allclose(corners.reshape(-1, 3).min(axis=0), [1, 0, 0.1]) and np.allclose(corners.reshape(-1, 3).max(axis=0), [1.2, 0.2, 0.1])
    assert np.allclose(normals.reshape(-1, 3), [0, 0, 1])
    assert sorted(tuple(c[0]) for c in colors) == [(0, 1, 0, 1), (1, 0, 0, 1)] #the material of the file, else the URDF material
    (corners, normals, colors) = _Triangles(linkGraphics['l2'][0]) #mirrored: the triangles turned with their normals
    assert np.allclose(corners[:, :, 2], -0.05) and np.allclose(normals.reshape(-1, 3), [0, 0, -1])
    assert np.allclose(np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])[:, 2], -0.01)
    assert sorted(tuple(c[0]) for c in colors) == [(0.6, 0.6, 0.6, 1), (1, 0, 0, 1)]
    blue = LoadURDFgraphics(urdfFile, color=[0, 0, 1, 1])
    assert np.allclose(_Triangles(blue['l1'][0])[2].reshape(-1, 4), [0, 0, 1, 1])
