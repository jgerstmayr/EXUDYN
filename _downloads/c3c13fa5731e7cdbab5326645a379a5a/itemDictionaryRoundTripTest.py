#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The dictionary of an item written back unchanged: mbs.ModifyNode(i, mbs.GetNode(i)), and the same for
#           objects, markers, loads and sensors, leaves the item as it is. GetObject without addGraphicsData gives
#           the graphics data as the placeholder [{'graphicsData': '<not requested>'}], which ModifyObject and
#           SetObjectParameter take as 'keep the graphics data'; with addGraphicsData=True the graphics data itself
#           is written back; GetObjectParameter and SetObjectParameter get and set 'VgraphicsData'. A pendulum of a rigid body and a mass point with graphics, a ground with graphics, a
#           kinematic tree with the graphics of its links, a spring-damper with a user function, a load with a user
#           function, a graphics user function of the ground and sensors: the items are compared before and after the
#           round trip, the triangles drawn are counted, and the simulation after the round trip gives the same
#           result as without it.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

def UFspring(mbs, t, itemNumber, u, v, k, d, offset):
    return k*(u - offset) + d*v + 0.5*u**3

def UFload(mbs, t, load):
    return [0, -2 + 16*t**2, 0]

def UFgraphics(mbs, objectNumber): #a sphere at the joint, drawn by the ground
    return [graphics.Sphere(point=[0, 0, 0.05], radius=0.06, color=graphics.color.red, nTiles=12)]

def Model():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -1.2, 0], normal=[0, 1, 0], size=3)])
    body = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.6, 0.1, 0.1]), referencePosition=[0.3, 0, 0], gravity=[0, -9.81, 0],
                               graphicsDataList=[graphics.Brick(size=[0.6, 0.1, 0.1], color=graphics.color.steelblue),
                                                 graphics.Sphere(point=[0.3, 0, 0], radius=0.06, color=graphics.color.orange)])
    mbs.CreateRevoluteJoint(itemNumbers=[ground, body], position=[0, 0, 0], axis=[0, 0, 1])
    mass = mbs.CreateMassPoint(mass=2, referencePosition=[0.6, -0.5, 0], gravity=[0, -9.81, 0])
    mbs.SetObjectParameter(ground, 'VgraphicsDataUserFunction', UFgraphics)
    spring = mbs.CreateSpringDamper(itemNumbers=[body, mass], localPosition0=[0.3, 0, 0], stiffness=400, damping=2,
                                    springForceUserFunction=UFspring)
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), loadVector=[0, 0, 0],
                                loadVectorUserFunction=UFload))
    #a kinematic tree of two links with the graphics of each link
    nTree = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0, 0], initialCoordinates=[0.4, -0.2], initialCoordinates_t=[0, 0],
                                         numberOfODE2Coordinates=2))
    mbs.AddObject(ObjectKinematicTree(nodeNumber=nTree, jointTypes=[exu.JointType.RevoluteZ]*2, linkParents=[-1, 0],
                  jointTransformations=exu.Matrix3DList([np.eye(3)]*2), jointOffsets=exu.Vector3DList([[-1, 0, 0], [0.4, 0, 0]]),
                  linkInertiasCOM=exu.Matrix3DList([np.diag([0.01, 0.01, 0.01])]*2), linkCOMs=exu.Vector3DList([[0.2, 0, 0]]*2),
                  linkMasses=[1, 1], gravity=[0, -9.81, 0],
                  visualization=VObjectKinematicTree(graphicsDataList=[[graphics.Brick(centerPoint=[0.2, 0, 0], size=[0.4, 0.05, 0.05], color=graphics.color.green)],
                                                                       [graphics.Brick(centerPoint=[0.2, 0, 0], size=[0.4, 0.04, 0.04], color=graphics.color.lightgreen)]])))
    mbs.AddSensor(SensorBody(bodyNumber=mass, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
    mbs.AddSensor(SensorObject(objectNumber=spring, storeInternal=True, outputVariableType=exu.OutputVariableType.Force))
    return SC, mbs

def Same(a, b):
    """equal dictionaries of items, with lists, numpy arrays and the user functions (compared by identity)"""
    if isinstance(a, dict):
        return isinstance(b, dict) and a.keys() == b.keys() and all(Same(a[key], b[key]) for key in a)
    if isinstance(a, (list, tuple, np.ndarray)) and not isinstance(a, str):
        return len(a) == len(b) and all(Same(x, y) for (x, y) in zip(a, b))
    if hasattr(a, 'GetPythonObject'): #exu.MatrixContainer
        return Same(a.GetPythonObject(), b.GetPythonObject())
    try:
        return bool(a == b) or np.array_equal(np.asarray(a, dtype=float), np.asarray(b, dtype=float))
    except Exception:
        return str(a) == str(b)

kinds = [('Node', 'NumberOfNodes'), ('Object', 'NumberOfObjects'), ('Marker', 'NumberOfMarkers'), ('Load', 'NumberOfLoads'),
         ('Sensor', 'NumberOfSensors')]

def Get(mbs, kind, i):
    return mbs.GetObject(i, addGraphicsData=True) if kind == 'Object' else getattr(mbs, 'Get' + kind)(i)

def RoundTrip(mbs, addGraphicsData):
    """every item written back with its own dictionary; the number of items and the items changed"""
    nItems, changed = 0, []
    for (kind, numberName) in kinds:
        for i in range(getattr(mbs.systemData, numberName)()):
            before = Get(mbs, kind, i)
            data = mbs.GetObject(i, addGraphicsData=addGraphicsData) if kind == 'Object' else Get(mbs, kind, i)
            getattr(mbs, 'Modify' + kind)(i, data)
            nItems += 1
            if not Same(before, Get(mbs, kind, i)):
                changed.append(kind + ' ' + str(i))
    return nItems, changed

def Simulate(SC, mbs):
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.timeIntegration.numberOfSteps = 50
    settings.timeIntegration.endTime = 0.25
    settings.timeIntegration.verboseMode = 0
    mbs.SolveDynamic(settings)
    return np.array(mbs.systemData.GetODE2Coordinates())

errors = 0
SC0, mbs0 = Model()
qReference = Simulate(SC0, mbs0)

SC, mbs = Model()
mbs.Assemble()
trianglesBefore = len(SC.renderer.GetGraphicsData()['triangles']['items'])
placeholder = mbs.GetObject(0)['VgraphicsData']
if placeholder != [{'graphicsData': '<not requested>'}]:
    errors += 1
    exu.Print('ERROR: the placeholder of the graphics data is', placeholder)

nItems = 0
for addGraphicsData in [False, True]: #the placeholder, then the graphics data itself
    n, changed = RoundTrip(mbs, addGraphicsData)
    nItems += n
    if changed:
        errors += len(changed)
        exu.Print('ERROR: changed by the round trip with addGraphicsData=' + str(addGraphicsData) + ':', changed)

#the placeholder given to SetObjectParameter keeps the graphics data, as in ModifyObject
nGraphics = len(mbs.GetObject(0, addGraphicsData=True)['VgraphicsData'])
mbs.SetObjectParameter(0, 'VgraphicsData', placeholder)
errors += len(mbs.GetObjectParameter(0, 'VgraphicsData')) != nGraphics

#the graphics data got and set by GetObjectParameter and SetObjectParameter: replaced by a sphere, then set back
graphicsList = mbs.GetObjectParameter(0, 'VgraphicsData')
mbs.SetObjectParameter(0, 'VgraphicsData', [graphics.Sphere(radius=0.1, nTiles=8)])
sphereList = mbs.GetObjectParameter(0, 'VgraphicsData')
mbs.SetObjectParameter(0, 'VgraphicsData', graphicsList)
if (len(sphereList) != 1 or sphereList[0]['type'] != 'Spheres' or len(graphicsList) != nGraphics
        or not Same(mbs.GetObjectParameter(0, 'VgraphicsData'), graphicsList)):
    errors += 1
    exu.Print('ERROR: the graphics data set and got by Set/GetObjectParameter:', sphereList)

mbs.Assemble()
trianglesAfter = len(SC.renderer.GetGraphicsData()['triangles']['items'])
if trianglesAfter != trianglesBefore or trianglesBefore == 0:
    errors += 1
    exu.Print('ERROR: triangles drawn before and after the round trip:', trianglesBefore, trianglesAfter)

#the user functions are still there and act as before
difference = np.max(np.abs(Simulate(SC, mbs) - qReference))
if difference != 0:
    errors += 1
    exu.Print('ERROR: the simulation after the round trip differs by', difference)

if not testIsActive:
    exu.Print('items:', nItems, ', triangles drawn:', trianglesBefore)
    mbs.SolutionViewer()

exu.Print('itemDictionaryRoundTripTest: items written back', nItems, ', errors =', errors)
exu.sys['testResult'] = nItems + 1000*errors
