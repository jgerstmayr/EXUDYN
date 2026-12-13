#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The section quantities of the 3D beams and their drawing:
#           (a) the output variables StrainLocal, CurvatureLocal, ForceLocal and TorqueLocal of ObjectANCFBeam with 2
#               and 3 nodes and of ObjectBeamGeometricallyExact: a cantilever under a tip force along its axis and
#               under a tip moment about z, against F/EA, F, M/EI and M;
#           (b) the contour plot of TorqueLocal under a tip force on the cross section geometry of the beams: the
#               drawn triangles, from SC.renderer.GetGraphicsData, have the colors of the line drawing of the axis;
#           (c) the slope vectors of the nodes of ObjectANCFBeam (nodes.showNodalSlopes): lines of length
#               nodes.basisSize times the slope, in green (r_y) and blue (r_z), and the frame of nodes.showBasis.
#           The result is the number of passed checks plus the bending moment of the 3-node ObjectANCFBeam.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-23
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

checks = []
L, n = 1., 4
EA, GA, GJ, EI = 1e5, 4e4, 50., 100.
F, M, P = 20., 0.5, 0.2 #the tip force along the axis, the tip moment about z, the tip force in y

def Section():
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
    section.massPerLength = 1.
    section.inertia = 1e-4*np.diag([2, 1, 1])
    return section

sectionGeometry = exu.BeamSectionGeometry()
box = exu.Vector2DList()
for p in [[-0.03, -0.05], [0.03, -0.05], [0.03, 0.05], [-0.03, 0.05]]:
    box.Append(p)
sectionGeometry.polygonalPoints = box

def Cantilever(kind, force, torque, withGeometry=True):
    """a cantilever along x of kind 'ANCF2', 'ANCF3' or 'GE' with a tip force and a tip torque, drawn with the cross
    section geometry or as a line"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    h = L/n
    geometry = sectionGeometry if withGeometry else exu.BeamSectionGeometry()
    if kind == 'GE':
        nodes = [mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[h*i, 0, 0, 0, 0, 0])) for i in range(n + 1)]
        elements = [mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=nodes[i:i + 2], length=h, sectionData=Section(),
                                  visualization=VObjectBeamGeometricallyExact(sectionGeometry=geometry))) for i in range(n)]
    else:
        nn = 2 if kind == 'ANCF2' else 3 #nodes per element
        nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[h*i/(nn - 1), 0, 0, 0, 1, 0, 0, 0, 1])) for i in range((nn - 1)*n + 1)]
        elements = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes[(nn - 1)*i:(nn - 1)*i + nn], length=h, sectionData=Section(),
                                  visualization=VObjectANCFBeam(sectionGeometry=geometry))) for i in range(n)]
    for k in range(len(mbs.GetNodeOutput(nodes[0], exu.OutputVariableType.Coordinates, exu.ConfigurationType.Reference))):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=k))]))
    mTip = mbs.AddMarker(MarkerBodyRigid(bodyNumber=elements[-1], localHT=exu.HT(translation=[0.5*h, 0, 0])))
    mbs.AddLoad(LoadForceVector(markerNumber=mTip, loadVector=force))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mTip, loadVector=torque))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive and withGeometry #for the SolutionViewer
    mbs.SolveStatic(settings)
    return SC, mbs, nodes, elements

def ContourColors(SC, elements, kind):
    """the contour of TorqueLocal z: the element, point and color of each vertex of the lines or triangles of the elements"""
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.TorqueLocal
    SC.visualizationSettings.contour.outputVariableComponent = 2
    data = SC.renderer.GetGraphicsData()[kind]
    select = (data['items'][:, 1] == int(exu.ItemType.Object)) & np.isin(data['items'][:, 2], [int(e) for e in elements])
    vertices = 3 if kind == 'triangles' else 2
    return (np.repeat(data['items'][select, 2], vertices), np.array(data['points'])[select].reshape(-1, 3),
            np.array(data['colors'])[select].reshape(-1, 4))

h = L/n
for kind in ['ANCF2', 'ANCF3', 'GE']:
    #(a) the section quantities at the ends and the middle of each element, under an axial force and under a moment
    errors = []
    for case in ['force', 'torque']:
        SC, mbs, nodes, elements = Cantilever(kind, [F, 0, 0] if case == 'force' else [0, 0, 0], [0, 0, M] if case == 'torque' else [0, 0, 0])
        for e in elements:
            for x in [-0.5*h, 0., 0.5*h]:
                out = lambda variable: mbs.GetObjectOutputBody(e, variable, localPosition=[x, 0, 0])
                strain, curvature = out(exu.OutputVariableType.StrainLocal), out(exu.OutputVariableType.CurvatureLocal)
                force, torque = out(exu.OutputVariableType.ForceLocal), out(exu.OutputVariableType.TorqueLocal)
                if case == 'force':
                    errors += [abs(strain[0]/(F/EA) - 1), abs(force[0]/F - 1), cMath.norm(curvature)/(M/EI)]
                else:
                    errors += [abs(curvature[2]/(M/EI) - 1), abs(torque[2]/M - 1), cMath.norm(strain)/(F/EA)]
                errors += [(abs(strain[4]) + abs(strain[5]))/(F/EA) + (abs(curvature[0]) + abs(curvature[1]))/(M/EI)] #no shear, twist, y-bending
    exu.Print('(a)', kind, ': largest relative error of strain, curvature, force, torque:', max(errors))
    checks += [max(errors) < 1e-3]
    if kind == 'ANCF3': torqueANCF3 = mbs.GetObjectOutputBody(elements[1], exu.OutputVariableType.TorqueLocal, localPosition=[0, 0, 0])[2]

    #(b) the contour of the bending moment of a tip force in y, varying along the beam: the triangles of the cross
    #section geometry have the colors of the line drawing at the same axial position
    SC, mbs, nodes, elements = Cantilever(kind, [0, P, 0], [0, 0, 0])
    items, points, colors = ContourColors(SC, elements, 'triangles')
    SCline, mbsLine, nodesLine, elementsLine = Cantilever(kind, [0, P, 0], [0, 0, 0], withGeometry=False)
    itemsLine, pointsLine, colorsLine = ContourColors(SCline, elementsLine, 'lines')
    def LineColor(item, x):
        """the color of the line drawing of the element item at the axial position nearest to x"""
        select = itemsLine == item
        return colorsLine[select][np.argmin(abs(pointsLine[select, 0] - x))]
    difference = max(cMath.norm(colors[i] - LineColor(items[i], points[i, 0])) for i in range(len(points)))
    distinct = len(np.unique(colors.round(4), axis=0))
    exu.Print('(b)', kind, ': contour colors of', len(points), 'vertices,', distinct, 'distinct, largest difference to the line drawing', difference)
    checks += [len(points) > 0 and distinct > 1 and difference < 1e-5]

    if kind == 'ANCF3':
        #(c) the slope vectors of the nodes, as lines with drawSimplified, and the frame of the slopes
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType._None
        SC.visualizationSettings.nodes.showNodalSlopes = True
        SC.visualizationSettings.nodes.drawSimplified = True
        SC.visualizationSettings.nodes.basisSize = 0.1
        lines = SC.renderer.GetGraphicsData()['lines']
        node = nodes[-1]
        select = (lines['items'][:, 1] == int(exu.ItemType.Node)) & (lines['items'][:, 2] == int(node))
        points = np.array(lines['points'])[select].reshape(-1, 2, 3)
        colors = np.array(lines['colors'])[select].reshape(-1, 2, 4)
        q = mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates) + mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates, exu.ConfigurationType.Reference)
        slopes = [0.1*q[3:6], 0.1*q[6:9]]
        drawn = [points[k, 1] - points[k, 0] for k in range(len(points))]
        exu.Print('(c) slope lines of the tip node:', len(drawn), ', largest difference to basisSize times the slopes',
                  max(cMath.norm(drawn[k] - slopes[k]) for k in range(min(2, len(drawn)))) if len(drawn) == 2 else -1)
        checks += [len(drawn) == 2 and max(cMath.norm(drawn[k] - slopes[k]) for k in range(2)) < 1e-6 and
                   np.argmax(colors[0, 0, 0:3]) == 1 and np.argmax(colors[1, 0, 0:3]) == 2] #green r_y, blue r_z
        SC.visualizationSettings.nodes.showNodalSlopes = False
        SC.visualizationSettings.nodes.showBasis = True
        lines = SC.renderer.GetGraphicsData()['lines']
        select = (lines['items'][:, 1] == int(exu.ItemType.Node)) & (lines['items'][:, 2] == int(node))
        points = np.array(lines['points'])[select].reshape(-1, 2, 3)
        A = mbs.GetNodeOutput(node, exu.OutputVariableType.RotationMatrix).reshape(3, 3)
        exu.Print('(c) frame lines of the tip node:', len(points))
        checks += [len(points) == 3 and max(cMath.norm(points[k, 1] - points[k, 0] - 0.1*A[:, k]) for k in range(3)) < 1e-6]
        SC.visualizationSettings.nodes.showBasis = False

    if not testIsActive and kind == 'ANCF3':
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.TorqueLocal
        SC.visualizationSettings.contour.outputVariableComponent = 2
        SC.visualizationSettings.nodes.showNodalSlopes = True
        SC.visualizationSettings.nodes.drawSimplified = False
        mbs.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(torqueANCF3, 6))
exu.Print('solution of beamSectionOutputDrawingTest=', u)
exu.sys['testResult'] = u
