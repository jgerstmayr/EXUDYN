#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  visualizationSettings.bodies.deformationScaleFactor for the drawing of beams: a cantilever of each beam
#           type (ObjectANCFCable2D, ObjectANCFCable, ObjectANCFBeam, ObjectBeamGeometricallyExact2D,
#           ObjectBeamGeometricallyExact), bent by a static tip force, drawn with the scale 0, 1 and 3: relative
#           to the drawing with the scale 0, the reference configuration, the largest drawn deflection is the
#           computed one and three times it, from SC.renderer.GetGraphicsData.
#           The result is the number of passed checks plus the drawn tip deflection of the ANCF beam with the scale 3.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
L, n, F = 1., 4, -0.5
EA, GA, GJ, EI = 1e5, 4e4, 50., 10.

def Section():
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
    section.massPerLength = 1.
    section.inertia = 1e-4*np.diag([2, 1, 1])
    return section

def Cantilever(kind):
    """a cantilever along x of kind, bent by a tip force in y (2D) or z (3D); returns the system, the deflection
    direction and the elements"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    h = L/n
    direction = 1 if kind in ['ANCFCable2D', 'GE2D'] else 2
    if kind == 'ANCFCable2D':
        nodes = [mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[h*i, 0, 1, 0])) for i in range(n + 1)]
        elements = [mbs.AddObject(ObjectANCFCable2D(nodeNumbers=nodes[i:i + 2], length=h, massPerLength=1, bendingStiffness=EI, axialStiffness=EA))
                    for i in range(n)]
    elif kind == 'ANCFCable':
        nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=[h*i, 0, 0, 1, 0, 0])) for i in range(n + 1)]
        elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=nodes[i:i + 2], length=h, massPerLength=1, bendingStiffness=EI, axialStiffness=EA))
                    for i in range(n)]
    elif kind == 'ANCFBeam':
        nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[h*i/2, 0, 0, 0, 1, 0, 0, 0, 1])) for i in range(2*n + 1)]
        elements = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes[2*i:2*i + 3], length=h, sectionData=Section())) for i in range(n)]
    elif kind == 'GE2D':
        nodes = [mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[h*i, 0, 0])) for i in range(n + 1)]
        elements = [mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=nodes[i:i + 2], length=h, massPerLength=1,
                                                                   bendingStiffness=EI, axialStiffness=EA, shearStiffness=GA))
                    for i in range(n)]
    else:
        nodes = [mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[h*i, 0, 0, 0, 0, 0])) for i in range(n + 1)]
        elements = [mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=nodes[i:i + 2], length=h, sectionData=Section())) for i in range(n)]
    for k in range(len(mbs.GetNodeOutput(nodes[0], exu.OutputVariableType.Coordinates, exu.ConfigurationType.Reference))):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=k))]))
    force = [0, 0, 0]
    force[direction] = F
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=force))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    mbs.SolveStatic(settings)
    tip = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)[direction]
    return SC, mbs, direction, elements, tip

def DrawnDeflection(SC, direction, elements):
    """the extreme coordinate in direction of the lines and triangles drawn for the elements"""
    graphics = SC.renderer.GetGraphicsData()
    values = []
    for kind in ['lines', 'triangles']:
        data = graphics[kind]
        if len(data['items']) == 0: continue
        select = (data['items'][:, 1] == int(exu.ItemType.Object)) & np.isin(data['items'][:, 2], [int(e) for e in elements])
        points = np.array(data['points'])[select].reshape(-1, 3)
        if len(points): values.append(np.min(points[:, direction]))
    return float(min(values))

for kind in ['ANCFCable2D', 'ANCFCable', 'ANCFBeam', 'GE2D', 'GE']:
    SC, mbs, direction, elements, tip = Cantilever(kind)
    drawn = []
    for scale in [0., 1., 3.]:
        SC.visualizationSettings.bodies.deformationScaleFactor = scale
        drawn.append(DrawnDeflection(SC, direction, elements))
    #relative to the drawing with the scale 0, the reference configuration (the band of GE2D has a height)
    deflections = [drawn[1] - drawn[0], drawn[2] - drawn[0]]
    exu.Print(kind, ': tip deflection', tip, ', drawn with the scales 1, 3:', deflections)
    tolerance = 2e-2 if kind == 'GE2D' else 1e-5 #the edge of the band turns with the section
    checks += [abs(deflections[0]/tip - 1) < tolerance, abs(deflections[1]/(3*tip) - 1) < tolerance]
    if kind == 'ANCFBeam': drawnANCF = deflections[1]

exu.Print('checks', checks)
u = float(sum(checks) + round(drawnANCF, 6))
exu.Print('solution of beamDeformationScaleTest=', u)
exu.sys['testResult'] = u
