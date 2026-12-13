#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  beams.GenerateBeamElementsAlongLine with the beam elements in 3D: ObjectANCFCable, ObjectANCFBeam with 2
#           and 3 nodes, ObjectBeamGeometricallyExact with Euler parameter and with Tait-Bryan nodes; a cantilever
#           along an inclined line with the local y-axis of the cross section given by axisY, clamped at the start and
#           loaded at the end by a small force along the local y-axis, against the deflection of the Timoshenko beam
#           F L^3/(3 EI_z) + F L/GA_y; the bending stiffness about the local y-axis is ten times larger, so that a wrong
#           orientation of the cross section shows. The nodes and elements are counted, the frames of the end nodes
#           are checked against the frame of the line.
#           The result is the number of passed checks plus the deflection of the 3-node ObjectANCFBeam.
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
from exudyn.beams import GenerateBeamElementsAlongLine
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

checks = []
L, nElements, F = 2., 8, 0.5
EA, GA, GJ, EIy, EIz = 1e6, 4e5, 100., 1000., 100.
start = np.array([0.1, 0.2, 0.3])
direction = np.array([1., 1., 0.])/cMath.sqrt(2.)
axisY = [0, 0, 1] #the local y-axis of the cross section: global z
A = np.array([direction, [0, 0, 1], np.cross(direction, [0, 0, 1])]).T #the frame of the line, [direction, y, z]
deflectionExact = F*L**3/(3*EIz) + F*L/GA

def Section():
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EIy, EIz])
    section.massPerLength = 1.
    section.inertia = 1e-4*np.diag([2, 1, 1])
    return section

sectionGeometry = exu.BeamSectionGeometry()
box = exu.Vector2DList()
for p in [[-0.03, -0.01], [0.03, -0.01], [0.03, 0.01], [-0.03, 0.01]]:
    box.Append(p)
sectionGeometry.polygonalPoints = box

cases = [('ANCFCable', ObjectANCFCable(nodeNumbers=[0, 0], massPerLength=1, bendingStiffness=EIz, axialStiffness=EA), None, 6, 1),
         ('ANCFBeam2', ObjectANCFBeam(nodeNumbers=[0, 0], sectionData=Section(), visualization=VObjectANCFBeam(sectionGeometry=sectionGeometry)), None, 9, 1),
         ('ANCFBeam3', ObjectANCFBeam(nodeNumbers=[0, 0, 0], sectionData=Section(), visualization=VObjectANCFBeam(sectionGeometry=sectionGeometry)), None, 9, 2),
         ('GE-EP', ObjectBeamGeometricallyExact(nodeNumbers=[0, 0], sectionData=Section(), visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry)),
          exu.NodeType.RotationEulerParameters, 7, 1),
         ('GE-Rxyz', ObjectBeamGeometricallyExact(nodeNumbers=[0, 0], sectionData=Section(), visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry)),
          exu.NodeType.RotationRxyz, 6, 1)]
for (kind, template, nodeType, nCoordinates, nodesPerElement) in cases:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    arguments = {} if nodeType is None else {'nodeType': nodeType}
    beamData = GenerateBeamElementsAlongLine(mbs, positionStart=start, positionEnd=start + L*direction, numberOfElements=nElements,
                                             beamTemplate=template, groundConstraintsStart=[True]*nCoordinates, axisY=axisY, **arguments)
    nodes, elements = beamData['nodes'], beamData['elements']
    mTip = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1]))
    mbs.AddLoad(LoadForceVector(markerNumber=mTip, loadVector=F*A[:, 1]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    mbs.SolveStatic(settings)

    deflection = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement) @ A[:, 1]
    tolerance = 0.02 if kind in ['ANCFBeam2', 'GE-EP', 'GE-Rxyz'] else 1e-3 #the linear elements converge slower
    if kind == 'ANCFCable': deflectionTarget = F*L**3/(3*EIz) #no shear
    else: deflectionTarget = deflectionExact
    counts = [len(nodes) == nodesPerElement*nElements + 1, len(elements) == nElements, len(beamData['constraintObjects']) == nCoordinates]
    frameOk = True
    if kind != 'ANCFCable': #the frame of the cross section at the clamped node is the frame of the line
        R = mbs.GetNodeOutput(nodes[0], exu.OutputVariableType.RotationMatrix).reshape(3, 3)
        frameOk = cMath.norm(R - A) < 1e-10
    exu.Print(kind, ': deflection', deflection, 'against', deflectionTarget, ', counts', counts, ', frame', frameOk)
    checks += [abs(deflection/deflectionTarget - 1) < tolerance and all(counts) and frameOk]
    if kind == 'ANCFBeam3': deflectionANCF3 = deflection

    if not testIsActive and kind == 'ANCFBeam3':
        SC.visualizationSettings.nodes.showNodalSlopes = True
        SC.visualizationSettings.nodes.basisSize = 0.1
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.TorqueLocal
        SC.visualizationSettings.contour.outputVariableComponent = 2
        mbs.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(deflectionANCF3, 6))
exu.Print('solution of generateBeamElementsAlongLineTest=', u)
exu.sys['testResult'] = u
