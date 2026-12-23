#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactCurveSurface (#3833), a tube along a curve against a surface marker, a line contact: (1) a
#           flexible beam dropped onto a plane patch at rest at the same heights as on the quad of
#           ObjectContactCurveTriangle; (2) a rope draped over a drum, an exact cylinder on a rigid body held by a
#           revolute joint, with friction: coming to rest, the contact force carries the weight of the rope; (3) the
#           same rope over the drum as surfaces.SmoothTriangleMesh on the ground lies as over the exact one; (4) the data node of
#           the wrong size is refused at Assemble. The result is the number of failed checks plus the height of the
#           middle of the rope on the drum.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.beams import GenerateBeamElementsAlongLine
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the ropes

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactCurveSurfaceTest: FAILED: ' + message)
        failed += 1

g = 9.81
def Settings(tEnd, h):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = 0.01
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = int(tEnd/h)
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-6 #a resting beam keeps a round-off residual
    settings.timeIntegration.discontinuous.iterationTolerance = 1e-3
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Beam(mbs, p0, p1, nElements, rT, rhoA, EI, damping):
    """a beam of ObjectBeamGeometricallyExact elements from p0 to p1 with gravity and its MarkerBeamCurve"""
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([2e4, 8e3, 8e3, EI, EI, EI]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
    section.dampingMatrix = damping*section.stiffnessMatrix
    section.massPerLength = rhoA
    section.inertia = rhoA*rT**2/4*np.diag([2, 1, 1])
    sectionGeometry = exu.BeamSectionGeometry() #a polygon of 12 points about the axis, for the drawing
    sectionGeometry.polygonalPoints = exu.Vector2DList([[rT*cMath.cos(phi), rT*cMath.sin(phi)] for phi in np.linspace(0, 2*np.pi, 12, endpoint=False)])
    template = ObjectBeamGeometricallyExact(sectionData=section, visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry))
    beam = GenerateBeamElementsAlongLine(mbs, p0, p1, nElements, beamTemplate=template, gravity=[0, 0, -g])
    return beam, mbs.AddMarker(MarkerBeamCurve(bodyNumbers=beam['elements']))

def DataNode(mbs, nElements, numberOfPoints=None):
    """the data node of the 4 Gauss points per segment: the patch -1, found at Assemble, (u, v), a positive gap"""
    n = 4*nElements if numberOfPoints is None else numberOfPoints
    return mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*n, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*n))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a flexible beam of 8 elements dropped onto a plane patch and onto the quad of ObjectContactCurveTriangle
(rT, rhoA, L, k) = (0.02, 1.5, 1., 1e5)
heights = {}
for case in ['surface', 'triangle']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5, 0, -0.001], size=3)])
    beam, mCurve = Beam(mbs, [0, 0, 0.03], [L, 0, 0.03], 8, rT, rhoA, 20, 1e-3)
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    law = dict(curveRadius=rT, dynamicFriction=0.3, frictionProportionalZone=1e-2, contactStiffness=k, contactDamping=1e3)
    if case == 'surface':
        mPlane = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix([surfaces.PlanePatch([-1, -1, 0], [3, 0, 0], [0, 2, 0])])))
        oContact = mbs.AddObject(ObjectContactCurveSurface(markerNumbers=[mCurve, mPlane], nodeNumber=DataNode(mbs, 8), **law))
    else:
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3*4*8, initialCoordinates=[1]*(3*4*8)))
        oContact = mbs.AddObject(ObjectContactCurveTriangle(markerNumbers=[mCurve, mGround], nodeNumber=nData,
                                                            trianglePoints=exu.Vector3DList([[-1, -1, 0], [2, -1, 0], [2, 1, 0], [-1, 1, 0]]), **law))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(0.5, 1e-3))
    heights[case] = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Position)[2] for n in beam['nodes']])
    if case == 'surface':
        force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
deviation = max(abs(heights['surface'] - heights['triangle']))
exu.Print('(1) the beam on the plane patch: heights from', min(heights['surface']), 'to', max(heights['surface']),
          ', from those on the quad by', deviation, ', force', force)
Check(deviation < 1e-10, 'the beam on the plane patch as on the quad: ' + str(deviation))
Check(cMath.norm(force - np.array([0, 0, rhoA*L*g])) < 1e-3*rhoA*L*g, 'the force on the beam: ' + str(force))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2), (3) a rope draped over a drum of radius R with the axis x; the middle node of the rope held in y, viscous dampers
#at its nodes, so that it comes to rest; its ends still swing a little at the end
(R, width, nElements, rT, rhoA, L, k) = (0.1, 0.1, 16, 0.01, 0.5, 0.8, 1e5)
def DrumMesh(nAround, nAlong):
    """the points and the triangles of a cylinder of radius R about the axis x, its normals outward"""
    points = [[x, R*cMath.cos(phi), R*cMath.sin(phi)] for x in np.linspace(-0.5*width, 0.5*width, nAlong + 1)
              for phi in np.linspace(0, 2*np.pi, nAround, endpoint=False)]
    triangles = []
    for i in range(nAlong):
        for j in range(nAround):
            (a, b, c, d) = (i*nAround + j, i*nAround + (j + 1) % nAround, (i + 1)*nAround + (j + 1) % nAround, (i + 1)*nAround + j)
            triangles += [[a, b, c], [a, c, d]]
    return (np.array(points), np.array(triangles))

ropes = {}
forces = {}
for case in ['exact', 'mesh']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.5], size=1.5)])
    if case == 'exact':
        drumMass = 2.
        oDrum = mbs.CreateRigidBody(referencePosition=[0, 0, 0], inertia=InertiaCylinder(density=drumMass/(np.pi*R**2*width), length=width, outerRadius=R, axis=0),
                                    graphicsDataList=[graphics.Cylinder(pAxis=[-0.5*width, 0, 0], vAxis=[width, 0, 0], radius=R*0.99, color=graphics.color.lightgrey, nTiles=32)])
        mbs.CreateRevoluteJoint(itemNumbers=[oGround, oDrum], position=[0, 0, 0], axis=[1, 0, 0], axisRadius=0.02, axisLength=0.15)
        patches = surfaces.SurfaceMatrix([surfaces.CylinderPatch([0, 0, 0], R, [-0.5*width, 0.5*width], rotationMatrix=RotationMatrixY(0.5*np.pi))])
        mDrum = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oDrum)), patches=patches,
                                                 visualization=VMarkerRigidSurface(show=False)))
    else:
        (points, triangles) = DrumMesh(24, 2)
        mDrum = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                                 patches=surfaces.SmoothTriangleMesh(points, triangles),
                                                 visualization=VMarkerRigidSurface(color=[0.7, 0.7, 0.7, 1])))
    beam, mCurve = Beam(mbs, [0, -0.5*L, R + rT + 0.002], [0, 0.5*L, R + rT + 0.002], nElements, rT, rhoA, 0.05, 1e-2)
    mGroundPosition = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
    for n in beam['nodes']: #viscous dampers to the ground
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGroundPosition, mbs.AddMarker(MarkerNodePosition(nodeNumber=n))],
                                            stiffness=[0]*3, damping=[0.2]*3, visualization=VCartesianSpringDamper(show=False)))
    nMiddle = beam['nodes'][nElements//2]
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMiddle, coordinate=1)),
                                                      mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))]))
    oContact = mbs.AddObject(ObjectContactCurveSurface(markerNumbers=[mCurve, mDrum], nodeNumber=DataNode(mbs, nElements), curveRadius=rT,
                                                       dynamicFriction=0.2, frictionProportionalZone=1e-2, contactStiffness=k, contactDamping=200))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(1., 4e-3))
    ropes[case] = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Position) for n in beam['nodes']])
    forces[case] = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
    exu.Print('(' + ('2' if case == 'exact' else '3') + ') the rope over the drum, ' + case + ': the ends at z =', ropes[case][0, 2],
              ', the middle at', ropes[case][nElements//2, 2], ', the force', forces[case], ', the weight', rhoA*L*g)
    Check(cMath.norm(forces[case] - np.array([0, 0, rhoA*L*g])) < 1e-2*rhoA*L*g, 'the force carries the weight of the rope, ' + case + ': ' + str(forces[case]))
    Check(ropes[case][0, 2] < -0.1, 'the rope hangs down, ' + case)
    if case == 'exact':
        angle = mbs.GetObjectOutputBody(oDrum, exu.OutputVariableType.Rotation)[0]
        Check(abs(angle) < 1e-6, 'the drum does not turn: ' + str(angle))
        SCview, mbsView = SC, mbs
deviation = float(np.max([cMath.norm(d) for d in ropes['mesh'] - ropes['exact']]))
exu.Print('(3) the rope over the smooth mesh of the drum deviates from that over the exact one by', deviation)
Check(deviation < 2e-3*R, 'the rope over the smooth mesh as over the exact drum: ' + str(deviation))
Check(cMath.norm(forces['mesh'] - forces['exact']) < 1e-4*rhoA*L*g, 'the force on the smooth mesh as on the exact drum')
middleHeight = ropes['exact'][nElements//2, 2]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the data node of the wrong size, refused at Assemble
try:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    beam, mCurve = Beam(mbs, [0, 0, 0.03], [L, 0, 0.03], 2, 0.02, 1., 20, 1e-3)
    mPlane = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                              patches=surfaces.SurfaceMatrix([surfaces.PlanePatch([-1, -1, 0], [3, 0, 0], [0, 2, 0])])))
    mbs.AddObject(ObjectContactCurveSurface(markerNumbers=[mCurve, mPlane], nodeNumber=DataNode(mbs, 2, numberOfPoints=4), curveRadius=0.02))
    mbs.Assemble()
    Check(False, 'a data node of the wrong size is refused')
except Exception as e:
    Check('48' in str(e), 'the error names the size: ' + str(e)[:300])

if not testIsActive: #the rope over the exact drum
    SCview.visualizationSettings.contact.show.forces = True
    SCview.visualizationSettings.contact.forcesFactor = 0.01
    SCview.visualizationSettings.openGL.light0.shadow = 0.3
    SCview.visualizationSettings.nodes.show = False
    mbsView.SolutionViewer()

exu.Print('contactCurveSurfaceTest: failed checks:', failed)
result = failed + round(middleHeight, 8)
exu.Print('solution of contactCurveSurfaceTest=', result)
exu.sys['testResult'] = result
