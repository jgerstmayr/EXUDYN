#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactCurveTriangle (#3699), a tube against a triangle or a quad, as a floor: (1) a rigid rod - a
#           MarkerRigidCurve of 4 segments on a rigid body - dropped onto a quad, at rest at the radius minus the
#           penetration m g/(k L) of the line load, the force the weight; (2) the rod sliding on a tilted triangle with
#           friction, its acceleration g (sin - mu cos); (3) a flexible beam of ObjectBeamGeometricallyExact elements on
#           a MarkerBeamCurve dropped onto the quad, at rest at the radius minus rho A g/k; (4) the data node of the
#           wrong size is refused. The result is the number of failed checks plus the rest height of the beam.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.beams import GenerateBeamElementsAlongLine
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the beam

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactCurveTriangleTest: FAILED: ' + message)
        failed += 1

g, rT, L = 9.81, 0.02, 1.
quad = [[-1., -1., 0.], [2., -1., 0.], [2., 1., 0.], [-1., 1., 0.]] #the floor, z = 0, normal +z
law = dict(contactStiffness=1e5, contactDamping=2e2)
def Settings(tEnd, h):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = int(tEnd/h)
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-8
    settings.timeIntegration.discontinuous.iterationTolerance = 1e-3
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Rod(points, position, velocity=[0, 0, 0], **parameters):
    """a rigid rod of length L along x, its center at position, mass m, as a curve of 4 segments on the body"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    m = 2.
    rotation = parameters.pop('referenceRotation', np.eye(3))
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5, 0, -0.001], size=3)])
    oRod = mbs.CreateRigidBody(referencePosition=position, referenceRotationMatrix=rotation, initialVelocity=velocity, gravity=[0, 0, -g],
                               inertia=InertiaCylinder(density=m/(np.pi*rT**2*L), length=L, outerRadius=rT, axis=0),
                               graphicsDataList=[graphics.Cylinder(pAxis=[-0.5*L, 0, 0], vAxis=[L, 0, 0], radius=rT, color=graphics.color.orange)])
    segments = curves.CurveMatrix([curves.LineSegment([-0.5*L + 0.25*L*k, 0, 0], [-0.5*L + 0.25*L*(k + 1), 0, 0], normal=[0, 0, 1]) for k in range(4)])
    mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oRod)), segments=segments))
    nData =mbs.AddNode(NodeGenericData(numberOfDataCoordinates=parameters.pop('numberOfData', 3*4*4), initialCoordinates=[1]*parameters.pop('numberOfInitial', 3*4*4)))
    oContact = mbs.AddObject(ObjectContactCurveTriangle(markerNumbers=[mCurve, mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))], nodeNumber=nData,
                                                        curveRadius=rT, trianglePoints=exu.Vector3DList(points), **law, **parameters))
    mbs.Assemble()
    return SC, mbs, oRod, oContact, m

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the rigid rod dropped onto the quad
SC, mbs, oRod, oContact, m = Rod(quad, [0.5*L, 0, 0.05])
mbs.SolveDynamic(Settings(1., 1e-3))
z = mbs.GetObjectOutputBody(oRod, exu.OutputVariableType.Position)[2]
zExpected = rT - m*g/(law['contactStiffness']*L)
force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
exu.Print('(1) the rod at rest: z =', z, ', expected', zExpected, ', force', force)
Check(abs(z - zExpected) < 1e-6, 'the rest height of the rod: ' + str(z - zExpected))
Check(cMath.norm(force - np.array([0, 0, m*g])) < 1e-4*m*g, 'the force on the rod: ' + str(force))
Check(abs(mbs.GetObjectOutput(oContact, exu.OutputVariableType.Distance) + m*g/(law['contactStiffness']*L)) < 1e-6, 'the distance')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the rod sliding down a triangle tilted about y, with friction: the acceleration g (sin(a) - mu cos(a)) along it
alpha, mu, v0 = 0.3, 0.2, 0.5
A = RotationMatrixY(alpha) #the face descends along +x
triangle = [list(A @ np.array(p)) for p in [[-2, -3, 0], [6, -3, 0], [-2, 5, 0]]]
nFace = A @ np.array([0, 0, 1.])
#the rod starts on the face, not rotated - the face is tilted about the axis y, normal to the rod, which it touches
#along its length only if turned with it: it is given the rotation of the face
p0 = A @ np.array([0.5*L, 0, 0]) + (rT - m*g*cMath.cos(alpha)/(law['contactStiffness']*L))*nFace
SC, mbs, oRod, oContact, m = Rod(triangle, list(p0), velocity=list(v0*(A @ np.array([1., 0, 0]))), dynamicFriction=mu,
                                 frictionProportionalZone=1e-3, referenceRotation=A)
tEnd = 0.5
mbs.SolveDynamic(Settings(tEnd, 1e-3))
v = mbs.GetObjectOutputBody(oRod, exu.OutputVariableType.Velocity) @ (A @ np.array([1., 0, 0]))
vExpected = v0 + g*(cMath.sin(alpha) - mu*cMath.cos(alpha))*tEnd
exu.Print('(2) sliding: v =', v, ', expected', vExpected)
Check(abs(v - vExpected) < 2e-3*vExpected, 'the velocity sliding down the triangle: ' + str(v - vExpected))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a flexible beam of 8 elements dropped onto the quad, damped so that it comes to rest without bouncing
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5, 0, -0.001], size=3)])
nElements, rhoA = 8, 1.5
section = exu.BeamSection()
section.stiffnessMatrix = np.diag([2e5, 8e4, 8e4, 15, 20, 20]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
section.dampingMatrix = 1e-3*section.stiffnessMatrix
section.massPerLength = rhoA
section.inertia = rhoA*rT**2/4*np.diag([2, 1, 1])
sectionGeometry = exu.BeamSectionGeometry() #a polygon of 12 points about the axis, for the drawing
sectionGeometry.polygonalPoints = exu.Vector2DList([[rT*cMath.cos(phi), rT*cMath.sin(phi)] for phi in np.linspace(0, 2*np.pi, 12, endpoint=False)])
beamTemplate = ObjectBeamGeometricallyExact(sectionData=section, visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry))
beam = GenerateBeamElementsAlongLine(mbs, [0, 0, 0.03], [L, 0, 0.03], nElements, beamTemplate=beamTemplate, gravity=[0, 0, -g])
mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=beam['elements']))
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3*4*nElements, initialCoordinates=[1]*(3*4*nElements)))
oContact = mbs.AddObject(ObjectContactCurveTriangle(markerNumbers=[mCurve, mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))], nodeNumber=nData,
                                                    curveRadius=rT, trianglePoints=exu.Vector3DList(quad), dynamicFriction=0.3, frictionProportionalZone=1e-2,
                                                    contactStiffness=law['contactStiffness'], contactDamping=1e3))
mbs.Assemble()
settings = Settings(0.5, 1e-3)
settings.timeIntegration.newton.relativeTolerance = 1e-6 #the lying beam keeps a round-off residual
mbs.SolveDynamic(settings)
heights = [mbs.GetNodeOutput(n, exu.OutputVariableType.Position)[2] for n in beam['nodes']]
zExpected = rT - rhoA*g/law['contactStiffness']
force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
exu.Print('(3) the beam at rest: heights from', min(heights), 'to', max(heights), ', expected', zExpected, ', force', force)
Check(max(abs(np.array(heights) - zExpected)) < 5e-5, 'the rest height of the beam: ' + str(max(abs(np.array(heights) - zExpected))))
Check(cMath.norm(force - np.array([0, 0, rhoA*L*g])) < 1e-3*rhoA*L*g, 'the force on the beam: ' + str(force))
beamHeight = heights[nElements//2]
SCview, mbsView = SC, mbs

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the data node of the wrong size
try:
    SC, mbs, oRod, oContact, m = Rod(quad, [0.5*L, 0, 0.05], numberOfData=12, numberOfInitial=12)
    mbs.GetObjectOutput(oContact, exu.OutputVariableType.Distance) #the size is checked at the first evaluation
    Check(False, 'a data node of the wrong size is refused')
except Exception as e:
    Check('48' in str(e), 'the error names the size: ' + str(e)[:300])

if not testIsActive: #the beam dropped onto the floor
    SCview.visualizationSettings.contact.show.forces = True
    SCview.visualizationSettings.contact.forcesFactor = 0.05
    mbsView.SolutionViewer()

exu.Print('contactCurveTriangleTest: failed checks:', failed)
result = failed + round(beamHeight, 8)
exu.Print('solution of contactCurveTriangleTest=', result)
exu.sys['testResult'] = result
