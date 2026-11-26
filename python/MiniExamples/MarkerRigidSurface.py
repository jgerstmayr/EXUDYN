#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
# 
# Details:  Mini example for class MarkerRigidSurface
# 
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
# 
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics

import numpy as np

#create an environment for mini example
SC = exu.SystemContainer()
mbs = SC.AddSystem()

oGround=mbs.AddObject(ObjectGround(referencePosition= [0,0,0]))
nGround = mbs.AddNode(NodePointGround(referenceCoordinates=[0,0,0]))

#a sphere of radius 0.5 in the frame of a rigid body at [1, 0, 0]; its poles turned to the x-axis
import exudyn.surfaces as surfaces
body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=1, radius=0.5), referencePosition=[1, 0, 0], gravity=[0, 0, 0])
mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
patches = surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], 0.5, rotationMatrix=RotationMatrixY(np.pi/2))])
mSurface = mbs.AddMarker(MarkerRigidSurface(markerNumber=mBody, patches=patches))

mbs.Assemble()
#the point at the longitude pi and the latitude 0 of the sphere: local [0, 0, 0.5], global [1, 0, 0.5]
surface = mbs.GetMarkerSurfaceOutput(mSurface, patch=0, u=0.5, v=0.5)
exu.sys['testResult'] = surface['position'][2] + surface['normal'][2] #1.5

exu.Print("example for MarkerRigidSurface completed, test result =", exu.sys['testResult'])

