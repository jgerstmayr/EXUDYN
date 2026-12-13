#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The item handles: the index that mbs.Add..., mbs.Create... and mbs.Get...Number return knows its system.
#           The parameters of the item are its attributes (oMass.mass, oMass.name = ...), the visualization
#           parameters those of oMass.visualization, and the functions of the system are those of the handle
#           (GetItemDict, GetOutput, GetValues, GetStoredData); an index in a parameter is a handle as well; dict(oMass)
#           gives the attributes; createInfo the items that a Create function added besides its main item, empty after
#           a deletion of any item. The parameter IDs of itemInterface (ObjectMassPoint.parameterIDs.mass) read and write a parameter like its name.
#           A plain index, an unknown name and a handle of a reset system, also its visualization, are refused with
#           clear errors.
#           A mass on a spring is simulated, its mass set through the handle; the result is the sum of the coordinates of the mass
#           at the end plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import pickle
import numpy as np

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('itemHandlesTest: FAILED:', text)

def Refused(function, errorType):
    """True if function raises errorType"""
    try:
        function()
    except errorType:
        return True
    except Exception as e:
        exu.Print('itemHandlesTest: unexpected', type(e).__name__, e)
    return False

SC = exu.SystemContainer()
mbs = SC.AddSystem()

oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=1, gravity=[0, -9.81, 0])
oSpring = mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], referenceLength=1, stiffness=400, damping=2)
nMass = mbs.GetObjectNumber(oMass.name) #the same handle, found by the name
sPosition = mbs.AddSensor(SensorBody(bodyNumber=oMass, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))

#the attributes: name, type and the parameters of the item
Check(oMass.typeName == 'ObjectMassPoint' and oSpring.typeName == 'ObjectConnectorSpringDamper', 'typeName')
Check(oMass.mainSystem is mbs and int(nMass) == int(oMass) and nMass.mainSystem is mbs, 'mainSystem and GetObjectNumber')
Check(oMass.mass == 1 and oSpring.stiffness == 400, 'the parameters as attributes')
oMass.mass = 2 #the same as mbs.SetObjectParameter(oMass, 'mass', 2)
Check(mbs.GetObjectParameter(oMass, 'mass') == 2, 'a parameter set as an attribute')

#the parameter IDs: the same parameter as its name
pMass = ObjectMassPoint.parameterIDs.mass
Check(mbs.GetObjectParameter(oMass, pMass) == 2, 'a parameter by its ID')
mbs.SetObjectParameter(oSpring, ObjectConnectorSpringDamper.parameterIDs.damping, 4)
Check(oSpring.damping == 4, 'a parameter set by its ID')

#an index in a parameter is a handle: the markers of the spring and the body of the marker
markers = oSpring.markerNumbers
Check(len(markers) == 2 and markers[1].typeName == 'MarkerBodyPosition' and int(markers[1].bodyNumber) == int(oMass),
      'the markers of the spring as handles')
nodeNumber = oMass.nodeNumber
Check(nodeNumber.typeName == 'NodePoint' and list(nodeNumber.referenceCoordinates) == [1, 0, 0], 'the node as a handle')

#the visualization parameters, and the dictionary of the item
Check(oSpring.visualization.show == True, 'visualization.show')
oSpring.visualization.show = False
Check(mbs.GetObjectParameter(oSpring, 'Vshow') == False and dict(oSpring.visualization)['show'] == False, 'visualization set')
d = oMass.GetItemDict()
Check(d['objectType'] == 'MassPoint' and d['mass'] == 2 and list(d) == list(mbs.GetObject(oMass)), 'GetItemDict')
d = dict(oMass) #the attributes of the handle
Check(d['typeName'] == 'ObjectMassPoint' and d['mass'] == 2 and 'show' in d['visualization'] and 'Vshow' not in d
      and list(d['createInfo']) == list(oMass.createInfo), 'dict of the handle')

#createInfo: what the Create function added besides the main item
info = oMass.createInfo
Check(sorted(info) == ['loadNumber', 'markerBodyMass', 'nodeNumber'] and info['loadNumber'].typeName == 'LoadMassProportional'
      and int(info['nodeNumber']) == int(oMass.nodeNumber), 'createInfo of a body with gravity')
Check(sorted(oSpring.createInfo) == ['markerNumber0', 'markerNumber1'] and int(oSpring.createInfo['markerNumber1'].bodyNumber) == 1,
      'createInfo of a connector')
mGiven = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oMass))
oSpring2 = mbs.CreateSpringDamper(itemNumbers=[oGround, mGiven], referenceLength=1, stiffness=0)
Check(list(oSpring2.createInfo) == ['markerNumber0'], 'a marker given to a Create function is not in createInfo')
Check(oGround.createInfo == {} and not mbs.AddObject(ObjectGround()).createInfo, 'createInfo empty: nothing added')
Check(info.loadNumber is not None and int(info.loadNumber) == int(info['loadNumber']) and hasattr(info, 'markerBodyMass')
      and not hasattr(info, 'groundNumber'), 'createInfo as attributes')
Check(mbs.CreateMassPoint(referencePosition=[5, 0, 0], mass=1, returnDict=True)['bodyNumber'].createInfo == {},
      'returnDict: no createInfo')

#== of two indices: the same kind, number and system; an index and an int by the number; hash of the number
mbs2 = SC.AddSystem()
oGround2 = mbs2.CreateGround()
Check(nMass == oMass and oMass == 1 and 1 == oMass and oMass != 2 and oMass != oGround, '== of handles and ints')
Check(not (oMass == None) and oMass != None and exu.ObjectIndex(3) == exu.ObjectIndex(3), '== with None, plain indices')
Check(int(oGround2) == int(oGround) and oGround2 != oGround, 'the same number in another system')
Check({oMass: 'mass'}[1] == 'mass' and len({oMass, nMass, 1}) == 1 and oMass in [oGround, nMass], 'hash and in')
Check(Refused(lambda: oMass == exu.NodeIndex(1), TypeError), '== with an index of another kind')
Check(Refused(lambda: oMass == exu.ObjectIndex(1), TypeError), '== of a handle and an index without system')
Check(Refused(lambda: oMass == 1., TypeError) and Refused(lambda: oMass == '1', TypeError)
      and Refused(lambda: oMass == True, TypeError), '== with a float, a string, a bool')

#the handle is still the number of the item
Check(int(oMass) == 1 and oMass + 1 == 2 and int(pickle.loads(pickle.dumps(oMass))) == 1, 'the number')
Check(list(np.array([oGround, oMass], dtype=int)) == [0, 1], 'a numpy array of handles holds the numbers')

#what is refused
Check(Refused(lambda: exu.ObjectIndex(1).mass, AttributeError), 'a plain index has no attributes')
Check(Refused(lambda: oMass.massx, AttributeError), 'an unknown parameter')
Check(Refused(lambda: oMass.Vshow, AttributeError), 'a visualization parameter as attribute of the handle')
Check(Refused(lambda: setattr(oMass, 'massx', 1), AttributeError), 'set an unknown parameter')
Check(Refused(lambda: oMass.visualization.colour, AttributeError), 'an unknown visualization parameter')
Check(Refused(lambda: mbs.GetObjectParameter(oMass, ObjectConnectorSpringDamper.parameterIDs.damping), exu.ExudynValueError),
      'the ID of another item type')

#simulate: the handle gives the output of the body and the values of the sensor
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 200
simulationSettings.timeIntegration.endTime = 0.5
simulationSettings.solution.file.write = False
mbs.SolveDynamic(simulationSettings)

position = oMass.GetOutputBody(exu.OutputVariableType.Position)
Check(np.allclose(position, mbs.GetObjectOutputBody(oMass, exu.OutputVariableType.Position)), 'GetOutputBody')
Check(np.allclose(nodeNumber.GetOutput(exu.OutputVariableType.Position), position), 'GetOutput of the node')
Check(np.allclose(sPosition.GetValues(), position), 'the values of the sensor')
Check(sPosition.GetStoredData().shape == (51, 4), 'the stored data of the sensor, every 0.01 s')
exu.Print('itemHandlesTest: position', position)

#createInfo after a deletion: each delete function forgets what the Create functions added, since the numbers move
mbs3 = SC.AddSystem()
oGround3 = mbs3.CreateGround()
for (kind, Add) in [('Node', lambda: mbs3.AddNode(NodePointGround())), ('Object', lambda: mbs3.AddObject(ObjectGround())),
                    ('Marker', lambda: mbs3.AddMarker(MarkerBodyPosition(bodyNumber=oGround3))),
                    ('Load', lambda: mbs3.AddLoad(LoadForceVector(markerNumber=mbs3.AddMarker(MarkerBodyPosition(bodyNumber=oGround3))))),
                    ('Sensor', lambda: mbs3.AddSensor(SensorBody(bodyNumber=oGround3, storeInternal=True)))]:
    oPoint = mbs3.CreateMassPoint(referencePosition=[0, 0, 0], mass=1, gravity=[0, -9.81, 0])
    item = Add()
    hadInfo = len(oPoint.createInfo) > 0
    getattr(mbs3, 'Delete' + kind)(item)
    Check(hadInfo and oPoint.createInfo == {} and 'createInfo' not in mbs3.sys, 'createInfo empty after Delete' + kind)

#a handle of a reset system, and its visualization kept over the reset
massVisualization = oMass.visualization
mbs.Reset()
Check(Refused(lambda: oMass.mass, exu.ExudynValueError), 'a handle of a reset system')
Check(Refused(lambda: massVisualization.show, exu.ExudynValueError), 'the visualization of a reset system, read')
def SetShow(): massVisualization.show = False
Check(Refused(SetShow, exu.ExudynValueError), 'the visualization of a reset system, written')

exu.Print('itemHandlesTest: failed checks', errors)
exu.sys['testResult'] = float(np.sum(position)) + errors
exu.Print('solution of itemHandlesTest=', exu.sys['testResult'])
