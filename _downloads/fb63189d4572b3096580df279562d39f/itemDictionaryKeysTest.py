#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  An item given as a dictionary to AddNode, AddObject, AddMarker, AddLoad, AddSensor or the Modify
#           functions refuses a key that its type does not have with an exudyn.ExudynValueError (a ValueError) that
#           names the item type, the key and the closest names of the type (#4077), as the item classes of
#           exudyn.itemInterface refuse an unknown keyword; nothing is added. Every key that the item classes give
#           in their dictionary - the type key, name, the parameters, the visualization parameters 'V...' - is
#           accepted, for every item type, and so is a former name of a parameter.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#uses deprecated names on purpose: a former name is accepted in the dictionary (the check of the current names leaves it out)
import exudyn as exu
import exudyn.types as types
import exudyn.itemInterface as eii
import warnings

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

nNode = mbs.AddNode({'nodeType': 'Point', 'referenceCoordinates': [0, 0, 0]})
nObject = mbs.AddObject({'objectType': 'MassPoint', 'mass': 1, 'nodeNumber': nNode})
nMarker = mbs.AddMarker({'markerType': 'NodePosition', 'nodeNumber': nNode})
nLoad = mbs.AddLoad({'loadType': 'ForceVector', 'markerNumber': nMarker, 'loadVector': [0, -9.81, 0]})
nSensor = mbs.AddSensor({'sensorType': 'Node', 'nodeNumber': nNode, 'storeInternal': True})

#the function, the arguments, the texts the message must contain
cases = [
    (mbs.AddObject, [{'objectType': 'MassPoint', 'mass': 1, 'nodeNumber': nNode, 'fooBar': 3}], ['AddObject', 'ObjectMassPoint', "'fooBar'"]),
    (mbs.AddObject, [{'objectType': 'MassPoint', 'masss': 1, 'nodeNumber': nNode}], ["'masss'", 'closest names', 'mass']),
    (mbs.AddNode, [{'nodeType': 'Point', 'referenceCoordinate': [0, 0, 0]}], ['NodePoint', 'referenceCoordinates']),
    (mbs.AddMarker, [{'markerType': 'NodePosition', 'node': nNode}], ['MarkerNodePosition', "'node'", 'nodeNumber']),
    (mbs.AddLoad, [{'loadType': 'ForceVector', 'markerNumber': nMarker, 'loadVectorUserFunction': 0, 'load': [1, 0, 0]}], ['LoadForceVector', "'load'"]),
    (mbs.AddSensor, [{'sensorType': 'Node', 'nodeNumber': nNode, 'storeIntern': True}], ['SensorNode', 'storeInternal']),
    (mbs.ModifyObject, [nObject, {'activeElement': False}], ['ModifyObject', "'activeElement'", 'activeBody']),
    (mbs.ModifyNode, [nNode, {'initialVelocity': [1, 0, 0]}], ['ModifyNode', 'initialVelocities']),
    ]

errors = 0
numberOfItems = (mbs.systemData.NumberOfNodes(), mbs.systemData.NumberOfObjects(), mbs.systemData.NumberOfMarkers(),
                 mbs.systemData.NumberOfLoads(), mbs.systemData.NumberOfSensors())
for (function, arguments, expected) in cases:
    message = ''
    try:
        function(*arguments)
    except exu.ExudynValueError as error:
        message = str(error)
    missing = [text for text in expected if text not in message]
    if missing:
        errors += 1
        exu.Print('ERROR:', arguments, 'gave', repr(message), ', missing', missing)
    elif not testIsActive:
        exu.Print(message)

#nothing was added, nothing modified
errors += numberOfItems != (mbs.systemData.NumberOfNodes(), mbs.systemData.NumberOfObjects(), mbs.systemData.NumberOfMarkers(),
                            mbs.systemData.NumberOfLoads(), mbs.systemData.NumberOfSensors())
errors += mbs.GetObjectParameter(nObject, 'activeBody') != True

#the dictionary of every item class is accepted: other errors of the default parameters do not count here
nItemTypes = 0
with warnings.catch_warnings():
    warnings.simplefilter('ignore', DeprecationWarning)
    for name in types.ItemNames():
        kind = [kind for kind in ['Node', 'Marker', 'Load', 'Sensor'] if name.startswith(kind)]
        kind = kind[0] if kind else 'Object'
        data = dict(getattr(eii, name)())
        nItemTypes += 1
        try:
            getattr(mbs, 'Add' + kind)(data)
        except Exception as error:
            if 'has no parameter' in str(error):
                errors += 1
                exu.Print('ERROR:', name, 'refuses its own dictionary:', error)

    #a former name of a parameter is accepted
    mbs.AddObject({'objectType': 'MassPoint', 'physicsMass': 2, 'nodeNumber': nNode})

exu.Print('itemDictionaryKeysTest:', nItemTypes, 'item types, errors =', errors)
exu.sys['testResult'] = len(cases) + 10*errors #8 cases, 0 errors
