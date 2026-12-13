#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN definition file
#
# Details:  the item indices and the handles (documentation only): the page of the Python-C++ interface after the
#           general information. The calls are recorded by PybindInterface (pybindTypes.py) and replayed by
#           tools/generators/pybindEmitter.py into the Python-C++ interface documentation.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04 (from pybindGeneralInformation.py)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from pybindTypes import *

pb = PybindInterface()

pb.CreateNewRSTfile('ItemIndices')
pb.AddDocu(r"""Every item of a system has a number, counted from 0 for each kind: nodes, objects, markers, loads, sensors and
materials. The number is a typed index - `NodeIndex`, `ObjectIndex`, `MarkerIndex`, `LoadIndex`, `SensorIndex`,
`MaterialIndex` - so that an object number cannot be given where a node number is expected. The index that a system
returns is in addition a **handle** of its item: it knows its system and gives access to the parameters of the item as
attributes, `oMass.mass = 2`.""", section='Item index', sectionLevel=2, sectionLabel='sec:itemIndex')

pb.AddDocu(r"""**The index as a number.**

- `mbs.AddNode(...)` returns a `NodeIndex`, `mbs.AddObject(...)` an `ObjectIndex`, and so on; a function that expects an
  object number takes this index or a plain `int`: `mbs.AddObject(MassPoint(nodeNumber=13, ...))`.
- `int(oi)` or `oi.GetIndex()` gives the number, `oi.GetTypeString()` the type of the index, `print(oi)` the number.
- An index works in arithmetic, `2*ObjectIndex(42)+1`, with addition, subtraction and multiplication; the result is an
  `int`. It is a list index, and `np.array([o0, o1])` holds the numbers.
- An index made by the user, `ObjectIndex(42)`, is a number only: it has no system, and its attributes raise an
  `AttributeError`.
- `==` of two indices of the same kind is true if their numbers and their systems agree: `oMass ==
  mbs.GetObjectNumber('mass')`, but not the indices of the same number in two systems; two indices made by the user
  compare by their numbers. An index equals an `int` with its number, `oMass == 3`, and `oMass == None` is false.
  Every other comparison raises a `TypeError`: indices of different kinds, `ObjectIndex(3) == NodeIndex(3)`, a handle
  and an index made by the user, a float, a string - compare `int(a) == int(b)` there. The hash of an index is that of
  its number, so an index is found in a `set` or as the key of a `dict` by its number.
- An index is pickled as its number.""")

pb.AddDocu(r"""Every index that the system returns is a handle: from `mbs.Add...`, the `mbs.Create...` functions,
`mbs.Get...Number(name)` and the parameters that hold indices (`oSpring.markerNumbers`, `marker.bodyNumber`,
`oBody.nodeNumber`). The parameters of the item are the attributes of its handle, the visualization parameters those of
`.visualization`:""", section='Item handles', sectionLevel=2, sectionLabel='sec:itemHandles')

pb.AddDocu(r"""```python
oMass = mbs.CreateMassPoint(referencePosition=[1,0,0], mass=1, gravity=[0,-9.81,0])
oSpring = mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], stiffness=400)
oMass.mass = 2                     #the same as mbs.SetObjectParameter(oMass, 'mass', 2)
print(oSpring.stiffness)           #mbs.GetObjectParameter(oSpring, 'stiffness')
m1 = oSpring.markerNumbers[1]      #the indices in a parameter are handles as well
print(m1.typeName, m1.bodyNumber)  #'MarkerBodyPosition' 1
oSpring.visualization.show = False #the parameter 'Vshow' of mbs.SetObjectParameter
oMass.GetItemDict()                #mbs.GetObject(oMass)
dict(oMass)                        #the attributes of the handle, with typeName, visualization and createInfo
oMass.createInfo.loadNumber        #the load of gravity, which CreateMassPoint added
#don't: mbs.AddObject(oMass) or mbs.AddObject(dict(oMass)) - the item is in the system already; a change goes through
#       the attributes or mbs.ModifyObject, a second item is added from its class in exudyn.itemInterface
```""")

pb.AddDocu(r"""| attribute or function | gives |
|---|---|
| a parameter, `oMass.mass` | the parameter, read and written as `mbs.Get/SetObjectParameter`; an unknown name raises an `AttributeError` that lists the parameters of the item |
| `.visualization.show` | a visualization parameter, without its prefix `V` |
| `typeName` | the class name in `exudyn.itemInterface`, `'ObjectMassPoint'`, the name of its reference page |
| `mainSystem` | the `MainSystem` of the item |
| `createInfo` | the items that a Create function added besides this item, see {ref}`sec-createinfo` |
| `GetItemDict()` | the dict of the item, as `mbs.GetObject(o)`, `mbs.GetNode(n)`, ...; for an object `GetItemDict(addGraphicsData=True)` adds the graphics data |
| `dict(o)` | the attributes of the handle: `typeName`, the parameters, `visualization` as a dict of the visualization parameters without `V`, and `createInfo`; `dict(o.visualization)` the visualization parameters alone |
| `GetOutput(variableType)`, `GetOutputBody(variableType, localPosition)` | the output of a node, an object or a marker; `GetOutputBody` for a body |
| `GetValues()`, `GetStoredData()`, `SetStoredData(index, row)` | the values of a sensor or a load; the data a sensor stored with `storeInternal=True`, and a row of it set, as `mbs.SetSensorStoredData` |
| `Inspect(what)`, `ComputeItem(what)` | as `mbs.Inspect(o, what)` and `mbs.ComputeItem(o, what)` |""")

pb.AddDocu(r"""A handle is iterable over its attributes, which `dict(o)` uses; so `hasattr(o, '__iter__')` is true for an index,
and a test of a single index against a list of indices is written `isinstance(x, list)`. After `mbs.Reset()`, or when
the system is deleted, its handles raise an `ExudynValueError`. After `mbs.DeleteObject(...)`, a handle is the item
that has its number now, as the numbers of the items behind the deleted one move; the indices of the user hold the
numbers in the same way.

**Parameter IDs.** A parameter is also given by its ID, an integer of the class in `exudyn.itemInterface`:
`mbs.GetObjectParameter(oMass, ObjectMassPoint.parameterIDs.mass)` is the same as `'mass'`; an IDE completes the names
of `parameterIDs`, and an ID of another item type raises an `ExudynValueError`.""")

pb.AddDocu(r"""The index that `mbs.AddMaterial` and `mbs.GetMaterialNumber` return, and the `materialNumber` of a solid, is a
handle of the material. Its parameters are attributes, and each group (`damping`, `thermalExpansion`, `plasticity`,
`viscoelasticity`, `thermalConduction`, `thermalCapacity`) is an attribute object with the parameters of its law. Reading and writing go through
`mbs.GetMaterialParameter` and `mbs.SetMaterialParameter`, so a change acts in the next evaluation, also during a
simulation. A group is not assigned as a whole: set its parameters, or give its dict to
`mbs.SetMaterialParameter(m, 'damping', {...})` or `mbs.ModifyMaterial`. A group object, `mSteel.damping`, reaches
the system through its material handle, so that one kept over `mbs.Reset()` raises as the handle does. `dict(mSteel)` and `dict(mSteel.damping)` give
the attributes with `typeName`; `mSteel.GetItemDict()` gives the dict of `mbs.GetMaterial`. The parameter IDs have a
nested class per group, and `group` is the ID of the whole group.""",
           section='Material handles', sectionLevel=2, sectionLabel='sec:materialHandles')

pb.AddDocu(r"""```python
mSteel = mbs.AddMaterial(MaterialSolidBasic(name='steel', density=7850, youngsModulus=2.1e11,
                                            poissonsRatio=0.3, damping=LawDampingRayleigh(beta=1e-4)))
mSteel.youngsModulus = 2e11          #mbs.SetMaterialParameter(mSteel, 'youngsModulus', 2e11)
mSteel.damping.beta = 2e-4           #the path 'damping.beta'
print(mSteel.typeName, mSteel.damping.typeName)  #MaterialSolidBasic LawDampingRayleigh
print(dict(mSteel.damping))          #{'typeName': 'LawDampingRayleigh', 'alpha': 0.0, 'beta': 0.0002}
pBeta = MaterialSolidBasic.parameterIDs.damping.beta
beta = mbs.GetMaterialParameter(mSteel, pBeta)   #the same as 'damping.beta'
```""")

pb.AddDocu(r"""A `mbs.Create...` function adds a main item, which it returns, and the items that the main item needs: the
node of a body, the markers of a joint, the data node of a contact. `createInfo` of the returned handle is a dict of
the items that the function added besides the main item, as handles, also given as attributes:
`oBody.createInfo.loadNumber` is `oBody.createInfo['loadNumber']`. A key is there only if the function added the item:
a marker given in `itemNumbers` is not in it, the load of gravity only with gravity; `'loadNumber' in oBody.createInfo`,
`hasattr(oBody.createInfo, 'loadNumber')` and `oBody.createInfo.get('loadNumber')` check it, and an attribute that is
not there raises an `AttributeError` with the keys that are. `createInfo` is empty for an item that no Create function
made, after `mbs.Reset()` and after a deletion of an item of the system, which moves the numbers.""",
           section='What a Create function added: createInfo', sectionLevel=2, sectionLabel='sec:createInfo')

pb.AddDocu(r"""| function | keys of `createInfo` |
|---|---|
| `CreateMassPoint`, `CreateRigidBody` | `nodeNumber`; with gravity `markerBodyMass`, `loadNumber`; none with `returnDict=True`, whose dict holds them with `bodyNumber` |
| `CreateSpringDamper`, `CreateCartesianSpringDamper`, `CreateRigidBodySpringDamper`, `CreateLinearSpringDamper`, `CreateHelicalJoint`, `CreateSphericalJoint`, `CreateDistanceConstraint`, `CreateRollingDisc` | `markerNumber0`, `markerNumber1` |
| `CreateTorsionalSpringDamper` | `markerNumber0`, `markerNumber1`; `nodeNumber` with `unlimitedRotations` |
| `CreateRevoluteJoint`, `CreatePrismaticJoint`, `CreateGenericJoint` | `markerNumber0`, `markerNumber1`; with `axisFeatures` the items of the axis: `axisMarkerNumber`, `axisNodeNumber` (a rotation), `axisConnectorNumber`, `axisConnectorNodeNumber`, `axisServoNumber`, for the generic joint followed by the index of the axis, `axisConnectorNumber5` |
| `CreateCoordinateConstraint` | `markerNumber0`, `markerNumber1`; `groundNodeNumber0`, `groundNodeNumber1` for a side on ground |
| `CreateRollingDiscPenalty`, `CreateSphereSphereContact`, `CreateSphereTriangleContact`, `CreateSphereCylinderContact`, `CreateCylinderCylinderContact`, `CreateCylinderTriangleContact`, `CreateConeConeContact`, `CreateConeTriangleContact`, `CreateConvexConvexContact`, `CreatePrimitiveConvexContact` | `markerNumber0`, `markerNumber1`, `nodeNumber` (the data node) |
| `CreateKinematicTree` | `nodeNumber`; `groundNumber` with base graphics |
| `CreateForce`, `CreateTorque` | `markerNumber` |
| `CreateDistanceSensor` | `groundNumber` with `addGraphicsObject` |""")

pb.AddDocu(r"""`CreateGround` adds only its main item. `CreateSphereQuadContact`, `CreateFFRFReducedOrderObject` and
`CreateDistanceSensorGeometry` return a dict or a number, as do the functions of the libraries that build an assembly
(robots, machines, FEM meshes, beams); they have no `createInfo`. The contacts and joints are named by `name`, their
markers `Marker0:<name>`, `Marker1:<name>`.""")
