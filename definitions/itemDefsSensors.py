#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Sensor item definitions
#
# Details:  The input of the generators for sensor items.
#           This IS Python: import it and read "definitions", a list of dicts.
#
#           ORDER MATTERS. The generators emit in the order the definitions appear,
#           and the generated C++/pybind/RST is compared byte-for-byte, so
#           reordering this list changes generated files. Append at the end unless
#           you mean to reorder.
#
#           Only descriptions, LaTeX and C++ code are raw strings; every other field
#           is a name, a flag constant or a short literal and needs no escaping.
#
#           The constants come from definitionTypes.py, which is hand-written: a
#           value used here with no constant there stops the emit and says what to
#           add, so the two can never drift apart silently.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Contents: SensorNode, SensorObject, SensorBody, SensorSuperElement, SensorKinematicTree, SensorMarker, ...
#
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from definitionTypes import *
from outputVariableTypes import *
from outputVariableDescriptions import *

definitions = []
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorNode   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='SensorNode',
    cParentClass=ParentClassCSensor,
    overallDescription=r"""A sensor attached to a node, which measures one of the output variables of the node.""",
    classType=ClassTypeSensor,
    miniExample=r"""    #the position of a node, stored during the simulation
    node = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0], initialVelocities=[1,0,0]))
    mbs.AddObject(ObjectMassPoint(nodeNumber=node, mass=1))
    sNode = mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Position,
                                     storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveDynamic()

    #rows [t, x, y, z]; the last row at t=1
    data = mbs.GetSensorStoredData(sNode)
    exu.sys['testResult'] = data[-1,0] + data[-1,1] #1+1
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1660510},
    examples=['Examples/plotSensorExamples.py', 'TestModels/system/sensorUserFunctionTest.py', 'TestModels/connectors/springDamperUserFunctionTest.py', 'TestModels/rigidBodies/rigidBodyCOMtest.py', 'TestModels/graphics/plotSensorTest.py'],
    detailedDescription=r"""    #### Attached to

    The node `nodeNumber`: every node, with ABRV:ODE2, ABRV:ODE1 or other coordinates.

    #### Measures

    `outputVariableType` is one of the output variables of the node, as its page lists them under
    **Output variables** - `Position`, `Velocity`, `Coordinates`, and for a rigid body node also
    `RotationMatrix`, `AngularVelocity` and the like. The frame is the one the node page gives for the
    variable.
    """,
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TIndex(ItemNode), destination=DestComp+DestParam,
            pythonName='nodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'node number to which sensor is attached to'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(type=TOutputVariableType, destination=DestComp+DestParam,
            pythonName='outputVariableType',
            defaultValue='OutputVariableType::_None',
            description=r'OutputVariableType for sensor'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemFunctionDef('GetNodeNumber',
            implementation='return parameters.nodeNumber;'),
        ItemFunctionDef('SetNodeNumber',
            implementation='parameters.nodeNumber = nodeNumber;'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::Node;',
            description=r'return sensor type'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return parameters.outputVariableType;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "Node";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorObject   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='SensorObject',
    cParentClass=ParentClassCSensor,
    overallDescription=r"""A sensor attached to an object other than a body - a connector, a constraint, a joint - which measures one of the output variables of the object; a body is measured at a point, with SensorBody.""",
    classType=ClassTypeSensor,
    miniExample=r"""    #the force in a spring-damper, measured at the object
    node = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0]))
    mbs.AddObject(ObjectMassPoint(nodeNumber=node, mass=1))
    mNode = mbs.AddMarker(MarkerNodePosition(nodeNumber=node))
    mFixed = mbs.AddMarker(MarkerNodePosition(nodeNumber=nGround))
    oSpring = mbs.AddObject(ObjectConnectorSpringDamper(markerNumbers=[mFixed, mNode], stiffness=100, referenceLength=1))
    mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[mFixed, mNode], stiffness=[0,100,100],
                                                       offset=[1,0,0])) #holds y and z
    mbs.AddLoad(LoadForceVector(markerNumber=mNode, loadVector=[10,0,0]))
    sForce = mbs.AddSensor(SensorObject(objectNumber=oSpring, outputVariableType=exu.OutputVariableType.Force,
                                        storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveStatic()

    #the spring force equals the load
    exu.sys['testResult'] = mbs.GetSensorValues(sForce)[0] #10
    """,
    miniExamplePerformanceTest={'numberOfSteps': 759980},
    examples=['Examples/notebooks/tutorialSpringDamper.py', 'Examples/notebooks/tutorialSpringDamperCreate.py', 'Examples/pendulum2Dconstraint.py', 'Examples/plotSensorExamples.py'],
    detailedDescription=r"""    #### Attached to

    The object `objectNumber`, usually a connector, constraint or joint, which is measured as a whole and
    not at a point.

    #### Measures

    `outputVariableType` is one of the output variables of the object, as its page lists them under
    **Output variables** - for a spring-damper e.g. `Force` and `Distance`, for a joint the reaction
    forces and torques in the frame its page gives.
    """,
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='objectNumber',
            defaultValue=DVInvalidIndex,
            description=r'object (e.g. connector) number to which sensor is attached to'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(type=TOutputVariableType, destination=DestComp+DestParam,
            pythonName='outputVariableType',
            defaultValue='OutputVariableType::_None',
            description=r'OutputVariableType for sensor'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.objectNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber',
            implementation='parameters.objectNumber = objectNumber;'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::Object;',
            description=r'return sensor type'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return parameters.outputVariableType;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "Object";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown; sensors can be shown at the position assiciated with the object - note that in some cases, there might be no such position (e.g. data object)!'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorBody   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='SensorBody',
    cParentClass=ParentClassCSensor,
    overallDescription=r"""A sensor attached to a body at a local position $\pLocB$, which measures one of the output variables of the body at that point.""",
    classType=ClassTypeSensor,
    miniExample=r"""    #a point of a body given by its local position: a planar rigid body spinning about its center
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5,0.2,0], initialVelocities=[0,0,0.5*np.pi]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=1, inertia=0.1))
    sPoint = mbs.AddSensor(SensorBody(bodyNumber=body, localPosition=[0.5,0,0],
                                      outputVariableType=exu.OutputVariableType.Position,
                                      storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveDynamic()

    #after a quarter turn the point [0.5,0,0] of the body at [0.5,0.2] is at [0.5,0.7,0]
    exu.sys['testResult'] = mbs.GetSensorValues(sPoint)[1] #0.7
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1650230},
    examples=['Examples/notebooks/tutorialSpringDamperCreate.py', 'Examples/notebooks/tutorialRigidBody.py', 'Examples/notebooks/tutorialRigidBodyCreate.py', 'Examples/fourBarMechanism3D.py',
              'TestModels/system/sensorBodyForceMassPointTest.py', 'TestModels/system/sensorBodyForceRigidBodyTest.py', 'TestModels/system/sensorBodyForceFFRFTest.py'],
    detailedDescription=r"""    #### Attached to

    The body `bodyNumber`, at the point `localPosition` $\pLocB$. The local position is given in the
    body frame and measured from the **reference point** of the body - the position of its node, which
    is `referencePosition` in `CreateRigidBody`. The center of mass of an `ObjectRigidBody` lies at
    `centerOfMass` from it, so a sensor at the center of mass has that local position.

    #### Measures

    `outputVariableType` is one of the output variables of the body, evaluated at $\pLocB$, as its page
    lists them under **Output variables** - e.g. `Position`, `Velocity`, `Displacement`,
    `AngularVelocity`; for a flexible body also strains or forces along its axis.

    #### The force on a mass point, a rigid body, an FFRF body or a superelement

    For `ObjectMassPoint`, `ObjectMassPoint2D`, `ObjectMass1D`, `ObjectRigidBody` and `ObjectRigidBody2D`, `Force` is
    the force that acts on the body, computed when the sensor is evaluated, at the current state, from the items acting
    on its coordinates: the connectors - spring-dampers, joints with penalty, contact objects - by their forces on the
    body (the negative of their contributions to the left-hand side of the equations of motion), the constraints by
    their reaction forces with the current Lagrange multipliers, the loads on markers of the body or its node, with the
    load factor of the static solver, and the contacts of a `GeneralContact`. `forceSources` selects them; without the
    loads, for example, the force of a spring holding a mass under gravity is $-m g$, with all sources it is 0 at rest.
    The force is global; of a 2D body with a zero third component, of a 1D mass along its axis. It costs nothing during
    the solution; a `GeneralContact` is evaluated once more for the sensor.

    Of a rigid body, `Force` is the sum of the forces, `Torque` their moment about the reference point of the body,
    both global; `ForceLocal` and `TorqueLocal` are the same in the body frame. The torque follows from the generalized
    forces $\mathbf{Q}_\theta$ on the rotation parameters with the matrix $\mathbf{G}$ of the node,
    $\boldsymbol{\omega} = \mathbf{G} \dot{\boldsymbol{\theta}}$: $\boldsymbol{\tau} = (\mathbf{G}\mathbf{G}\tp)^{-1}
    \mathbf{G} \mathbf{Q}_\theta$, which is $\mathbf{G}^{-\mathrm{T}} \mathbf{Q}_\theta$ for three rotation parameters
    and leaves out the normalization of Euler parameters; Tait-Bryan or Euler angles at their singular orientation
    raise an error. `localPosition` is not used. A node shared with another body or object with equations of its own is
    refused, as the force between them cannot be separated.

    Of an `ObjectFFRF` or `ObjectFFRFreducedOrder`, `Force`, `Torque`, `ForceLocal` and `TorqueLocal` are those of its
    reference frame, as of a rigid body: the sum of the forces on the body and their moment about the reference point,
    the local values in the reference frame; the elastic, damping and inertia forces of the body are not part of them.
    `ForceCoordinates`, for all these bodies and for every superelement (`ObjectGenericODE2`, ...), is the vector of
    the generalized forces on the coordinates of the body, in their order - for an FFRF body the coordinates of the
    reference frame and then the flexible ones.
    """,
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'body (=object) number to which sensor is attached to'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition',
            defaultValue=DVZeroVector3D,
            description=r'$\pLocB$local (body-fixed) body position of sensor'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(type=TOutputVariableType, destination=DestComp+DestParam,
            pythonName='outputVariableType',
            defaultValue='OutputVariableType::_None',
            description=r'OutputVariableType for sensor'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam,
            pythonName='forceSources',
            defaultValue=15,
            description=r'the items whose forces the outputs Force, ForceLocal, Torque, TorqueLocal and ForceCoordinates sum, as the sum of 1: connectors, 2: constraints, 4: loads, 8: GeneralContact; 15: all of them'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index bodyNumber',
            implementation='parameters.bodyNumber = bodyNumber;'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::Body;',
            description=r'return sensor type'),
        ItemFunction(type=TVectorND(3), destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetBodyLocalPosition',
            implementation='return parameters.localPosition;',
            description=r'get local position'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return parameters.outputVariableType;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "Body";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorSuperElement   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='SensorSuperElement',
    cParentClass=ParentClassCSensor,
    overallDescription=r"""A sensor attached to a mesh node of a superelement, which measures one of the output variables of the superelement at that mesh node.""",
    classType=ClassTypeSensor,
    miniExample=r"""    #a mesh node of a super element, here of a ObjectGenericODE2 of two free mass points
    n0 = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0]))
    n1 = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0]))
    oSuper = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[n0,n1], massMatrix=np.eye(6)))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=n1)), loadVector=[1,0,0]))
    sMesh = mbs.AddSensor(SensorSuperElement(bodyNumber=oSuper, meshNodeNumber=1,
                                             outputVariableType=exu.OutputVariableType.Displacement,
                                             storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveDynamic()

    #mesh node 1: x = F/(2m)*t^2 at t=1
    exu.sys['testResult'] = mbs.GetSensorValues(sMesh)[0] #0.5
    """,
    miniExamplePerformanceTest={'numberOfSteps': 719900},
    detailedDescription=r"""    #### Attached to

    The superelement `bodyNumber` - `ObjectFFRF`, `ObjectFFRFreducedOrder`, `ObjectGenericODE2` - at its
    mesh node `meshNodeNumber`, a node number local to the object, starting with 0. The mesh node may be
    a node of the system (`ObjectFFRF`) or exist only in the object and be reconstructed from its
    coordinates (`ObjectFFRFreducedOrder`).

    #### Measures

    `outputVariableType` is one of the output variables the superelement provides for its mesh nodes, as
    its page lists them - the section on superelement output variables of `ObjectFFRFreducedOrder`, e.g.
    the displacement or position of the mesh node in the local or global frame.

    The forces on a superelement are measured by `SensorBody`: `ForceCoordinates`, the generalized forces on all its
    coordinates, and of an FFRF body the force and the torque on its reference frame.
    """,
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='bodyNumber',
            defaultValue=DVInvalidIndex,
            description=r'body (=object) number to which sensor is attached to'),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam, cFlags=CFMustBeGiven,
            pythonName='meshNodeNumber',
            defaultValue=DVInvalidIndex,
            description=r'mesh node number, which is a local node number with in the object (starting with 0); the node number may represent a real Node in mbs, or may be virtual and reconstructed from the object coordinates such as in ObjectFFRFreducedOrder'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(type=TOutputVariableType, destination=DestComp+DestParam,
            pythonName='outputVariableType',
            defaultValue='OutputVariableType::_None',
            description=r"""OutputVariableType for sensor, based on the output variables available for the mesh nodes (see special section for super element output variables, e.g, in ObjectFFRFreducedOrder, [](#sec-objectffrfreducedorder-superelementoutput))"""),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.bodyNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index bodyNumber',
            implementation='parameters.bodyNumber = bodyNumber;'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::SuperElement;',
            description=r'return sensor type'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetMeshNodeNumber',
            implementation='return parameters.meshNodeNumber;',
            description=r'get local position'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return parameters.outputVariableType;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "SuperElement";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorKinematicTree   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='SensorKinematicTree',
    cParentClass=ParentClassCSensor,
    overallDescription=r"""A sensor attached to a link $n_l$ of an ObjectKinematicTree at a local position $\pLocB$ in the frame of the link, which measures one of the output variables of the kinematic tree at that point.""",
    classType=ClassTypeSensor,
    miniExample=r"""    #a point of a link of a kinematic tree: one prismatic link along x, pulled by a force
    nTree = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0.], initialCoordinates=[0.],
                                        initialCoordinates_t=[0.], numberOfODE2Coordinates=1))
    oTree = mbs.AddObject(ObjectKinematicTree(nodeNumber=nTree, jointTypes=[exu.JointType.PrismaticX], linkParents=[-1],
                                              jointTransformations=exu.Matrix3DList([np.eye(3)]),
                                              jointOffsets=exu.Vector3DList([[0,0,0]]),
                                              linkInertiasCOM=exu.Matrix3DList([np.eye(3)]),
                                              linkCOMs=exu.Vector3DList([[0,0,0]]), linkMasses=[2.]))
    mLink = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=0))
    mbs.AddLoad(LoadForceVector(markerNumber=mLink, loadVector=[1,0,0]))
    sLink = mbs.AddSensor(SensorKinematicTree(objectNumber=oTree, linkNumber=0, localPosition=[0.5,0,0],
                                              outputVariableType=exu.OutputVariableType.Position,
                                              storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveDynamic()

    #local position 0.5 plus the joint coordinate F/(2m)*t^2 at t=1
    exu.sys['testResult'] = mbs.GetSensorValues(sLink)[0] #0.75
    """,
    miniExamplePerformanceTest={'numberOfSteps': 628000},
    examples=['TestModels/robotics/kinematicTreeConstraintTest.py', 'TestModels/robotics/kinematicTreeJointForceTest.py', 'Examples/robotics/serialRobotJointForces.py'],
    detailedDescription=r"""    #### Attached to

    The `ObjectKinematicTree` `objectNumber`, at its link `linkNumber` $n_l$ and the point
    `localPosition` $\LU{l}{\bv}$, given in the frame of that link.

    #### Measures

    `outputVariableType` is one of the output variables the kinematic tree provides for a link, as its
    page lists them under the output variables of `SensorKinematicTree` - e.g. the position, velocity or
    rotation of that point of the link.

    `Force` and `Torque`, global, and `ForceLocal` and `TorqueLocal`, in the frame of the link, measure with
    `jointReaction=True` the force $\fv$ and the torque the parent link (or the ground) transmits to the link through
    its joint - what a force sensor in the joint measures: the recursive Newton-Euler forces of the link and its
    descendants with the current accelerations, less the forces of the loads, connectors and constraints on their
    markers `MarkerKinematicTreeRigid`, each taken as a force and a torque by the Jacobians of a rigid motion of these
    links. Its component along the joint axis is the joint force - the control, `jointForceVector`, the
    `forceUserFunction` -, the others are the reaction of the joint. With `jointReaction=False` they measure the
    external force on the link: the items on its markers, its `linkForces` and `linkTorques` and its weight. The torque
    is taken about the point `localPosition`, by default the origin of the link on its joint axis. A tree with a
    floating base has no joint reaction, and an item with a marker of the tree between its first and its last marker,
    whose part of the force is not known, is refused; a `GeneralContact` is not included.
    """,
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TIndex(ItemObject), destination=DestComp+DestParam,
            pythonName='objectNumber',
            defaultValue=DVInvalidIndex,
            description=r'object number of KinematicTree to which sensor is attached to'),
        ItemParameter(type=TIndex(minimum=0), destination=DestComp+DestParam, cFlags=CFMustBeGiven,
            pythonName='linkNumber',
            defaultValue=DVInvalidIndex,
            description=r'$n_l$number of link in KinematicTree to measure quantities'),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='localPosition',
            defaultValue=DVZeroVector3D,
            description=r"""$\LU{l}{\bv}$local (link-fixed) position of sensor, defined in link ($n_l$) coordinate system"""),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(type=TOutputVariableType, destination=DestComp+DestParam,
            pythonName='outputVariableType',
            defaultValue='OutputVariableType::_None',
            description=r'OutputVariableType for sensor'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='jointReaction',
            defaultValue=True,
            description=r'for Force, Torque, ForceLocal and TorqueLocal: True: the force and torque the parent link, or the ground, transmits to the link through its joint; False: the external force and torque on the link, of the loads, connectors and constraints on its markers, its linkForces and linkTorques and gravity'),
        ItemFunctionDef('GetObjectNumber',
            implementation='return parameters.objectNumber;'),
        ItemFunctionDef('SetObjectNumber',
            args='Index objectNumber',
            implementation='parameters.objectNumber = objectNumber;'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::KinematicTree;',
            description=r'return sensor type'),
        ItemFunction(type=TVectorND(3), destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetBodyLocalPosition',
            implementation='return parameters.localPosition;',
            description=r'get local position'),
        ItemFunction(type=TIndex, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='GetLinkNumber',
            implementation='return parameters.linkNumber;',
            description=r'general access to link number'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return parameters.outputVariableType;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "KinematicTree";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorMarker   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='SensorMarker',
    cParentClass=ParentClassCSensor,
    overallDescription=r"""A sensor attached to a marker, which measures what the marker provides, in the current configuration.""",
    classType=ClassTypeSensor,
    miniExample=r"""    #what a marker provides, here the velocity of a point of a body
    node = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0], initialVelocities=[0,2,0]))
    body = mbs.AddObject(ObjectMassPoint(nodeNumber=node, mass=1))
    mBody = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[0,0,0]))
    mbs.AddLoad(LoadForceVector(markerNumber=mBody, loadVector=[0,-1,0]))
    sVelocity = mbs.AddSensor(SensorMarker(markerNumber=mBody, outputVariableType=exu.OutputVariableType.Velocity,
                                           storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveDynamic()

    #v = v0 + F/m*t at t=1
    exu.sys['testResult'] = mbs.GetSensorValues(sVelocity)[1] #1
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1307060},
    examples=['TestModels/graphics/plotSensorTest.py', 'TestModels/rigidBodies/pendulumFriction.py'],
    detailedDescription=r"""    #### Attached to

    The marker `markerNumber`, any kind of marker.

    #### Measures

    What the marker provides, which depends on its types; the coordinates only in the **current** configuration:

    | the marker provides | `outputVariableType` can be |
    |---|---|
    | a position (`MarkerBodyPosition`, `MarkerNodePosition`, ...) | `Position`, `Displacement`, `Velocity`, `Acceleration` |
    | an orientation (`MarkerBodyRigid`, `MarkerNodeRigid`, ...) | in addition `RotationMatrix`, `Rotation`, `AngularVelocity`, `AngularVelocityLocal`, `AngularAcceleration`, `HomogeneousTransformation` |
    | coordinates (`MarkerNodeCoordinate`, `MarkerNodeCoordinates`, ...) | `Coordinates`, `Coordinates_t` |
    | a relative coordinate of two bodies | `Coordinates`, `Coordinates_t` |

    `Acceleration` and `AngularAcceleration` are those of the body at the local position of the marker or of its node,
    where the body or the node gives them; otherwise, e.g. for `MarkerKinematicTreeRigid`, they are computed from the
    Jacobian of the marker and the derivative of its velocity by the coordinates, in the current configuration.

    Markers have no output variables of their own, which is why this sensor lists them here.
    """,
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r'marker number to which sensor is attached to'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(type=TOutputVariableType, destination=DestComp+DestParam,
            pythonName='outputVariableType',
            defaultValue='OutputVariableType::_None',
            description=r'OutputVariableType for sensor; output variables are only possible according to markertype, see general description of SensorMarker'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemFunctionDef('GetMarkerNumber',
            implementation='return parameters.markerNumber;',
            description='general access to marker number'),
        ItemFunctionDef('SetMarkerNumber',
            implementation='parameters.markerNumber = markerNumber;'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::Marker;',
            description=r'return sensor type'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return parameters.outputVariableType;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "Marker";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorLoad   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
definitions.append(ItemDefinition(
    className='SensorLoad',
    drawing=r'At the position of the marker of its load, if the marker has a position; a load on a coordinate has none.',
    cParentClass=ParentClassCSensor,
    overallDescription=r"""A sensor attached to a load, which measures the value of the load.""",
    classType=ClassTypeSensor,
    miniExample=r"""    #the value of a load, here of a load with a user function, which the load vector does not show
    node = mbs.AddNode(Node1D(referenceCoordinates=[0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=1))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    def UFload(mbs, t, load):
        return load*np.cos(np.pi*t)
    lCoord = mbs.AddLoad(LoadCoordinate(markerNumber=mCoord, load=2, loadUserFunction=UFload))
    sLoad = mbs.AddSensor(SensorLoad(loadNumber=lCoord, storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveDynamic()

    #the load at t=1: 2*cos(pi)
    exu.sys['testResult'] = mbs.GetSensorValues(sLoad) #-2
    """,
    miniExamplePerformanceTest={'numberOfSteps': 989710},
    examples=['TestModels/connectors/springDamperUserFunctionTest.py', 'TestModels/graphics/plotSensorTest.py'],
    detailedDescription=r"""    #### Attached to

    The load `loadNumber`.

    #### Measures

    The value of the load at the current time: the vector or the scalar, as the load item computes it -
    from `loadVector` or `load`, or from its user function - and in the frame it is given in, which is
    the body frame for a load with `bodyFixed = True`. The load factor of a static computation is not
    included. There is no `outputVariableType`.
    """,
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TIndex(ItemLoad), destination=DestComp+DestParam,
            pythonName='loadNumber',
            defaultValue=DVInvalidIndex,
            description=r'load number to which sensor is attached to'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemFunctionDef('GetLoadNumber',
            implementation='return parameters.loadNumber;'),
        ItemFunctionDef('SetLoadNumber',
            implementation='parameters.loadNumber = loadNumber;'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::Load;',
            description=r'return sensor type'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return OutputVariableType::_None;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "Load";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown; the sensor is drawn at the position of the marker of its load, if the marker has a position'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   SensorUserFunction   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def SensorUserFunction_sensorUserFunction(mbs: MainSystem, t: Real, numbers: Array,
                                          factors: Vector, configuration: ConfigurationType) -> Vector:
    r"""A user function, which computes a sensor output from other sensor outputs, from items of the system, or from generic time dependent functions.

    The configuration in general will be the exudyn.ConfigurationType.Current, but others could be used as well except for SensorMarker.

    The user function arguments are as follows:

    Args:
        mbs: provides MainSystem mbs to which object belongs
        t: current time in mbs
        numbers: $\in \Ncal^n$ list of the sensor numbers, or of the item numbers if itemNumbers is given
        factors: $\in \Rcal^n$ list of factors that can be freely used for the user function
        configuration: usually the exudyn.ConfigurationType.Current, but could also be different in user defined functions.
    Returns:
        $\in \Rcal^{n_r}$ returns list or numpy array of sensor output values; size $n_r$ is implicitly defined by the returned list and may not be changed during simulation.
    """

definitions.append(ItemDefinition(
    className='SensorUserFunction',
    drawing=r'The item draws nothing.',
    cParentClass=ParentClassCSensor,
    overallDescription=r'A sensor defined by a user function. The sensor is intended to collect sensor values of a list of given sensors, or values of a list of items, and recombine them into a new value for output or control purposes. It is also possible to use this sensor without any dependence on other sensors in order to generate output for, e.g., any quantities in mbs or solvers.',
    classType=ClassTypeSensor,
    miniExample=r"""    #a value computed from other sensors: the distance between two mass points
    nA = mbs.AddNode(NodePoint(referenceCoordinates=[0,0,0], initialVelocities=[-1,0,0]))
    nB = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0], initialVelocities=[0,1,0]))
    mbs.AddObject(ObjectMassPoint(nodeNumber=nA, mass=1))
    mbs.AddObject(ObjectMassPoint(nodeNumber=nB, mass=1))
    sA = mbs.AddSensor(SensorNode(nodeNumber=nA, outputVariableType=exu.OutputVariableType.Position, writeToFile=False))
    sB = mbs.AddSensor(SensorNode(nodeNumber=nB, outputVariableType=exu.OutputVariableType.Position, writeToFile=False))
    def UFdistance(mbs, t, sensorNumbers, factors, configuration):
        pA = mbs.GetSensorValues(sensorNumbers[0], configuration)
        pB = mbs.GetSensorValues(sensorNumbers[1], configuration)
        return [np.linalg.norm(np.array(pB) - np.array(pA))]
    sDistance = mbs.AddSensor(SensorUserFunction(sensorNumbers=[sA, sB], sensorUserFunction=UFdistance,
                                                 storeInternal=True, writeToFile=False))

    mbs.Assemble()
    mbs.SolveDynamic()

    #at t=1: pA = [-1,0,0], pB = [1,1,0]
    exu.sys['testResult'] = mbs.GetSensorValues(sDistance) #sqrt(5), a scalar for one value
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1443940},
    examples=['TestModels/system/sensorUserFunctionTest.py'],
    detailedDescription=r"""    The sensor collects data via a user function, which completely describes the output itself.
    The user function gets the `sensorNumbers`, or the `itemNumbers` if those are given - at most one of the two
    lists may be non-empty. The item numbers are plain integers of any kind of item - objects, nodes, markers, loads -
    which the user function reads through mbs, e.g. `mbs.GetObjectOutputBody(numbers[i], ...)`; which kind they are is
    the user's to know.
    Note that the sensorNumbers and factors need to be consistent. 
    The return value of the user function is a list of `float` numbers which cast to a `std::vector` in pybind.
    This list can have arbitrary dimension, but should be kept constant during simulation.

""",
    mainParentClass=MainParentClassMainSensor,
    visuParentClass=VisuParentClassVisualizationSensor,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"sensor's unique name"),
        ItemParameter(type=TArrayIndex(ItemSensor), destination=DestComp+DestParam,
            pythonName='sensorNumbers',
            defaultValue='ArrayIndex()',
            description=r"""$\mathbf{n}_s = [s_0,\,\ldots,\,s_n]\tp$optional list of $n$ sensor numbers for use in user function"""),
        ItemParameter(type=TArrayIndex, destination=DestComp+DestParam,
            pythonName='itemNumbers',
            defaultValue='ArrayIndex()',
            description=r"""$\mathbf{n}_i = [i_0,\,\ldots,\,i_n]\tp$optional list of $n$ item numbers (objects, nodes, markers, loads) for use in the user function, which gets them instead of sensorNumbers; sensorNumbers must then be empty"""),
        ItemParameter(type=TVector, destination=DestComp+DestParam,
            pythonName='factors',
            defaultValue='Vector()',
            description=r"""$\mathbf{f}_s = [f_0,\,\ldots,\,f_m]\tp$optional list of $m$ factors which can be used, e.g., for weighting sensor values"""),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='writeToFile',
            defaultValue=True,
            description=r"True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''"),
        ItemParameter(type=TString, destination=DestComp+DestParam,
            pythonName='fileName',
            defaultValue=NoDefaultValue,
            description=r'directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist'),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='sensorUserFunction',
            defaultValue=0,
            description=r'A Python function which defines the time-dependent user function, which usually evaluates one or several sensors and computes a new sensor value, see example',
            userFunction=SensorUserFunction_sensorUserFunction,
            userFunctionExample=r'''
import exudyn as exu
from exudyn.itemInterface import *
from math import pi, atan2
SC = exu.SystemContainer()
mbs = SC.AddSystem()
node = mbs.AddNode(NodePoint(referenceCoordinates = [1,1,0], 
                             initialCoordinates=[0,0,0],
                             initialVelocities=[0,-1,0]))
mbs.AddObject(MassPoint(nodeNumber = node, mass=1))

sNode = mbs.AddSensor(SensorNode(nodeNumber=node, fileName='solution/sensorTest.txt',
                      outputVariableType=exu.OutputVariableType.Position))

#user function for sensor, convert position into angle:
def UFsensor(mbs, t, sensorNumbers, factors, configuration):
    val = mbs.GetSensorValues(sensorNumbers[0]) #x,y,z
    phi = atan2(val[1],val[0]) #compute angle from x,y: atan2(y,x)
    return [factors[0]*phi] #return angle in degree

sUser = mbs.AddSensor(SensorUserFunction(sensorNumbers=[sNode], factors=[180/pi], 
                                 fileName='solution/sensorTest2.txt',
                                 sensorUserFunction=UFsensor))

#assemble and solve system for default parameters
mbs.Assemble()
mbs.SolveDynamic()

if False:
    from exudyn.plot import PlotSensor
    PlotSensor(mbs, [sNode, sNode, sUser], [0, 1, 0])
'''),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='storeInternal',
            defaultValue=False,
            description=r'true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available'),
        ItemParameter(type=TStringList, destination=DestComp+DestParam,
            pythonName='componentNames',
            defaultValue='StringList()',
            description=r"names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation"),
        ItemFunctionDef('GetSensorNumber',
            implementation='return parameters.sensorNumbers[localIndex];'),
        ItemFunctionDef('GetNumberOfSensors',
            implementation='return parameters.sensorNumbers.NumberOfItems();'),
        ItemFunctionDef('SetSensorNumber',
            implementation='parameters.sensorNumbers[localIndex] = sensorNumber;'),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemFunction(type=TSensorType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return SensorType::UserFunction;',
            description=r'return sensor type'),
        ItemFunctionDef('GetWriteToFileFlag',
            implementation='return parameters.writeToFile;'),
        ItemFunctionDef('GetStoreInternalFlag',
            implementation='return parameters.storeInternal;'),
        ItemFunctionDef('GetComponentNames',
            implementation='return parameters.componentNames;'),
        ItemFunctionDef('GetFileName',
            implementation='return parameters.fileName;'),
        ItemFunctionDef('GetOutputVariableType',
            implementation='return OutputVariableType::_None;'),
        ItemFunctionDef('GetSensorValues'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "UserFunction";',
            description=r"Get type name of sensor (without keyword 'Sensor'...!)"),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst, isVirtual=False,
            pythonName='EvaluateUserFunction',
            args='Vector& sensorValues, const MainSystemBase& mainSystem, Real t, ConfigurationType configuration',
            description=r'call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places'),
        ItemFunctionDef('UpdateGraphics',
            implementation=';'),
        ],
    ))
