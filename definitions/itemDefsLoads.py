#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Load item definitions
#
# Details:  The input of the generators for load items.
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
# Contents: LoadForceVector, LoadTorqueVector, LoadMassProportional, LoadCoordinate, LoadDistributed, LoadSurfacePressure
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from definitionTypes import *
from outputVariableTypes import *
from outputVariableDescriptions import *

definitions = []
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LoadForceVector   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def LoadForceVector_loadVectorUserFunction(mbs: MainSystem, t: Real, loadVector: Vector3D) -> Vector3D:
    r"""A user function, which computes the force vector depending on time and object parameters, which is hereafter applied to object or node.

    Args:
        mbs: provides MainSystem mbs to which load belongs
        t: current time in mbs
        loadVector: $\fv$ copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time
    Returns:
        computed force vector
    """

definitions.append(ItemDefinition(
    className='LoadForceVector',
    image='itemImages/LoadForceVector.png', #the representative image of the page (#2830)
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    cParentClass=ParentClassCLoad,
    overallDescription=r'Load with (3D) force vector; attached to position-based marker.',
    classType=ClassTypeLoad,
    miniExample=r"""    #a body-fixed force on a planar rigid body turned by 90 degrees: the local x-direction is global y
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5,0.2,0.5*np.pi]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=2, inertia=0.1))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    mbs.AddLoad(LoadForceVector(markerNumber=mBody, loadVector=[1,0,0], bodyFixed=True))

    mbs.Assemble()
    mbs.SolveDynamic()

    #y = F/(2m)*t^2 at t=1; x stays 0
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[1] #0.25
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1201600},
    createFunctions=['CreateForce'],
    examples=['Examples/notebooks/tutorialSpringDamperCreate.py', 'Examples/notebooks/tutorialRigidBodyCreate.py', 'Examples/rigidPendulum.py', 'Examples/doublePendulum2D.py', 'Examples/pendulum2Dconstraint.py'],
    detailedDescription=r"""    #### Load and its frame

    The force $\fv$ = `loadVector`, or the return value of `loadVectorUserFunction`, acts at the point
    of the marker. With `bodyFixed = False` it is given in the global frame, $\LU{0}{\fv} = \fv$. With
    `bodyFixed = True` it is given in the frame of the marker and turns with it - a follower force -
    which needs a marker that provides an orientation (`MarkerBodyRigid`, `MarkerNodeRigid`); it is
    transformed into the global frame with the rotation matrix of the marker,

    $$
    \LU{0}{\fv} = \LU{0m}{\Rot}\, \LU{m}{\fv} .
    $$

    #### Generalized forces

    The global force enters the equations of the body or node through the position Jacobian of the
    marker, $\LU{0}{\Jm_{pos}} = \partial \LU{0}{\pv}_m / \partial \qv$,

    $$
    \Qm = \LU{0}{\Jm_{pos}}\tp\, \LU{0}{\fv} ,
    $$

    multiplied by the load factor of a static computation unless a user function gives the load, see
    the page of the loads.
    """,
    mainParentClass=MainParentClassMainLoad,
    pythonShortName='Force',
    visuParentClass=VisuParentClassVisualizationLoad,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"load's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r"marker's number to which load is applied"),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='loadVector',
            defaultValue=DVZeroVector3D,
            description=r"""$\fv$vector-valued load [SI:N]; in case of a user function, this vector is ignored"""),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='bodyFixed',
            defaultValue=False,
            description=r'if bodyFixed is true, the load is defined in body-fixed (local) coordinates, leading to a follower force; if false: global coordinates are used'),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='loadVectorUserFunction',
            defaultValue=0,
            description=r"""$\mathrm{UF} \in \Rcal^3$A Python function which defines the time-dependent load and replaces loadVector; see description below; NOTE that in static computations, the loadFactor is always 1 for forces computed by user functions (this means for the static computation, that a user function returning [t*5,t*1,0] corresponds to loadVector=[5,1,0] without a user function); the render window draws the load with the value of the user function if visualizationSettings.loads.drawWithUserFunction is True and the user function is symbolic, or a Python function with visualizationSettings.general.useMultiThreadedRendering = False - the render thread cannot call Python -, otherwise with loadVector; a sensor (SensorLoad) returns the force of the user function in any case""",
            userFunction=LoadForceVector_loadVectorUserFunction,
            userFunctionExample=r'''
from math import sin, cos, pi
def UFforce(mbs, t, loadVector): 
    return [loadVector[0]*sin(t*10*2*pi),0,0]
'''),
        ItemFunctionDef('GetMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('SetMarkerNumber',
            implementation='parameters.markerNumber = markerNumberInit;'),
        ItemRequestedTypes('Marker', ['Position']),
        ItemFunction(type=TLoadType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return (LoadType)((Index)LoadType::Force);',
            description=r'return force type'),
        ItemFunctionDef('IsVector',
            implementation='return true;'),
        ItemFunctionDef('GetLoadVector'),
        ItemFunctionDef('IsBodyFixed',
            implementation='return parameters.bodyFixed;'),
        ItemFunctionDef('HasUserFunction',
            implementation='return parameters.loadVectorUserFunction != 0;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "ForceVector";',
            description=r"Get type name of load (without keyword 'Load'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LoadTorqueVector   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def LoadTorqueVector_loadVectorUserFunction(mbs: MainSystem, t: Real, loadVector: Vector3D) -> Vector3D:
    r"""A user function, which computes the torque vector depending on time and object parameters, which is hereafter applied to object or node.

    Args:
        mbs: provides MainSystem mbs to which load belongs
        t: current time in mbs
        loadVector: $\ttau$ copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time
    Returns:
        computed torque vector
    """

definitions.append(ItemDefinition(
    className='LoadTorqueVector',
    drawing=r'A double arrow.',
    image='itemImages/LoadTorqueVector.png', #the representative image of the page (#2830)
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    cParentClass=ParentClassCLoad,
    overallDescription=r'Load with (3D) torque vector; attached to rigidbody-based marker.',
    classType=ClassTypeLoad,
    miniExample=r"""    #a torque about z spins a rigid body up
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4,0.2,0.1])
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0.5,0.2,0.1]+eulerParameters0))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(),
                                         inertia=inertia.GetInertia6D()))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mBody, loadVector=[0,0,1]))

    mbs.Assemble()
    mbs.SolveDynamic()

    #angular velocity = M/J_zz*t at t=1
    Jzz = inertia.GetInertia6D()[2]
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.AngularVelocity)[2]*Jzz #1, to the accuracy of the time integration
    """,
    miniExamplePerformanceTest={'numberOfSteps': 577350},
    createFunctions=['CreateTorque'],
    examples=['Examples/notebooks/tutorialRigidBodyCreate.py', 'Examples/SliderCrank.py', 'Examples/rigidBodyIMUtest.py'],
    detailedDescription=r"""    #### Load and its frame

    The torque $\ttau$ = `loadVector`, or the return value of `loadVectorUserFunction`, acts on the body
    or node of the marker, which must provide an orientation (`MarkerBodyRigid`, `MarkerNodeRigid`).
    With `bodyFixed = False` it is given in the global frame, $\LU{0}{\ttau} = \ttau$; with
    `bodyFixed = True` in the frame of the marker, turning with it, and transformed into the global frame
    with the rotation matrix of the marker,

    $$
    \LU{0}{\ttau} = \LU{0m}{\Rot}\, \LU{m}{\ttau} .
    $$

    #### Generalized forces

    The global torque enters the equations through the rotation Jacobian of the marker, the derivative
    of the global angular velocity with respect to the velocity coordinates,
    $\LU{0}{\Jm_{rot}} = \partial \LU{0}{\tomega}_m / \partial \dot\qv$,

    $$
    \Qm = \LU{0}{\Jm_{rot}}\tp\, \LU{0}{\ttau} .
    $$

    For a rigid body node, $\LU{0}{\Jm_{rot}}$ contains the velocity transformation $\LU{0}{\Gm}$ of its
    rotation parameters, which is how a torque reaches Euler parameters or angles, see the page of the
    node. The load factor applies as for a force.
    """,
    mainParentClass=MainParentClassMainLoad,
    pythonShortName='Torque',
    visuParentClass=VisuParentClassVisualizationLoad,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"load's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r"marker's number to which load is applied"),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='loadVector',
            defaultValue=DVZeroVector3D,
            description=r"""$\ttau$vector-valued load [SI:N]; in case of a user function, this vector is ignored"""),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='bodyFixed',
            defaultValue=False,
            description=r'if bodyFixed is true, the load is defined in body-fixed (local) coordinates, leading to a follower torque; if false: global coordinates are used'),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='loadVectorUserFunction',
            defaultValue=0,
            description=r"""$\mathrm{UF} \in \Rcal^3$A Python function which defines the time-dependent load and replaces loadVector; see description below; see also notes on loadFactor and drawing in LoadForceVector! Example for Python function: def f(mbs, t, loadVector): return [loadVector[0]*np.sin(t*10*2*3.1415),0,0]""",
            userFunction=LoadTorqueVector_loadVectorUserFunction,
            userFunctionExample=r'''
from math import sin, cos, pi
def UFforce(mbs, t, loadVector): 
    return [loadVector[0]*sin(t*10*2*pi),0,0]
'''),
        ItemFunctionDef('GetMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('SetMarkerNumber',
            implementation='parameters.markerNumber = markerNumberInit;'),
        ItemRequestedTypes('Marker', ['Orientation']),
        ItemFunction(type=TLoadType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return (LoadType)((Index)LoadType::Torque);',
            description=r'return load type'),
        ItemFunctionDef('IsVector',
            implementation='return true;'),
        ItemFunctionDef('GetLoadVector'),
        ItemFunctionDef('IsBodyFixed',
            implementation='return parameters.bodyFixed;'),
        ItemFunctionDef('HasUserFunction',
            implementation='return parameters.loadVectorUserFunction != 0;'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "TorqueVector";',
            description=r"Get type name of load (without keyword 'Load'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LoadMassProportional   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def LoadMassProportional_loadVectorUserFunction(mbs: MainSystem, t: Real,
                                                loadVector: Vector3D) -> Vector3D:
    r"""A user function, which computes the mass proporitional load vector depending on time and object parameters, which is hereafter applied to object or node.

    Example of user function: functionality same as in `LoadForceVector`

    Args:
        mbs: provides MainSystem mbs to which load belongs
        t: current time in mbs
        loadVector: $\bv$ copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time
    Returns:
        computed load vector
    """

definitions.append(ItemDefinition(
    className='LoadMassProportional',
    image='itemImages/LoadMassProportional.png', #the representative image of the page (#2830)
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    cParentClass=ParentClassCLoad,
    overallDescription=r'Load attached to MarkerBodyMass marker, applying a 3D vector load (e.g. the vector [0,-g,0] is used to apply gravitational loading of size g in negative y-direction).',
    classType=ClassTypeLoad,
    createFunctions=['CreateMassPoint', 'CreateRigidBody'],
    examples=['Examples/basicTutorial2024.py', 'Examples/notebooks/tutorialSpringDamperCreate.py', 'Examples/notebooks/tutorialRigidBody.py', 'Examples/notebooks/tutorialRigidBodyCreate.py'],
    detailedDescription=r"""    #### Load and its frame

    The load $\bv$ = `loadVector`, or the return value of `loadVectorUserFunction`, is a force **per
    mass** - an acceleration, $[0,\,-g,\,0]$ for gravity along $-y$ - given in the global frame. It acts
    on every part of the body in proportion to its density $\rho$, and is not a point force at the
    center of mass: on a flexible body it is the distributed body load.

    #### Generalized forces

    `MarkerBodyMass` provides the mass-weighted integral of the position Jacobian of the body, and the
    generalized forces are

    $$
    \Qm = \left(\int_V \rho\, \LU{0}{\Jm_{pos}} \, dV\right)\tp \LU{0}{\bv} .
    $$

    For a rigid body this is the force $m\,\LU{0}{\bv}$ at the center of mass. The load factor applies
    as for a force.
    """,
    mainParentClass=MainParentClassMainLoad,
    miniExample=r"""    node = mbs.AddNode(NodePoint(referenceCoordinates = [1,0,0]))
    body = mbs.AddObject(MassPoint(nodeNumber = node, mass=2))
    mMass = mbs.AddMarker(MarkerBodyMass(bodyNumber=body))
    mbs.AddLoad(LoadMassProportional(markerNumber=mMass, loadVector=[0,0,-9.81]))

    #assemble and solve system for default parameters
    mbs.Assemble()
    mbs.SolveDynamic()

    #check result
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Position)[2]
    #final z-coordinate of position shall be -g/2 due to constant acceleration with g=-9.81
    #result independent of mass
""",
    miniExamplePerformanceTest={'numberOfSteps': 1603210},
    pythonShortName='Gravity',
    visuParentClass=VisuParentClassVisualizationLoad,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"load's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r"marker's number to which load is applied"),
        ItemParameter(type=TVectorND(3), destination=DestComp+DestParam,
            pythonName='loadVector',
            defaultValue=DVZeroVector3D,
            description=r"""$\bv$vector-valued load [SI:N/kg = m/s$^2$]; typically, this will be the gravity vector in global coordinates; in case of a user function, this v is ignored"""),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='loadVectorUserFunction',
            defaultValue=0,
            description=r"""$\mathrm{UF} \in \Rcal^3$A Python function which defines the time-dependent load; see description below; see also notes on loadFactor and drawing in LoadForceVector!""",
            userFunction=LoadMassProportional_loadVectorUserFunction),
        ItemFunctionDef('GetMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('SetMarkerNumber',
            implementation='parameters.markerNumber = markerNumberInit;'),
        ItemRequestedTypes('Marker', ['BodyMass']),
        ItemFunction(type=TLoadType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return (LoadType)((Index)LoadType::ForcePerMass);',
            description=r'return load type'),
        ItemFunctionDef('IsVector',
            implementation='return true;'),
        ItemFunctionDef('HasUserFunction',
            implementation='return parameters.loadVectorUserFunction != 0;'),
        ItemFunctionDef('GetLoadVector'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "MassProportional";',
            description=r"Get type name of load (without keyword 'Load'...!); could also be realized via a string -> type conversion?"),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LoadCoordinate   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def LoadCoordinate_loadUserFunction(mbs: MainSystem, t: Real, load: Real) -> Real:
    r"""A user function, which computes the scalar load depending on time and the object's `load` parameter.

    Args:
        mbs: provides MainSystem mbs to which load belongs
        t: current time in mbs
        load: $\bv$ copied from object; WARNING: this parameter does not work in combination with static computation, as it is changed by the solver over step time
    Returns:
        computed load
    """

definitions.append(ItemDefinition(
    className='LoadCoordinate',
    drawing=r'The item draws nothing.',
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    cParentClass=ParentClassCLoad,
    overallDescription=r'Load with scalar value, which is attached to a coordinate-based marker; the load can be used e.g. to apply a force to a single axis of a body, a nodal coordinate of a finite element  or a torque to the rotatory DOF of a rigid body.',
    classType=ClassTypeLoad,
    miniExample=r"""    #a load on one coordinate, growing in time through its user function
    node = mbs.AddNode(Node1D(referenceCoordinates=[0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=1))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    def UFload(mbs, t, load):
        return load*t
    mbs.AddLoad(LoadCoordinate(markerNumber=mCoord, load=1, loadUserFunction=UFload))

    mbs.Assemble()
    mbs.SolveDynamic()

    #q = t^3/6 at t=1
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates) #0.1667
    """,
    miniExamplePerformanceTest={'numberOfSteps': 1285720},
    examples=['Examples/notebooks/tutorialSpringDamper.py', 'Examples/coordinateSpringDamper.py', 'Examples/plotSensorExamples.py', 'Examples/slidercrankWithMassSpring.py', 'TestModels/connectors/CoordinateSpringDamperTest.py'],
    detailedDescription=r"""    #### Load and its frame

    The scalar $f$ = `load`, or the return value of `loadUserFunction`, acts on one coordinate: the one
    the coordinate marker selects, e.g. `MarkerNodeCoordinate`. It has no frame of its own: it is a
    generalized force in the direction of the coordinate, which is a force for a displacement coordinate
    and a torque-like quantity for a rotation parameter - for Euler parameters or a slope, not a torque
    in the physical sense, so take care what the coordinate means.

    #### Generalized forces

    $$
    Q_i = f
    $$

    for the marked coordinate $i$, and zero for all others. The load factor applies as for a force.
    """,
    mainParentClass=MainParentClassMainLoad,
    visuParentClass=VisuParentClassVisualizationLoad,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"load's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r"marker's number to which load is applied"),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='load',
            defaultValue=0.,
            description=r'$f$scalar load [SI:N]; in case of a user function, this value is ignored'),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='loadUserFunction',
            defaultValue=0,
            description=r"""$\mathrm{UF} \in \Rcal$A Python function which defines the time-dependent load and replaces the load; see description below; see also notes on loadFactor and drawing in LoadForceVector!""",
            userFunction=LoadCoordinate_loadUserFunction,
            userFunctionExample=r'''
from math import sin, cos, pi
#this example uses the object's stored parameter load to compute a time-dependent load
def UFload(mbs, t, load): 
    return load*sin(10*(2*pi)*t)

n0=mbs.AddNode(Point())
nodeMarker = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n0,coordinate=0))
mbs.AddLoad(LoadCoordinate(markerNumber = markerCoordinate,
                           load = 10,
                           loadUserFunction = UFload))
'''),
        ItemFunctionDef('GetMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('SetMarkerNumber',
            implementation='parameters.markerNumber = markerNumberInit;'),
        ItemRequestedTypes('Marker', ['Coordinate']),
        ItemFunction(type=TLoadType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return (LoadType)((Index)LoadType::Coordinate);',
            description=r'return load type'),
        ItemFunctionDef('IsVector',
            implementation='return false;'),
        ItemFunctionDef('HasUserFunction',
            implementation='return parameters.loadUserFunction != 0;'),
        ItemFunctionDef('GetLoadValue'),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "Coordinate";',
            description=r"Get type name of load (without keyword 'Load'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('UpdateGraphics',
            implementation=';'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LoadDistributed   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def LoadDistributed_loadUserFunction(mbs: MainSystem, t: Real, loadNumber: Index, position: Vector3D,
                                     referencePosition: Vector3D, velocity: Vector3D, density: Real,
                                     parameters: Vector) -> Vector3D:
    r"""A user function, which computes the force density of the field at one point; the body calls it at each of its integration points, a position marker once.

    The field of a user function is not scaled by the load factor of a static computation.

    Args:
        mbs: provides MainSystem mbs to which load belongs
        t: current time in mbs
        loadNumber: integer number of the load in mbs
        position: $\LU{0}{\pv}$, the current global position of the point
        referencePosition: $\LU{0}{\pv}_0$, the global position of the point in the reference configuration
        velocity: $\LU{0}{\vv}$, the global velocity of the point
        density: $\rho$, the density of the material at the point, or `pointWeight` for a position marker
        parameters: $\in \Rcal^{n_p}$ the parameters of the load
    Returns:
        $\LU{0}{\bv} \in \Rcal^3$, the force per reference volume - for a position marker the force -, or with densityWeighted the acceleration, which is multiplied by the density
    """

definitions.append(ItemDefinition(
    className='LoadDistributed',
    drawing=r'An arrow of fixed size: at the marker in the direction of the acceleration for Acceleration, at the point $\LU{0}{\pv}_A$ along the axis of rotation for Centrifugal and FrameMotion - along the acceleration of the point if the frame does not rotate -; for UserFunction nothing.',
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    cParentClass=ParentClassCLoad,
    overallDescription=r'Load of a field of force density that depends on the position, the velocity and the density of a point - a centrifugal field, the inertia forces of a moving frame, a field in space given by a user function -, integrated by a body over its volume (MarkerBodyMass) or applied at the point of a position marker.',
    classType=ClassTypeLoad,
    miniExample=r"""    #a mass point held by a spring in the centrifugal field of a rotation about the z axis
    node = mbs.AddNode(NodePoint(referenceCoordinates=[1,0,0]))
    mbs.AddObject(MassPoint(nodeNumber=node, mass=2))
    mNode = mbs.AddMarker(MarkerNodePosition(nodeNumber=node))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[1,0,0]))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], stiffness=[100,100,100]))
    #the field at the node, with the weight 2 of the point: the parameters are the point on the axis and omega
    mbs.AddLoad(LoadDistributed(markerNumber=mNode, distributedLoadType=exu.DistributedLoadType.Centrifugal,
                                parameters=[0,0,0, 0,0,3], pointWeight=2))

    mbs.Assemble()
    mbs.SolveStatic()

    #k u = m omega^2 (1 + u): u = 18/82
    exu.sys['testResult'] = mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[0] #0.21951219512195122
    """,
    examples=['TestModels/connectors/loadDistributedTest.py', 'TestModels/solids/solidFEMFrameMotionTest.py'],
    detailedDescription=r"""    #### Load and its frame

    The load is a field of force density $\LU{0}{\bv}$ in the global frame, a function of the current position
    $\LU{0}{\pv}$, the reference position $\LU{0}{\pv}_0$ and the velocity $\LU{0}{\vv}$ of a material point and of
    its density $\rho$. `distributedLoadType` selects the field, `parameters` holds its constants:

    | distributedLoadType | parameters | force density $\LU{0}{\bv}$ |
    |---|---|---|
    | `Acceleration` | $[a_x,\, a_y,\, a_z]$ | $\rho\, \LU{0}{\av}$ |
    | `Centrifugal` | $[\LU{0}{\pv}_A,\, \LU{0}{\tomega}]$, 6 values | $-\rho\, \LU{0}{\tomega} \times \left(\LU{0}{\tomega} \times (\LU{0}{\pv} - \LU{0}{\pv}_A)\right)$ |
    | `UserFunction` | any, passed to `loadUserFunction` | $\mathrm{UF}$, or $\rho\, \mathrm{UF}$ with `densityWeighted` |
    | `FrameMotion` | $[\pv_A,\, \tomega,\, \talpha,\, \av_A]$, 12 values | $-\rho \left(\av_A + \talpha \times \pv_r + \tomega \times (\tomega \times \pv_r) + 2\, \tomega \times \vv \right)$, $\pv_r = \pv - \pv_A$ |

    $\LU{0}{\pv}_A$ is a point on the axis of rotation and $\LU{0}{\tomega}$ the angular velocity vector. The
    centrifugal field acts at the current position and thus softens the structure (spin softening); the Euler
    and the Coriolis forces of a rotating frame are not part of it.

    #### Body in a moving frame

    `FrameMotion` gives the inertia forces of a body whose coordinates are those of a moving frame, e.g. a rotor,
    a blade or a disk in a frame turning with it. The global frame of the model is then the moving frame, and
    all quantities are given in it: $\pv$ and $\vv$ are the position and the velocity relative to the frame,
    $\pv_A$ is a point fixed in the frame, $\tomega$ and $\talpha$ are the angular velocity and the angular
    acceleration of the frame and $\av_A$ is the acceleration of the point $\pv_A$, all in the coordinates of the
    frame. The field has the four parts of the relative motion: the acceleration of the point, the Euler force
    $-\rho\, \talpha \times \pv_r$, the centrifugal force and the Coriolis force $-2 \rho\, \tomega \times \vv$.
    Gravity enters as $\av_A = -\mathbf{g}$, or by a separate load. The parameters are constants; a frame motion
    that changes in time is set by `mbs.SetLoadParameter` in a `preStepUserFunction`, for an implicit integrator
    with the values at the end of the step, $t + h$.

    The derivatives are analytic,

    $$
    \frac{\partial \bv}{\partial \pv} = -\rho \left(\tilde{\talpha} + \tilde{\tomega}\tilde{\tomega} \right) , \qquad
    \frac{\partial \bv}{\partial \vv} = -2 \rho\, \tilde{\tomega} ,
    $$

    the second is the gyroscopic (Coriolis) matrix. The static solver and `ComputeODE2Eigenvalues` with
    `computeAtStaticEquilibrium=True` include both; the time integrators include the derivative by the velocity
    with `timeIntegration.computeLoadsJacobian = 2`.

    #### Generalized forces

    On a `MarkerBodyMass`, the body integrates the field over its reference volume $V_0$ with its shape
    functions $\mathbf{N}$ and its density,

    $$
    \Qm = \int_{V_0} \mathbf{N}\tp\, \LU{0}{\bv}\left(t, \LU{0}{\pv}, \LU{0}{\pv}_0, \LU{0}{\vv}, \rho\right) dV_0 ,
    $$

    at the points of its mass rule, so that the fields linear in the position are integrated exactly. The bodies
    that integrate a field are `ObjectSolidTetrahedron` and `ObjectSolidFEM`; on another body `Assemble` refuses
    the load. The body computes the derivatives $\partial \Qm / \partial \qv$ and $\partial \Qm / \partial \dot \qv$,
    analytically for the built-in fields and by central differences at each point for a user function, if the
    solver includes the Jacobian of the loads (`computeLoadsJacobian`). The centrifugal field and `FrameMotion`
    depend on the position, and their stiffness is missing in the Newton iteration without that Jacobian: the static solver and the
    implicit time integrators then warn at their start, see [](#sec-solver-convergencewarnings).

    On a marker with a position - `MarkerNodePosition`, `MarkerBodyPosition`, any marker that provides a
    position - the field acts at the point of the marker only, with $\rho$ = `pointWeight`, usually the mass
    lumped at the point:

    $$
    \Qm = \LU{0}{\Jm_{pos}}\tp\, \LU{0}{\bv}\left(t, \LU{0}{\pv}_m, \LU{0}{\pv}_{m,0}, \LU{0}{\vv}_m, \rho\right) .
    $$

    The load factor of a static computation scales $\Qm$, unless a user function gives the field.
    """,
    mainParentClass=MainParentClassMainLoad,
    visuParentClass=VisuParentClassVisualizationLoad,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"load's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r"marker's number to which load is applied: a MarkerBodyMass of a body that integrates the field, or a marker with a position"),
        ItemParameter(type=TDistributedLoadType, destination=DestComp+DestParam,
            pythonName='distributedLoadType',
            defaultValue='DistributedLoadType::Acceleration',
            description=r'the field, see DistributedLoadType: Acceleration, Centrifugal, UserFunction or FrameMotion; the integers 0 to 3 are accepted as well'),
        ItemParameter(type=TNumpyVector, destination=DestComp+DestParam,
            pythonName='parameters',
            defaultValue='Vector()',
            description=r"""$\pv_{par} \in \Rcal^{n_p}$the constants of the field: 3 for Acceleration, 6 for Centrifugal, 12 for FrameMotion, any number for UserFunction, passed to loadUserFunction"""),
        ItemParameter(type=TReal(minimum=0), destination=DestComp+DestParam,
            pythonName='pointWeight',
            defaultValue=1.,
            description=r'[SI:kg] the weight $\rho$ of the point of a position marker, usually the mass lumped there; not used on MarkerBodyMass, where the density of the material is used'),
        ItemParameter(type=TBool, destination=DestComp+DestParam,
            pythonName='densityWeighted',
            defaultValue=False,
            description=r'True: loadUserFunction returns an acceleration, which is multiplied by the density (or pointWeight); False: it returns the force per reference volume (or the force at the point)'),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='loadUserFunction',
            defaultValue=0,
            description=r"""$\mathrm{UF} \in \Rcal^3$A Python function which defines the field for distributedLoadType = UserFunction; see description below""",
            userFunction=LoadDistributed_loadUserFunction,
            userFunctionExample=r'''
#the field of a point mass at the origin, an acceleration GM/r^2 towards it
def UFfield(mbs, t, loadNumber, position, referencePosition, velocity, density, parameters):
    r = np.linalg.norm(position)
    return -parameters[0]/r**3*np.array(position)

mbs.AddLoad(LoadDistributed(markerNumber=mBodyMass, distributedLoadType=exu.DistributedLoadType.UserFunction,
                            parameters=[3.986e14], densityWeighted=True, loadUserFunction=UFfield))
'''),
        ItemFunctionDef('GetMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('SetMarkerNumber',
            implementation='parameters.markerNumber = markerNumberInit;'),
        ItemRequestedTypes('Marker', []),
        ItemFunction(type=TLoadType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return LoadType::Distributed;',
            description=r'return load type'),
        ItemFunctionDef('IsVector',
            implementation='return true;'),
        ItemFunctionDef('HasUserFunction',
            implementation='return parameters.loadUserFunction != 0;'),
        ItemFunctionDef('GetLoadVector'),
        ItemFunction(type=Tvoid, destination=DestComp, cFlags=CFConst,
            pythonName='EvaluateField',
            args='const MainSystemBase& mbs, Real t, Index loadNumber, const Vector3D& x, const Vector3D& x0, const Vector3D& v, Real density, Vector3D& b, Matrix3D* b_x, Matrix3D* b_v',
            description=r'the force density b of the field at a point and, if b_x and b_v are not nullptr, its derivatives by the position and the velocity (#3600)', isVirtual=False),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "Distributed";',
            description=r"Get type name of load (without keyword 'Load'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++   LoadSurfacePressure   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def LoadSurfacePressure_loadUserFunction(mbs: MainSystem, t: Real, loadNumber: Index, pressure: Real) -> Real:
    r"""A user function, which computes the pressure depending on time and the parameter `pressure` of the load.

    The pressure of a user function is not scaled by the load factor of a static computation.

    Args:
        mbs: provides MainSystem mbs to which load belongs
        t: current time in mbs
        loadNumber: integer number of the load in mbs
        pressure: $p$ copied from the load
    Returns:
        the pressure $p$, positive pushing into the body
    """

definitions.append(ItemDefinition(
    className='LoadSurfacePressure',
    drawing=r'An arrow of the size `loads.defaultSize` at the center of each face, in the direction of the force of a positive pressure, against the outward normal of the face; the faces are drawn with the displacements scaled by `bodies.deformationScaleFactor`.',
    drawingSettings=['bodies.deformationScaleFactor'],
    addIncludesC=r"""class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h
""",
    cParentClass=ParentClassCLoad,
    overallDescription=r'Load of a pressure on the faces of a surface marker, MarkerSuperElementSurface on ObjectSolidFEM or ObjectGenericODE2, or MarkerNodesSurface on point nodes such as those of ObjectSolidTetrahedron and ObjectSolidElement: on the faces of the reference configuration, a constant load, or on the current faces, a follower load with its stiffness.',
    classType=ClassTypeLoad,
    miniExample=r"""    #a cube of tetrahedra on symmetry conditions under a pressure on its top face z = 1: a uniaxial stress -p
    from exudyn.FEM import FEMmodel
    from exudyn.FEM.nonlinear import CreateSolidFEM
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1])
    [body, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1000, poissonsRatio=0.3)),
                                   linearKinematics=True)
    top = fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])))
    mTop = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=body, faces=top))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=mTop, pressure=2))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    for k in range(3): #the planes x = 0, y = 0 and z = 0 fixed in their normal direction
        for i in fem.GetNodesInPlane([0, 0, 0], np.eye(3)[k]):
            mNode = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mNode]))

    mbs.Assemble()
    mbs.SolveStatic()

    #the top face moves by -p/E
    exu.sys['testResult'] = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([1, 1, 1])], exu.OutputVariableType.Displacement)[2] #-0.002
    """,
    miniExamplePerformanceTest={'skip': True},
    examples=['TestModels/solids/solidFEMPressureTest.py', 'TestModels/solids/solidPressureTest.py', 'TestModels/solids/loadSurfacePressureTest.py',
              'TestModels/ffrf/loadSurfacePressureFFRFTest.py'],
    detailedDescription=r"""    #### Load and its faces

    The pressure $p$ = `pressure`, or the return value of `loadUserFunction`, acts on the faces of the surface marker:
    triangles of 3 or 6 nodes or quadrilaterals of 4 or 8 nodes, the corners counterclockwise seen from outside, so
    that their normal points outward, then the mid nodes of the edges 0-1, 1-2, ... A positive pressure pushes into the body, against
    the outward normal. `pressureMode` selects the faces:

    | pressureMode | faces | Jacobian |
    |---|---|---|
    | `Reference` | the positions of the nodes in the reference configuration | none, the forces are constant |
    | `Follower` | the current positions of the nodes | the follower stiffness, unsymmetric |
    | `BodyFixed` | the faces of the reference configuration turning and moving with the floating frame of the body | the frame part, numerical |

    A body allows the modes intended for it, and `Assemble` refuses the others: `ObjectSolidFEM` and
    `ObjectGenericODE2` take `Reference` and `Follower`, as do the nodes of `MarkerNodesSurface`; `ObjectFFRF` and
    `ObjectFFRFreducedOrder` take `BodyFixed` only - they are bodies of small deformation, so that the change of the
    faces by the deformation is of the order of the neglected terms, and the force is linear in the pressure and turns
    with the body, as the pressure of a fluid on a rotating part. A pressure that differs over the surface is several
    markers, one per region, each with its load.

    #### Generalized forces

    A face with the global positions $\LU{0}{\pv}_k$ of its nodes and the linear (3 nodes) or quadratic (6 nodes)
    shape functions $N_k(\xi, \eta)$ of the triangle, with $\xi$ and $\eta$ along the edges 0-1 and 0-2, is
    $\LU{0}{\rv}(\xi, \eta) = \sum_k N_k\, \LU{0}{\pv}_k$; a quadrilateral has the bilinear (4 nodes) or serendipity
    (8 nodes) shape functions on $-1 \le \xi, \eta \le 1$, $\xi$ from corner 0 to 1, $\eta$ from 0 to 3, and its
    integrals below run over this square. The force on its node $i$ is, for a triangle,

    $$
    \LU{0}{\fv}_i = -p \int_0^1 \int_0^{1 - \eta} N_i \left( \LU{0}{\rv}_{,\xi} \times \LU{0}{\rv}_{,\eta} \right) d\xi\, d\eta ,
    $$

    as $\left| \LU{0}{\rv}_{,\xi} \times \LU{0}{\rv}_{,\eta} \right| d\xi\, d\eta$ is the area element; the integral
    is exact with one point for 3 nodes and with the 6 points of degree 4 for 6 nodes; the quadrilaterals take 2x2
    (4 nodes) and 3x3 Gauss points (8 nodes), exact also for the warped or curved ones. The nodal forces of all faces
    act through the position Jacobians $\LU{0}{\Jm}_i = \partial \LU{0}{\pv}_i / \partial \qv$ of the nodes,

    $$
    \Qm = \sum_i \LU{0}{\Jm}_i\tp\, \LU{0}{\fv}_i ,
    $$

    on the coordinates of the surface, for the mesh nodes of `ObjectSolidFEM` and for `MarkerNodesSurface` the
    coordinates of the nodes. With `BodyFixed`, the faces are those of the reference positions $\LU{b}{\xv}_{k}$ of the
    mesh nodes in the floating frame, $\LU{0}{\pv}_k = \LU{0}{\pv}_\mathrm{f} + \LU{0b}{\Rot}\, \LU{b}{\xv}_{k}$ with the
    position $\LU{0}{\pv}_\mathrm{f}$ and the rotation $\LU{0b}{\Rot}$ of the frame, and $\LU{0}{\Jm}_i$ are the
    Jacobians of the current mesh node positions, which give the forces and torques on the frame and the modal
    forces. The load
    factor of a static computation scales $\Qm$, unless a user function gives the pressure. `GetLoadValues` and
    `SensorLoad` give the pressure $p$.

    #### Jacobian

    With `Follower`, the forces depend on the current positions; their derivatives follow from
    $d(\av \times \bv) = \av \times d\bv - \bv \times d\av$,

    $$
    \frac{\partial \LU{0}{\fv}_i}{\partial \LU{0}{\pv}_j} = -p \int_0^1 \int_0^{1 - \eta} N_i \left(
    N_{j,\eta}\, \LU{0}{\tilde \rv}_{,\xi} - N_{j,\xi}\, \LU{0}{\tilde \rv}_{,\eta} \right) d\xi\, d\eta ,
    $$

    with the skew-symmetric matrix $\tilde \av$ of $\tilde \av\, \bv = \av \times \bv$; the follower stiffness
    $\Km = -\partial \Qm / \partial \qv$ is not symmetric; it is added analytically to the Jacobian of the system.
    With `BodyFixed`, the forces turn with the floating frame and act through the Jacobians $\LU{0}{\Jm}_i$ of the
    mesh nodes, which depend on the rotation of the frame and on the modal coordinates; this frame part is the numerical
    derivative of $\Qm$ by the coordinates of the body. With `Reference` the forces are constant and have no Jacobian.

    Both Jacobians are added only if the solver computes the Jacobian of the loads: `computeLoadsJacobian` of
    `staticSolver` is on by default, `computeLoadsJacobian` of `timeIntegration` is off by default. A dynamic
    simulation with `Follower` or `BodyFixed` needs `timeIntegration.computeLoadsJacobian = 1`; without it the Newton
    iterations converge slowly or diverge as soon as the pressure stiffness is not small against the mass and the
    stiffness of the body, e.g. a pressure close to the elastic stiffness or a slow, nearly static loading.
    The solver warns at its start about such a load, unless `simulationSettings.convergenceWarnings = False`.
    """,
    mainParentClass=MainParentClassMainLoad,
    visuParentClass=VisuParentClassVisualizationLoad,
    members=[
        ItemParameter(type=TString, destination=DestMain, fromParent=True,
            pythonName='name',
            defaultValue=NoDefaultValue,
            description=r"load's unique name"),
        ItemParameter(type=TIndex(ItemMarker), destination=DestComp+DestParam,
            pythonName='markerNumber',
            defaultValue=DVInvalidIndex,
            description=r"marker's number to which load is applied: a surface marker that gives the forces of a pressure, MarkerSuperElementSurface or MarkerNodesSurface"),
        ItemParameter(type=TReal, destination=DestComp+DestParam,
            pythonName='pressure',
            defaultValue=0.,
            description=r'$p$the pressure, positive pushing into the body against the outward normals of the faces [SI:Pa]; in case of a user function, this value is passed to it'),
        ItemParameter(type=TPressureMode, destination=DestComp+DestParam,
            pythonName='pressureMode',
            defaultValue='PressureMode::Reference',
            description=r'the faces on which the pressure acts, see PressureMode: Reference (the faces of the reference configuration), Follower (the current faces) or BodyFixed (the reference faces turning with the floating frame); the integers 0 to 2 are accepted as well'),
        ItemParameter(destination=DestComp+DestParam,
            pythonName='loadUserFunction',
            defaultValue=0,
            description=r"""$\mathrm{UF} \in \Rcal$A Python function which defines the time-dependent pressure and replaces pressure; see description below""",
            userFunction=LoadSurfacePressure_loadUserFunction,
            userFunctionExample=r'''
#a pressure rising linearly to its value at t = 1
def UFpressure(mbs, t, loadNumber, pressure):
    return pressure*min(t, 1)

mbs.AddLoad(LoadSurfacePressure(markerNumber=mSurface, pressure=1e5, pressureMode=exu.PressureMode.Follower,
                                loadUserFunction=UFpressure))
'''),
        ItemFunctionDef('GetMarkerNumber',
            implementation='return parameters.markerNumber;'),
        ItemFunctionDef('SetMarkerNumber',
            implementation='parameters.markerNumber = markerNumberInit;'),
        ItemRequestedTypes('Marker', ['Surface']),
        ItemFunction(type=TLoadType, destination=DestComp, cFlags=CFConst,
            pythonName='GetType',
            implementation='return LoadType::SurfacePressure;',
            description=r'return load type'),
        ItemFunctionDef('IsVector',
            implementation='return false;'),
        ItemFunctionDef('HasUserFunction',
            implementation='return parameters.loadUserFunction != 0;'),
        ItemFunctionDef('GetLoadValue'),
        ItemFunction(type=TReal, destination=DestComp, cFlags=CFConst,
            pythonName='GetPressure',
            args='const MainSystemBase& mbs, Real t, Index loadNumber',
            description=r'the pressure of the load with the number loadNumber: pressure, or the value of the user function', isVirtual=False),
        ItemFunction(type='const char*', destination=DestMain, cFlags=CFConst,
            pythonName='GetTypeName',
            implementation='return "SurfacePressure";',
            description=r"Get type name of load (without keyword 'Load'...!); could also be realized via a string -> type conversion?"),
        ItemFunctionDef('CheckPreAssembleConsistency'),
        ItemParameter(type=TBool, destination=DestVisu, fromParent=True,
            pythonName='show',
            defaultValue=True,
            description=r'set true, if item is shown in visualization and false if it is not shown'),
        ItemFunctionDef('UpdateGraphics'),
        ],
    ))
