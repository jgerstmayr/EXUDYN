/** ********************************************************************************************
* @brief        AUTO GENERATED FILE - DO NOT EDIT
*
* @details      The enumeration types shared by C++ and Python, and their string functions,
*               generated from definitions/enumTypes.py by tools/generators/enumEmitter.py.
*               Namespaces (Node, Joint, Contact) are reopened by the hand-written headers
*               for their further helper functions.
*
* @author       Gerstmayr Johannes
* @copyright    This file is part of Exudyn. Exudyn is free software: see LICENSE.txt
*
************************************************************************************* */

#ifndef ENUMTYPES__H
#define ENUMTYPES__H

#include <ostream>
#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Main/UserTypes.h"

namespace Node {
    //! node types are used for integrity checks to verify that a node is suitable for an object; bit 11 was LieGroupWithDataCoordinates (never used)
    enum Type {
        _None = 0,                          //!< node has no type
        Ground = 1 << 0,                    //!< ground node
        Position2D = 1 << 1,                //!< 2D position node 
        Orientation2D = 1 << 2,             //!< node with 2D rotation
        Point2DSlope1 = 1 << 3,             //!< 2D node with 1 slope vector
        Position = 1 << 4,                  //!< 3D position node
        Orientation = 1 << 5,               //!< 3D orientation node
        RigidBody = 1 << 6,                 //!< node that can be used for rigid bodies
        RotationEulerParameters = 1 << 7,   //!< node with 3D orientations that are modelled with Euler parameters (unit quaternions)
        RotationRxyz = 1 << 8,              //!< node with 3D orientations that are modelled with Tait-Bryan angles
        RotationRotationVector = 1 << 9,    //!< node with 3D orientations that are modelled with the rotation vector
        LieGroupWithDirectUpdate = 1 << 10, //!< node to be solved with Lie group methods, without data coordinates
        GenericODE2 = 1 << 12,              //!< node with general ODE2 variables
        GenericODE1 = 1 << 13,              //!< node with general ODE1 variables
        GenericAE = 1 << 14,                //!< node with general algebraic variables
        GenericData = 1 << 15,              //!< node with general data variables
        PointSlope1 = 1 << 16,              //!< node with 1 slope vector
        PointSlope12 = 1 << 17,             //!< node with 2 slope vectors in x and y direction
        PointSlope23 = 1 << 18,             //!< node with 2 slope vectors in y and z direction
        UserType0 = 1 << 19,                //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
        UserType1 = 1 << 20,                //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
        UserType2 = 1 << 21,                //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
        UserType3 = 1 << 22                 //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
    };

    //! transform type into string (e.g. for error messages); this is slow and cannot be used during computation!
    inline STDstring GetTypeString(Type var)
    {
        STDstring t; //empty string
        if (var == _None) { t = "_None/Undefined"; }
        if (var & Ground) { t += "Ground"; }
        if (var & Position2D) { t += "Position2D"; }
        if (var & Orientation2D) { t += "Orientation2D"; }
        if (var & Point2DSlope1) { t += "Point2DSlope1"; }
        if (var & Position) { t += "Position"; }
        if (var & Orientation) { t += "Orientation"; }
        if (var & RigidBody) { t += "RigidBody"; }
        if (var & RotationEulerParameters) { t += "RotationEulerParameters"; }
        if (var & RotationRxyz) { t += "RotationRxyz"; }
        if (var & RotationRotationVector) { t += "RotationRotationVector"; }
        if (var & LieGroupWithDirectUpdate) { t += "LieGroupWithDirectUpdate"; }
        if (var & GenericODE2) { t += "GenericODE2"; }
        if (var & GenericODE1) { t += "GenericODE1"; }
        if (var & GenericAE) { t += "GenericAE"; }
        if (var & GenericData) { t += "GenericData"; }
        if (var & PointSlope1) { t += "PointSlope1"; }
        if (var & PointSlope12) { t += "PointSlope12"; }
        if (var & PointSlope23) { t += "PointSlope23"; }
        if (var & UserType0) { t += UserTypes::Name(UserTypes::Node, 0); }
        if (var & UserType1) { t += UserTypes::Name(UserTypes::Node, 1); }
        if (var & UserType2) { t += UserTypes::Name(UserTypes::Node, 2); }
        if (var & UserType3) { t += UserTypes::Name(UserTypes::Node, 3); }
        if (t.length() == 0) { CHECKandTHROWstring("Node::GetTypeString(...) called for invalid type!"); }
        return t;
    }
} //namespace Node

namespace Marker {
    //! markers transfer observable and controllable quantities into object/node coordinates; available types are e.g. Node: 2+4+16, Body: 1+4+16; SuperElementAlternativeRotationMode of AccessFunctionType uses bit 31
    enum Type {
        _None = 0,                             //!< no type is used
        Body = 1 << 0,                         //!< marker is attached to a body (must also be Object)
        Node = 1 << 1,                         //!< marker is attached to a node
        Object = 1 << 2,                       //!< marker is attached to an object
        SuperElement = 1 << 3,                 //!< marker only applicable to super elements; accesses (virtual) nodes of super elements
        KinematicTree = 1 << 4,                //!< marker only applicable to KinematicTree; accesses (virtual) nodes of KinematicTree
        Position = 1 << 5,                     //!< can measure position, apply distance constraint
        Orientation = 1 << 6,                  //!< can measure rotation, apply general rigid body constraint (if Position is set)
        Coordinate = 1 << 7,                   //!< access any coordinate (always available)
        Coordinates = 1 << 8,                  //!< access all coordinates (always available)
        BodyLine = 1 << 9,                     //!< line load (vector load applied to line)
        BodySurface = 1 << 10,                 //!< surface load / connector (e.g. for revolute joint with FE-mesh)
        BodyVolume = 1 << 11,                  //!< volume load, usually gravity
        BodyMass = 1 << 12,                    //!< mass proportional load, usually gravity
        BodySurfaceNormal = 1 << 13,           //!< surface pressure (uses scalar load)
        MultiNodal = 1 << 14,                  //!< multinodal marker uses a weighting matrix to transform node values into the marker value
        ReducedCoordinates = 1 << 15,          //!< marker uses reduced (modal) coordinates of a super element
        ODE1 = 1 << 16,                        //!< marker addresses ODE1 coordinate(s) (standard is ODE2)
        JacobianDerivativeNonZero = 1 << 17,   //!< the derivative of the marker jacobian is non-zero (e.g. for rotations)
        JacobianDerivativeAvailable = 1 << 18, //!< the derivative of the marker jacobian is implemented
        HasPostNewton = 1 << 19,               //!< the PostNewton function has to be called
        Beam2DShape = 1 << 20,                 //!< access to 2D beam shape
        Beam3DShape = 1 << 21,                 //!< access to 3D beam shape
        Curve = 1 << 22,                       //!< a curve with the curve parameter s, evaluated by ComputeCurveData (MarkerRigidCurve)
        Surface = 1 << 23,                     //!< a surface of patches with the parameters (u, v), evaluated by ComputeSurfaceData (MarkerRigidSurface)
        UserType0 = 1 << 24,                   //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
        UserType1 = 1 << 25,                   //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
        UserType2 = 1 << 26,                   //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
        UserType3 = 1 << 27,                   //!< a type for a user item, e.g. a strain of a user element; its name is set with exudyn.special.userTypes.SetName, which also adds it as an alias of this value
        EndOfEnumList = 1 << 28                //!< the (2^i) maximum of the list
    };

    //! transform type into string (e.g. for error messages); this is slow and cannot be used during computation!
    inline STDstring GetTypeString(Type var)
    {
        STDstring t; //empty string
        if (var == _None) { t = "_None/Undefined"; }
        if (var & Body) { t += "Body"; }
        if (var & Node) { t += "Node"; }
        if ((var & Object) && !(var & Body)) { t += "Object"; }
        if (var & SuperElement) { t += "SuperElement"; }
        if (var & KinematicTree) { t += "KinematicTree"; }
        if (var & Position) { t += "Position"; }
        if (var & Orientation) { t += "Orientation"; }
        if (var & Coordinate) { t += "Coordinate"; }
        if (var & Coordinates) { t += "Coordinates"; }
        if (var & BodyLine) { t += "Line"; }
        if (var & BodySurface) { t += "BodySurface"; }
        if (var & BodyVolume) { t += "Volume"; }
        if (var & BodyMass) { t += "Mass"; }
        if (var & BodySurfaceNormal) { t += "SurfaceNormal"; }
        if (var & MultiNodal) { t += "MultiNodal"; }
        if (var & ReducedCoordinates) { t += "ReducedCoordinates"; }
        if (var & ODE1) { t += "ODE1"; }
        if (var & Beam2DShape) { t += "Beam2DShape"; }
        if (var & Beam3DShape) { t += "Beam3DShape"; }
        if (var & Curve) { t += "Curve"; }
        if (var & Surface) { t += "Surface"; }
        if (var & UserType0) { t += UserTypes::Name(UserTypes::Marker, 0); }
        if (var & UserType1) { t += UserTypes::Name(UserTypes::Marker, 1); }
        if (var & UserType2) { t += UserTypes::Name(UserTypes::Marker, 2); }
        if (var & UserType3) { t += UserTypes::Name(UserTypes::Marker, 3); }
        if (t.length() == 0) { CHECKandTHROWstring("Marker::GetTypeString(...) called for invalid type!"); }
        return t;
    }
} //namespace Marker

namespace Joint {
    //! used for KinematicTree
    enum Type {
        _None = 0,      //!< node has no type
        RevoluteX = 1,  //!< revolute joint type with rotation around local X axis
        RevoluteY = 2,  //!< revolute joint type with rotation around local Y axis
        RevoluteZ = 3,  //!< revolute joint type with rotation around local Z axis
        PrismaticX = 4, //!< prismatic joint type with translation along local X axis
        PrismaticY = 5, //!< prismatic joint type with translation along local Y axis
        PrismaticZ = 6  //!< prismatic joint type with translation along local Z axis
    };

    //! transform type into string (e.g. for error messages); this is slow and cannot be used during computation!
    inline STDstring GetTypeString(Type var)
    {
        switch (var)
        {
        case _None: return "_None/Undefined";
        case RevoluteX: return "RevoluteX";
        case RevoluteY: return "RevoluteY";
        case RevoluteZ: return "RevoluteZ";
        case PrismaticX: return "PrismaticX";
        case PrismaticY: return "PrismaticY";
        case PrismaticZ: return "PrismaticZ";
        default: CHECKandTHROWstring("Joint::GetTypeString(...) called for invalid type!"); return "";
        }
    }
} //namespace Joint

namespace Contact {
    //! type of attachment and type of contact element in GeneralContact
    enum Type {
        _None = 0,                  //!< no type is used
        MarkerBased = 1 << 0,       //!< attached to a marker
        NodeBased = 1 << 1,         //!< attached to a node
        ObjectBased = 1 << 2,       //!< attached to an object
        RigidBodyAttached = 1 << 3, //!< attached to rigid body (using marker)
        Sphere = 1 << 4,            //!< sphere (circle) attached e.g. to Marker
        ANCFCable2D = 1 << 5,       //!< very special contact, only accepting ANCFCable2D elements (using cubic spline)
        Line2D = 1 << 6,            //!< line (x/y line for 2D contact, represent planes with z in [-infty,+infty]
        Triangle = 1 << 7           //!< triangle
    };

    //! transform type into string (e.g. for error messages); this is slow and cannot be used during computation!
    inline STDstring GetTypeString(Type var)
    {
        STDstring t; //empty string
        if (var == _None) { t = "_None/Undefined"; }
        if (var & MarkerBased) { t += "MarkerBased"; }
        if (var & NodeBased) { t += "NodeBased"; }
        if (var & ObjectBased) { t += "ObjectBased"; }
        if (var & RigidBodyAttached) { t += "RigidBodyAttached"; }
        if (var & Sphere) { t += "Sphere"; }
        if (var & ANCFCable2D) { t += "ANCFCable2D"; }
        if (var & Line2D) { t += "Line2D"; }
        if (var & Triangle) { t += "Triangle"; }
        if (t.length() == 0) { CHECKandTHROWstring("Contact::GetTypeString(...) called for invalid type!"); }
        return t;
    }

    //! maps contact types to arrays in GeneralContact
    enum TypeIndex {
        IndexSpheresMarkerBased = 0,  //!< spheres attached to markers
        IndexANCFCable2D = 1,         //!< ANCFCable2D contact items
        IndexTrigsRigidBodyBased = 2, //!< triangles attached to rigid body (or rigid body marker)
        IndexEndOfEnumList = 3        //!< signals end of list
    };

    //! transform type into string (e.g. for error messages); this is slow and cannot be used during computation!
    inline STDstring GetTypeIndexString(TypeIndex var)
    {
        switch (var)
        {
        case IndexSpheresMarkerBased: return "SpheresMarkerBased";
        case IndexANCFCable2D: return "ANCFCable2D";
        case IndexTrigsRigidBodyBased: return "TrigsRigidBodyBased";
        case IndexEndOfEnumList: return "EndOfEnumList";
        default: CHECKandTHROWstring("Contact::GetTypeIndexString(...) called for invalid type!"); return "";
        }
    }
} //namespace Contact

//! the questions of MainSystem::PyInspect (#2203)
enum class InspectType {
    OutputVariables = 1,      //!< the output variables of an object, node or marker (OutputVariableType), with its current parameters: the energies only where they can be computed
    ObjectType = 2,           //!< the type flags of an object (ObjectType): Body, Connector, Constraint, SuperElement, ...
    NodeType = 3,             //!< the types a node provides (NodeType): Position, Orientation, RotationEulerParameters, ...
    RequestedNodeTypes = 4,   //!< for each node of an object, the node types it requests (NodeType), all of them; for the node of a node marker, a list of requirements, each a list of alternatives of which the node provides one - [[NodeType.Position, NodeType.Position2D]] for MarkerNodePosition
    MarkerType = 5,           //!< the types a marker provides (MarkerType)
    RequestedMarkerTypes = 6, //!< for each marker of a connector, constraint or load, the marker types it requests (MarkerType)
    AccessFunctions = 7       //!< the access functions a body offers (AccessFunctionType), which decide the body markers it takes
};

//! ostream operator for printing of InspectType
inline std::ostream& operator<<(std::ostream& os, InspectType value)
{
    switch (value)
    {
    case InspectType::OutputVariables: return os << "OutputVariables";
    case InspectType::ObjectType: return os << "ObjectType";
    case InspectType::NodeType: return os << "NodeType";
    case InspectType::RequestedNodeTypes: return os << "RequestedNodeTypes";
    case InspectType::MarkerType: return os << "MarkerType";
    case InspectType::RequestedMarkerTypes: return os << "RequestedMarkerTypes";
    case InspectType::AccessFunctions: return os << "AccessFunctions";
    default: return os << "InspectType::invalid";
    }
}

//! what MainSystem::PyComputeItem computes (#2779)
enum class ComputeItemType {
    PositionJacobian = 1,               //!< the position Jacobian, d(velocity)/d(q_t): of a body at localPosition, of a node, of a marker
    RotationJacobian = 2,               //!< the rotation Jacobian, d(angular velocity)/d(q_t), global: of a body at localPosition, of a node, of a rigid marker
    JacobianTTimesVectorDerivative = 3, //!< the derivative of the transposed Jacobian times a vector by the coordinates: of a body at localPosition and of a marker, d(J_pos^T f + J_rot^T tau)/dq with vector = [f, tau] (6 values); of a node, d(J_rot^T tau)/dq with vector = tau (3 values); an empty matrix where it is zero
    MassWeightedPositionJacobian = 4,   //!< the integral of the density times the position Jacobian over a body, as the mass-proportional load uses it
    ODE2LHS = 5,                        //!< the left-hand side of the second order equations of an object - a body, or the forces of a connector projected on its markers -, with the sign of ComputeODE2LHS
    MassMatrix = 6,                     //!< the mass matrix of a body
    AlgebraicEquations = 7,             //!< the algebraic equations of a constraint, of a body or of a node with algebraic equations (Euler parameters), at position level
    ConstraintJacobian = 8,             //!< the Jacobian of the algebraic equations by the ODE2 coordinates (by the velocities for a constraint at velocity level)
    ReactionForces = 9,                 //!< the reaction forces C_q^T lambda of a constraint, with the current Lagrange multipliers
    Kinematics = 10,                    //!< the marker data of a marker, without Jacobians, as a dict: position, velocity, rotationMatrix and angularVelocityLocal where the marker has an orientation, value and value_t for a coordinate marker
    CoordinateJacobian = 11,            //!< the Jacobian of a coordinate marker by the coordinates it acts on
    JacobianODE2 = 12,                  //!< the analytic Jacobian d(ODE2LHS)/dq of a body or connector, where it has one - the one the solver uses; for the others, NumericalJacobian of ODE2LHS
    JacobianODE2_t = 13,                //!< the analytic Jacobian d(ODE2LHS)/dq_t of a body or connector, where it has one
    AlgebraicEquations_t = 14,          //!< the algebraic equations at velocity level, as with useIndex2Constraints: the time derivative of a position-level constraint, the equations of a velocity-level constraint; of a constraint, a body or a node with algebraic equations
    ConstraintDrift = 15                //!< the drift of the position-level constraints: AlgebraicEquations, zero for the equations of a velocity-level constraint (rolling disc, velocityLevel=True), as the solver checks it with checkConstraintDrift
};

//! ostream operator for printing of ComputeItemType
inline std::ostream& operator<<(std::ostream& os, ComputeItemType value)
{
    switch (value)
    {
    case ComputeItemType::PositionJacobian: return os << "PositionJacobian";
    case ComputeItemType::RotationJacobian: return os << "RotationJacobian";
    case ComputeItemType::JacobianTTimesVectorDerivative: return os << "JacobianTTimesVectorDerivative";
    case ComputeItemType::MassWeightedPositionJacobian: return os << "MassWeightedPositionJacobian";
    case ComputeItemType::ODE2LHS: return os << "ODE2LHS";
    case ComputeItemType::MassMatrix: return os << "MassMatrix";
    case ComputeItemType::AlgebraicEquations: return os << "AlgebraicEquations";
    case ComputeItemType::ConstraintJacobian: return os << "ConstraintJacobian";
    case ComputeItemType::ReactionForces: return os << "ReactionForces";
    case ComputeItemType::Kinematics: return os << "Kinematics";
    case ComputeItemType::CoordinateJacobian: return os << "CoordinateJacobian";
    case ComputeItemType::JacobianODE2: return os << "JacobianODE2";
    case ComputeItemType::JacobianODE2_t: return os << "JacobianODE2_t";
    case ComputeItemType::AlgebraicEquations_t: return os << "AlgebraicEquations_t";
    case ComputeItemType::ConstraintDrift: return os << "ConstraintDrift";
    default: return os << "ComputeItemType::invalid";
    }
}

//! EndOfEnumList must remain the (consecutive) maximum of the list
enum class ConfigurationType {
    _None = 0,         //!< no configuration; usually not valid, but may be used, e.g., if no configurationType is required
    Initial = 1,       //!< initial configuration prior to static or dynamic solver; is computed during mbs.Assemble() or AssembleInitializeSystemCoordinates()
    Current = 2,       //!< current configuration during and at the end of the computation of a step (static or dynamic)
    Reference = 3,     //!< configuration used to define deformable bodies (reference configuration for finite elements) or joints (configuration for which some joints are defined)
    StartOfStep = 4,   //!< during computation, this refers to the solution at the start of the step = end of last step, to which the solver falls back if convergence fails
    Visualization = 5, //!< this is a state completely de-coupled from computation, used for visualization: the state drawn last by a running renderer, the end state after a solve without a running renderer, or a state written by the user, e.g. with SetSolutionState
    EndOfEnumList = 6  //!< this marks the end of the list, usually not important to the user
};

//! used e.g. for visualization; adapt index2ItemIDindexShift if values are added
enum class ItemType {
    _None = 0,  //!< item has no type
    Node = 1,   //!< item or index is of type Node
    Object = 2, //!< item or index is of type Object
    Marker = 3, //!< item or index is of type Marker
    Load = 4,   //!< item or index is of type Load
    Sensor = 5  //!< item or index is of type Sensor
};

//! ostream operator for printing of ItemType
inline std::ostream& operator<<(std::ostream& os, ItemType value)
{
    switch (value)
    {
    case ItemType::_None: return os << "_None";
    case ItemType::Node: return os << "Node";
    case ItemType::Object: return os << "Object";
    case ItemType::Marker: return os << "Marker";
    case ItemType::Load: return os << "Load";
    case ItemType::Sensor: return os << "Sensor";
    default: return os << "ItemType::invalid";
    }
}

//! determines which connectors and loads can be applied to an object; underscores mark the derivative w.r.t. q
enum class AccessFunctionType {
    _None = 0,                                                              //!< no access function
    TranslationalVelocity_qt = (Index)Marker::Position,                     //!< for application of forces, position constraints
    AngularVelocity_qt = (Index)Marker::Orientation,                        //!< for application of torques, rotational constraints
    Coordinate_q = (Index)Marker::Coordinate,                               //!< for application of generalized forces
    DisplacementLineIntegral_q = (Index)Marker::BodyLine,                   //!< for line loads
    DisplacementSurfaceIntegral_q = (Index)Marker::BodySurface,             //!< for surface loads
    DisplacementVolumeIntegral_q = (Index)Marker::BodyVolume,               //!< for distributed (body-volume) loads
    DisplacementMassIntegral_q = (Index)Marker::BodyMass,                   //!< for distributed (body-mass) loads
    DisplacementSurfaceNormalIntegral_q = (Index)Marker::BodySurfaceNormal, //!< for surface loads; pressure acts normal to the surface
    SuperElement = (Index)Marker::SuperElement,                             //!< for super elements, using TranslationalVelocity_qt and AngularVelocity_qt
    KinematicTree = (Index)Marker::KinematicTree,                           //!< for KinematicTree, using TranslationalVelocity_qt and AngularVelocity_qt
    OwnMarkersOnly = (1 << 29),                                             //!< the access functions serve only the object's own markers (super element or kinematic tree markers); the general body markers are refused
    JacobianTtimesVector_q = (1 << 30)                                      //!< derivative of jacobian^T times vector (provided in markerData.vectorValue)
};

enum class DynamicSolverType {
    GeneralizedAlpha = 1,  //!< an implicit solver for index 3 problems; intended to be used for solving directly the index 3 constraints using the spectralRadius sufficiently small (usually 0.5 .. 1)
    TrapezoidalIndex2 = 2, //!< an implicit solver for index 3 problems with index2 reduction; uses generalized alpha solver with settings for Newmark with index2 reduction
    ExplicitEuler = 3,     //!< an explicit 1st order solver (generally not compatible with constraints)
    ExplicitMidpoint = 4,  //!< an explicit 2nd order solver (generally not compatible with constraints)
    RK33 = 5,              //!< an explicit 3 stage 3rd order Runge-Kutta method, aka "Heun third order"; (generally not compatible with constraints)
    RK44 = 6,              //!< an explicit 4 stage 4th order Runge-Kutta method, aka "classical Runge Kutta" (generally not compatible with constraints), compatible with Lie group integration and elimination of CoordinateConstraints
    RK67 = 7,              //!< an explicit 7 stage 6th order Runge-Kutta method, see 'On Runge-Kutta Processes of High Order', J. C. Butcher, J. Austr Math Soc 4, (1964); can be used for very accurate (reference) solutions, but without step size control!
    ODE23 = 8,             //!< an explicit Runge Kutta method with automatic step size selection with 3rd order of accuracy and 2nd order error estimation, see Bogacki and Shampine, 1989; also known as ODE23 in MATLAB
    DOPRI5 = 9,            //!< an explicit Runge Kutta method with automatic step size selection with 5th order of accuracy and 4th order error estimation, see  Dormand and Prince, 'A Family of Embedded Runge-Kutta Formulae.', J. Comp. Appl. Math. 6, 1980
    DVERK6 = 10,           //!< [NOT IMPLEMENTED YET] an explicit Runge Kutta solver of 6th order with 5th order error estimation; includes adaptive step selection
    VelocityVerlet = 11,   //!< a special explicit time integration scheme, the 'velocity Verlet' method (similar to leap frog method), with second order accuracy for conservative second order differential equations and first order if forces depend on velocities (damping, gyroscopic terms), often used for particle dynamics and contact; implementation uses Explicit Euler for ODE1 equations
    TrapezoidalGGL = 12,   //!< an implicit solver for index 3 problems: the trapezoidal rule with the constraints and the velocity constraints at the end of the step, the positions moved onto the constraints by a second multiplier (GGL stabilization); order 2, without numerical damping; automatic step size by the error of the embedded trapezoidal solution
    LobattoIIIA4 = 13,     //!< an implicit Runge-Kutta solver for index 3 problems: Lobatto IIIA with three stages (start, middle, end of the step), the constraints and the velocity constraints at the end of the step; order 4 in positions and velocities, without numerical damping; automatic step size by an error estimate of the order of the method
    LobattoIIIC4GGL = 14,  //!< an implicit Runge-Kutta solver for index 3 problems: Lobatto IIIC with three implicit stages, the constraints and velocity constraints at each stage with the GGL stabilization; order 4 in positions and velocities, L-stable (damps fast modes); automatic step size as LobattoIIIA4
    Radau3 = 15,           //!< an implicit Runge-Kutta solver for index 3 problems: Radau IIA with the stages at 1/3 and the end of the step, the constraints as LobattoIIIA4; order 3, L-stable; automatic step size as LobattoIIIA4
    Radau5 = 16            //!< an implicit Runge-Kutta solver for index 3 problems: Radau IIA with three stages at (4 - sqrt 6)/10, (4 + sqrt 6)/10 and the end of the step, the constraints as LobattoIIIA4; order 5 in positions and velocities, L-stable; automatic step size as LobattoIIIA4
};

//! ostream operator for printing of DynamicSolverType
inline std::ostream& operator<<(std::ostream& os, DynamicSolverType value)
{
    switch (value)
    {
    case DynamicSolverType::GeneralizedAlpha: return os << "GeneralizedAlpha";
    case DynamicSolverType::TrapezoidalIndex2: return os << "TrapezoidalIndex2";
    case DynamicSolverType::ExplicitEuler: return os << "ExplicitEuler";
    case DynamicSolverType::ExplicitMidpoint: return os << "ExplicitMidpoint";
    case DynamicSolverType::RK33: return os << "RK33";
    case DynamicSolverType::RK44: return os << "RK44";
    case DynamicSolverType::RK67: return os << "RK67";
    case DynamicSolverType::ODE23: return os << "ODE23";
    case DynamicSolverType::DOPRI5: return os << "DOPRI5";
    case DynamicSolverType::DVERK6: return os << "DVERK6";
    case DynamicSolverType::VelocityVerlet: return os << "VelocityVerlet";
    case DynamicSolverType::TrapezoidalGGL: return os << "TrapezoidalGGL";
    case DynamicSolverType::LobattoIIIA4: return os << "LobattoIIIA4";
    case DynamicSolverType::LobattoIIIC4GGL: return os << "LobattoIIIC4GGL";
    case DynamicSolverType::Radau3: return os << "Radau3";
    case DynamicSolverType::Radau5: return os << "Radau5";
    default: return os << "DynamicSolverType::invalid";
    }
}

enum class CrossSectionType {
    _None = 0,         //!< no type is used
    Polygon = 1 << 0,  //!< cross section profile defined by polygon
    Circular = 1 << 1, //!< cross section is circle or elliptic
    Tube = 1 << 2      //!< cross section is a circular tube: the outer radius crossSectionRadiusY, the inner radius innerRadius
};

//! key codes as defined in GLFW, used for Python keyPressUserFunction
enum class KeyCode {
    _None = 0,       //!< no key
    SPACE = 32,      //!< space key
    ESCAPE = 256,    //!< escape key
    ENTER = 257,     //!< enter (return) key
    TAB = 258,       //!< 
    BACKSPACE = 259, //!< 
    RIGHT = 262,     //!< cursor right
    LEFT = 263,      //!< cursor left
    DOWN = 264,      //!< cursor down
    UP = 265,        //!< cursor up
    F1 = 291,        //!< function key F1
    F2 = 292,        //!< function key F2
    F3 = 293,        //!< function key F3
    F4 = 294,        //!< function key F4
    F5 = 295,        //!< function key F5
    F6 = 296,        //!< function key F6
    F7 = 297,        //!< function key F7
    F8 = 298,        //!< function key F8
    F9 = 299,        //!< function key F9
    F10 = 300        //!< function key F10
};

//! determines how to set up the system matrix
enum class LinearSolverType {
    _None = 0,                     //!< no value; used, e.g., if no solver is selected
    EXUdense = 1 << 0,             //!< use dense matrices and according solvers for densly populated matrices (usually the CPU time grows cubically with the number of unknowns)
    EigenSparse = 1 << 1,          //!< use sparse matrices and according solvers; additional overhead for very small multibody systems; specifically, memory allocation is performed during a factorization process
    EigenSparseSymmetric = 1 << 2, //!< use sparse matrices and according solvers; NOTE: this is the symmetric mode, which assumes symmetric system matrices; this is EXPERIMENTAL and should only be used of user knows that the system matrices are (nearly) symmetric; does not work with scaled GeneralizedAlpha matrices; does not work with constraints, as it must be symmetric positive definite
    EigenDense = 1 << 3,           //!< use Eigen's LU factorization with partial pivoting (faster than EXUdense) or full pivot (if linearSolver.ignoreSingularJacobian=True; is much slower, but can resolve overdetermined and underdetermined problems!); NOTE: in the default partial pivoting mode a singular matrix is NOT detected - Eigen provides no invertibility check there - so the solver continues with an undefined result instead of reporting a singular jacobian; use EXUdense or EigenSparse if that must be reported, or full pivot (ignoreSingularJacobian=True), which resolves the singular system by least squares on purpose
    PardisoMKL = 1 << 4,           //!< use sparse matrices as EigenSparse, factorized and solved by Intel MKL PARDISO, which the user installs into the Python environment (pip install mkl, or conda install mkl; x86-64 only) and which Exudyn loads at run time; faster than EigenSparse for frequent factorizations of large systems (full Newton, contact), slower in the back-substitution; the residual is checked after the first factorization of a pattern and periodically, and a failure falls back to SparseLU with a warning; exudyn.special.solver.PardisoInfo() tells whether MKL is found, and exudyn.special.solver holds the settings; EXPERIMENTAL
    Dense = (1 << 0) + (1 << 3)    //!< any dense solver
};

//! ostream operator for printing of LinearSolverType
inline std::ostream& operator<<(std::ostream& os, LinearSolverType value)
{
    switch (value)
    {
    case LinearSolverType::_None: return os << "_None";
    case LinearSolverType::EXUdense: return os << "EXUdense";
    case LinearSolverType::EigenSparse: return os << "EigenSparse";
    case LinearSolverType::EigenSparseSymmetric: return os << "EigenSparseSymmetric";
    case LinearSolverType::EigenDense: return os << "EigenDense";
    case LinearSolverType::PardisoMKL: return os << "PardisoMKL";
    case LinearSolverType::Dense: return os << "Dense";
    default: return os << "LinearSolverType::invalid";
    }
}

enum class TextureInterpretation {
    Grey = 0,     //!< one channel, the brightness; multiplied with the color of the triangle it shades a colored surface
    RGB = 1,      //!< three channels, the color; opaque
    RGBA = 2,     //!< four channels, the color and A the opacity; transparent where A < 1, multiplied with the alpha of the triangle
    RGBAMask = 3  //!< four channels, the color and A a mask: a pixel with A < 0.5 is not drawn, the others are opaque; for cut-out shapes without the sorting that transparency needs
};

//! ostream operator for printing of TextureInterpretation
inline std::ostream& operator<<(std::ostream& os, TextureInterpretation value)
{
    switch (value)
    {
    case TextureInterpretation::Grey: return os << "Grey";
    case TextureInterpretation::RGB: return os << "RGB";
    case TextureInterpretation::RGBA: return os << "RGBA";
    case TextureInterpretation::RGBAMask: return os << "RGBAMask";
    default: return os << "TextureInterpretation::invalid";
    }
}

enum class TextureFlags {
    _None = 0,        //!< no flag
    Nearest = 1 << 0, //!< the nearest pixel instead of linear interpolation; sharp pixels, e.g. for a checkerboard or a pixel image
    Clamp = 1 << 1,   //!< texture coordinates outside 0 to 1 take the color of the border instead of repeating the texture
    Replace = 1 << 2  //!< the texture replaces the color of the triangle instead of being multiplied with it; the triangle color and the lighting are not applied
};

//! the impact model of the penalty contacts
enum class ContactImpactModel {
    Linear = 0,                  //!< the linear model: the contact stiffness and only the linear contactDamping
    HuntCrossley = 1,            //!< the model of Hunt and Crossley: a damping proportional to the penetration, from the restitution coefficient and the impact velocity
    GonthierCarvalhoMartins = 2  //!< the mixed model of Gonthier et al. and Carvalho and Martins, much more accurate for the coefficient of restitution in the full range (0, 1]
};

//! the model of the film of the journal bearing (#3335)
enum class JournalBearingModel {
    Short = 0, //!< the infinitely short bearing of Ocvirk, for a length/diameter ratio below about 0.5
    Long = 1   //!< the infinitely long bearing of Sommerfeld, with the half-film (Guembel) condition
};

//! the film boundary of the journal bearing (#4114)
enum class JournalBearingFilm {
    FixedPiFilm = 0,  //!< the pressure over the half of the circumference from the largest gap in the direction of rotation, whatever the rate of the eccentricity, after Flores et al. (2009): exact in the steady state, but a pure squeeze motion gets a tangential force and the wrong radial force
    ZeroPressure = 1  //!< the positive pressure only, between the two angles where it vanishes, which move with the rate of the eccentricity: the same steady state as FixedPiFilm, and the exact force of a squeeze motion
};

//! the shape of ObjectContactPrimitiveConvex (#3364)
enum class ContactPrimitiveType {
    Sphere = 0,   //!< a sphere of the radius
    Capsule = 1,  //!< a capsule: the radius and the length between the centers of its half spheres
    Cylinder = 2, //!< a finite cylinder of the radius and the length
    Cone = 3      //!< a truncated cone with the length, the radius at -length/2 and radius1 at +length/2
};

//! the field of LoadDistributed (#3600)
enum class DistributedLoadType {
    Acceleration = 0, //!< a constant acceleration, the force density rho a; parameters = [ax, ay, az]
    Centrifugal = 1,  //!< the centrifugal field of a rotation about an axis, the force density -rho omega x (omega x (x - xA)); parameters = [xA, omega], the point xA on the axis and the angular velocity vector omega
    UserFunction = 2, //!< the field of loadUserFunction
    FrameMotion = 3   //!< the inertia forces of a body described in a moving frame, the force density -rho (aA + omega_t x r + omega x (omega x r) + 2 omega x v) with r = x - xA; parameters = [xA, omega, omega_t, aA], the point xA of the frame, the angular velocity omega and the angular acceleration omega_t of the frame and the acceleration aA of the point xA, all in the frame
};

//! the rotation of MarkerSuperElementRigid (#3613)
enum class MarkerRotationMode {
    Standard = 0,    //!< DEPRECATED (since 1.13.796, removed in 2029): use Alternative, or BestFit for large rotations of the interface. the displacements weighted by the squared distances of the nodes; half the bending rotation of a flat face
    Alternative = 1, //!< the rotation vector of the displacements weighted by the inertia of the node set, as a rotation by the exponential map; for bodies with a reference frame such as ObjectFFRFreducedOrder, where the interface turns little relative to the frame
    BestFit = 2      //!< the best-fit rotation of the nodes, the rotation of the polar decomposition of their weighted positions; for large rotations of the interface on superelements without a reference frame such as ObjectSolidFEM
};

//! the faces of LoadSurfacePressure (#3976)
enum class PressureMode {
    Reference = 0, //!< the faces of the reference configuration, a constant load
    BodyFixed = 1, //!< the faces of the reference configuration turning and moving with the floating frame of the body, for ObjectFFRF and ObjectFFRFreducedOrder
    Follower = 2   //!< the faces of the current configuration: the load follows the deformed faces
};

#endif //ENUMTYPES__H
