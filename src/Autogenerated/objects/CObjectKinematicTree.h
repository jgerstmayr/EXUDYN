/** ***********************************************************************************************
* @class        CObjectKinematicTreeParameters
* @brief        Parameter class for CObjectKinematicTree
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-03  09:52:33 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTKINEMATICTREEPARAMETERS__H
#define COBJECTKINEMATICTREEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
#include "Linalg/RigidBodyMath.h"//for transformations
#include "Pymodules/PyMatrixVector.h"//for some matrix and vector lists
#include "Main/OutputVariable.h"
#include <pybind11/numpy.h>//for NumpyMatrix
#include <pybind11/stl.h>//for NumpyMatrix
#include <pybind11/pybind11.h>
#include "Pymodules/PyMatrixVector.h"//for some matrix and vector lists
class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h

//! AUTO: Parameters for class CObjectKinematicTreeParameters
class CObjectKinematicTreeParameters // AUTO:
{
public: // AUTO:
    Index nodeNumber;                             //!< AUTO: node number (type NodeIndex) of GenericODE2 node containing the coordinates for the kinematic tree; \f$n\f$ being the number of minimal coordinates
    Vector3D gravity;                             //!< AUTO: gravity vector in inertial coordinates; used to simply apply gravity as LoadMassProportional is not available for KinematicTree
    Vector3D baseOffset;                          //!< AUTO: offset vector for base, in global coordinates; with a floating base in the coordinates of the base node
    bool jacobianMassMatrixDerivative;            //!< AUTO: True: the ODE2 Jacobian of the tree contains the derivative of \f$\Mm(\qv)\,\ddot\qv\f$ by the joint coordinates, at the current accelerations, which the Newton method of the implicit solvers then has; False: without it, as the Jacobians of the other items
    Index baseNodeNumber;                         //!< AUTO: node number (type NodeIndex) of a rigid body node, NodeRigidBodyRotVecLG, NodeRigidBodyEP or NodeRigidBodyRxyz, whose frame is the base of the tree, a floating base; the invalid index (default) is a base fixed in the global frame
    JointTypeList jointTypes;                     //!< AUTO: joint types of kinematic Tree joints, using exu.JointType, like exu.JointType.RevoluteZ; must be always set
    ArrayIndex linkParents;                       //!< AUTO: index of parent joint/link; if no parent exists, the value is \f$-1\f$; by default, \f$p_0=-1\f$ because the \f$i\f$th parent index must always fulfill \f$p_i<i\f$; must be always set
    Matrix3DList jointTransformations;            //!< AUTO: list of constant joint transformations from parent joint coordinates \f$p_0\f$ to this joint coordinates \f$j_0\f$; this allows to adjust the orientation of the joint axes (but it does not affect the joint offset); if no parent exists (\f$-1\f$), the base coordinate system \f$0\f$ is used; must be always set
    Vector3DList jointOffsets;                    //!< AUTO: list of constant joint offsets from parent joint to this joint; \f$p_0\f$, \f$p_1\f$, \f$\ldots\f$ denote the parent coordinate systems; this means that the joint offset is added prior to performing the joint transformation; if no parent exists (\f$-1\f$), the base coordinate system \f$0\f$ is used; must be always set
    Matrix3DList linkInertiasCOM;                 //!< AUTO: list of link inertia tensors w.r.t. ABRV:COM in joint/link \f$j_i\f$ coordinates; must be always set
    Vector3DList linkCOMs;                        //!< AUTO: list of vectors for center of mass (COM) in joint/link \f$j_i\f$ coordinates; must be always set
    Vector linkMasses;                            //!< AUTO: masses of links; must be always set
    Vector3DList linkForces;                      //!< AUTO: list of 3D force vectors per link in global coordinates acting on joint frame origin; use force-torque couple to realize off-origin forces; defaults to empty list \f$[]\f$, adding no forces
    Vector3DList linkTorques;                     //!< AUTO: list of 3D torque vectors per link in global coordinates; defaults to empty list \f$[]\f$, adding no torques
    Vector jointForceVector;                      //!< AUTO: generalized force vector per coordinate added to RHS of EOM; represents a torque around the axis of rotation in revolute joints and a force in prismatic joints; for a revolute joint \f$i\f$, the torque \f$f[i]\f$ acts positive (w.r.t. rotation axis) on link \f$i\f$ and negative on parent link \f$p_i\f$; must be either empty list/array \f$[]\f$ (default) or have size \f$n\f$
    Vector jointPositionOffsetVector;             //!< AUTO: offset for joint coordinates used in P(D) control; acts in positive joint direction similar to jointForceVector; should be modified, e.g., in preStepUserFunction; must be either empty list/array \f$[]\f$ (default) or have size \f$n\f$
    Vector jointVelocityOffsetVector;             //!< AUTO: velocity offset for joint coordinates used in (P)D control; acts in positive joint direction similar to jointForceVector; should be modified, e.g., in preStepUserFunction; must be either empty list/array \f$[]\f$ (default) or have size \f$n\f$
    Vector jointPControlVector;                   //!< AUTO: proportional (P) control values per joint (multiplied with position error between joint value and offset \f$\uv_o\f$); note that more complicated control laws must be implemented with user functions; must be either empty list/array \f$[]\f$ (default) or have size \f$n\f$
    Vector jointDControlVector;                   //!< AUTO: derivative (D) control values per joint (multiplied with velocity error between joint velocity and velocity offset \f$\vv_o\f$); note that more complicated control laws must be implemented with user functions; must be either empty list/array \f$[]\f$ (default) or have size \f$n\f$
    PythonUserFunctionBase< std::function<StdVector(const MainSystem&,Real,Index,const StdVector&,const StdVector&)> > forceUserFunction;//!< AUTO: A Python user function which computes the generalized force vector on RHS with identical action as jointForceVector; see description below
    //! AUTO: default constructor with parameter initialization
    CObjectKinematicTreeParameters()
    {
        nodeNumber = EXUstd::InvalidIndex;
        gravity = Vector3D({0.,0.,0.});
        baseOffset = Vector3D({0.,0.,0.});
        jacobianMassMatrixDerivative = true;
        baseNodeNumber = EXUstd::InvalidIndex;
        jointTypes = JointTypeList();
        linkParents = ArrayIndex();
        jointTransformations = Matrix3DList();
        jointOffsets = Vector3DList();
        linkInertiasCOM = Matrix3DList();
        linkCOMs = Vector3DList();
        linkMasses = Vector();
        linkForces = Vector3DList();
        linkTorques = Vector3DList();
        jointForceVector = Vector();
        jointPositionOffsetVector = Vector();
        jointVelocityOffsetVector = Vector();
        jointPControlVector = Vector();
        jointDControlVector = Vector();
        forceUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CObjectKinematicTree
* @brief        A special object to represent open kinematic trees using minimal coordinate formulation. The kinematic tree is defined by lists of joint types, parents, inertia parameters (w.r.t. COM), etc. per link (body) and given joint (pre) transformations from the previous joint. Every joint / link is defined by the position and orientation of the previous joint and a coordinate transformation (incl. translation) from the previous link's to this link's joint coordinates. The joint can be combined with a marker, which allows to attach connectors as well as joints to represent closed loop mechanisms. Efficient models can be created by using tree structures in combination with constraints and very long chains should be avoided and replaced by (smaller) jointed chains if possible. The class Robot from exudyn.robotics can also be used to create kinematic trees, which are then exported as KinematicTree or as redundant multibody system. Use specialized settings in VisualizationSettings.bodies.kinematicTree for showing joint frames and other properties.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

//! AUTO: CObjectKinematicTree
class CObjectKinematicTree: public CObjectSuperElement // AUTO:
{
protected: // AUTO:
    CObjectKinematicTreeParameters parameters; //! AUTO: contains all parameters for CObjectKinematicTree
    mutable ResizableVector tempVector;           //!< AUTO: temporary vector during computation of mass and ODE2LHS
    mutable ResizableVector tempVector2;          //!< AUTO: second temporary vector during computation of mass and ODE2LHS
    mutable ResizableVector tempUserFunctionForce;//!< AUTO: the force of the user function, kept between the calls (#3006)
    mutable ResizableMatrix tempMatrix;           //!< AUTO: temporary matrix during computation of inverse of mass matrix
    mutable ArrayIndex tempArrayIndex;            //!< AUTO: temporary array during computation of inverse of mass matrix
    mutable HomogeneousTransformationList jointTransformationsTemp;//!< AUTO: the placements of the links in the current configuration, as homogeneous transformations; the cache of PreCompute (#3229)
    mutable Vector6DList jointVelocitiesTemp;     //!< AUTO: the 6D velocities of the links in the current configuration; the cache of PreCompute (#3229)
    mutable Vector6DList jointAccelerationsTemp;  //!< AUTO: the 6D accelerations of the links in the current configuration; the cache of PreCompute (#3229)
    mutable ResizableVector treeCacheCoordinates; //!< AUTO: the current coordinates, velocities and accelerations and the reference coordinates of the nodes from which the cache is computed (#3229)
    mutable bool treeCacheValid;                  //!< AUTO: false after a change of the parameters, until PreCompute computes the cache (#3229)
    mutable HomogeneousTransformationList jointTransformationsTempVis;//!< AUTO: temporary list of the placements of the links, as homogeneous transformations; for visualization
    mutable Vector6DList jointVelocitiesTempVis;  //!< AUTO: temporary list containing 6D velocities per joint; for visualization!
    mutable Vector6DList jointAccelerationsTempVis;//!< AUTO: temporary list containing 6D accelerations per joint; for visualization!

public: // AUTO:
    static constexpr Index noParent = -1;//AUTO: number which defines that this link has no parent
    //! if set, ComputeRigidBodyMarkerDataKT gives a marker on a link marked here the 3 x 6 Jacobians of a rigid motion of the
    //! link - the velocity of virtualJacobianPoint, then the angular velocity - and zero ones on the other links: the
    //! generalized force of an item on the marker is then its force and its torque about that point, for the force of a link (#1989)
    mutable const std::vector<bool>* virtualJacobianLinks = nullptr;
    mutable Vector3D virtualJacobianPoint;
    //! AUTO: default constructor with parameter initialization
    CObjectKinematicTree()
    {
        tempVector = ResizableVector();
        tempVector2 = ResizableVector();
        tempUserFunctionForce = ResizableVector();
        tempMatrix = ResizableMatrix();
        tempArrayIndex = ArrayIndex();
        jointTransformationsTemp = HomogeneousTransformationList();
        jointVelocitiesTemp = Vector6DList();
        jointAccelerationsTemp = Vector6DList();
        treeCacheCoordinates = ResizableVector();
        treeCacheValid = false;
        jointTransformationsTempVis = HomogeneousTransformationList();
        jointVelocitiesTempVis = Vector6DList();
        jointAccelerationsTempVis = Vector6DList();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectKinematicTreeParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectKinematicTreeParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.forceUserFunction);
    }

    //! AUTO:  Write (Reference) access to:temporary vector during computation of mass and ODE2LHS
    void SetTempVector(const ResizableVector& value) { tempVector = value; }
    //! AUTO:  Read (Reference) access to:temporary vector during computation of mass and ODE2LHS
    const ResizableVector& GetTempVector() const { return tempVector; }
    //! AUTO:  Read (Reference) access to:temporary vector during computation of mass and ODE2LHS
    ResizableVector& GetTempVector() { return tempVector; }

    //! AUTO:  Write (Reference) access to:second temporary vector during computation of mass and ODE2LHS
    void SetTempVector2(const ResizableVector& value) { tempVector2 = value; }
    //! AUTO:  Read (Reference) access to:second temporary vector during computation of mass and ODE2LHS
    const ResizableVector& GetTempVector2() const { return tempVector2; }
    //! AUTO:  Read (Reference) access to:second temporary vector during computation of mass and ODE2LHS
    ResizableVector& GetTempVector2() { return tempVector2; }

    //! AUTO:  Write (Reference) access to:\f$\fv_{temp} \in \Rcal^{n}\f$the force of the user function, kept between the calls (#3006)
    void SetTempUserFunctionForce(const ResizableVector& value) { tempUserFunctionForce = value; }
    //! AUTO:  Read (Reference) access to:\f$\fv_{temp} \in \Rcal^{n}\f$the force of the user function, kept between the calls (#3006)
    const ResizableVector& GetTempUserFunctionForce() const { return tempUserFunctionForce; }
    //! AUTO:  Read (Reference) access to:\f$\fv_{temp} \in \Rcal^{n}\f$the force of the user function, kept between the calls (#3006)
    ResizableVector& GetTempUserFunctionForce() { return tempUserFunctionForce; }

    //! AUTO:  Write (Reference) access to:temporary matrix during computation of inverse of mass matrix
    void SetTempMatrix(const ResizableMatrix& value) { tempMatrix = value; }
    //! AUTO:  Read (Reference) access to:temporary matrix during computation of inverse of mass matrix
    const ResizableMatrix& GetTempMatrix() const { return tempMatrix; }
    //! AUTO:  Read (Reference) access to:temporary matrix during computation of inverse of mass matrix
    ResizableMatrix& GetTempMatrix() { return tempMatrix; }

    //! AUTO:  Write (Reference) access to:temporary array during computation of inverse of mass matrix
    void SetTempArrayIndex(const ArrayIndex& value) { tempArrayIndex = value; }
    //! AUTO:  Read (Reference) access to:temporary array during computation of inverse of mass matrix
    const ArrayIndex& GetTempArrayIndex() const { return tempArrayIndex; }
    //! AUTO:  Read (Reference) access to:temporary array during computation of inverse of mass matrix
    ArrayIndex& GetTempArrayIndex() { return tempArrayIndex; }

    //! AUTO:  Write (Reference) access to:the placements of the links in the current configuration, as homogeneous transformations; the cache of PreCompute (#3229)
    void SetJointTransformationsTemp(const HomogeneousTransformationList& value) { jointTransformationsTemp = value; }
    //! AUTO:  Read (Reference) access to:the placements of the links in the current configuration, as homogeneous transformations; the cache of PreCompute (#3229)
    const HomogeneousTransformationList& GetJointTransformationsTemp() const { return jointTransformationsTemp; }
    //! AUTO:  Read (Reference) access to:the placements of the links in the current configuration, as homogeneous transformations; the cache of PreCompute (#3229)
    HomogeneousTransformationList& GetJointTransformationsTemp() { return jointTransformationsTemp; }

    //! AUTO:  Write (Reference) access to:\f$\Vm_j \in \Rcal^{n \times 6}\f$the 6D velocities of the links in the current configuration; the cache of PreCompute (#3229)
    void SetJointVelocitiesTemp(const Vector6DList& value) { jointVelocitiesTemp = value; }
    //! AUTO:  Read (Reference) access to:\f$\Vm_j \in \Rcal^{n \times 6}\f$the 6D velocities of the links in the current configuration; the cache of PreCompute (#3229)
    const Vector6DList& GetJointVelocitiesTemp() const { return jointVelocitiesTemp; }
    //! AUTO:  Read (Reference) access to:\f$\Vm_j \in \Rcal^{n \times 6}\f$the 6D velocities of the links in the current configuration; the cache of PreCompute (#3229)
    Vector6DList& GetJointVelocitiesTemp() { return jointVelocitiesTemp; }

    //! AUTO:  Write (Reference) access to:\f$\Am_j \in \Rcal^{n \times 6}\f$the 6D accelerations of the links in the current configuration; the cache of PreCompute (#3229)
    void SetJointAccelerationsTemp(const Vector6DList& value) { jointAccelerationsTemp = value; }
    //! AUTO:  Read (Reference) access to:\f$\Am_j \in \Rcal^{n \times 6}\f$the 6D accelerations of the links in the current configuration; the cache of PreCompute (#3229)
    const Vector6DList& GetJointAccelerationsTemp() const { return jointAccelerationsTemp; }
    //! AUTO:  Read (Reference) access to:\f$\Am_j \in \Rcal^{n \times 6}\f$the 6D accelerations of the links in the current configuration; the cache of PreCompute (#3229)
    Vector6DList& GetJointAccelerationsTemp() { return jointAccelerationsTemp; }

    //! AUTO:  Write (Reference) access to:the current coordinates, velocities and accelerations and the reference coordinates of the nodes from which the cache is computed (#3229)
    void SetTreeCacheCoordinates(const ResizableVector& value) { treeCacheCoordinates = value; }
    //! AUTO:  Read (Reference) access to:the current coordinates, velocities and accelerations and the reference coordinates of the nodes from which the cache is computed (#3229)
    const ResizableVector& GetTreeCacheCoordinates() const { return treeCacheCoordinates; }
    //! AUTO:  Read (Reference) access to:the current coordinates, velocities and accelerations and the reference coordinates of the nodes from which the cache is computed (#3229)
    ResizableVector& GetTreeCacheCoordinates() { return treeCacheCoordinates; }

    //! AUTO:  Write (Reference) access to:false after a change of the parameters, until PreCompute computes the cache (#3229)
    void SetTreeCacheValid(const bool& value) { treeCacheValid = value; }
    //! AUTO:  Read (Reference) access to:false after a change of the parameters, until PreCompute computes the cache (#3229)
    const bool& GetTreeCacheValid() const { return treeCacheValid; }
    //! AUTO:  Read (Reference) access to:false after a change of the parameters, until PreCompute computes the cache (#3229)
    bool& GetTreeCacheValid() { return treeCacheValid; }

    //! AUTO:  Write (Reference) access to:temporary list of the placements of the links, as homogeneous transformations; for visualization
    void SetJointTransformationsTempVis(const HomogeneousTransformationList& value) { jointTransformationsTempVis = value; }
    //! AUTO:  Read (Reference) access to:temporary list of the placements of the links, as homogeneous transformations; for visualization
    const HomogeneousTransformationList& GetJointTransformationsTempVis() const { return jointTransformationsTempVis; }
    //! AUTO:  Read (Reference) access to:temporary list of the placements of the links, as homogeneous transformations; for visualization
    HomogeneousTransformationList& GetJointTransformationsTempVis() { return jointTransformationsTempVis; }

    //! AUTO:  Write (Reference) access to:\f$\Vm_j \in \Rcal^{n \times 6}\f$temporary list containing 6D velocities per joint; for visualization!
    void SetJointVelocitiesTempVis(const Vector6DList& value) { jointVelocitiesTempVis = value; }
    //! AUTO:  Read (Reference) access to:\f$\Vm_j \in \Rcal^{n \times 6}\f$temporary list containing 6D velocities per joint; for visualization!
    const Vector6DList& GetJointVelocitiesTempVis() const { return jointVelocitiesTempVis; }
    //! AUTO:  Read (Reference) access to:\f$\Vm_j \in \Rcal^{n \times 6}\f$temporary list containing 6D velocities per joint; for visualization!
    Vector6DList& GetJointVelocitiesTempVis() { return jointVelocitiesTempVis; }

    //! AUTO:  Write (Reference) access to:\f$\Am_j \in \Rcal^{n \times 6}\f$temporary list containing 6D accelerations per joint; for visualization!
    void SetJointAccelerationsTempVis(const Vector6DList& value) { jointAccelerationsTempVis = value; }
    //! AUTO:  Read (Reference) access to:\f$\Am_j \in \Rcal^{n \times 6}\f$temporary list containing 6D accelerations per joint; for visualization!
    const Vector6DList& GetJointAccelerationsTempVis() const { return jointAccelerationsTempVis; }
    //! AUTO:  Read (Reference) access to:\f$\Am_j \in \Rcal^{n \times 6}\f$temporary list containing 6D accelerations per joint; for visualization!
    Vector6DList& GetJointAccelerationsTempVis() { return jointAccelerationsTempVis; }

    //! AUTO:  no PotentialEnergy while a user function or the link forces and torques define forces (#2202, #3510)
    virtual bool PotentialEnergyAvailable() const override
    {
        return !parameters.forceUserFunction && parameters.linkForces.NumberOfItems() == 0 && parameters.linkTorques.NumberOfItems() == 0;
    }

    //! AUTO:  return true, if object has a computation user function
    virtual bool HasUserFunction() const override
    {
        return (parameters.forceUserFunction!=0);
    }

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override;

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  Flags to determine, which access (forces, moments, connectors, ...) to object are possible
    virtual AccessFunctionType GetAccessFunctionTypes() const override
    {
        return (AccessFunctionType)((Index)AccessFunctionType::TranslationalVelocity_qt + (Index)AccessFunctionType::AngularVelocity_qt + (Index)AccessFunctionType::KinematicTree + (Index)AccessFunctionType::OwnMarkersOnly);
    }

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableBody(OutputVariableType variableType, const Vector3D& localPosition, ConfigurationType configuration, Vector& value) const override;

    //! AUTO:  the potential energy of the P control springs, the constant joint forces and the built-in gravity (#2202)
    Real ComputePotentialEnergy(ConfigurationType configuration) const;

    //! AUTO:  return the (global) position of 'localPosition' according to configuration type
    virtual Vector3D GetPosition(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) displacement of 'localPosition' according to configuration type
    virtual Vector3D GetDisplacement(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) velocity of 'localPosition' according to configuration type
    virtual Vector3D GetVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the local position of the center of mass, used for massProportionalLoad, which may NOT be appropriate for GenericODE2
    virtual Vector3D GetLocalCenterOfMass() const override;

    //! AUTO:  return the (global) position of 'localPosition' of linkNumber according to configuration type
    Vector3D GetPositionKinematicTree(const Vector3D& localPosition, Index linkNumber, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the rotation matrix of of linkNumber according to configuration type
    Matrix3D GetRotationMatrixKinematicTree(Index linkNumber, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the (global) velocity of 'localPosition' and linkNumber according to configuration type
    Vector3D GetVelocityKinematicTree(const Vector3D& localPosition, Index linkNumber, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the (global) angular velocity of linkNumber according to configuration type
    Vector3D GetAngularVelocityKinematicTree(Index linkNumber, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the (local) angular velocity of linkNumber according to configuration type
    Vector3D GetAngularVelocityLocalKinematicTree(Index linkNumber, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the (global) acceleration of 'localPosition' and linkNumber according to configuration type
    Vector3D GetAccelerationKinematicTree(const Vector3D& localPosition, Index linkNumber, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the (global) angular acceleration of linkNumber according to configuration type
    Vector3D GetAngularAccelerationKinematicTree(Index linkNumber, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        CHECKandTHROW(localIndex == 0 || (localIndex == 1 && HasFloatingBase()), __EXUDYN_invalid_local_node);
        return (localIndex == 0) ? parameters.nodeNumber : parameters.baseNodeNumber;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        if (localIndex == 0) { parameters.nodeNumber = nodeNumber; } else { parameters.baseNodeNumber = nodeNumber; }
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return HasFloatingBase() ? 2 : 1;
    }

    //! AUTO:  number of ABRV:ODE2 coordinates: the joint coordinates and those of a floating base (#1549)
    virtual Index GetODE2Size() const override
    {
        return parameters.jointTransformations.NumberOfItems() + NumberOfBaseCoordinates();
    }

    //! AUTO:  true with a floating base, baseNodeNumber (#1549)
    bool HasFloatingBase() const
    {
        return parameters.baseNodeNumber != EXUstd::InvalidIndex;
    }

    //! AUTO:  the number of ODE2 coordinates of the floating base, 0 without (#1549)
    Index NumberOfBaseCoordinates() const
    {
        return HasFloatingBase() ? GetCNode(1)->GetNumberOfODE2Coordinates() : 0;
    }

    //! AUTO:  the placement (A, p) of the floating base in the global frame and its velocity (w, v) and acceleration (aw, av) in its frame; without a floating base the unit placement and no motion (#1549)
    void BaseMotion(ConfigurationType configuration, bool computeVelocitiesAccelerations, Matrix3D& A, Vector3D& p, Vector3D& w, Vector3D& v, Vector3D& aw, Vector3D& av) const;

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::MultiNoded + (Index)CObjectType::SuperElement + (Index)CObjectType::KinematicTree);
    }

    //! AUTO:  return true if object has time and coordinate independent (=constant) mass matrix
    virtual bool HasConstantMassMatrix() const override
    {
        return false;
    }

    //! AUTO:  the parameters have changed, so the cache of the frames is computed again (#3229)
    virtual void ParametersHaveChanged() override
    {
        treeCacheValid = false;
    }

    //! AUTO:  the tree keeps the frames of its links in a cache, which PreCompute validates (#3229)
    virtual bool HasPreCompute() const override
    {
        return true;
    }

    //! AUTO:  the cache of the placements, velocities and accelerations of the links in the current configuration, computed again only if the coordinates of the node differ from those it is computed from; inside a parallel loop it is only read (#3229)
    virtual void PreCompute() const override;

    //! AUTO:  the placements, velocities and accelerations of the links: of the current configuration from the cache, of the others computed (#3229)
    void GetTreeTransformations(ConfigurationType configuration, bool computeVelocitiesAccelerations, const HomogeneousTransformationList*& frames, const Vector6DList*& V, const Vector6DList*& A) const;

    //! AUTO:  number of links used in computation functions for kinematic tree
    Index NumberOfLinks() const
    {
        return parameters.jointTransformations.NumberOfItems();
    }

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionForce(Vector& force, const MainSystemBase& mainSystem, Real t, const Vector& coordinates, const Vector& coordinates_t) const;

    //! AUTO:  the placements of the links (in the base, or in their parents), and their velocities and accelerations as (omega, v) in link coordinates (#2829)
    void ComputeTreeTransformations(ConfigurationType configuration, bool computeVelocitiesAccelerations, bool computeAbsoluteTransformations, HomogeneousTransformationList& frames, Vector6DList& V, Vector6DList& A) const;

    //! AUTO:  compute mass matrix if computeMass = true and compute ODE2LHS vector if computeMass=false; of the current state, or of the joint coordinates qTotal (with the reference) and velocities q_t given, with the accelerations q_tt the inverse dynamics M q_tt + LHS (#3211)
    void ComputeMassMatrixAndODE2LHS(ResizableMatrix* massMatrix, Vector* ode2Lhs, bool computeMass, const Vector* qTotal = nullptr, const Vector* q_t = nullptr, const Vector* q_tt = nullptr) const;

    //! AUTO:  subtract the forces given per joint from the joint forces f: jointForceVector, the P and D control and the forceUserFunction
    void AddJointForces(Vector& f, const LinkedDataVector& q, const LinkedDataVector& q_t) const;

    //! AUTO:  return true, if object has reference frame; return according LOCAL node number
    virtual bool HasReferenceFrame(Index& localReferenceFrameNode) const override
    {
        localReferenceFrameNode = 0; return false;
    }

    //! AUTO:  return the number of mesh nodes; these are virtual nodes per link, emulating rigid bodies recomputed from kinematic tree
    virtual Index GetNumberOfMeshNodes() const override
    {
        return parameters.jointTransformations.NumberOfItems();
    }

    //! AUTO:  return the (global) position of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodePosition(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) velocity of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeVelocity(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the position or rotation Jacobian of a MarkerSuperElementPosition or MarkerSuperElementRigid on the mesh nodes meshNodeNumbers with weightingFactors and the interface computed at Assemble (#3450); for details see the CObjectSuperElement header file
    virtual void GetAccessFunctionSuperElement(AccessFunctionType accessType, const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, const Vector3D& localOffset, const Matrix3D& rotTangentCorrection, Matrix& value) const override;

    //! AUTO:  get extended output variable types for multi-nodal objects with mesh nodes; some objects have meshNode-dependent OutputVariableTypes
    virtual OutputVariableType GetOutputVariableTypesSuperElement(Index meshNodeNumber) const override;

    //! AUTO:  get extended output variables for multi-nodal objects with mesh nodes
    void GetOutputVariableKinematicTree(OutputVariableType variableType, const Vector3D& localPosition, Index linkNumber, ConfigurationType configuration, Vector& value) const;

    //! AUTO:  accelerator function for faster computation of MarkerData for rigid bodies/joints
    void ComputeRigidBodyMarkerDataKT(const Vector3D& localPosition, Index linkNumber, bool computeJacobian, MarkerData& markerData) const;

    //! AUTO:  compute rot+pos jacobian of (global) position at linkNumber, using pre-computed joint transformations
    void ComputeJacobian(Index linkNumber, const Vector3D& position, const HomogeneousTransformationList& jointTransformations, ResizableMatrix& positionJacobian, ResizableMatrix& rotationJacobian) const;

    //! AUTO:  the global velocity of the point at position of linkNumber on a floating base as the position Jacobian times the velocities, also off the unit norm of Euler parameters (#3514)
    Vector3D ComputePointVelocityFloatingBase(Index linkNumber, const Vector3D& position, const HomogeneousTransformationList& jointTransformations, ConfigurationType configuration) const;

    //! AUTO:  the links from linkNumber to the base, the link first (#3216)
    void GetLinkChain(Index linkNumber, ArrayIndex& chain) const;

    //! AUTO:  the derivative of column i of the position and rotation Jacobians of a global point on a link by the coordinate of joint j of its chain (#3216)
    void JacobianColumnDerivative(Index i, Index j, bool jAboveI, const Vector3D& position, const HomogeneousTransformationList& jointTransformations, Vector3D& positionColumn_q, Vector3D& rotationColumn_q) const;

    //! AUTO:  the derivatives of the global velocity and angular velocity of a point on a link by the joint coordinates, 3 x n each (#3216)
    void GetVelocity_qKinematicTree(const Vector3D& localPosition, Index linkNumber, Matrix& velocity_q, Matrix& angularVelocity_q) const;

    //! AUTO:  the derivative of the Jacobians of a point on a link, transposed times a global force and torque, by the joint coordinates, n x n (#3216)
    void GetJacobianTransposedTimesVectorDerivativeKinematicTree(const Vector3D& localPosition, Index linkNumber, const Vector6D& forceTorque, Matrix& value) const;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Coordinates +
            (Index64)OutputVariableType::Coordinates_t +
            (Index64)OutputVariableType::Coordinates_tt +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectKinematicTree require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectKinematicTree::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectKinematicTree declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");

#endif //#ifdef include once...
