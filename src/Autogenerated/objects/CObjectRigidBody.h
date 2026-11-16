/** ***********************************************************************************************
* @class        CObjectRigidBodyParameters
* @brief        Parameter class for CObjectRigidBody
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-16  00:52:40 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTRIGIDBODYPARAMETERS__H
#define COBJECTRIGIDBODYPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code

//! AUTO: Parameters for class CObjectRigidBodyParameters
class CObjectRigidBodyParameters // AUTO:
{
public: // AUTO:
    Real mass;                                    //!< AUTO: must be >= 0; mass [SI:kg] of rigid body
    Vector6D inertia;                             //!< AUTO: inertia components [SI:kgm\f$^2\f$]: \f$[J_{xx}, J_{yy}, J_{zz}, J_{yz}, J_{xz}, J_{xy}]\f$ in body-fixed coordinate system and w.r.t. to the reference point of the body, NOT necessarily w.r.t. to ABRV:COM; use the class RigidBodyInertia of exudynRigidBodyUtilities.py to handle inertia, ABRV:COM and mass
    Vector3D centerOfMass;                        //!< AUTO: local position of ABRV:COM relative to the body's reference point; if the vector of the ABRV:COM is [0,0,0], the computation will not consider additional terms for the ABRV:COM and it is faster
    Index nodeNumber;                             //!< AUTO: node number (type NodeIndex) for rigid body node
    bool activeBody;                              //!< AUTO: flag, which determines if the body is active: an inactive body contributes nothing to the equations - no mass, no forces -, while its node, its markers, its outputs and its drawing work as before; the energies of the system skip it; loads on it act on its node (#3527)
    //! AUTO: default constructor with parameter initialization
    CObjectRigidBodyParameters()
    {
        mass = 0.;
        inertia = Vector6D({0.,0.,0., 0.,0.,0.});
        centerOfMass = Vector3D({0.,0.,0.});
        nodeNumber = EXUstd::InvalidIndex;
        activeBody = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectRigidBody
* @brief        A 3D rigid body which is attached to a 3D rigid body node. The rotation parametrization of the rigid body follows the rotation parametrization of the node. Use Euler parameters in the general case (no singularities), with implicit solvers (GeneralizedAlpha or TrapezoidalIndex2) and with explicit solvers, Tait-Bryan angles for special cases, e.g., rotors where no singularities occur if you rotate about \f$x\f$ or \f$z\f$ axis, or the Lie-group formulation with rotation vector together with explicit Lie group solvers. REMARK: Use the class `RigidBodyInertia`, see [](#sec-rigidbodyutilities-rigidbodyinertia---init--) of `exudyn.rigidBodyUtilities` to handle inertia, ABRV:COM and mass.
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

//! AUTO: CObjectRigidBody
class CObjectRigidBody: public CObjectBody // AUTO:
{
protected: // AUTO:
    static constexpr Index nDim3D = 3; //used to avoid pure 3 in code where dimensionality applies
    static constexpr Index nDisplacementCoordinates = 3; //code currently implemented for 3 displacemnet coordinates; this constant used to change this in future implementation
    CObjectRigidBodyParameters parameters; //! AUTO: contains all parameters for CObjectRigidBody

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectRigidBodyParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectRigidBodyParameters& GetParameters() const { return parameters; }

    //! AUTO:  return if connector is active-->speeds up computation
    virtual bool IsActive() const override
    {
        return parameters.activeBody;
    }

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  add the mass matrix times the accelerations of the body, taken from systemAccelerations by ltg, to localODE2Lhs, without forming the mass matrix; false: not available, the caller multiplies the mass matrix (#3500)
    virtual bool AddMassTimesAcceleration(const Vector& systemAccelerations, const ArrayIndex& ltg, Vector& localODE2Lhs) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  Compute algebraic equations part of rigid body
    virtual void ComputeAlgebraicEquations(Vector& algebraicEquations, bool useIndex2 = false) const override;

    //! AUTO:  Compute jacobians of algebraic equations part of rigid body w.r.t. ABRV:ODE2, ABRV:ODE2 time derivatives, ABRV:ODE1, ABRV:AE
    virtual void ComputeJacobianAE(ResizableMatrix& jacobian_ODE2, ResizableMatrix& jacobian_ODE2_t, ResizableMatrix& jacobian_ODE1, ResizableMatrix& jacobian_AE) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override;

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  the ODE2 Jacobian on the Lie group node, in closed form (#3217)
    void ComputeJacobianODE2_ODE2LieGroup(EXUmath::MatrixContainer& jacobianODE2, Real factorODE2, Real factorODE2_t) const;

    //! AUTO:  Flags to determine, which access (forces, moments, connectors, ...) to object are possible
    virtual AccessFunctionType GetAccessFunctionTypes() const override
    {
        return (AccessFunctionType)((Index)AccessFunctionType::TranslationalVelocity_qt + (Index)AccessFunctionType::AngularVelocity_qt + (Index)AccessFunctionType::JacobianTtimesVector_q + (Index)AccessFunctionType::DisplacementMassIntegral_q);
    }

    //! AUTO:  the position Jacobian d(v)/d(q_t) at localPosition, 3 x n
    virtual void GetPositionJacobian(const Vector3D& localPosition, Matrix& value) const override;

    //! AUTO:  the rotation Jacobian d(omega)/d(q_t), omega global, 3 x n
    virtual void GetRotationJacobian(const Vector3D& localPosition, Matrix& value) const override;

    //! AUTO:  d(J_pos^T force + J_rot^T torque)/dq at localPosition, n x n; false if it is zero
    virtual bool GetJacobianTransposedTimesVectorDerivative(const Vector3D& localPosition, const Vector6D& forceTorque, Matrix& value) const override;

    //! AUTO:  dv/dq at localPosition and domega/dq (global) at fixed velocities, 3 x n each (#3201); false if not provided
    virtual bool GetVelocity_q(const Vector3D& localPosition, Matrix& velocity_q, Matrix& angularVelocity_q) const override
    {
        return RigidBodyNodeVelocity_q(*(const CNodeODE2*)GetCNode(0), localPosition, velocity_q, angularVelocity_q);
    }

    //! AUTO:  the derivative of the position at localPosition and of the rotation matrix along the Euler parameters, and the row of that direction (#3201); false if there is none
    virtual bool GetRadialKinematics(const Vector3D& localPosition, Vector3D& position_r, Matrix3D& rotation_r, Vector& radial_q) const override
    {
        return RigidBodyNodeRadialKinematics(*(const CNodeODE2*)GetCNode(0), localPosition, position_r, rotation_r, radial_q);
    }

    //! AUTO:  the mass-weighted position Jacobian int(rho J_pos dV), 3 x n
    virtual void GetMassWeightedPositionJacobian(Matrix& value) const override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableBody(OutputVariableType variableType, const Vector3D& localPosition, ConfigurationType configuration, Vector& value) const override;

    //! AUTO:  return the (global) position of 'localPosition' according to configuration type
    virtual Vector3D GetPosition(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) displacement of 'localPosition' according to configuration type
    virtual Vector3D GetDisplacement(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) acceleration of 'localPosition' according to configuration type
    Vector3D GetAcceleration(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the (global) velocity of 'localPosition' according to configuration type
    virtual Vector3D GetVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent rotation matrix of node; returns always a 3D Matrix, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Matrix3D GetRotationMatrix(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent angular velocity of node; returns always a 3D Vector, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Vector3D GetAngularVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Vector3D GetAngularVelocityLocal(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) angular acceleration of 'localPosition' according to configuration type
    Vector3D GetAngularAcceleration(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return the local position of the center of mass, needed for equations of motion and for massProportionalLoad
    virtual Vector3D GetLocalCenterOfMass() const override
    {
        return parameters.centerOfMass;
    }

    //! AUTO:  accelerator function for faster computation of MarkerData for rigid bodies/joints
    virtual void ComputeRigidBodyMarkerData(const Vector3D& localPosition, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  add J_pos^T force at localPosition without forming the Jacobian: the force on the translations, G_local^T (b x A^T f) on the rotation parameters (#2745)
    virtual void AddPositionForce(const Vector3D& localPosition, const Vector3D& force, ResizableMatrix& tempMatrix, LinkedDataVector& ode2Lhs) const override;

    //! AUTO:  frame and velocities at localPosition from one evaluation of the node; keeps the rotation matrix, G_local and G in temp for AddForceTorque (#2745)
    virtual void GetKinematicsRigid(const Vector3D& localPosition, MarkerRigid<Real>& kinematics, MarkerTemp& temp) const override;

    //! AUTO:  add J_pos^T force + J_rot^T torque at localPosition without forming the Jacobians: the force on the translations, G_local^T (b x A^T f) + G^T torque on the rotation parameters (#2745)
    virtual void AddForceTorque(const Vector3D& localPosition, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp, LinkedDataVector& ode2Lhs) const override;

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        CHECKandTHROW(localIndex == 0, __EXUDYN_invalid_local_node);
        return parameters.nodeNumber;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        parameters.nodeNumber=nodeNumber;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return 1;
    }

    //! AUTO:  number of ABRV:ODE2 coordinates; depends on node
    virtual Index GetODE2Size() const override;

    //! AUTO:  number of ABRV:AE coordinates; depends on node
    virtual Index GetAlgebraicEquationsSize() const override;

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::SingleNoded);
    }

    //! AUTO:  return true if object has time and coordinate independent (=constant) mass matrix
    virtual bool HasConstantMassMatrix() const override;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::VelocityLocal +
            (Index64)OutputVariableType::RotationMatrix +
            (Index64)OutputVariableType::HomogeneousTransformation +
            (Index64)OutputVariableType::Rotation +
            (Index64)OutputVariableType::AngularVelocity +
            (Index64)OutputVariableType::AngularVelocityLocal +
            (Index64)OutputVariableType::Acceleration +
            (Index64)OutputVariableType::AccelerationLocal +
            (Index64)OutputVariableType::AngularAcceleration +
            (Index64)OutputVariableType::AngularAccelerationLocal +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectRigidBody require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectRigidBody declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetPosition), decltype(&CObjectBody::GetPosition)>::value, "CObjectRigidBody declares TranslationalVelocity_qt and must implement GetPosition; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetVelocity), decltype(&CObjectBody::GetVelocity)>::value, "CObjectRigidBody declares TranslationalVelocity_qt and must implement GetVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetDisplacement), decltype(&CObjectBody::GetDisplacement)>::value, "CObjectRigidBody declares TranslationalVelocity_qt and must implement GetDisplacement; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetRotationMatrix), decltype(&CObjectBody::GetRotationMatrix)>::value, "CObjectRigidBody declares AngularVelocity_qt and must implement GetRotationMatrix; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetAngularVelocity), decltype(&CObjectBody::GetAngularVelocity)>::value, "CObjectRigidBody declares AngularVelocity_qt and must implement GetAngularVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetAngularVelocityLocal), decltype(&CObjectBody::GetAngularVelocityLocal)>::value, "CObjectRigidBody declares AngularVelocity_qt and must implement GetAngularVelocityLocal; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectRigidBody::GetLocalCenterOfMass), decltype(&CObjectBody::GetLocalCenterOfMass)>::value, "CObjectRigidBody declares DisplacementMassIntegral_q and must implement GetLocalCenterOfMass; the default of CObjectBody raises");

#endif //#ifdef include once...
