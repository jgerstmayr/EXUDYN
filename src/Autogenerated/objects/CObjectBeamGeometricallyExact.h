/** ***********************************************************************************************
* @class        CObjectBeamGeometricallyExactParameters
* @brief        Parameter class for CObjectBeamGeometricallyExact
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-17  10:32:54 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTBEAMGEOMETRICALLYEXACTPARAMETERS__H
#define COBJECTBEAMGEOMETRICALLYEXACTPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Main/StructuralElementsDataStructures.h"

//! AUTO: Parameters for class CObjectBeamGeometricallyExactParameters
class CObjectBeamGeometricallyExactParameters // AUTO:
{
public: // AUTO:
    Index2 nodeNumbers;                           //!< AUTO: two node numbers for beam element
    Real length;                                  //!< AUTO: must be > 0;  [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives \f$\rho A L\f$; must be positive
    Real massPerLength;                           //!< AUTO: must be >= 0;  [SI:kg/m] mass per length of beam; this data is used internally for computation
    Matrix3D crossSectionInertia;                 //!< AUTO:  [SI:kg m] cross section mass moment of inertia tensor; with 0 the rotation coordinates have no mass, which the explicit solvers and ComputeODE2Eigenvalues cannot handle; this data is used internally for computation
    Vector3D torsionalBendingStiffness;           //!< AUTO:  [SI:Nm\f$^2\f$] bending and torsional stiffness vector;
    Vector3D axialShearStiffness;                 //!< AUTO:  [SI:N] axial and shear stiffness;
    Vector3D torsionalBendingDamping;             //!< AUTO:  [SI:Nm\f$^2\f$/s] viscous damping of the torsion and the bending, of the rates of the curvatures
    Vector3D axialShearDamping;                   //!< AUTO:  [SI:N/s] viscous damping of the axial and shear strain rates
    bool lumpedMass;                              //!< AUTO: True: the lumped mass of the nodes and their quadratic velocity vector, for comparisons; False: the mass matrix of the interpolated velocity field, which represents a rigid motion exactly
    //! AUTO: default constructor with parameter initialization
    CObjectBeamGeometricallyExactParameters()
    {
        nodeNumbers = Index2({EXUstd::InvalidIndex, EXUstd::InvalidIndex});
        length = 0.;
        massPerLength = 0.;
        crossSectionInertia = EXUmath::zeroMatrix3D;
        torsionalBendingStiffness = 0.;
        axialShearStiffness = 0.;
        torsionalBendingDamping = Vector3D({0.,0.,0.});
        axialShearDamping = Vector3D({0.,0.,0.});
        lumpedMass = false;
    };
};


/** ***********************************************************************************************
* @class        CObjectBeamGeometricallyExact
* @brief        A 3D geometrically exact (shear deformable) beam finite element with two 3D rigid body nodes, interpolated on SE(3). The localPosition \f$x\f$ of the beam ranges from \f$-L/2\f$ (at node 0) to \f$L/2\f$ (at node 1); the axial coordinate is \f$x\f$ (first coordinate) and the cross section is spanned by the local \f$y\f$- and \f$z\f$-axes.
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

//! AUTO: CObjectBeamGeometricallyExact
class CObjectBeamGeometricallyExact: public CObjectBody // AUTO:
{
protected: // AUTO:
    CObjectBeamGeometricallyExactParameters parameters; //! AUTO: contains all parameters for CObjectBeamGeometricallyExact

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectBeamGeometricallyExactParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectBeamGeometricallyExactParameters& GetParameters() const { return parameters; }

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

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

    //! AUTO:  the mass-weighted position Jacobian int(rho J_pos dV), 3 x n
    virtual void GetMassWeightedPositionJacobian(Matrix& value) const override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableBody(OutputVariableType variableType, const Vector3D& localPosition, ConfigurationType configuration, Vector& value) const override;

    //! AUTO:  return the (global) position of 'localPosition' according to configuration type
    virtual Vector3D GetPosition(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) displacement of 'localPosition' according to configuration type
    virtual Vector3D GetDisplacement(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) velocity of 'localPosition' according to configuration type
    virtual Vector3D GetVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent rotation matrix of node; returns always a 3D Matrix, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Matrix3D GetRotationMatrix(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent angular velocity of node; returns always a 3D Vector, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Vector3D GetAngularVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; in 2D case, this is the same as the global angular velocity; returns always a 3D Vector
    virtual Vector3D GetAngularVelocityLocal(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the local position of the center of mass, needed for equations of motion and for massProportionalLoad
    virtual Vector3D GetLocalCenterOfMass() const override
    {
        return Vector3D({0.,0.,0.});
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        CHECKandTHROW(localIndex <= 1, __EXUDYN_invalid_local_node1);
        return parameters.nodeNumbers[localIndex];
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        parameters.nodeNumbers[localIndex]=nodeNumber;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return 2;
    }

    //! AUTO:  number of ABRV:ODE2 coordinates; needed for object?
    virtual Index GetODE2Size() const override;

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::MultiNoded);
    }

    //! AUTO:  return true if object has time and coordinate independent (=constant) mass matrix
    virtual bool HasConstantMassMatrix() const override
    {
        return false;
    }

    //! AUTO:  This flag is reset upon change of parameters; says that mass matrix (future: other pre-computed values) need to be recomputed
    virtual void ParametersHaveChanged() override
    {
        ;
    }

    //! AUTO:  map two vectors q0 and q1 at nodes 0 and 1 onto shape vectors SV; if SV=SV(x), it returns Vector of interpolated coordinates at certain position x
    Vector3D MapVectors(const Vector2D& SV, const Vector3D& q0, const Vector3D& q1) const;

    //! AUTO:  Get frame as homogeneous transformation at some localPosition[0], using correct interpolation according to Lie groups
    HomogeneousTransformation GetLocalPositionFrame(const Vector3D& localPosition, ConfigurationType configuration) const;

    //! AUTO:  get compressed shape function vector \f$\Sm_v\f$, depending local position \f$x \in [0,L]\f$
    Vector2D ComputeShapeFunctions(Real x) const;

    //! AUTO:  the relative motion h of node 1 to node 0 in the given configuration, and h0, the one of the stress-free configuration, which is the reference configuration of the nodes
    void ComputeIncrementalMotion(Vector6D& h, Vector6D& h0, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  the damping section forces of the strain rates, with the inverse tangent operators TexpInv of the nodes; false without damping
    bool ComputeDampingSectionForces(const Matrix6D TexpInv[2], Vector6D& dampingForces) const;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Rotation +
            (Index64)OutputVariableType::RotationMatrix +
            (Index64)OutputVariableType::HomogeneousTransformation +
            (Index64)OutputVariableType::AngularVelocity +
            (Index64)OutputVariableType::AngularVelocityLocal +
            (Index64)OutputVariableType::StrainLocal +
            (Index64)OutputVariableType::CurvatureLocal +
            (Index64)OutputVariableType::ForceLocal +
            (Index64)OutputVariableType::TorqueLocal +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectBeamGeometricallyExact require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectBeamGeometricallyExact declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetPosition), decltype(&CObjectBody::GetPosition)>::value, "CObjectBeamGeometricallyExact declares TranslationalVelocity_qt and must implement GetPosition; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetVelocity), decltype(&CObjectBody::GetVelocity)>::value, "CObjectBeamGeometricallyExact declares TranslationalVelocity_qt and must implement GetVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetDisplacement), decltype(&CObjectBody::GetDisplacement)>::value, "CObjectBeamGeometricallyExact declares TranslationalVelocity_qt and must implement GetDisplacement; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetRotationMatrix), decltype(&CObjectBody::GetRotationMatrix)>::value, "CObjectBeamGeometricallyExact declares AngularVelocity_qt and must implement GetRotationMatrix; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetAngularVelocity), decltype(&CObjectBody::GetAngularVelocity)>::value, "CObjectBeamGeometricallyExact declares AngularVelocity_qt and must implement GetAngularVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetAngularVelocityLocal), decltype(&CObjectBody::GetAngularVelocityLocal)>::value, "CObjectBeamGeometricallyExact declares AngularVelocity_qt and must implement GetAngularVelocityLocal; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectBeamGeometricallyExact::GetLocalCenterOfMass), decltype(&CObjectBody::GetLocalCenterOfMass)>::value, "CObjectBeamGeometricallyExact declares DisplacementMassIntegral_q and must implement GetLocalCenterOfMass; the default of CObjectBody raises");

#endif //#ifdef include once...
