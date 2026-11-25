/** ***********************************************************************************************
* @class        CObjectANCFBeamParameters
* @brief        Parameter class for CObjectANCFBeam
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-25  22:03:12 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTANCFBEAMPARAMETERS__H
#define COBJECTANCFBEAMPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Main/StructuralElementsDataStructures.h"

//! AUTO: Parameters for class CObjectANCFBeamParameters
class CObjectANCFBeamParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: two node numbers (linear element) or three node numbers, left, middle and right (quadratic element)
    Real length;                                  //!< AUTO: must be > 0;  [SI:m] reference length of beam; such that the total volume (e.g. for volume load) gives \f$\rho A L\f$; must be positive
    Real massPerLength;                           //!< AUTO: must be >= 0;  [SI:kg/m] mass per length of beam; this data is used internally for computation
    Matrix3D crossSectionInertia;                 //!< AUTO:  [SI:kg m] cross section mass moment of inertia tensor, local \f$x\f$ the axis; its entries \f$J_{yy}\f$, \f$J_{zz}\f$ and \f$J_{yz}\f$ give the inertia of the cross section vectors; this data is used internally for computation
    Vector3D torsionalBendingStiffness;           //!< AUTO:  [SI:Nm\f$^2\f$] bending and torsional stiffness vector;
    Vector3D axialShearStiffness;                 //!< AUTO:  [SI:N] axial and shear stiffness;
    Vector3D crossSectionPenaltyFactor;           //!< AUTO:  [SI:1] additional penalty factors for cross section deformation, which are in total \f$k_{cs} = [f_{yy}\cdot EA,\, f_{zz}\cdot EA,\, f_{yz}\cdot (GA_y+GA_z)]\tp\f$
    Vector3D torsionalBendingDamping;             //!< AUTO:  [SI:Nm\f$^2\f$] viscous damping of bending and torsional deformation, according to \f$k_\kappa\f$
    Vector3D axialShearDamping;                   //!< AUTO:  [SI:N] viscous damping of axial and shear deformation, according to \f$k_{as}\f$
    Vector3D crossSectionDamping;                 //!< AUTO:  [SI:1] viscous damping according to penalty factors for cross section deformation; the damping is relative to the stiffness and should be thus usually much smaller than 1; the viscous damping factors read  \f$d_{cs} = [d_{fyy}\cdot EA,\, d_{fzz}\cdot EA,\, d_{fyz}\cdot (GA_y+GA_z)]\tp\f$
    Vector3D referenceAxialShearStrain;           //!< AUTO:  [SI:1] reference axial and shear strains, constant in the element: the strains without stress, which the beam keeps without loads; e.g. a thermal or piezoelectric elongation
    Vector3D referenceTwistCurvature;             //!< AUTO:  [SI:1/m] reference twist and curvatures, constant in the element: a precurved or pretwisted beam, or the curvature of a heated bimetal or of a piezo layer
    Real strainIsRelativeToReference;             //!< AUTO:  1: the reference configuration of the nodes is the stress-free state (to which the reference strains and curvatures add); 0: the straight beam with unit cross section vectors is; values between 0 and 1 blend the two
    //! AUTO: default constructor with parameter initialization
    CObjectANCFBeamParameters()
    {
        nodeNumbers = ArrayIndex();
        length = 0.;
        massPerLength = 0.;
        crossSectionInertia = EXUmath::zeroMatrix3D;
        torsionalBendingStiffness = Vector3D({0.,0.,0.});
        axialShearStiffness = Vector3D({0.,0.,0.});
        crossSectionPenaltyFactor = Vector3D({1.,1.,1.});
        torsionalBendingDamping = Vector3D({0.,0.,0.});
        axialShearDamping = Vector3D({0.,0.,0.});
        crossSectionDamping = Vector3D({0.,0.,0.});
        referenceAxialShearStrain = Vector3D({0.,0.,0.});
        referenceTwistCurvature = Vector3D({0.,0.,0.});
        strainIsRelativeToReference = 0.;
    };
};


/** ***********************************************************************************************
* @class        CObjectANCFBeam
* @brief        A 3D beam finite element based on the absolute nodal coordinate formulation, using two nodes (linear) or three nodes (quadratic). The localPosition \f$x\f$ of the beam ranges from \f$-L/2\f$ (at node 0) to \f$L/2\f$ (at the last node); the middle node of the quadratic element is at \f$x = 0\f$. The axial coordinate is \f$x\f$ (first coordinate) and the cross section is spanned by local \f$y\f$/\f$z\f$ axes; assuming dimensions \f$w_y\f$ and \f$w_z\f$ in cross section, the local position range is \f$\in [[-L/2,L/2],\, [-wy/2,wy/2],\, [-wz/2,wz/2] ]\f$. NOTE: Requires further development and tests!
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

//! AUTO: CObjectANCFBeam
class CObjectANCFBeam: public CObjectBody // AUTO:
{
protected: // AUTO:
    mutable bool massMatrixComputed; //!< flag which shows that mass matrix has been computed; will be set to false at time when parameters are set
    CObjectANCFBeamParameters parameters; //! AUTO: contains all parameters for CObjectANCFBeam

public: // AUTO:
    static constexpr Index nODE2perNode = 9; //!< the coordinates of a node: the position and the slopes r_y, r_z
    static constexpr Index nSFperNode = 3; //!< the shape functions of a node
    static constexpr Index maxNNodes = 3; //!< 2 nodes (linear) or 3 nodes (quadratic)
    static constexpr Index maxODE2coordinates = maxNNodes * nODE2perNode; //!< the coordinates of the 3-node element
    mutable ConstSizeMatrix<maxODE2coordinates*maxODE2coordinates> precomputedMassMatrix; //!< if massMatrixComputed=true, this contains the (constant) mass matrix for faster computation (should be in protected area, but needs nODE2perNode)

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectANCFBeamParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectANCFBeamParameters& GetParameters() const { return parameters; }

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  Flags to determine, which access (forces, moments, connectors, ...) to object are possible
    virtual AccessFunctionType GetAccessFunctionTypes() const override
    {
        return (AccessFunctionType)((Index)AccessFunctionType::TranslationalVelocity_qt + (Index)AccessFunctionType::AngularVelocity_qt + (Index)AccessFunctionType::JacobianTtimesVector_q + (Index)AccessFunctionType::DisplacementMassIntegral_q);
    }

    //! AUTO:  the position Jacobian d(v)/d(q_t) at localPosition, 3 x n
    virtual void GetPositionJacobian(const Vector3D& localPosition, Matrix& value) const override;

    //! AUTO:  the mass-weighted position Jacobian int(rho J_pos dV), 3 x n
    virtual void GetMassWeightedPositionJacobian(Matrix& value) const override;

    //! AUTO:  the rotation Jacobian d(omega)/d(q_t), omega global, 3 x n
    virtual void GetRotationJacobian(const Vector3D& localPosition, Matrix& value) const override;

    //! AUTO:  d(J_pos^T force + J_rot^T torque)/dq at localPosition, n x n; false if it is zero
    virtual bool GetJacobianTransposedTimesVectorDerivative(const Vector3D& localPosition, const Vector6D& forceTorque, Matrix& value) const override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableBody(OutputVariableType variableType, const Vector3D& localPosition, ConfigurationType configuration, Vector& value) const override;

    //! AUTO:  the elastic energy of the deformations and integration rules of the elastic forces; current configuration (#2202)
    Real ComputeElasticEnergy() const;

    //! AUTO:  return the (global) position of 'localPosition' according to configuration type
    virtual Vector3D GetPosition(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) displacement of 'localPosition' according to configuration type
    virtual Vector3D GetDisplacement(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) velocity of 'localPosition' according to configuration type
    virtual Vector3D GetVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) acceleration of 'localPosition' according to configuration type
    Vector3D GetAcceleration(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return configuration dependent rotation matrix of node; returns always a 3D Matrix, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Matrix3D GetRotationMatrix(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent angular velocity of node; returns always a 3D Vector, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Vector3D GetAngularVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; in 2D case, this is the same as the global angular velocity; returns always a 3D Vector
    virtual Vector3D GetAngularVelocityLocal(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the center of mass in the local frame: the middle of the beam axis, local x from -L/2 to L/2 (#3406)
    virtual Vector3D GetLocalCenterOfMass() const override
    {
        return Vector3D({0.,0.,0.});
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        CHECKandTHROW(localIndex < parameters.nodeNumbers.NumberOfItems(), __EXUDYN_invalid_local_node0);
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
        return parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  number of ABRV:ODE2 coordinates
    virtual Index GetODE2Size() const override
    {
        return parameters.nodeNumbers.NumberOfItems() * nODE2perNode;
    }

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::MultiNoded);
    }

    //! AUTO:  return true if object has time and coordinate independent (=constant) mass matrix
    virtual bool HasConstantMassMatrix() const override
    {
        return true;
    }

    //! AUTO:  This flag is reset upon change of parameters; says that mass matrix (future: other pre-computed values) need to be recomputed
    virtual void ParametersHaveChanged() override
    {
        massMatrixComputed = false;
    }

    //! AUTO:  precompute mass terms if it has not been done yet
    void PreComputeMassTerms() const;

    //! AUTO:  Get frame as homogeneous transformation at some localPosition[0]
    HomogeneousTransformation GetLocalPositionFrame(const Vector3D& localPosition, ConfigurationType configuration) const;

    //! AUTO:  compute the slope vector at a certain position, for given configuration
    void ComputeSlopeVectors(Real x, ConfigurationType configuration, Vector3D& slopeX,  Vector3D& slopeY,  Vector3D& slopeZ) const;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::VelocityLocal +
            (Index64)OutputVariableType::AngularVelocity +
            (Index64)OutputVariableType::AngularVelocityLocal +
            (Index64)OutputVariableType::Acceleration +
            (Index64)OutputVariableType::Rotation +
            (Index64)OutputVariableType::RotationMatrix +
            (Index64)OutputVariableType::HomogeneousTransformation +
            (Index64)OutputVariableType::StrainLocal +
            (Index64)OutputVariableType::CurvatureLocal +
            (Index64)OutputVariableType::ForceLocal +
            (Index64)OutputVariableType::TorqueLocal +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectANCFBeam require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectANCFBeam declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetPosition), decltype(&CObjectBody::GetPosition)>::value, "CObjectANCFBeam declares TranslationalVelocity_qt and must implement GetPosition; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetVelocity), decltype(&CObjectBody::GetVelocity)>::value, "CObjectANCFBeam declares TranslationalVelocity_qt and must implement GetVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetDisplacement), decltype(&CObjectBody::GetDisplacement)>::value, "CObjectANCFBeam declares TranslationalVelocity_qt and must implement GetDisplacement; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetRotationMatrix), decltype(&CObjectBody::GetRotationMatrix)>::value, "CObjectANCFBeam declares AngularVelocity_qt and must implement GetRotationMatrix; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetAngularVelocity), decltype(&CObjectBody::GetAngularVelocity)>::value, "CObjectANCFBeam declares AngularVelocity_qt and must implement GetAngularVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetAngularVelocityLocal), decltype(&CObjectBody::GetAngularVelocityLocal)>::value, "CObjectANCFBeam declares AngularVelocity_qt and must implement GetAngularVelocityLocal; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectANCFBeam::GetLocalCenterOfMass), decltype(&CObjectBody::GetLocalCenterOfMass)>::value, "CObjectANCFBeam declares DisplacementMassIntegral_q and must implement GetLocalCenterOfMass; the default of CObjectBody raises");

#endif //#ifdef include once...
