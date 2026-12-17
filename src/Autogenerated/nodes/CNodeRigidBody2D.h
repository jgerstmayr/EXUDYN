/** ***********************************************************************************************
* @class        CNodeRigidBody2DParameters
* @brief        Parameter class for CNodeRigidBody2D
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-17  16:39:23 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CNODERIGIDBODY2DPARAMETERS__H
#define CNODERIGIDBODY2DPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CNodeRigidBody2DParameters
class CNodeRigidBody2DParameters // AUTO:
{
public: // AUTO:
    Vector3D referenceCoordinates;                //!< AUTO: reference coordinates (x-pos,y-pos and rotation) of node ==> e.g. ref. coordinates for finite elements; global position of node without displacement
    //! AUTO: default constructor with parameter initialization
    CNodeRigidBody2DParameters()
    {
        referenceCoordinates = Vector3D({0.,0.,0.});
    };
};


/** ***********************************************************************************************
* @class        CNodeRigidBody2D
* @brief        A 2D rigid body node for rigid bodies or beams. The node has 2 displacement degrees of freedom and one rotation coordinate (rotation around z-axis: \f$\psi_0\f$). All coordinates are ABRV:ODE2, used for second order differetial equations.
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

//! AUTO: CNodeRigidBody2D
class CNodeRigidBody2D: public CNodeODE2 // AUTO:
{
protected: // AUTO:
    CNodeRigidBody2DParameters parameters; //! AUTO: contains all parameters for CNodeRigidBody2D

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CNodeRigidBody2DParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CNodeRigidBody2DParameters& GetParameters() const { return parameters; }

    //! AUTO:  return number of second order diff. eq. coordinates
    virtual Index GetNumberOfODE2Coordinates() const override
    {
        return 3;
    }

    //! AUTO:  return node type (for node treatment in computation)
    virtual Node::Type GetType() const override
    {
        return (Node::Type)((Index)Node::Position2D + (Index)Node::Orientation2D + (Index)Node::RigidBody);
    }

    //! AUTO:  return configuration dependent position of node; returns always a 3D Vector
    virtual Vector3D GetPosition(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent velocity of node; returns always a 3D Vector
    virtual Vector3D GetVelocity(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent acceleration of node
    virtual Vector3D GetAcceleration(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent rotation matrix of node; returns always a 3D matrix
    virtual Matrix3D GetRotationMatrix(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the local frame of the node for the modified Newton in the local frame; false: the node has none
    virtual bool GetLocalNewtonFrame(ConfigurationType configuration, LocalNewtonFrame& frame) const override;

    //! AUTO:  return configuration dependent angular velocity of node; returns always a 3D Vector
    virtual Vector3D GetAngularVelocity(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; in 2D case, this is the same as the global angular velocity; returns always a 3D Vector
    virtual Vector3D GetAngularVelocityLocal(ConfigurationType configuration = ConfigurationType::Current) const override
    {
        return GetAngularVelocity(configuration);
    }

    //! AUTO:  return configuration dependent angular acceleration of node
    virtual Vector3D GetAngularAcceleration(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  provide position jacobian \f$\Jm_P\f$ of node; derivative of global 3D position with respect to all nodal coordiantes; action of force: \f$\Qm_f = \Jm_P^T \fv\f$; zero-size matrix for ground node (no action)
    virtual void GetPositionJacobian(Matrix& value) const override
    {
        value.SetMatrix(3,3,{1.f,0.f,0.f, 0.f,1.f,0.f, 0.f,0.f,0.f});
    }

    //! AUTO:  provide 'rotation' jacobian \f$\Jm_R\f$ of node; derivative of global 3D angular velocity vector with respect to all velocity coordinates ('G-matrix'); action of torque \f$\mv\f$: \f$\Qm_m = \Jm_R^T \mv\f$
    virtual void GetRotationJacobian(Matrix& value) const override
    {
        value.SetMatrix(3,3,{0.f,0.f,0.f, 0.f,0.f,0.f, 0.f,0.f,1.f});
    }

    //! AUTO:  provide derivative w.r.t. coordinates of rotation Jacobian times vector; for current configuration
    virtual void GetRotationJacobianTTimesVector_q(const Vector3D& vector, Matrix& jacobian_q) const override
    {
        jacobian_q.SetNumberOfRowsAndColumns(0, 0);
    }

    //! AUTO:  return internally stored reference coordinates of node
    virtual LinkedDataVector GetReferenceCoordinateVector() const override
    {
        return parameters.referenceCoordinates;
    }

    //! AUTO:  provide according output variable in 'value'; used e.g. for postprocessing and sensors
    virtual void GetOutputVariable(OutputVariableType variableType, ConfigurationType configuration, Vector& value) const override;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Acceleration +
            (Index64)OutputVariableType::AngularVelocity +
            (Index64)OutputVariableType::CoordinatesTotal +
            (Index64)OutputVariableType::Coordinates +
            (Index64)OutputVariableType::Coordinates_t +
            (Index64)OutputVariableType::Coordinates_tt +
            (Index64)OutputVariableType::RotationMatrix +
            (Index64)OutputVariableType::HomogeneousTransformation +
            (Index64)OutputVariableType::Rotation +
            (Index64)OutputVariableType::AngularVelocityLocal +
            (Index64)OutputVariableType::AngularAcceleration );
    }

};


//! AUTO: the member functions that the declarations of CNodeRigidBody2D require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetOutputVariable), decltype(&CNode::GetOutputVariable)>::value, "CNodeRigidBody2D declares output variables and must implement GetOutputVariable; the default of CNode raises");
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetPosition), decltype(&CNodeODE2::GetPosition)>::value, "CNodeRigidBody2D declares Position2D and must implement GetPosition; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetVelocity), decltype(&CNodeODE2::GetVelocity)>::value, "CNodeRigidBody2D declares Position2D and must implement GetVelocity; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetPositionJacobian), decltype(&CNodeODE2::GetPositionJacobian)>::value, "CNodeRigidBody2D declares Position2D and must implement GetPositionJacobian; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetRotationMatrix), decltype(&CNodeODE2::GetRotationMatrix)>::value, "CNodeRigidBody2D declares Orientation2D and must implement GetRotationMatrix; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetAngularVelocity), decltype(&CNodeODE2::GetAngularVelocity)>::value, "CNodeRigidBody2D declares Orientation2D and must implement GetAngularVelocity; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetAngularVelocityLocal), decltype(&CNodeODE2::GetAngularVelocityLocal)>::value, "CNodeRigidBody2D declares Orientation2D and must implement GetAngularVelocityLocal; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodeRigidBody2D::GetRotationJacobian), decltype(&CNodeODE2::GetRotationJacobian)>::value, "CNodeRigidBody2D declares Orientation2D and must implement GetRotationJacobian; the default of CNodeODE2 raises");

#endif //#ifdef include once...
