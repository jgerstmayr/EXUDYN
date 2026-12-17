/** ***********************************************************************************************
* @class        CNodePointSlope23Parameters
* @brief        Parameter class for CNodePointSlope23
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-17  16:50:35 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CNODEPOINTSLOPE23PARAMETERS__H
#define CNODEPOINTSLOPE23PARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CNodePointSlope23Parameters
class CNodePointSlope23Parameters // AUTO:
{
public: // AUTO:
    Vector9D referenceCoordinates;                //!< AUTO: reference coordinates (x-pos,y-pos,z-pos; x-slopey, y-slopey, z-slopey; x-slopez, y-slopez, z-slopez) of node; global position of node without displacement
    //! AUTO: default constructor with parameter initialization
    CNodePointSlope23Parameters()
    {
        referenceCoordinates = Vector9D({0.,0.,0.,0.,1.,0.,0.,0.,1.});
    };
};


/** ***********************************************************************************************
* @class        CNodePointSlope23
* @brief        A 3D point/slope vector node for spatial, shear and cross-section deformable ANCF (absolute nodal coordinate formulation) beam elements, with 3 position and 2 \f$\times\f$ 3 slope coordinates, all ABRV:ODE2; the slope vectors are the derivatives of the position with respect to the two cross section coordinates \f$y\f$ and \f$z\f$.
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

//! AUTO: CNodePointSlope23
class CNodePointSlope23: public CNodeODE2 // AUTO:
{
protected: // AUTO:
    CNodePointSlope23Parameters parameters; //! AUTO: contains all parameters for CNodePointSlope23

public: // AUTO:
    static constexpr Index nODE2coordinates = 9;//AUTO: number of coordinates, used for fixed-size templates

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CNodePointSlope23Parameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CNodePointSlope23Parameters& GetParameters() const { return parameters; }

    //! AUTO:  return number of second order diff. eq. coordinates
    virtual Index GetNumberOfODE2Coordinates() const override
    {
        return 9;
    }

    //! AUTO:  return node type (for node treatment in computation)
    virtual Node::Type GetType() const override
    {
        return (Node::Type)((Index)Node::Position + (Index)Node::Orientation + (Index)Node::PointSlope23);
    }

    //! AUTO:  the local frame of the node for the modified Newton in the local frame; false: the node has none
    virtual bool GetLocalNewtonFrame(ConfigurationType configuration, LocalNewtonFrame& frame) const override;

    //! AUTO:  return configuration dependent position of node; returns always a 3D Vector
    virtual Vector3D GetPosition(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent velocity of node; returns always a 3D Vector
    virtual Vector3D GetVelocity(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent acceleration of node
    virtual Vector3D GetAcceleration(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent rotation matrix of node; returns always a 3D matrix
    virtual Matrix3D GetRotationMatrix(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent time derivative of rotation matrix of node
    Matrix3D GetRotationMatrix_t(ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector
    virtual Vector3D GetAngularVelocity(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; in 2D case, this is the same as the global angular velocity; returns always a 3D Vector
    virtual Vector3D GetAngularVelocityLocal(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  provide position jacobian \f$\Jm_P\f$ of node; derivative of global 3D position with respect to all nodal coordiantes; action of force: \f$\Qm_f = \Jm_P^T \fv\f$; zero-size matrix for ground node (no action)
    virtual void GetPositionJacobian(Matrix& value) const override;

    //! AUTO:  provide 'rotation' jacobian \f$\Jm_R\f$ of node; derivative of global 3D angular velocity vector with respect to all velocity coordinates ('G-matrix'); action of torque \f$\mv\f$: \f$\Qm_m = \Jm_R^T \mv\f$
    virtual void GetRotationJacobian(Matrix& value) const override;

    //! AUTO:  provide derivative w.r.t. coordinates of rotation Jacobian times vector; for current configuration
    virtual void GetRotationJacobianTTimesVector_q(const Vector3D& vector, Matrix& jacobian_q) const override;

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
            (Index64)OutputVariableType::CoordinatesTotal +
            (Index64)OutputVariableType::Coordinates +
            (Index64)OutputVariableType::Coordinates_t +
            (Index64)OutputVariableType::Coordinates_tt +
            (Index64)OutputVariableType::RotationMatrix +
            (Index64)OutputVariableType::HomogeneousTransformation +
            (Index64)OutputVariableType::Rotation +
            (Index64)OutputVariableType::AngularVelocity +
            (Index64)OutputVariableType::AngularVelocityLocal );
    }

};


//! AUTO: the member functions that the declarations of CNodePointSlope23 require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetOutputVariable), decltype(&CNode::GetOutputVariable)>::value, "CNodePointSlope23 declares output variables and must implement GetOutputVariable; the default of CNode raises");
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetPosition), decltype(&CNodeODE2::GetPosition)>::value, "CNodePointSlope23 declares Position and must implement GetPosition; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetVelocity), decltype(&CNodeODE2::GetVelocity)>::value, "CNodePointSlope23 declares Position and must implement GetVelocity; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetPositionJacobian), decltype(&CNodeODE2::GetPositionJacobian)>::value, "CNodePointSlope23 declares Position and must implement GetPositionJacobian; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetRotationMatrix), decltype(&CNodeODE2::GetRotationMatrix)>::value, "CNodePointSlope23 declares Orientation and must implement GetRotationMatrix; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetAngularVelocity), decltype(&CNodeODE2::GetAngularVelocity)>::value, "CNodePointSlope23 declares Orientation and must implement GetAngularVelocity; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetAngularVelocityLocal), decltype(&CNodeODE2::GetAngularVelocityLocal)>::value, "CNodePointSlope23 declares Orientation and must implement GetAngularVelocityLocal; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope23::GetRotationJacobian), decltype(&CNodeODE2::GetRotationJacobian)>::value, "CNodePointSlope23 declares Orientation and must implement GetRotationJacobian; the default of CNodeODE2 raises");

#endif //#ifdef include once...
