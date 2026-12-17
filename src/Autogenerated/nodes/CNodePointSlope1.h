/** ***********************************************************************************************
* @class        CNodePointSlope1Parameters
* @brief        Parameter class for CNodePointSlope1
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

#ifndef CNODEPOINTSLOPE1PARAMETERS__H
#define CNODEPOINTSLOPE1PARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CNodePointSlope1Parameters
class CNodePointSlope1Parameters // AUTO:
{
public: // AUTO:
    Vector6D referenceCoordinates;                //!< AUTO: reference coordinates (x-pos,y-pos,z-pos; x-slopex, y-slopex, z-slopex) of node; global position of node without displacement
    //! AUTO: default constructor with parameter initialization
    CNodePointSlope1Parameters()
    {
        referenceCoordinates = Vector6D({0.,0.,0.,1.,0.,0.});
    };
};


/** ***********************************************************************************************
* @class        CNodePointSlope1
* @brief        A 3D point/slope vector node for spatial Bernoulli-Euler ANCF (absolute nodal coordinate formulation) beam elements, with 3 position and 3 slope coordinates, all ABRV:ODE2; the slope vector is the derivative of the position with respect to the axial coordinate, \f$[1,\;0,\;0]\tp\f$ for a straight beam along the global \f$x\f$-axis.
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

//! AUTO: CNodePointSlope1
class CNodePointSlope1: public CNodeODE2 // AUTO:
{
protected: // AUTO:
    CNodePointSlope1Parameters parameters; //! AUTO: contains all parameters for CNodePointSlope1

public: // AUTO:
    static constexpr Index nODE2coordinates = 6;//AUTO: number of coordinates, used for fixed-size templates

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CNodePointSlope1Parameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CNodePointSlope1Parameters& GetParameters() const { return parameters; }

    //! AUTO:  return number of second order diff. eq. coordinates
    virtual Index GetNumberOfODE2Coordinates() const override
    {
        return 6;
    }

    //! AUTO:  return node type (for node treatment in computation)
    virtual Node::Type GetType() const override
    {
        return (Node::Type)((Index)Node::Position + (Index)Node::PointSlope1);
    }

    //! AUTO:  the local frame of the node for the modified Newton in the local frame; false: the node has none
    virtual bool GetLocalNewtonFrame(ConfigurationType configuration, LocalNewtonFrame& frame) const override;

    //! AUTO:  return configuration dependent position of node; returns always a 3D Vector
    virtual Vector3D GetPosition(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent velocity of node; returns always a 3D Vector
    virtual Vector3D GetVelocity(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent acceleration of node
    virtual Vector3D GetAcceleration(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent rotation matrix of node; the slope vector \f$\rv^\prime = [1,0]\f$ is defines as zero angle (\f$\varphi = 0\f$), leading to a matrix \f$\Am = \mr{\cos\varphi}{-\sin\varphi}{0} {\sin\varphi}{\cos\varphi}{0} {0}{0}{1}\f$; the function always computes a 3D Matrix
    virtual Matrix3D GetRotationMatrix(ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  provide position jacobian \f$\Jm_P\f$ of node; derivative of global 3D position with respect to all nodal coordiantes; action of force: \f$\Qm_f = \Jm_P^T \fv\f$; zero-size matrix for ground node (no action)
    virtual void GetPositionJacobian(Matrix& value) const override;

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
            (Index64)OutputVariableType::Coordinates_tt );
    }

};


//! AUTO: the member functions that the declarations of CNodePointSlope1 require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CNodePointSlope1::GetOutputVariable), decltype(&CNode::GetOutputVariable)>::value, "CNodePointSlope1 declares output variables and must implement GetOutputVariable; the default of CNode raises");
static_assert(!std::is_same<decltype(&CNodePointSlope1::GetPosition), decltype(&CNodeODE2::GetPosition)>::value, "CNodePointSlope1 declares Position and must implement GetPosition; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope1::GetVelocity), decltype(&CNodeODE2::GetVelocity)>::value, "CNodePointSlope1 declares Position and must implement GetVelocity; the default of CNodeODE2 raises");
static_assert(!std::is_same<decltype(&CNodePointSlope1::GetPositionJacobian), decltype(&CNodeODE2::GetPositionJacobian)>::value, "CNodePointSlope1 declares Position and must implement GetPositionJacobian; the default of CNodeODE2 raises");

#endif //#ifdef include once...
