/** ***********************************************************************************************
* @class        CMarkerSuperElementRigidParameters
* @brief        Parameter class for CMarkerSuperElementRigid
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-04  23:40:38 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CMARKERSUPERELEMENTRIGIDPARAMETERS__H
#define CMARKERSUPERELEMENTRIGIDPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class CObjectSuperElement;
#include "System/SuperElementMarkerInterface.h" //the interface of the superelement markers (#3450)

//! AUTO: Parameters for class CMarkerSuperElementRigidParameters
class CMarkerSuperElementRigidParameters // AUTO:
{
public: // AUTO:
    Index bodyNumber;                             //!< AUTO: body number to which marker is attached to
    HomogeneousTransformation localHT;            //!< AUTO: the frame of the marker against the frame of the interface, which the marker computes from the mesh nodes (the weighted position and the rotation of rotationMode), as homogeneous transformation: its translation is a point fixed to the interface and turns with it, its rotation turns the marker frame; a 4x4 matrix, its 16 values row by row or an exu.HT; None: not given
    ArrayIndex meshNodeNumbers;                   //!< AUTO: a list of \f$n_m\f$ mesh node numbers of superelement (=interface nodes) which are used to compute the body-fixed marker position and orientation; the related nodes must provide 3D position information, such as NodePoint, NodePoint2D, NodeRigidBody[..]; in order to retrieve the global node number, the generic body needs to convert local into global node numbers
    Vector weightingFactors;                      //!< AUTO: a list of \f$n_m\f$ weighting factors per node to compute the final local position and orientation; these factors could be based on surface integrals of the constrained mesh faces
    MarkerRotationMode rotationMode;              //!< AUTO: how the rotation of the marker follows from its mesh nodes, see MarkerRotationMode: Alternative (the default), for bodies with a reference frame such as ObjectFFRFreducedOrder; BestFit, for large rotations of the interface on superelements without a reference frame such as ObjectSolidFEM; the integers 0 (Standard), 1 (Alternative) and 2 (BestFit) are accepted as well
    Index rotationsExponentialMap;                //!< AUTO: 2, the default, is the exponential map for the rotation and its rate for the angular velocity and the rotation Jacobian (3 is the same); 0 linearized rotations and angular velocities, 1 the exponential map with linearized angular velocities, 4 to 6 other variants of the tangent map, none of them consistent (#3613)
    //! AUTO: default constructor with parameter initialization
    CMarkerSuperElementRigidParameters()
    {
        bodyNumber = EXUstd::InvalidIndex;
        localHT = HomogeneousTransformation();
        meshNodeNumbers = ArrayIndex();
        weightingFactors = Vector();
        rotationMode = MarkerRotationMode::Alternative;
        rotationsExponentialMap = 2;
    };
};


/** ***********************************************************************************************
* @class        CMarkerSuperElementRigid
* @brief        A position and orientation (rigid-body) marker attached to a SuperElement, such as ObjectFFRF, ObjectGenericODE2 and ObjectFFRFreducedOrder. The marker acts on the mesh nodes, not on the underlying nodes of the object. On a superelement whose mesh nodes are nodes of the object (ObjectSolidFEM, ObjectGenericODE2, ObjectFFRF), the marker depends on the coordinates of its mesh nodes and of the reference frame only: a connector or load on it is differentiated by these coordinates, and its Jacobians (mbs.ComputeItem) have these columns, those of the reference frame first, then those of the mesh nodes in the order of meshNodeNumbers. On ObjectFFRFreducedOrder, the weighted sums over the mesh nodes are computed once at Assemble as weighted sums of the modes (`precomputeMarkerModes`), so that the cost per evaluation does not grow with the number of mesh nodes. Note that in contrast to the MarkerSuperElementPosition, this marker needs a set of interface nodes which are not aligned at one line, such that these node points can represent a rigid body motion. Note that definitions of marker positions are slightly different from MarkerSuperElementPosition.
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

//! AUTO: CMarkerSuperElementRigid
class CMarkerSuperElementRigid: public CMarker // AUTO:
{
protected: // AUTO:
    CMarkerSuperElementRigidParameters parameters; //! AUTO: contains all parameters for CMarkerSuperElementRigid
    mutable SuperElementMarkerInterface markerInterface;//!< AUTO: what the marker needs of the mesh nodes that depends only on the reference configuration, computed at Assemble (#3450)

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    CMarkerSuperElementRigid()
    {
        markerInterface = SuperElementMarkerInterface();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CMarkerSuperElementRigidParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CMarkerSuperElementRigidParameters& GetParameters() const { return parameters; }

    //! AUTO:  Write (Reference) access to:what the marker needs of the mesh nodes that depends only on the reference configuration, computed at Assemble (#3450)
    void SetMarkerInterface(const SuperElementMarkerInterface& value) { markerInterface = value; }
    //! AUTO:  Read (Reference) access to:what the marker needs of the mesh nodes that depends only on the reference configuration, computed at Assemble (#3450)
    const SuperElementMarkerInterface& GetMarkerInterface() const { return markerInterface; }
    //! AUTO:  Read (Reference) access to:what the marker needs of the mesh nodes that depends only on the reference configuration, computed at Assemble (#3450)
    SuperElementMarkerInterface& GetMarkerInterface() { return markerInterface; }

    //! AUTO:  a parameter of the marker was changed, so what it computed at Assemble is computed again (#3450)
    virtual void ParametersHaveChanged() override
    {
        markerInterface.isInitialized = false;
    }

    //! AUTO:  operations done after Assemble(), after those of the objects (#3450)
    virtual void PostAssemble(const CSystemData& cSystemData) override;

    //! AUTO:  operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors and loads
    virtual void AssembleCoordinates(const CSystemData& cSystemData) override;

    //! AUTO:  the global ODE2 coordinates of a marker that depends on a part of the coordinates of its object only, or on those of the markers it is made of, in the order of the columns of its Jacobians; nullptr: all coordinates of its objects and nodes
    virtual const ArrayIndex* GetODE2CoordinateSubset() const override
    {
        return markerInterface.HasCoordinateSubset() ? &markerInterface.globalODE2Coordinates : nullptr;
    }

    //! AUTO:  the interface computed at Assemble, or computed into temp if a parameter changed since (#3450)
    const SuperElementMarkerInterface& ValidMarkerInterface(const CObjectSuperElement& cObject, SuperElementMarkerInterface& temp) const;

    //! AUTO:  general access to object number
    virtual Index GetObjectNumber(Index localIndex = 0) const override
    {
        return parameters.bodyNumber;
    }

    //! AUTO:  change bodyNumber
    virtual void SetObjectNumber(Index objectNumber, Index localIndex = 0) override
    {
        parameters.bodyNumber = objectNumber;
    }

    //! AUTO:  general access to object number
    virtual Index GetNumberOfObjects() const override
    {
        return 1;
    }

    //! AUTO:  return marker type (for node treatment in computation)
    virtual Marker::Type GetType() const override
    {
        return (Marker::Type)((Index)Marker::Body + (Index)Marker::Object + (Index)Marker::Position + (Index)Marker::Orientation + (Index)Marker::SuperElement);
    }

    //! AUTO:  return dimension of connector, which an attached connector would have; for coordinate markers, it gives the number of coordinates used by the marker
    virtual Index GetDimension(const CSystemData& cSystemData) const override
    {
        return 3;
    }

    //! AUTO:  return position of marker
    virtual void GetPosition(const CSystemData& cSystemData, Vector3D& position, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return velocity of marker
    virtual void GetVelocity(const CSystemData& cSystemData, Vector3D& velocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent rotation matrix of node; returns always a 3D Matrix
    virtual void GetRotationMatrix(const CSystemData& cSystemData, Matrix3D& rotationMatrix, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent angular velocity of node; returns always a 3D Vector
    virtual void GetAngularVelocity(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector
    virtual void GetAngularVelocityLocal(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  Compute marker data (e.g. position and positionJacobian) for a marker
    virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const override;

    //! AUTO:  the derivative of the position and rotation matrix of the marker along the Euler parameters, and the row of that direction (#3201); false if there is none
    virtual bool GetRadialKinematics(const CSystemData& cSystemData, Vector3D& position_r, Matrix3D& rotation_r, Vector& radial_q) const override;

    //! AUTO:  frame and velocities, and the position and rotation Jacobians into temp, without the marker data (#2745)
    virtual void GetKinematicsJacobianRigid(const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp) const override;

    //! AUTO:  frame and velocities, without the Jacobians, which AddGeneralizedForceTorque forms (#2745)
    virtual Index GetKinematicsRigid(const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp) const override;

    //! AUTO:  add J_pos^T force + J_rot^T torque to ode2Lhs; the Jacobians formed here (#2745)
    virtual void AddGeneralizedForceTorque(const CSystemData& cSystemData, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp, LinkedDataVector& ode2Lhs) const override;

    //! AUTO:  the weighted rotation of the mesh nodes, in the frame of the superelement
    void GetWeightedRotations(const CSystemData& cSystemData, Vector3D& weightedRotations, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  the angular velocity of the marker relative to the frame of the superelement, in that frame: the rate of the rotation (#3613)
    void GetWeightedAngularVelocity(const CSystemData& cSystemData, Vector3D& weightedAngularVelocity, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  the rotation matrix of the marker from the rotation of the floating frame and the weighted rotations, as rotationsExponentialMap chooses
    void ComputeRotationMatrix(const Matrix3D& frameRotationMatrix, const Vector3D& weightedRotations, Matrix3D& rotationMatrix) const;

};


//! AUTO: the member functions that the declarations of CMarkerSuperElementRigid require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CMarkerSuperElementRigid::GetPosition), decltype(&CMarker::GetPosition)>::value, "CMarkerSuperElementRigid declares Position and must implement GetPosition; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerSuperElementRigid::GetVelocity), decltype(&CMarker::GetVelocity)>::value, "CMarkerSuperElementRigid declares Position and must implement GetVelocity; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerSuperElementRigid::ComputeMarkerData), decltype(&CMarker::ComputeMarkerData)>::value, "CMarkerSuperElementRigid declares Position and must implement ComputeMarkerData; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerSuperElementRigid::GetRotationMatrix), decltype(&CMarker::GetRotationMatrix)>::value, "CMarkerSuperElementRigid declares Orientation and must implement GetRotationMatrix; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerSuperElementRigid::GetAngularVelocity), decltype(&CMarker::GetAngularVelocity)>::value, "CMarkerSuperElementRigid declares Orientation and must implement GetAngularVelocity; the default of CMarker raises");
static_assert(!std::is_same<decltype(&CMarkerSuperElementRigid::GetAngularVelocityLocal), decltype(&CMarker::GetAngularVelocityLocal)>::value, "CMarkerSuperElementRigid declares Orientation and must implement GetAngularVelocityLocal; the default of CMarker raises");

#endif //#ifdef include once...
