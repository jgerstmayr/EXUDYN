/** ***********************************************************************************************
* @class        CObjectFFRFParameters
* @brief        Parameter class for CObjectFFRF
*
* @author       Gerstmayr Johannes, Zwölfer Andreas
* @date         2019-07-01 (generated)
* @date         2026-12-11  08:38:35 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTFFRFPARAMETERS__H
#define COBJECTFFRFPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
#include <pybind11/numpy.h>//for NumpyMatrix
#include <pybind11/stl.h>//for NumpyMatrix
#include <pybind11/pybind11.h>
typedef py::array_t<Real> NumpyMatrix;
#include "Pymodules/PyMatrixContainer.h"//for some ABRV:FFRF matrices
class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h

//! AUTO: Parameters for class CObjectFFRFParameters
class CObjectFFRFParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: node numbers which provide the coordinates for the object (consecutively as provided in this list); the \f$(n_\mathrm{nf}+1)\f$ nodes represent the nodes of the FE mesh (except for node 0); the global nodal position needs to be reconstructed from the rigid-body motion of the reference frame
    PyMatrixContainer massMatrixFF;               //!< AUTO: body-fixed and ONLY flexible coordinates part of mass matrix of object given in Python numpy format (sparse (CSR) or dense, converted to sparse matrix); internally data is stored in triplet format
    PyMatrixContainer stiffnessMatrixFF;          //!< AUTO: body-fixed and ONLY flexible coordinates part of stiffness matrix of object in Python numpy format (sparse (CSR) or dense, converted to sparse matrix); internally data is stored in triplet format
    PyMatrixContainer dampingMatrixFF;            //!< AUTO: body-fixed and ONLY flexible coordinates part of damping matrix of object in Python numpy format (sparse (CSR) or dense, converted to sparse matrix); internally data is stored in triplet format
    Vector forceVector;                           //!< AUTO: generalized, force vector added to RHS; the rigid body part \f$\fv_r\f$ is directly applied to rigid body coordinates while the flexible part \f$\fv\indf\f$ is transformed from global to local coordinates; note that this force vector only allows to add gravity forces for bodies with ABRV:COM at the origin of the reference frame
    PythonUserFunctionBase< std::function<StdVector(const MainSystem&,Real,Index,const StdVector&,const StdVector&)> > forceUserFunction;//!< AUTO: A Python user function which computes the generalized user force vector for the ABRV:ODE2 equations; note the different coordinate systems for rigid body and flexible part; The function args are mbs, time, objectNumber, coordinates q (without reference values) and coordinate velocities q_t; see description below
    PythonUserFunctionBase< std::function<NumpyMatrix(const MainSystem&,Real,Index,const StdVector&,const StdVector&)> > massMatrixUserFunction;//!< AUTO: A Python user function which computes the TOTAL mass matrix (including reference node) and adds the local constant mass matrix; note the different coordinate systems as described in the ABRV:FFRF mass matrix; see description below
    bool computeFFRFterms;                        //!< AUTO: flag decides whether the standard ABRV:FFRF terms are computed; use this flag for user-defined definition of ABRV:FFRF terms in mass matrix and quadratic velocity vector
    bool sparseMassMatrix;                        //!< AUTO: True: the mass matrix is given to the solver as sparse triplets - the triplets of `massMatrixFF` and the nonzero entries of the coupling blocks -, which is much faster for larger meshes; False: as a dense matrix of all coordinates, whose size and work grow with the square of the number of mesh coordinates; the dense matrix is used anyway with a `massMatrixUserFunction`, with `computeFFRFterms` = False or with a dense `massMatrixFF`
    bool numericalJacobian;                       //!< AUTO: False: the object computes its ABRV:ODE2 Jacobian as sparse triplets - the stiffness, damping and mass matrices and the quadratic velocity terms by the mesh coordinates analytic, by the rotation parameters of the reference frame by local differences -, on Euler parameters and Tait-Bryan angles without a forceUserFunction; True: the system differentiates the object numerically, by all of its coordinates
    //! AUTO: default constructor with parameter initialization
    CObjectFFRFParameters()
    {
        nodeNumbers = ArrayIndex();
        massMatrixFF = PyMatrixContainer();
        stiffnessMatrixFF = PyMatrixContainer();
        dampingMatrixFF = PyMatrixContainer();
        forceVector = Vector();
        forceUserFunction = 0;
        massMatrixUserFunction = 0;
        computeFFRFterms = true;
        sparseMassMatrix = true;
        numericalJacobian = false;
    };
};


/** ***********************************************************************************************
* @class        CObjectFFRF
* @brief        This object is used to represent equations modelled by the ABRV:FFRF. It contains a RigidBodyNode (always node 0) and a list of other nodes representing the finite element nodes used in the ABRV:FFRF. Note that temporary matrices and vectors are subject of change in future. NOTE: Usually you SHOULD NOT USE THIS OBJECT - use the much more efficient ObjectFFRFreducedOrder object with modal reduction instead.
*
* @author       Gerstmayr Johannes, Zwölfer Andreas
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

//! AUTO: CObjectFFRF
class CObjectFFRF: public CObjectSuperElement // AUTO:
{
protected: // AUTO:
    CObjectFFRFParameters parameters; //! AUTO: contains all parameters for CObjectFFRF
    ArrayIndex coordinateIndexPerNode;            //!< AUTO: this list contains the local coordinate index for every node, which is needed, e.g., for markers; the list is generated automatically every time parameters have been changed
    bool objectIsInitialized;                     //!< AUTO: ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    Real mass;                                    //!< AUTO: must be >= 0; total mass [SI:kg] of ABRV:FFRF object, auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    Matrix3D inertia;                             //!< AUTO: inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body, auto-computed from the mass matrix \f$\LU{b}{\Mm}\f$
    Vector3D centerOfMass;                        //!< AUTO: local position of center of mass (ABRV:COM); auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    Matrix PHItTM;                                //!< AUTO: projector matrix; may be removed in future
    Vector referencePositions;                    //!< AUTO: vector containing the reference positions of all flexible nodes
    mutable Vector tempVector;                    //!< AUTO: temporary vector
    mutable Vector tempCoordinates;               //!< AUTO: temporary vector containing coordinates
    mutable ResizableVector tempUserFunctionForce;//!< AUTO: the force of the user function, kept between the calls (#3006)
    mutable Vector tempCoordinates_t;             //!< AUTO: temporary vector containing velocity coordinates
    mutable ResizableVector tempPositionsFF;      //!< AUTO: temporary vector of the local positions of the mesh nodes at the Jacobian (#3447)
    mutable ResizableVector tempFrameTerms0;      //!< AUTO: temporary vector of the terms of ComputeFrameTerms at the Jacobian (#3447)
    mutable ResizableVector tempFrameTerms1;      //!< AUTO: temporary vector of the terms of ComputeFrameTerms at a changed rotation, at the Jacobian (#3447)
    mutable Matrix tempRefPosSkew;                //!< AUTO: temporary matrix with skew symmetric local (deformed) node positions
    mutable Matrix tempVelSkew;                   //!< AUTO: temporary matrix with skew symmetric local node velocities
    mutable ResizableMatrix tempMatrix;           //!< AUTO: temporary matrix
    mutable ResizableMatrix tempMatrix2;          //!< AUTO: other temporary matrix

public: // AUTO:
    static constexpr Index ffrfNodeDim = 3; //dimension of nodes (=displacement coordinates per node)
    static constexpr Index rigidBodyNodeNumber  = 0; //number of rigid body node (usually = 0)
    //! AUTO: default constructor with parameter initialization
    CObjectFFRF()
    {
        coordinateIndexPerNode = ArrayIndex();
        objectIsInitialized = false;
        mass = 0.;
        inertia = EXUmath::unitMatrix3D;
        centerOfMass = Vector3D({0.,0.,0.});
        PHItTM = Matrix();
        referencePositions = Vector();
        tempVector = Vector();
        tempCoordinates = Vector();
        tempUserFunctionForce = ResizableVector();
        tempCoordinates_t = Vector();
        tempPositionsFF = ResizableVector();
        tempFrameTerms0 = ResizableVector();
        tempFrameTerms1 = ResizableVector();
        tempRefPosSkew = Matrix();
        tempVelSkew = Matrix();
        tempMatrix = ResizableMatrix();
        tempMatrix2 = ResizableMatrix();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectFFRFParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectFFRFParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.forceUserFunction);
        list.Append(&parameters.massMatrixUserFunction);
    }

    //! AUTO:  Write (Reference) access to:this list contains the local coordinate index for every node, which is needed, e.g., for markers; the list is generated automatically every time parameters have been changed
    void SetCoordinateIndexPerNode(const ArrayIndex& value) { coordinateIndexPerNode = value; }
    //! AUTO:  Read (Reference) access to:this list contains the local coordinate index for every node, which is needed, e.g., for markers; the list is generated automatically every time parameters have been changed
    const ArrayIndex& GetCoordinateIndexPerNode() const { return coordinateIndexPerNode; }
    //! AUTO:  Read (Reference) access to:this list contains the local coordinate index for every node, which is needed, e.g., for markers; the list is generated automatically every time parameters have been changed
    ArrayIndex& GetCoordinateIndexPerNode() { return coordinateIndexPerNode; }

    //! AUTO:  Write (Reference) access to:ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    void SetObjectIsInitialized(const bool& value) { objectIsInitialized = value; }
    //! AUTO:  Read (Reference) access to:ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    const bool& GetObjectIsInitialized() const { return objectIsInitialized; }
    //! AUTO:  Read (Reference) access to:ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    bool& GetObjectIsInitialized() { return objectIsInitialized; }

    //! AUTO:  Write (Reference) access to:\f$m\f$total mass [SI:kg] of ABRV:FFRF object, auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    void SetMass(const Real& value) { mass = value; }
    //! AUTO:  Read (Reference) access to:\f$m\f$total mass [SI:kg] of ABRV:FFRF object, auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    const Real& GetMass() const { return mass; }
    //! AUTO:  Read (Reference) access to:\f$m\f$total mass [SI:kg] of ABRV:FFRF object, auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    Real& GetMass() { return mass; }

    //! AUTO:  Write (Reference) access to:\f$J_r \in \Rcal^{3 \times 3}\f$inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body, auto-computed from the mass matrix \f$\LU{b}{\Mm}\f$
    void SetInertia(const Matrix3D& value) { inertia = value; }
    //! AUTO:  Read (Reference) access to:\f$J_r \in \Rcal^{3 \times 3}\f$inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body, auto-computed from the mass matrix \f$\LU{b}{\Mm}\f$
    const Matrix3D& GetInertia() const { return inertia; }
    //! AUTO:  Read (Reference) access to:\f$J_r \in \Rcal^{3 \times 3}\f$inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body, auto-computed from the mass matrix \f$\LU{b}{\Mm}\f$
    Matrix3D& GetInertia() { return inertia; }

    //! AUTO:  Write (Reference) access to:\f$\LU{b}{\bv}_{COM}\f$local position of center of mass (ABRV:COM); auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    void SetCenterOfMass(const Vector3D& value) { centerOfMass = value; }
    //! AUTO:  Read (Reference) access to:\f$\LU{b}{\bv}_{COM}\f$local position of center of mass (ABRV:COM); auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    const Vector3D& GetCenterOfMass() const { return centerOfMass; }
    //! AUTO:  Read (Reference) access to:\f$\LU{b}{\bv}_{COM}\f$local position of center of mass (ABRV:COM); auto-computed from mass matrix \f$\LU{b}{\Mm}\f$
    Vector3D& GetCenterOfMass() { return centerOfMass; }

    //! AUTO:  Write (Reference) access to:\f$\tPhi\indt\tp \in \Rcal^{n\indf \times 3}\f$projector matrix; may be removed in future
    void SetPHItTM(const Matrix& value) { PHItTM = value; }
    //! AUTO:  Read (Reference) access to:\f$\tPhi\indt\tp \in \Rcal^{n\indf \times 3}\f$projector matrix; may be removed in future
    const Matrix& GetPHItTM() const { return PHItTM; }
    //! AUTO:  Read (Reference) access to:\f$\tPhi\indt\tp \in \Rcal^{n\indf \times 3}\f$projector matrix; may be removed in future
    Matrix& GetPHItTM() { return PHItTM; }

    //! AUTO:  Write (Reference) access to:\f$\xv\cRef \in \Rcal^{n\indf}\f$vector containing the reference positions of all flexible nodes
    void SetReferencePositions(const Vector& value) { referencePositions = value; }
    //! AUTO:  Read (Reference) access to:\f$\xv\cRef \in \Rcal^{n\indf}\f$vector containing the reference positions of all flexible nodes
    const Vector& GetReferencePositions() const { return referencePositions; }
    //! AUTO:  Read (Reference) access to:\f$\xv\cRef \in \Rcal^{n\indf}\f$vector containing the reference positions of all flexible nodes
    Vector& GetReferencePositions() { return referencePositions; }

    //! AUTO:  Write (Reference) access to:\f$\vv_{temp} \in \Rcal^{n\indf}\f$temporary vector
    void SetTempVector(const Vector& value) { tempVector = value; }
    //! AUTO:  Read (Reference) access to:\f$\vv_{temp} \in \Rcal^{n\indf}\f$temporary vector
    const Vector& GetTempVector() const { return tempVector; }
    //! AUTO:  Read (Reference) access to:\f$\vv_{temp} \in \Rcal^{n\indf}\f$temporary vector
    Vector& GetTempVector() { return tempVector; }

    //! AUTO:  Write (Reference) access to:\f$\cv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing coordinates
    void SetTempCoordinates(const Vector& value) { tempCoordinates = value; }
    //! AUTO:  Read (Reference) access to:\f$\cv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing coordinates
    const Vector& GetTempCoordinates() const { return tempCoordinates; }
    //! AUTO:  Read (Reference) access to:\f$\cv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing coordinates
    Vector& GetTempCoordinates() { return tempCoordinates; }

    //! AUTO:  Write (Reference) access to:\f$\fv_{temp} \in \Rcal^{n}\f$the force of the user function, kept between the calls (#3006)
    void SetTempUserFunctionForce(const ResizableVector& value) { tempUserFunctionForce = value; }
    //! AUTO:  Read (Reference) access to:\f$\fv_{temp} \in \Rcal^{n}\f$the force of the user function, kept between the calls (#3006)
    const ResizableVector& GetTempUserFunctionForce() const { return tempUserFunctionForce; }
    //! AUTO:  Read (Reference) access to:\f$\fv_{temp} \in \Rcal^{n}\f$the force of the user function, kept between the calls (#3006)
    ResizableVector& GetTempUserFunctionForce() { return tempUserFunctionForce; }

    //! AUTO:  Write (Reference) access to:\f$\dot \cv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing velocity coordinates
    void SetTempCoordinates_t(const Vector& value) { tempCoordinates_t = value; }
    //! AUTO:  Read (Reference) access to:\f$\dot \cv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing velocity coordinates
    const Vector& GetTempCoordinates_t() const { return tempCoordinates_t; }
    //! AUTO:  Read (Reference) access to:\f$\dot \cv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing velocity coordinates
    Vector& GetTempCoordinates_t() { return tempCoordinates_t; }

    //! AUTO:  Write (Reference) access to:temporary vector of the local positions of the mesh nodes at the Jacobian (#3447)
    void SetTempPositionsFF(const ResizableVector& value) { tempPositionsFF = value; }
    //! AUTO:  Read (Reference) access to:temporary vector of the local positions of the mesh nodes at the Jacobian (#3447)
    const ResizableVector& GetTempPositionsFF() const { return tempPositionsFF; }
    //! AUTO:  Read (Reference) access to:temporary vector of the local positions of the mesh nodes at the Jacobian (#3447)
    ResizableVector& GetTempPositionsFF() { return tempPositionsFF; }

    //! AUTO:  Write (Reference) access to:temporary vector of the terms of ComputeFrameTerms at the Jacobian (#3447)
    void SetTempFrameTerms0(const ResizableVector& value) { tempFrameTerms0 = value; }
    //! AUTO:  Read (Reference) access to:temporary vector of the terms of ComputeFrameTerms at the Jacobian (#3447)
    const ResizableVector& GetTempFrameTerms0() const { return tempFrameTerms0; }
    //! AUTO:  Read (Reference) access to:temporary vector of the terms of ComputeFrameTerms at the Jacobian (#3447)
    ResizableVector& GetTempFrameTerms0() { return tempFrameTerms0; }

    //! AUTO:  Write (Reference) access to:temporary vector of the terms of ComputeFrameTerms at a changed rotation, at the Jacobian (#3447)
    void SetTempFrameTerms1(const ResizableVector& value) { tempFrameTerms1 = value; }
    //! AUTO:  Read (Reference) access to:temporary vector of the terms of ComputeFrameTerms at a changed rotation, at the Jacobian (#3447)
    const ResizableVector& GetTempFrameTerms1() const { return tempFrameTerms1; }
    //! AUTO:  Read (Reference) access to:temporary vector of the terms of ComputeFrameTerms at a changed rotation, at the Jacobian (#3447)
    ResizableVector& GetTempFrameTerms1() { return tempFrameTerms1; }

    //! AUTO:  Write (Reference) access to:\f$\tilde\pv\indf \in \Rcal^{n\indf \times 3}\f$temporary matrix with skew symmetric local (deformed) node positions
    void SetTempRefPosSkew(const Matrix& value) { tempRefPosSkew = value; }
    //! AUTO:  Read (Reference) access to:\f$\tilde\pv\indf \in \Rcal^{n\indf \times 3}\f$temporary matrix with skew symmetric local (deformed) node positions
    const Matrix& GetTempRefPosSkew() const { return tempRefPosSkew; }
    //! AUTO:  Read (Reference) access to:\f$\tilde\pv\indf \in \Rcal^{n\indf \times 3}\f$temporary matrix with skew symmetric local (deformed) node positions
    Matrix& GetTempRefPosSkew() { return tempRefPosSkew; }

    //! AUTO:  Write (Reference) access to:\f$\dot{\tilde\cv}\indf \in \Rcal^{n\indf \times 3}\f$temporary matrix with skew symmetric local node velocities
    void SetTempVelSkew(const Matrix& value) { tempVelSkew = value; }
    //! AUTO:  Read (Reference) access to:\f$\dot{\tilde\cv}\indf \in \Rcal^{n\indf \times 3}\f$temporary matrix with skew symmetric local node velocities
    const Matrix& GetTempVelSkew() const { return tempVelSkew; }
    //! AUTO:  Read (Reference) access to:\f$\dot{\tilde\cv}\indf \in \Rcal^{n\indf \times 3}\f$temporary matrix with skew symmetric local node velocities
    Matrix& GetTempVelSkew() { return tempVelSkew; }

    //! AUTO:  Write (Reference) access to:\f$\Xm_{temp} \in \Rcal^{n\indf \times 3}\f$temporary matrix
    void SetTempMatrix(const ResizableMatrix& value) { tempMatrix = value; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp} \in \Rcal^{n\indf \times 3}\f$temporary matrix
    const ResizableMatrix& GetTempMatrix() const { return tempMatrix; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp} \in \Rcal^{n\indf \times 3}\f$temporary matrix
    ResizableMatrix& GetTempMatrix() { return tempMatrix; }

    //! AUTO:  Write (Reference) access to:\f$\Xm_{temp2} \in \Rcal^{n\indf \times 4}\f$other temporary matrix
    void SetTempMatrix2(const ResizableMatrix& value) { tempMatrix2 = value; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp2} \in \Rcal^{n\indf \times 4}\f$other temporary matrix
    const ResizableMatrix& GetTempMatrix2() const { return tempMatrix2; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp2} \in \Rcal^{n\indf \times 4}\f$other temporary matrix
    ResizableMatrix& GetTempMatrix2() { return tempMatrix2; }

    //! AUTO:  no PotentialEnergy while a user function defines the force (#2202)
    virtual bool PotentialEnergyAvailable() const override
    {
        return !parameters.forceUserFunction;
    }

    //! AUTO:  return true, if object has a computation user function
    virtual bool HasUserFunction() const override
    {
        return (parameters.forceUserFunction!=0) || (parameters.massMatrixUserFunction!=0);
    }

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override;

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  the terms of the left-hand side that depend on the rotation of the reference frame - the quadratic velocity vector and the forceVector -, at the rotation, local angular velocity and Glocal_t theta_t (zero but for Tait-Bryan angles) of the reference frame and the local positions and velocities of the mesh nodes, added to ode2Lhs; for the left-hand side and its Jacobian (#3447)
    void ComputeFrameTerms(const Matrix3D& A, const ConstSizeMatrix<12>& Glocal, const Vector3D& omega3D, const Vector3D& Glocal_tTheta_t, const VectorBase<Real>& positionsFF, const VectorBase<Real>& velocitiesFF, Vector& ode2Lhs) const;

    //! AUTO:  Flags to determine, which access (forces, moments, connectors, ...) to object are possible
    virtual AccessFunctionType GetAccessFunctionTypes() const override
    {
        return (AccessFunctionType)((Index)AccessFunctionType::TranslationalVelocity_qt + (Index)AccessFunctionType::AngularVelocity_qt + (Index)AccessFunctionType::DisplacementMassIntegral_q + (Index)AccessFunctionType::SuperElement);
    }

    //! AUTO:  the position Jacobian d(v)/d(q_t) at localPosition, 3 x n
    virtual void GetPositionJacobian(const Vector3D& localPosition, Matrix& value) const override;

    //! AUTO:  the rotation Jacobian d(omega)/d(q_t), omega global, 3 x n
    virtual void GetRotationJacobian(const Vector3D& localPosition, Matrix& value) const override;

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

    //! AUTO:  return configuration dependent local (=body-fixed) angular velocity of node; returns always a 3D Vector, independent of 2D or 3D object; for rigid bodies, the argument localPosition has no effect
    virtual Vector3D GetAngularVelocityLocal(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the local position of the center of mass, needed for massProportionalLoad; this is only the reference-frame part!
    virtual Vector3D GetLocalCenterOfMass() const override
    {
        return centerOfMass;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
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

    //! AUTO:  number of ABRV:ODE2 coordinates; needed for object?
    virtual Index GetODE2Size() const override;

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::MultiNoded + (Index)CObjectType::SuperElement);
    }

    //! AUTO:  return true if object has time and coordinate independent (=constant) mass matrix
    virtual bool HasConstantMassMatrix() const override
    {
        return false;
    }

    //! AUTO:  This flag is reset upon change of parameters; says that the vector of coordinate indices has changed
    virtual void ParametersHaveChanged() override
    {
        objectIsInitialized = false;
    }

    //! AUTO:  operations done after Assemble()
    virtual void PostAssemble() override
    {
        InitializeObject();
    }

    //! AUTO:  read access to coordinate index array
    virtual Index GetLocalODE2CoordinateIndexPerNode(Index localNode) const override
    {
        return coordinateIndexPerNode[localNode];
    }

    //! AUTO:  compute object coordinates composed from all nodal coordinates; does not include reference coordinates
    void ComputeObjectCoordinates(Vector& coordinates, Vector& coordinates_t, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  compute object acceleration coordinates composed from all nodal coordinates
    void ComputeObjectCoordinates_tt(Vector& coordinates_tt, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  initialize coordinateIndexPerNode array
    void InitializeObject();

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionForce(Vector& force, const MainSystemBase& mainSystem, Real t, const Vector& coordinates, const Vector& coordinates_t) const;

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionMassMatrix(Matrix& massMatrix, const MainSystemBase& mainSystem, Real t, const StdVector& coordinates, const StdVector& coordinates_t) const;

    //! AUTO:  always true, because ObjectFFRF; return according LOCAL node number
    virtual bool HasReferenceFrame(Index& localReferenceFrameNode) const override
    {
        localReferenceFrameNode = rigidBodyNodeNumber; return true;
    }

    //! AUTO:  return the number of mesh nodes, which is 1 less than the number of nodes (but different in other SuperElements)
    virtual Index GetNumberOfMeshNodes() const override
    {
        return GetNumberOfNodes()-1;
    }

    //! AUTO:  return the mesh node pointer; for consistency checks
    virtual CNodeODE2* GetMeshNode(Index meshNodeNumber) const override;

    //! AUTO:  return the (local) position of a mesh node according to configuration type; use Configuration.Reference to access the mesh reference position; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeLocalPosition(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (local) velocity of a mesh node according to configuration type; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeLocalVelocity(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (local) acceleration of a mesh node according to configuration type; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeLocalAcceleration(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) position of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodePosition(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) velocity of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeVelocity(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) acceleration of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeAcceleration(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the position or rotation Jacobian of a MarkerSuperElementPosition or MarkerSuperElementRigid on the mesh nodes meshNodeNumbers with weightingFactors and the interface computed at Assemble (#3450); for details see the CObjectSuperElement header file
    virtual void GetAccessFunctionSuperElement(AccessFunctionType accessType, const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, const Vector3D& localOffset, const Matrix3D& rotTangentCorrection, Matrix& value) const override;

    //! AUTO:  get extended output variable types for multi-nodal objects with mesh nodes; some objects have meshNode-dependent OutputVariableTypes
    virtual OutputVariableType GetOutputVariableTypesSuperElement(Index meshNodeNumber) const override;

    //! AUTO:  get extended output variables for multi-nodal objects with mesh nodes
    virtual void GetOutputVariableSuperElement(OutputVariableType variableType, Index meshNodeNumber, ConfigurationType configuration, Vector& value) const override;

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


//! AUTO: the member functions that the declarations of CObjectFFRF require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectFFRF::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectFFRF declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetPosition), decltype(&CObjectBody::GetPosition)>::value, "CObjectFFRF declares TranslationalVelocity_qt and must implement GetPosition; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetVelocity), decltype(&CObjectBody::GetVelocity)>::value, "CObjectFFRF declares TranslationalVelocity_qt and must implement GetVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetDisplacement), decltype(&CObjectBody::GetDisplacement)>::value, "CObjectFFRF declares TranslationalVelocity_qt and must implement GetDisplacement; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetRotationMatrix), decltype(&CObjectBody::GetRotationMatrix)>::value, "CObjectFFRF declares AngularVelocity_qt and must implement GetRotationMatrix; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetAngularVelocity), decltype(&CObjectBody::GetAngularVelocity)>::value, "CObjectFFRF declares AngularVelocity_qt and must implement GetAngularVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetAngularVelocityLocal), decltype(&CObjectBody::GetAngularVelocityLocal)>::value, "CObjectFFRF declares AngularVelocity_qt and must implement GetAngularVelocityLocal; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetLocalCenterOfMass), decltype(&CObjectBody::GetLocalCenterOfMass)>::value, "CObjectFFRF declares DisplacementMassIntegral_q and must implement GetLocalCenterOfMass; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetNumberOfMeshNodes), decltype(&CObjectSuperElement::GetNumberOfMeshNodes)>::value, "CObjectFFRF declares SuperElement and must implement GetNumberOfMeshNodes; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetMeshNode), decltype(&CObjectSuperElement::GetMeshNode)>::value, "CObjectFFRF declares SuperElement and must implement GetMeshNode; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetMeshNodeLocalPosition), decltype(&CObjectSuperElement::GetMeshNodeLocalPosition)>::value, "CObjectFFRF declares SuperElement and must implement GetMeshNodeLocalPosition; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetMeshNodeLocalVelocity), decltype(&CObjectSuperElement::GetMeshNodeLocalVelocity)>::value, "CObjectFFRF declares SuperElement and must implement GetMeshNodeLocalVelocity; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetMeshNodePosition), decltype(&CObjectSuperElement::GetMeshNodePosition)>::value, "CObjectFFRF declares SuperElement and must implement GetMeshNodePosition; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetMeshNodeVelocity), decltype(&CObjectSuperElement::GetMeshNodeVelocity)>::value, "CObjectFFRF declares SuperElement and must implement GetMeshNodeVelocity; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetAccessFunctionSuperElement), decltype(&CObjectSuperElement::GetAccessFunctionSuperElement)>::value, "CObjectFFRF declares SuperElement and must implement GetAccessFunctionSuperElement; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetOutputVariableTypesSuperElement), decltype(&CObjectSuperElement::GetOutputVariableTypesSuperElement)>::value, "CObjectFFRF declares SuperElement and must implement GetOutputVariableTypesSuperElement; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRF::GetOutputVariableSuperElement), decltype(&CObjectSuperElement::GetOutputVariableSuperElement)>::value, "CObjectFFRF declares SuperElement and must implement GetOutputVariableSuperElement; the default of CObjectSuperElement raises");

#endif //#ifdef include once...
