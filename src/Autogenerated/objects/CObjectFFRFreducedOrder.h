/** ***********************************************************************************************
* @class        CObjectFFRFreducedOrderParameters
* @brief        Parameter class for CObjectFFRFreducedOrder
*
* @author       Gerstmayr Johannes, Zwölfer Andreas
* @date         2019-07-01 (generated)
* @date         2026-12-22  11:29:14 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTFFRFREDUCEDORDERPARAMETERS__H
#define COBJECTFFRFREDUCEDORDERPARAMETERS__H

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

//! AUTO: Parameters for class CObjectFFRFreducedOrderParameters
class CObjectFFRFreducedOrderParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: node numbers of rigid body node and NodeGenericODE2 for modal coordinates; the global nodal position needs to be reconstructed from the rigid-body motion of the reference frame, the modal coordinates and the mode basis
    PyMatrixContainer massMatrixReduced;          //!< AUTO: body-fixed and ONLY flexible coordinates part of reduced mass matrix; provided as MatrixContainer(sparse/dense matrix)
    PyMatrixContainer stiffnessMatrixReduced;     //!< AUTO: body-fixed and ONLY flexible coordinates part of reduced stiffness matrix; provided as MatrixContainer(sparse/dense matrix)
    PyMatrixContainer dampingMatrixReduced;       //!< AUTO: body-fixed and ONLY flexible coordinates part of reduced damping matrix; provided as MatrixContainer(sparse/dense matrix)
    Matrix geometricStiffnessMatrices;            //!< AUTO: the six reduced geometric stiffness matrices \f$\bar \Km_{\mathrm{G},k}\f$ of the load parameters \f$p_k = \omega_1^2,\, \omega_2^2,\, \omega_3^2,\, \omega_1\omega_2,\, \omega_2\omega_3,\, \omega_1\omega_3\f$, with the angular velocity \f$\LU{b}{\tomega}\f$ of the frame in body coordinates, stacked in this order, as `FEMmodel.ComputeGeometricStiffeningMatrices` computes them; they add the stress stiffening of the centrifugal prestress, see the equations of motion; empty: no geometric stiffening; ignored with `computeFFRFterms = False`
    Matrix parametricStiffnessMatrices;           //!< AUTO: the \f$n\f$ reduced stiffness matrices \f$\bar \Km_1, \ldots, \bar \Km_n\f$ of the powers \f$p, \ldots, p^n\f$ of the speed parameter \f$p = (\omega_\mathrm{a}/\Omega_\mathrm{ref})^2\f$, with \f$\omega_\mathrm{a} = \LU{b}{\av}\tp \LU{b}{\tomega}\f$ the spin about the body axis `parametricStiffnessAxis`, stacked in this order, as the matrices 1 to \f$n\f$ of `FEMmodel.ComputeParametricStiffeningMatrices`, whose matrix 0 is `stiffnessMatrixReduced`; they add the stiffness of a large centrifugal prestress fitted over the speed, see the equations of motion; empty: no parametric stiffening; ignored with `computeFFRFterms = False`
    Matrix parametricStiffnessOffsets;            //!< AUTO: the static offsets \f$\fv_1, \ldots, \fv_n\f$ of the powers \f$p, \ldots, p^n\f$ as rows, as the offsets 1 to \f$n\f$ of `FEMmodel.ComputeParametricStiffeningMatrices`, so that the reduced elastic force at the static centrifugal state is \f$\bar \Km(p)\tzeta - \fv(p)\f$; empty: no offset
    Real parametricStiffnessReferenceSpeed;       //!< AUTO: must be >= 0; the reference speed [SI:rad/s] of the speed parameter \f$p\f$ of `parametricStiffnessMatrices`, the largest speed of the fit; must be positive if `parametricStiffnessMatrices` is given
    Vector3D parametricStiffnessAxis;             //!< AUTO: the unit vector of the axis of rotation of the fit in body coordinates, about which the spin \f$\omega_\mathrm{a}\f$ of `parametricStiffnessMatrices` is measured
    PythonUserFunctionBase< std::function<StdVector(const MainSystem&,Real,Index,const StdVector&,const StdVector&)> > forceUserFunction;//!< AUTO: A Python user function which computes the generalized user force vector for the ABRV:ODE2 equations; see description below
    PythonUserFunctionBase< std::function<NumpyMatrix(const MainSystem&,Real,Index,const StdVector&,const StdVector&)> > massMatrixUserFunction;//!< AUTO: A Python user function which computes the TOTAL mass matrix (including reference node) and adds the local constant mass matrix; see description below
    bool computeFFRFterms;                        //!< AUTO: flag decides whether the standard ABRV:FFRF/ABRV:CMS terms are computed - the mass matrix, the stiffness and damping terms and the quadratic velocity vector; use this flag for a user-defined definition of these terms
    bool numericalJacobian;                       //!< AUTO: False: the object computes its ABRV:ODE2 Jacobian, in parallel with the other objects; True: the system differentiates the object numerically, serially, as with a forceUserFunction or a node other than Euler parameters and Tait-Bryan angles
    bool precomputeMarkerModes;                   //!< AUTO: True: MarkerSuperElementPosition and MarkerSuperElementRigid on this body compute their position, rotation and Jacobians from the weighted sums of the modes over their mesh nodes, which are computed once at Assemble, so that their work per evaluation grows with the number of modes only; False: from the mesh nodes on every evaluation, whose work grows with the number of mesh nodes of the marker times the number of modes; both agree up to round-off; with the best-fit rotation (useAlternativeApproach = 2) of a MarkerSuperElementRigid, the matrix of the polar decomposition is a weighted sum of the modes as well
    Matrix modeBasis;                             //!< AUTO: mode basis, which transforms reduced coordinates to (full) nodal coordinates, written as a single vector \f$[u_{x,n_0},\,u_{y,n_0},\,u_{z,n_0},\,\ldots,\,u_{x,n_n},\,u_{y,n_n},\,u_{z,n_n}]\tp\f$
    Matrix outputVariableModeBasis;               //!< AUTO: mode basis, which transforms reduced coordinates to output variables per mode and per node; \f$s_{OV}\f$ is the size of the output variable, e.g., 6 for stress modes (\f$S_{xx},...,S_{xy}\f$)
    OutputVariableType outputVariableTypeModeBasis;//!< AUTO: this must be the output variable type of the outputVariableModeBasis, e.g. exu.OutputVariableType.Stress
    Vector referencePositions;                    //!< AUTO: vector containing the reference positions of all flexible nodes, needed for graphics
    Matrix mPsiTildePsi;                          //!< AUTO: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface
    Matrix mPsiTildePsiTilde;                     //!< AUTO: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface
    Matrix mPhitTPsi;                             //!< AUTO: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface
    Matrix mPhitTPsiTilde;                        //!< AUTO: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface
    Matrix mXRefTildePsi;                         //!< AUTO: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface
    Matrix mXRefTildePsiTilde;                    //!< AUTO: special FFRFreducedOrder matrix, computed in ObjectFFRFreducedOrderInterface
    //! AUTO: default constructor with parameter initialization
    CObjectFFRFreducedOrderParameters()
    {
        nodeNumbers = ArrayIndex();
        massMatrixReduced = PyMatrixContainer();
        stiffnessMatrixReduced = PyMatrixContainer();
        dampingMatrixReduced = PyMatrixContainer();
        geometricStiffnessMatrices = Matrix();
        parametricStiffnessMatrices = Matrix();
        parametricStiffnessOffsets = Matrix();
        parametricStiffnessReferenceSpeed = 0.;
        parametricStiffnessAxis = Vector3D({0,0,1});
        forceUserFunction = 0;
        massMatrixUserFunction = 0;
        computeFFRFterms = true;
        numericalJacobian = false;
        precomputeMarkerModes = true;
        modeBasis = Matrix();
        outputVariableModeBasis = Matrix();
        outputVariableTypeModeBasis = OutputVariableType::_None;
        referencePositions = Vector();
        mPsiTildePsi = Matrix();
        mPsiTildePsiTilde = Matrix();
        mPhitTPsi = Matrix();
        mPhitTPsiTilde = Matrix();
        mXRefTildePsi = Matrix();
        mXRefTildePsiTilde = Matrix();
    };
};


/** ***********************************************************************************************
* @class        CObjectFFRFreducedOrder
* @brief        This object is used to represent modally reduced flexible bodies using the ABRV:FFRF and the ABRV:CMS. It can be used to model real-life mechanical systems imported from finite element codes or Python tools such as NETGEN/NGsolve, see the `FEMmodel` in [](#sec-fem-femmodel---init--). It contains a RigidBodyNode (always node 0) and a NodeGenericODE2 representing the modal coordinates. The object computes the mass matrix and the quadratic velocity vector of the ABRV:FFRF in C++ (`computeFFRFterms = True`); it is created with its nodes and markers by `mbs.CreateFFRFReducedOrderObject`, [](#sec-mainsystemextensions-createffrfreducedorderobject), or by `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder`, [](#sec-fem-objectffrfreducedorderinterface-addobjectffrfreducedorder). The user functions `UFmassFFRFreducedOrder` and `UFforceFFRFreducedOrder` of the FEM module compute the same terms in Python, about ten times slower, [](#sec-fem-objectffrfreducedorderinterface-addobjectffrfreducedorderwithuserfunctions).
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

//! AUTO: CObjectFFRFreducedOrder
class CObjectFFRFreducedOrder: public CObjectSuperElement // AUTO:
{
protected: // AUTO:
    CObjectFFRFreducedOrderParameters parameters; //! AUTO: contains all parameters for CObjectFFRFreducedOrder
    bool objectIsInitialized;                     //!< AUTO: ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, some internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    Real mass;                                    //!< AUTO: must be >= 0; total mass [SI:kg] of FFRFreducedOrder object
    Matrix3D inertia;                             //!< AUTO: inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body
    Vector3D centerOfMass;                        //!< AUTO: local position of center of mass (ABRV:COM)
    Matrix3D centerOfMassTilde;                   //!< AUTO: tilde matrix from local position of ABRV:COM; autocomputed during initialization
    mutable Vector tempUserFunctionForce;         //!< AUTO: temporary vector for UF force
    mutable ResizableVector tempCoordinates;      //!< AUTO: temporary vector containing coordinates
    mutable ResizableVector tempCoordinates_t;    //!< AUTO: temporary vector containing velocity coordinates
    mutable ResizableMatrix tempKronZetaI;        //!< AUTO: temporary coordinate dependent matrix
    mutable ResizableMatrix tempKronZetaI_t;      //!< AUTO: temporary coordinate dependent matrix
    mutable ResizableMatrix tempKronIZetaOmegaT;  //!< AUTO: temporary coordinate dependent matrix
    mutable ResizableMatrix tempMatrix;           //!< AUTO: temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    mutable ResizableMatrix tempMatrix2;          //!< AUTO: second temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    mutable ResizableVector tempVector;           //!< AUTO: temporary vector at computation of ODE2Lhs
    mutable ResizableVector tempVector2;          //!< AUTO: second temporary vector at computation of ODE2Lhs
    mutable ResizableVector tempQuadraticVelocity0;//!< AUTO: temporary vector of the quadratic velocity terms at the Jacobian (#3351)
    mutable ResizableVector tempQuadraticVelocity1;//!< AUTO: temporary vector of the perturbed quadratic velocity terms at the Jacobian (#3351)

public: // AUTO:
    static constexpr Index ffrfNodeDim = 3; //dimension of nodes (=displacement coordinates per node)
    static constexpr Index rigidBodyNodeNumber = 0; //node number of rigid body node (usually = 0)
    static constexpr Index genericNodeNumber = 1;//node number for modal coordinates
    //! AUTO: default constructor with parameter initialization
    CObjectFFRFreducedOrder()
    {
        objectIsInitialized = false;
        mass = 0.;
        inertia = EXUmath::unitMatrix3D;
        centerOfMass = Vector3D({0.,0.,0.});
        centerOfMassTilde = EXUmath::zeroMatrix3D;
        tempUserFunctionForce = Vector();
        tempCoordinates = ResizableVector();
        tempCoordinates_t = ResizableVector();
        tempKronZetaI = ResizableMatrix();
        tempKronZetaI_t = ResizableMatrix();
        tempKronIZetaOmegaT = ResizableMatrix();
        tempMatrix = ResizableMatrix();
        tempMatrix2 = ResizableMatrix();
        tempVector = ResizableVector();
        tempVector2 = ResizableVector();
        tempQuadraticVelocity0 = ResizableVector();
        tempQuadraticVelocity1 = ResizableVector();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectFFRFreducedOrderParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectFFRFreducedOrderParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.forceUserFunction);
        list.Append(&parameters.massMatrixUserFunction);
    }

    //! AUTO:  Write (Reference) access to:ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, some internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    void SetObjectIsInitialized(const bool& value) { objectIsInitialized = value; }
    //! AUTO:  Read (Reference) access to:ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, some internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    const bool& GetObjectIsInitialized() const { return objectIsInitialized; }
    //! AUTO:  Read (Reference) access to:ALWAYS set to False! flag used to correctly initialize all ABRV:FFRF matrices; as soon as this flag is False, some internal (constant) ABRV:FFRF matrices are recomputed during Assemble()
    bool& GetObjectIsInitialized() { return objectIsInitialized; }

    //! AUTO:  Write (Reference) access to:\f$m\f$total mass [SI:kg] of FFRFreducedOrder object
    void SetMass(const Real& value) { mass = value; }
    //! AUTO:  Read (Reference) access to:\f$m\f$total mass [SI:kg] of FFRFreducedOrder object
    const Real& GetMass() const { return mass; }
    //! AUTO:  Read (Reference) access to:\f$m\f$total mass [SI:kg] of FFRFreducedOrder object
    Real& GetMass() { return mass; }

    //! AUTO:  Write (Reference) access to:\f$\Jm_r \in \Rcal^{3 \times 3}\f$inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body
    void SetInertia(const Matrix3D& value) { inertia = value; }
    //! AUTO:  Read (Reference) access to:\f$\Jm_r \in \Rcal^{3 \times 3}\f$inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body
    const Matrix3D& GetInertia() const { return inertia; }
    //! AUTO:  Read (Reference) access to:\f$\Jm_r \in \Rcal^{3 \times 3}\f$inertia tensor [SI:kgm\f$^2\f$] of rigid body w.r.t. to the reference point of the body
    Matrix3D& GetInertia() { return inertia; }

    //! AUTO:  Write (Reference) access to:\f$\LU{b}{\bv}_{COM}\f$local position of center of mass (ABRV:COM)
    void SetCenterOfMass(const Vector3D& value) { centerOfMass = value; }
    //! AUTO:  Read (Reference) access to:\f$\LU{b}{\bv}_{COM}\f$local position of center of mass (ABRV:COM)
    const Vector3D& GetCenterOfMass() const { return centerOfMass; }
    //! AUTO:  Read (Reference) access to:\f$\LU{b}{\bv}_{COM}\f$local position of center of mass (ABRV:COM)
    Vector3D& GetCenterOfMass() { return centerOfMass; }

    //! AUTO:  Write (Reference) access to:\f$\LU{b}{\tilde \bv}_{COM}\f$tilde matrix from local position of ABRV:COM; autocomputed during initialization
    void SetCenterOfMassTilde(const Matrix3D& value) { centerOfMassTilde = value; }
    //! AUTO:  Read (Reference) access to:\f$\LU{b}{\tilde \bv}_{COM}\f$tilde matrix from local position of ABRV:COM; autocomputed during initialization
    const Matrix3D& GetCenterOfMassTilde() const { return centerOfMassTilde; }
    //! AUTO:  Read (Reference) access to:\f$\LU{b}{\tilde \bv}_{COM}\f$tilde matrix from local position of ABRV:COM; autocomputed during initialization
    Matrix3D& GetCenterOfMassTilde() { return centerOfMassTilde; }

    //! AUTO:  Write (Reference) access to:\f$\fv_{temp} \in \Rcal^{n_{ODE2}}\f$temporary vector for UF force
    void SetTempUserFunctionForce(const Vector& value) { tempUserFunctionForce = value; }
    //! AUTO:  Read (Reference) access to:\f$\fv_{temp} \in \Rcal^{n_{ODE2}}\f$temporary vector for UF force
    const Vector& GetTempUserFunctionForce() const { return tempUserFunctionForce; }
    //! AUTO:  Read (Reference) access to:\f$\fv_{temp} \in \Rcal^{n_{ODE2}}\f$temporary vector for UF force
    Vector& GetTempUserFunctionForce() { return tempUserFunctionForce; }

    //! AUTO:  Write (Reference) access to:\f$\pv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing coordinates
    void SetTempCoordinates(const ResizableVector& value) { tempCoordinates = value; }
    //! AUTO:  Read (Reference) access to:\f$\pv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing coordinates
    const ResizableVector& GetTempCoordinates() const { return tempCoordinates; }
    //! AUTO:  Read (Reference) access to:\f$\pv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing coordinates
    ResizableVector& GetTempCoordinates() { return tempCoordinates; }

    //! AUTO:  Write (Reference) access to:\f$\dot \pv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing velocity coordinates
    void SetTempCoordinates_t(const ResizableVector& value) { tempCoordinates_t = value; }
    //! AUTO:  Read (Reference) access to:\f$\dot \pv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing velocity coordinates
    const ResizableVector& GetTempCoordinates_t() const { return tempCoordinates_t; }
    //! AUTO:  Read (Reference) access to:\f$\dot \pv_{temp} \in \Rcal^{n\indf}\f$temporary vector containing velocity coordinates
    ResizableVector& GetTempCoordinates_t() { return tempCoordinates_t; }

    //! AUTO:  Write (Reference) access to:\f$(\tzeta \otimes \Im) \in \Rcal^{n\indf \times 3}\f$temporary coordinate dependent matrix
    void SetTempKronZetaI(const ResizableMatrix& value) { tempKronZetaI = value; }
    //! AUTO:  Read (Reference) access to:\f$(\tzeta \otimes \Im) \in \Rcal^{n\indf \times 3}\f$temporary coordinate dependent matrix
    const ResizableMatrix& GetTempKronZetaI() const { return tempKronZetaI; }
    //! AUTO:  Read (Reference) access to:\f$(\tzeta \otimes \Im) \in \Rcal^{n\indf \times 3}\f$temporary coordinate dependent matrix
    ResizableMatrix& GetTempKronZetaI() { return tempKronZetaI; }

    //! AUTO:  Write (Reference) access to:\f$(\tzeta \otimes \Im) \in \Rcal^{n\indf \times 3}\f$temporary coordinate dependent matrix
    void SetTempKronZetaI_t(const ResizableMatrix& value) { tempKronZetaI_t = value; }
    //! AUTO:  Read (Reference) access to:\f$(\tzeta \otimes \Im) \in \Rcal^{n\indf \times 3}\f$temporary coordinate dependent matrix
    const ResizableMatrix& GetTempKronZetaI_t() const { return tempKronZetaI_t; }
    //! AUTO:  Read (Reference) access to:\f$(\tzeta \otimes \Im) \in \Rcal^{n\indf \times 3}\f$temporary coordinate dependent matrix
    ResizableMatrix& GetTempKronZetaI_t() { return tempKronZetaI_t; }

    //! AUTO:  Write (Reference) access to:\f$(\Im_zeta \otimes \tomega)^T \in \Rcal^{n\indf \times 3 n\indf}\f$temporary coordinate dependent matrix
    void SetTempKronIZetaOmegaT(const ResizableMatrix& value) { tempKronIZetaOmegaT = value; }
    //! AUTO:  Read (Reference) access to:\f$(\Im_zeta \otimes \tomega)^T \in \Rcal^{n\indf \times 3 n\indf}\f$temporary coordinate dependent matrix
    const ResizableMatrix& GetTempKronIZetaOmegaT() const { return tempKronIZetaOmegaT; }
    //! AUTO:  Read (Reference) access to:\f$(\Im_zeta \otimes \tomega)^T \in \Rcal^{n\indf \times 3 n\indf}\f$temporary coordinate dependent matrix
    ResizableMatrix& GetTempKronIZetaOmegaT() { return tempKronIZetaOmegaT; }

    //! AUTO:  Write (Reference) access to:\f$\Xm_{temp}\f$temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    void SetTempMatrix(const ResizableMatrix& value) { tempMatrix = value; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp}\f$temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    const ResizableMatrix& GetTempMatrix() const { return tempMatrix; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp}\f$temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    ResizableMatrix& GetTempMatrix() { return tempMatrix; }

    //! AUTO:  Write (Reference) access to:\f$\Xm_{temp2}\f$second temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    void SetTempMatrix2(const ResizableMatrix& value) { tempMatrix2 = value; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp2}\f$second temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    const ResizableMatrix& GetTempMatrix2() const { return tempMatrix2; }
    //! AUTO:  Read (Reference) access to:\f$\Xm_{temp2}\f$second temporary matrix at several parts of computation MassMatrix, ODE2Lhs
    ResizableMatrix& GetTempMatrix2() { return tempMatrix2; }

    //! AUTO:  Write (Reference) access to:\f$\vv_{temp}\f$temporary vector at computation of ODE2Lhs
    void SetTempVector(const ResizableVector& value) { tempVector = value; }
    //! AUTO:  Read (Reference) access to:\f$\vv_{temp}\f$temporary vector at computation of ODE2Lhs
    const ResizableVector& GetTempVector() const { return tempVector; }
    //! AUTO:  Read (Reference) access to:\f$\vv_{temp}\f$temporary vector at computation of ODE2Lhs
    ResizableVector& GetTempVector() { return tempVector; }

    //! AUTO:  Write (Reference) access to:\f$\vv_{temp2}\f$second temporary vector at computation of ODE2Lhs
    void SetTempVector2(const ResizableVector& value) { tempVector2 = value; }
    //! AUTO:  Read (Reference) access to:\f$\vv_{temp2}\f$second temporary vector at computation of ODE2Lhs
    const ResizableVector& GetTempVector2() const { return tempVector2; }
    //! AUTO:  Read (Reference) access to:\f$\vv_{temp2}\f$second temporary vector at computation of ODE2Lhs
    ResizableVector& GetTempVector2() { return tempVector2; }

    //! AUTO:  Write (Reference) access to:temporary vector of the quadratic velocity terms at the Jacobian (#3351)
    void SetTempQuadraticVelocity0(const ResizableVector& value) { tempQuadraticVelocity0 = value; }
    //! AUTO:  Read (Reference) access to:temporary vector of the quadratic velocity terms at the Jacobian (#3351)
    const ResizableVector& GetTempQuadraticVelocity0() const { return tempQuadraticVelocity0; }
    //! AUTO:  Read (Reference) access to:temporary vector of the quadratic velocity terms at the Jacobian (#3351)
    ResizableVector& GetTempQuadraticVelocity0() { return tempQuadraticVelocity0; }

    //! AUTO:  Write (Reference) access to:temporary vector of the perturbed quadratic velocity terms at the Jacobian (#3351)
    void SetTempQuadraticVelocity1(const ResizableVector& value) { tempQuadraticVelocity1 = value; }
    //! AUTO:  Read (Reference) access to:temporary vector of the perturbed quadratic velocity terms at the Jacobian (#3351)
    const ResizableVector& GetTempQuadraticVelocity1() const { return tempQuadraticVelocity1; }
    //! AUTO:  Read (Reference) access to:temporary vector of the perturbed quadratic velocity terms at the Jacobian (#3351)
    ResizableVector& GetTempQuadraticVelocity1() { return tempQuadraticVelocity1; }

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

    //! AUTO:  the quadratic velocity vector of the FFRF terms at a given rotation, local angular velocity and Glocal_t theta_t (zero but for Tait-Bryan angles) of the reference frame, added to the left-hand side, for the left-hand side and its Jacobian (#3212)
    void ComputeQuadraticVelocityVector(const Matrix3D& A, const ConstSizeMatrix<12>& Glocal, const Vector3D& omega3D, const Vector3D& Glocal_tTheta_t, const LinkedDataVector& coordinatesFF, const LinkedDataVector& coordinatesFF_t, Vector& ode2Lhs) const;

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

    //! AUTO:  compute object coordinates composed from all nodal coordinates; does not include reference coordinates
    void ComputeObjectCoordinates(Vector& coordinates, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  compute object velocity coordinates composed from all nodal coordinates
    void ComputeObjectCoordinates_t(Vector& coordinates_t, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  initialize FFRFreducedOrder matrices
    void InitializeObject();

    //! AUTO:  compute coordinates for nodeNumber (without reference coordinates) from modeBasis (=multiplication of according part of mode Basis with modal coordinates)
    Vector3D GetMeshNodeCoordinates(Index nodeNumber, const Vector& coordinates) const;

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionForce(Vector& force, const MainSystemBase& mainSystem, Real t, const Vector& coordinates, const Vector& coordinates_t) const;

    //! AUTO:  call to user function implemented in separate file to avoid including pybind and MainSystem.h at too many places
    void EvaluateUserFunctionMassMatrix(Matrix& massMatrix, const MainSystemBase& mainSystem, Real t, const StdVector& coordinates, const StdVector& coordinates_t) const;

    //! AUTO:  always true, because ABRV:FFRF-based object; return according LOCAL node number
    virtual bool HasReferenceFrame(Index& localReferenceFrameNode) const override
    {
        localReferenceFrameNode = rigidBodyNodeNumber; return true;
    }

    //! AUTO:  return the number of mesh nodes, which is given according to the node reference positions
    virtual Index GetNumberOfMeshNodes() const override
    {
        return parameters.referencePositions.NumberOfItems()/3;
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

    //! AUTO:  the part of the interface of a superelement marker that depends only on the reference configuration, computed at Assemble (#3450)
    virtual void InitializeMarkerInterface(const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, bool computeRotation, Index rotationApproach, SuperElementMarkerInterface& markerInterface) const override;

    //! AUTO:  the weighted sum of the local positions of the mesh nodes of a superelement marker (#3450)
    virtual Vector3D GetMarkerLocalPosition(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, ConfigurationType configuration) const override;

    //! AUTO:  the weighted sum of the local velocities of the mesh nodes of a superelement marker (#3450)
    virtual Vector3D GetMarkerLocalVelocity(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, ConfigurationType configuration) const override;

    //! AUTO:  the weighted rotation of the mesh nodes of a MarkerSuperElementRigid, in the body frame (#3450)
    virtual Vector3D GetMarkerLocalRotation(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, ConfigurationType configuration) const override;

    //! AUTO:  the weighted angular velocity of the mesh nodes of a MarkerSuperElementRigid, in the body frame (#3450)
    virtual Vector3D GetMarkerLocalAngularVelocity(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, ConfigurationType configuration) const override;

    //! AUTO:  the best-fit rotation of the mesh nodes of a MarkerSuperElementRigid in the body frame and the inverse of its weighting matrix (#3606, #3612)
    virtual void GetMarkerLocalBestFitRotation(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, ConfigurationType configuration, Matrix3D& rotation, Matrix3D& weightingInverse) const override;

    //! AUTO:  the angular velocity of the best-fit rotation of the mesh nodes of a MarkerSuperElementRigid in the body frame (#3606, #3612)
    virtual Vector3D GetMarkerLocalBestFitAngularVelocity(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, ConfigurationType configuration) const override;

    //! AUTO:  get extended output variable types for multi-nodal objects with mesh nodes; some objects have meshNode-dependent OutputVariableTypes
    virtual OutputVariableType GetOutputVariableTypesSuperElement(Index meshNodeNumber) const override;

    //! AUTO:  get extended output variables for multi-nodal objects with mesh nodes
    virtual void GetOutputVariableSuperElement(OutputVariableType variableType, Index meshNodeNumber, ConfigurationType configuration, Vector& value) const override;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Coordinates +
            (Index64)OutputVariableType::Coordinates_t +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectFFRFreducedOrder require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectFFRFreducedOrder declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetPosition), decltype(&CObjectBody::GetPosition)>::value, "CObjectFFRFreducedOrder declares TranslationalVelocity_qt and must implement GetPosition; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetVelocity), decltype(&CObjectBody::GetVelocity)>::value, "CObjectFFRFreducedOrder declares TranslationalVelocity_qt and must implement GetVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetDisplacement), decltype(&CObjectBody::GetDisplacement)>::value, "CObjectFFRFreducedOrder declares TranslationalVelocity_qt and must implement GetDisplacement; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetRotationMatrix), decltype(&CObjectBody::GetRotationMatrix)>::value, "CObjectFFRFreducedOrder declares AngularVelocity_qt and must implement GetRotationMatrix; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetAngularVelocity), decltype(&CObjectBody::GetAngularVelocity)>::value, "CObjectFFRFreducedOrder declares AngularVelocity_qt and must implement GetAngularVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetAngularVelocityLocal), decltype(&CObjectBody::GetAngularVelocityLocal)>::value, "CObjectFFRFreducedOrder declares AngularVelocity_qt and must implement GetAngularVelocityLocal; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetLocalCenterOfMass), decltype(&CObjectBody::GetLocalCenterOfMass)>::value, "CObjectFFRFreducedOrder declares DisplacementMassIntegral_q and must implement GetLocalCenterOfMass; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetNumberOfMeshNodes), decltype(&CObjectSuperElement::GetNumberOfMeshNodes)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetNumberOfMeshNodes; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetMeshNode), decltype(&CObjectSuperElement::GetMeshNode)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetMeshNode; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetMeshNodeLocalPosition), decltype(&CObjectSuperElement::GetMeshNodeLocalPosition)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetMeshNodeLocalPosition; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetMeshNodeLocalVelocity), decltype(&CObjectSuperElement::GetMeshNodeLocalVelocity)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetMeshNodeLocalVelocity; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetMeshNodePosition), decltype(&CObjectSuperElement::GetMeshNodePosition)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetMeshNodePosition; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetMeshNodeVelocity), decltype(&CObjectSuperElement::GetMeshNodeVelocity)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetMeshNodeVelocity; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetAccessFunctionSuperElement), decltype(&CObjectSuperElement::GetAccessFunctionSuperElement)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetAccessFunctionSuperElement; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetOutputVariableTypesSuperElement), decltype(&CObjectSuperElement::GetOutputVariableTypesSuperElement)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetOutputVariableTypesSuperElement; the default of CObjectSuperElement raises");
static_assert(!std::is_same<decltype(&CObjectFFRFreducedOrder::GetOutputVariableSuperElement), decltype(&CObjectSuperElement::GetOutputVariableSuperElement)>::value, "CObjectFFRFreducedOrder declares SuperElement and must implement GetOutputVariableSuperElement; the default of CObjectSuperElement raises");

#endif //#ifdef include once...
