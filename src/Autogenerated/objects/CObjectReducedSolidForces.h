/** ***********************************************************************************************
* @class        CObjectReducedSolidForcesParameters
* @brief        Parameter class for CObjectReducedSolidForces
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-12  20:09:55 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTREDUCEDSOLIDFORCESPARAMETERS__H
#define COBJECTREDUCEDSOLIDFORCESPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Solids/SolidKernel.h" //the element formulas, shared with ObjectSolidFEM

//! AUTO: Parameters for class CObjectReducedSolidForcesParameters
class CObjectReducedSolidForcesParameters // AUTO:
{
public: // AUTO:
    Index nodeNumber;                             //!< AUTO: the NodeGenericODE2 of the \f$m\f$ modal coordinates \f$\qv\f$ of the reduced body, which the item shares with it
    Matrix referencePositions;                    //!< AUTO: the reference positions of the nodes of the elements in the frame of the body, one row of 3 per node
    Matrix modeBasis;                             //!< AUTO: the rows of the mode basis \f$\boldsymbol{\Psi}\f$ of the reduced body at the nodes of referencePositions, 3 rows (x, y, z) per node in their order, \f$m\f$ columns
    MatrixI elementNodes;                         //!< AUTO: the sampled elements, one per row, the numbers of their nodes in referencePositions in the node order of Abaqus, followed by -1 up to the columns of the matrix for elements of several types; the number of its nodes gives the type of an element: 4 (Tet4), 10 (Tet10), 8 (Hex8), 20 (Hex20), 6 (Wedge6), 15 (Wedge15) or 5 (Pyramid5)
    Vector elementWeights;                        //!< AUTO: the positive weight of each element, in the order of the rows of elementNodes
    ArrayIndex materialNumbers;                   //!< AUTO: the material items, at least one, each with an elastic solid law; their damping and thermal expansion are not used
    ArrayIndex elementMaterials;                  //!< AUTO: per element, in the order of the rows of elementNodes, the index of its material in materialNumbers; empty: all elements have materialNumbers[0]
    Index numberOfIntegrationPoints;              //!< AUTO: must be >= 0; the points of the integration of the forces per element, as in ObjectSolidFEM: 0 the default rule of the type of each element, or its full rule with enforceFullIntegration; or one of the numbers of the type, which must be one of every type of the elements
    bool enforceFullIntegration;                  //!< AUTO: False: the forces with the default rule of the type, the reduced rule \f$2 \times 2 \times 2\f$ of Hex20 and the full rule of the other types; True: with the full rule of every type, as in ObjectSolidFEM
    //! AUTO: default constructor with parameter initialization
    CObjectReducedSolidForcesParameters()
    {
        nodeNumber = EXUstd::InvalidIndex;
        referencePositions = Matrix();
        modeBasis = Matrix();
        elementNodes = MatrixI();
        elementWeights = Vector();
        materialNumbers = ArrayIndex();
        elementMaterials = ArrayIndex();
        numberOfIntegrationPoints = 0;
        enforceFullIntegration = false;
    };
};


/** ***********************************************************************************************
* @class        CObjectReducedSolidForces
* @brief        The elastic force of a geometrically nonlinear reduced body by energy-conserving sampling and weighting (ECSW): a few solid elements of its mesh with positive weights, evaluated at the displacements of the mode basis of their nodes and projected on it, acting on the modal coordinates of the reduced body; the whole elastic force of an `ObjectFFRFreducedOrder` with `stiffnessMatrixReduced` zero, for every elastic material of the solid elements.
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

//! AUTO: CObjectReducedSolidForces
class CObjectReducedSolidForces: public CObjectBody // AUTO:
{
protected: // AUTO:
    typedef Solids::ElementVector ElementVector;
    typedef Solids::ElementMatrix ElementMatrix;
    mutable bool precomputed = false; //!< the reference data of the elements is computed
    mutable std::vector<Index> precomputedCounters; //!< the change counters of the materials of the reference data
    //! per element its nodes, its integration points and where its data starts in the arrays below
    struct ElementLayout
    {
        Index nodes; //!< the nodes, the entries of its row of elementNodes before the -1 padding, which give its type
        Index points; //!< the integration points of the forces
        size_t point; //!< its first value in weights
        size_t gradient; //!< its first value in gradients, points x nodes x 3
        size_t mode; //!< its first value in elementModes, 3 nodes x m
    };
    mutable std::vector<ElementLayout> elementLayout; //!< per element, computed in PreCompute
    mutable std::vector<Real> gradients; //!< per element, integration point and node the reference gradient of the shape function
    mutable std::vector<Real> weights; //!< per element and integration point its weight times det J0
    mutable std::vector<Real> elementModes; //!< per element the rows of modeBasis of its nodes, 3 nodes x m, row by row
    CObjectReducedSolidForcesParameters parameters; //! AUTO: contains all parameters for CObjectReducedSolidForces

public: // AUTO:
    //! the number of elements, the rows of elementNodes
    Index NumberOfElements() const { return parameters.elementNodes.NumberOfRows(); }
    //! the nodes of an element, the entries of its row of elementNodes before the -1 padding, which give its type
    Index RowNodeCount(Index element) const
    {
        Index n = parameters.elementNodes.NumberOfColumns();
        while (n > 0 && parameters.elementNodes(element, n - 1) == -1) { n--; }
        return n;
    }
    //! the integration points of the forces of an element of nNodes nodes, by numberOfIntegrationPoints and enforceFullIntegration
    Index ElementPoints(Index nNodes) const { return Solids::NumberOfPoints(nNodes, parameters.numberOfIntegrationPoints, parameters.enforceFullIntegration); }
    //! the material item of element e, by elementMaterials and materialNumbers, checked
    const CMaterial& GetMaterial(Index element) const;
    //! the modal coordinates q of the node in a configuration
    void ModalCoordinates(ConfigurationType configuration, Vector& q) const;
    //! the force sum_e w_e Psi_e^T f_e(Psi_e q) of the elements, m values; with jacobian != nullptr also its derivative
    //! by q, m x m, and with energy != nullptr the strain energy sum_e w_e U_e(Psi_e q)
    void ReducedForces(const Vector& q, Vector& force, ResizableMatrix* jacobian, Real* energy) const;

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectReducedSolidForcesParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectReducedSolidForcesParameters& GetParameters() const { return parameters; }

    //! AUTO:  the reference data of the elements is computed by PreCompute, before the parallel loops
    virtual bool HasPreCompute() const override
    {
        return true;
    }

    //! AUTO:  the reference data of the elements and their rows of the mode basis; computed again if a material changed; inside a parallel loop it is only read
    virtual void PreCompute() const override;

    //! AUTO:  add the mass matrix times the accelerations of the body, taken from systemAccelerations by ltg, to localODE2Lhs, without forming the mass matrix; false: not available, the caller multiplies the mass matrix (#3500)
    virtual bool AddMassTimesAcceleration(const Vector& systemAccelerations, const ArrayIndex& ltg, Vector& localODE2Lhs) const override
    {
        return true;
    }

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_function);
    }

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  Flags to determine, which access (forces, moments, connectors, ...) to object are possible
    virtual AccessFunctionType GetAccessFunctionTypes() const override
    {
        return AccessFunctionType::_None;
    }

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableBody(OutputVariableType variableType, const Vector3D& localPosition, ConfigurationType configuration, Vector& value) const override;

    //! AUTO:  return the local position of the center of mass, needed for equations of motion and for massProportionalLoad
    virtual Vector3D GetLocalCenterOfMass() const override
    {
        return Vector3D({0.,0.,0.});
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        return parameters.nodeNumber;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        parameters.nodeNumber = nodeNumber;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return 1;
    }

    //! AUTO:  number of ABRV:ODE2 coordinates; needed for object?
    virtual Index GetODE2Size() const override
    {
        return GetCNode(0)->GetNumberOfODE2Coordinates();
    }

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::SingleNoded);
    }

    //! AUTO:  return true if object has time and coordinate independent (=constant) mass matrix
    virtual bool HasConstantMassMatrix() const override
    {
        return true;
    }

    //! AUTO:  This flag is reset upon change of parameters; says that mass matrix (future: other pre-computed values) need to be recomputed
    virtual void ParametersHaveChanged() override
    {
        precomputed = false;
    }

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectReducedSolidForces require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectReducedSolidForces::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectReducedSolidForces declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");

#endif //#ifdef include once...
