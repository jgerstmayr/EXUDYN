/** ***********************************************************************************************
* @class        VisualizationObjectReducedSolidForces
* @brief        The elastic force of a geometrically nonlinear reduced body by energy-conserving sampling and weighting (ECSW): a few solid elements of its mesh with positive weights, evaluated at the displacements of the mode basis of their nodes and projected on it, acting on the modal coordinates of the reduced body; the whole elastic force of an `ObjectFFRFreducedOrder` with `stiffnessMatrixReduced` zero, for every elastic material of the solid elements.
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

#ifndef VISUALIZATIONOBJECTREDUCEDSOLIDFORCES__H
#define VISUALIZATIONOBJECTREDUCEDSOLIDFORCES__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectReducedSolidForces: public VisualizationObject // AUTO:
{
protected: // AUTO:

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectReducedSolidForces()
    {
        show = true;
    };

    // AUTO: access functions
};



#endif //#ifdef include once...
