/** ***********************************************************************************************
* @class        VisualizationMarkerSuperElementInterface
* @brief        An interface of a mesh on ObjectFFRFreducedOrder, ObjectSolidFEM or ObjectGenericODE2: the pose of a MarkerSuperElementRigid on its mesh nodes plus the amplitudes of polynomial fields of the interface - its in-plane stretch and shear, its warping, the bending of its cross-section -, for ObjectConnectorInterfaceSpringDamper, which joins two interfaces with their deformation. The fields come from FEMinterface.GetInterface, which also computes the modes of the interface elements FlexibleIE and PolynomialIE of ComputeHurtyCraigBamptonModes.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-01  11:29:39 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONMARKERSUPERELEMENTINTERFACE__H
#define VISUALIZATIONMARKERSUPERELEMENTINTERFACE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerSuperElementInterface: public VisualizationMarker // AUTO:
{
protected: // AUTO:

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerSuperElementInterface()
    {
        show = true;
    };

    // AUTO: access functions
    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
