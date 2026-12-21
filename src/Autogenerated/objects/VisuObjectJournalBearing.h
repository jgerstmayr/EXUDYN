/** ***********************************************************************************************
* @class        VisualizationObjectJournalBearing
* @brief        A lubricated journal bearing between a journal (marker 0) and a bearing (marker 1), whose axis is the local z axis of marker 1: a connector without constraints, which gives only the force normal to the axis and the torque about it - the hydrodynamic force and the friction torque of the oil film by the model of the infinitely short or the infinitely long bearing, and the contact of the asperities with friction where the film becomes thinner than the transition gap (mixed friction); the viscosity of a temperature and an optional lumped thermal model; a user function for further models, which returns a force and a torque. The axial motion and the tilting of the journal are free; other joints or connectors must supply them; a planar journal, a 2D rigid body with MarkerBodyRigid, has none. The output Info gives the eccentricity ratio, the attitude angle, the Sommerfeld number and the power loss, the output Pressure the largest pressure of the film and Flow its side flow.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-21  23:28:38 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTJOURNALBEARING__H
#define VISUALIZATIONOBJECTJOURNALBEARING__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectJournalBearing: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA connector color; if R==-1, use default color

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectJournalBearing()
    {
        show = false;
        color = Float4({0.7f,0.7f,0.7f,1.f});
    };

    // AUTO: access functions
    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

    //! AUTO:  this function is needed to distinguish connector objects from body objects
    virtual bool IsConnector() const override
    {
        return true;
    }

    //! AUTO:  Write (Reference) access to:RGBA connector color; if R==-1, use default color
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA connector color; if R==-1, use default color
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA connector color; if R==-1, use default color
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
