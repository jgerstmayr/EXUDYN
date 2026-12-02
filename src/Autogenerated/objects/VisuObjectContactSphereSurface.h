/** ***********************************************************************************************
* @class        VisualizationObjectContactSphereSurface
* @brief        A penalty contact between a sphere (marker 0) and a surface marker (marker 1): the sphere touches the surface at the point closest to its center, found by a Newton iteration on the active patch and continued across its edges onto the neighbouring patches; on the side of the normal of the surface, or of a two-sided surface on the side of the sphere. Contact law, friction and user function as for ObjectContactSphereCurve.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-02  18:22:38 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTCONTACTSPHERESURFACE__H
#define VISUALIZATIONOBJECTCONTACTSPHERESURFACE__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectContactSphereSurface: public VisualizationObject // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color of the sphere; if R==-1, the color of contact.color.spheres is used

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectContactSphereSurface()
    {
        show = true;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
    };

    // AUTO: access functions
    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

    //! AUTO:  this function is needed to distinguish connector objects from body objects
    virtual bool IsConnector() const override
    {
        return true;
    }

    //! AUTO:  Write (Reference) access to:RGBA color of the sphere; if R==-1, the color of contact.color.spheres is used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color of the sphere; if R==-1, the color of contact.color.spheres is used
    const Float4& GetColor() const { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color of the sphere; if R==-1, the color of contact.color.spheres is used
    Float4& GetColor() { return color; }

};



#endif //#ifdef include once...
