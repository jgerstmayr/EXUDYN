/** ***********************************************************************************************
* @class        VisualizationMarkerSuperElementRigid
* @brief        A position and orientation (rigid-body) marker attached to a SuperElement, such as ObjectFFRF, ObjectGenericODE2 and ObjectFFRFreducedOrder. The marker acts on the mesh nodes, not on the underlying nodes of the object. On a superelement whose mesh nodes are nodes of the object (ObjectSolidFEM, ObjectGenericODE2, ObjectFFRF), the marker depends on the coordinates of its mesh nodes and of the reference frame only: a connector or load on it is differentiated by these coordinates, and its Jacobians (mbs.ComputeItem) have these columns, those of the reference frame first, then those of the mesh nodes in the order of meshNodeNumbers. On ObjectFFRFreducedOrder, the weighted sums over the mesh nodes are computed once at Assemble as weighted sums of the modes (`precomputeMarkerModes`), so that the cost per evaluation does not grow with the number of mesh nodes. Note that in contrast to the MarkerSuperElementPosition, this marker needs a set of interface nodes which are not aligned at one line, such that these node points can represent a rigid body motion. Note that definitions of marker positions are slightly different from MarkerSuperElementPosition.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-21  14:49:47 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONMARKERSUPERELEMENTRIGID__H
#define VISUALIZATIONMARKERSUPERELEMENTRIGID__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationMarkerSuperElementRigid: public VisualizationMarker // AUTO:
{
protected: // AUTO:
    bool showMarkerNodes;                         //!< AUTO: set true, if all nodes are shown (similar to marker, but with less intensity)

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationMarkerSuperElementRigid()
    {
        show = true;
        showMarkerNodes = true;
    };

    // AUTO: access functions
    //! AUTO:  Write (Reference) access to:set true, if all nodes are shown (similar to marker, but with less intensity)
    void SetShowMarkerNodes(const bool& value) { showMarkerNodes = value; }
    //! AUTO:  Read (Reference) access to:set true, if all nodes are shown (similar to marker, but with less intensity)
    const bool& GetShowMarkerNodes() const { return showMarkerNodes; }
    //! AUTO:  Read (Reference) access to:set true, if all nodes are shown (similar to marker, but with less intensity)
    bool& GetShowMarkerNodes() { return showMarkerNodes; }

    //! AUTO:  Update visualizationSystem -> graphicsData for item; index shows item Number in CData
    virtual void UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber) override;

};



#endif //#ifdef include once...
