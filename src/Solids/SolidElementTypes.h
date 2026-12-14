/** ***********************************************************************************************
* @brief        The types of the solid elements and their table: the natural coordinates of the nodes, the faces, the
*               integration points of the forces and of the mass, what the type allows; in the node order of Abaqus
*               (C3D4, C3D10, ...); docs/dev/internals/solidElements.md
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-08 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef SOLIDELEMENTTYPES__H
#define SOLIDELEMENTTYPES__H

#include "Linalg/BasicLinalg.h"

namespace Solids
{
	//! the solid element types; the value is the number of nodes, which tells the type
	enum class SolidElementType
	{
		Tet4 = 4,
		Pyramid5 = 5,
		Wedge6 = 6,
		Hex8 = 8,
		Tet10 = 10,
		Wedge15 = 15,
		Hex20 = 20
	};

	static constexpr Index typeMaxNodes = 20;		//!< the most nodes of a type, Hex20
	static constexpr Index typeMaxFaces = 6;		//!< the most faces of a type, the hexahedra
	static constexpr Index typeMaxFaceNodes = 8;	//!< the most nodes of a face, Quad8
	static constexpr Index typeMaxPointCounts = 4;	//!< the most allowed numbers of integration points of a type

	//! the table of a solid element type
	struct SolidElementInfo
	{
		SolidElementType type;
		const char* name;
		const char* abaqusName;							//!< the element of Abaqus with this node order
		Index numberOfNodes;
		Index numberOfCorners;							//!< the first nodes
		//! four corners a, b, c, d with (x_b - x_a) x (x_c - x_a) . (x_d - x_a) > 0 for a positively oriented element
		Index orientation[4];
		Real nodes[typeMaxNodes][3];					//!< the natural coordinates of the nodes
		Index numberOfFaces;
		Index faceNumberOfNodes[typeMaxFaces];
		//! the element nodes of the faces S1, S2, ... of Abaqus: the corners ordered so that the normal by the right-hand
		//! rule points out of a positively oriented element, then the mid nodes of the face edges 0-1, 1-2, ...
		Index faces[typeMaxFaces][typeMaxFaceNodes];
		Index defaultPoints;							//!< the integration points of the forces for numberOfIntegrationPoints = 0: the reduced rule where it has no spurious zero-energy modes, else the full rule
		Index fullPoints;								//!< the integration points of the forces of the full rule, for enforceFullIntegration
		Index massPoints;								//!< the integration points of the mass and of the distributed loads
		Index numberOfPointCounts;
		Index pointCounts[typeMaxPointCounts];			//!< the allowed numberOfIntegrationPoints besides 0
		bool plasticityAllowed;							//!< J2 plasticity
		bool historyAllowed;							//!< the history at the integration points: Maxwell, the user law
	};

	//! TET4, Abaqus C3D4: barycentric L1 = xi, L2 = eta, L3 = zeta
	inline constexpr SolidElementInfo tet4Info = { SolidElementType::Tet4, "Tet4", "C3D4", 4, 4, { 0, 1, 2, 3 },
		{ {0., 0., 0.}, {1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.} },
		4, { 3, 3, 3, 3 }, { {0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2} },
		1, 1, 4, 3, { 1, 4, 5 }, true, true };

	//! TET10, Abaqus C3D10: the corners of TET4, then the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
	inline constexpr SolidElementInfo tet10Info = { SolidElementType::Tet10, "Tet10", "C3D10", 10, 4, { 0, 1, 2, 3 },
		{ {0., 0., 0.}, {1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.},
		  {0.5, 0., 0.}, {0.5, 0.5, 0.}, {0., 0.5, 0.}, {0., 0., 0.5}, {0.5, 0., 0.5}, {0., 0.5, 0.5} },
		4, { 6, 6, 6, 6 }, { {0, 2, 1, 6, 5, 4}, {0, 1, 3, 4, 8, 7}, {1, 2, 3, 5, 9, 8}, {0, 3, 2, 7, 9, 6} },
		4, 4, 14, 3, { 1, 4, 5 }, true, true };

	//! HEX8, Abaqus C3D8: trilinear on [-1, 1]^3; the corners of the face zeta = -1 counterclockwise about the zeta-axis,
	//! then those of zeta = 1; the faces S1 (zeta = -1), S2 (zeta = 1), S3 (eta = -1), S4 (xi = 1), S5 (eta = 1), S6 (xi = -1);
	//! 8 points (default, the full rule) or 27; no reduced rule: its one point would need an hourglass control (#3973)
	inline constexpr SolidElementInfo hex8Info = { SolidElementType::Hex8, "Hex8", "C3D8", 8, 8, { 0, 1, 3, 4 },
		{ {-1., -1., -1.}, {1., -1., -1.}, {1., 1., -1.}, {-1., 1., -1.}, {-1., -1., 1.}, {1., -1., 1.}, {1., 1., 1.}, {-1., 1., 1.} },
		6, { 4, 4, 4, 4, 4, 4 }, { {0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7} },
		8, 8, 27, 2, { 8, 27 }, false, false };

	//! HEX20, Abaqus C3D20: serendipity on [-1, 1]^3; the corners of HEX8, then the mid nodes of the edges 0-1, 1-2, 2-3,
	//! 3-0, 4-5, 5-6, 6-7, 7-4, 0-4, 1-5, 2-6, 3-7; the faces of HEX8 with their mid nodes; 8 points (default, the
	//! reduced rule of C3D20R) or 27 (the full rule) (#3982)
	inline constexpr SolidElementInfo hex20Info = { SolidElementType::Hex20, "Hex20", "C3D20", 20, 8, { 0, 1, 3, 4 },
		{ {-1., -1., -1.}, {1., -1., -1.}, {1., 1., -1.}, {-1., 1., -1.}, {-1., -1., 1.}, {1., -1., 1.}, {1., 1., 1.}, {-1., 1., 1.},
		  {0., -1., -1.}, {1., 0., -1.}, {0., 1., -1.}, {-1., 0., -1.}, {0., -1., 1.}, {1., 0., 1.}, {0., 1., 1.}, {-1., 0., 1.},
		  {-1., -1., 0.}, {1., -1., 0.}, {1., 1., 0.}, {-1., 1., 0.} },
		6, { 8, 8, 8, 8, 8, 8 }, { {0, 3, 2, 1, 11, 10, 9, 8}, {4, 5, 6, 7, 12, 13, 14, 15}, {0, 1, 5, 4, 8, 17, 12, 16},
		  {1, 2, 6, 5, 9, 18, 13, 17}, {2, 3, 7, 6, 10, 19, 14, 18}, {3, 0, 4, 7, 11, 16, 15, 19} },
		8, 27, 27, 2, { 8, 27 }, false, false };

	//! WEDGE6, Abaqus C3D6: the triangle (L1, L2) = (xi, eta) times zeta in [-1, 1]; the corners of the triangle zeta = -1
	//! counterclockwise about the zeta-axis, then those of zeta = 1; the faces S1 (zeta = -1), S2 (zeta = 1), S3 (eta = 0),
	//! S4 (xi + eta = 1), S5 (xi = 0); 6 points (3 of the triangle times 2, default, the full rule, also the mass) or 2
	//! (1 times 2, the reduced rule, with a spurious zero-energy mode of a single element, #3982)
	inline constexpr SolidElementInfo wedge6Info = { SolidElementType::Wedge6, "Wedge6", "C3D6", 6, 6, { 0, 1, 2, 3 },
		{ {0., 0., -1.}, {1., 0., -1.}, {0., 1., -1.}, {0., 0., 1.}, {1., 0., 1.}, {0., 1., 1.} },
		5, { 3, 3, 4, 4, 4 }, { {0, 2, 1}, {3, 4, 5}, {0, 1, 4, 3}, {1, 2, 5, 4}, {2, 0, 3, 5} },
		6, 6, 6, 2, { 2, 6 }, false, false };

	//! WEDGE15, Abaqus C3D15: the corners of WEDGE6, then the mid nodes of the edges 0-1, 1-2, 2-0, 3-4, 4-5, 5-3, 0-3, 1-4,
	//! 2-5; the faces of WEDGE6 with their mid nodes; 9 points (3 of the triangle times 3, default, the full rule), 18
	//! (6 times 3, also the mass) or 6 (3 times 2, the reduced rule, with spurious zero-energy modes of a single element, #3982)
	inline constexpr SolidElementInfo wedge15Info = { SolidElementType::Wedge15, "Wedge15", "C3D15", 15, 6, { 0, 1, 2, 3 },
		{ {0., 0., -1.}, {1., 0., -1.}, {0., 1., -1.}, {0., 0., 1.}, {1., 0., 1.}, {0., 1., 1.},
		  {0.5, 0., -1.}, {0.5, 0.5, -1.}, {0., 0.5, -1.}, {0.5, 0., 1.}, {0.5, 0.5, 1.}, {0., 0.5, 1.},
		  {0., 0., 0.}, {1., 0., 0.}, {0., 1., 0.} },
		5, { 6, 6, 8, 8, 8 }, { {0, 2, 1, 8, 7, 6}, {3, 4, 5, 9, 10, 11}, {0, 1, 4, 3, 6, 13, 9, 12}, {1, 2, 5, 4, 7, 14, 10, 13},
		  {2, 0, 3, 5, 8, 12, 11, 14} },
		9, 9, 18, 3, { 6, 9, 18 }, false, false };

	//! PYRAMID5, Abaqus C3D5: the hexahedron on [-1, 1]^3 with its face zeta = 1 collapsed into the apex; the corners of
	//! the base zeta = -1 counterclockwise about the zeta-axis, then the apex (0, 0, 1); the faces S1 (the base), S2 to S5
	//! the triangles 0-1-4, 1-2-4, 2-3-4, 3-0-4, as in Abaqus C3D5 (#3970); 8 points (default) or 27;
	//! no reduced rule, as HEX8
	inline constexpr SolidElementInfo pyramid5Info = { SolidElementType::Pyramid5, "Pyramid5", "C3D5", 5, 5, { 0, 1, 3, 4 },
		{ {-1., -1., -1.}, {1., -1., -1.}, {1., 1., -1.}, {-1., 1., -1.}, {0., 0., 1.} },
		5, { 4, 3, 3, 3, 3 }, { {0, 3, 2, 1}, {0, 1, 4}, {1, 2, 4}, {2, 3, 4}, {3, 0, 4} },
		8, 8, 27, 2, { 8, 27 }, false, false };

	//! the element types, in the order of their index in the tables of the shape functions and rules
	inline constexpr const SolidElementInfo* solidElementTypes[] = { &tet4Info, &tet10Info, &hex8Info, &hex20Info, &wedge6Info, &wedge15Info, &pyramid5Info };
	static constexpr Index numberOfSolidElementTypes = sizeof(solidElementTypes) / sizeof(solidElementTypes[0]);

	//! the index of the type of nNodes nodes in solidElementTypes, -1 if no type has nNodes nodes
	inline Index TypeIndex(Index nNodes)
	{
		for (Index k = 0; k < numberOfSolidElementTypes; k++) { if (solidElementTypes[k]->numberOfNodes == nNodes) { return k; } }
		return -1;
	}

	//! the table of the element type of nNodes nodes; raises for a number of nodes without a type
	inline const SolidElementInfo& ElementInfo(Index nNodes)
	{
		if (nNodes == 4) { return tet4Info; } //the frequent cases first
		if (nNodes == 10) { return tet10Info; }
		const Index k = TypeIndex(nNodes);
		if (k >= 0) { return *solidElementTypes[k]; }
		CHECKandTHROWstring(("solid elements: no element type has " + EXUstd::ToString(nNodes)
			+ " nodes; the types have 4 (Tet4), 5 (Pyramid5), 6 (Wedge6), 8 (Hex8), 10 (Tet10), 15 (Wedge15) or 20 (Hex20)").c_str(), ExudynValueError);
		return tet4Info;
	}

	//! true if numberOfPoints is an allowed number of integration points of the forces of the type, 0 the default
	inline bool IsAllowedPointCount(const SolidElementInfo& info, Index numberOfPoints)
	{
		if (numberOfPoints == 0) { return true; }
		for (Index k = 0; k < info.numberOfPointCounts; k++) { if (info.pointCounts[k] == numberOfPoints) { return true; } }
		return false;
	}

	//! the allowed numbers of integration points of the type as text, "0 (the default), 1, 4 or 5"
	inline STDstring AllowedPointCounts(const SolidElementInfo& info)
	{
		STDstring text = "0 (the default)";
		for (Index k = 0; k < info.numberOfPointCounts; k++)
		{
			text += (k == info.numberOfPointCounts - 1 ? " or " : ", ") + EXUstd::ToString(info.pointCounts[k]);
		}
		return text;
	}
}

#endif
