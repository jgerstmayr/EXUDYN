/** ***********************************************************************************************
* @class        OverlayGraphics
* @brief        The overlay of a view in pixels: the primitives of the scopes, the controls and the icon bar, built on
*               the CPU once per frame and drawn by every renderer
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-14 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */
#ifndef OVERLAYGRAPHICS__H
#define OVERLAYGRAPHICS__H

#include "Utilities/BasicDefinitions.h"
#include "Linalg/BasicLinalg.h"
#include <vector>

enum class OverlayItemType { Rectangle, Line, Text, Image };

//! a primitive in pixels of the window from its bottom left corner: a filled rectangle p0-p1, a line p0-p1 of the
//! given width, a text with the bottom left corner of its first character cell at p0 and the font size as width, or
//! an image of the TextureStore filling the rectangle p0-p1 with its bottom row at p0; a vertical text is turned by
//! 90 degrees about p0, reading upwards (#3682)
class OverlayItem
{
public:
	OverlayItemType type;
	Float2 p0;
	Float2 p1;
	Float4 color;
	float width;
	STDstring text;
	bool vertical = false;
	Index textureID = -1;		//!< an image: the number of the texture in the TextureStore
};

//! the overlay of a view, or a part of it: the items are drawn in their order, without depth test, over the scene
class OverlayGraphics
{
public:
	std::vector<OverlayItem> items;
	STDstring message;	//!< a line that cannot be shown, e.g. of a sensor without storeInternal; the renderer shows it once

	void Clear() { items.clear(); message.clear(); }
	void AddRectangle(const Float2& p0, const Float2& p1, const Float4& color) { items.push_back({ OverlayItemType::Rectangle, p0, p1, color, 0.f, "" }); }
	void AddLine(const Float2& p0, const Float2& p1, const Float4& color, float width) { items.push_back({ OverlayItemType::Line, p0, p1, color, width, "" }); }
	void AddText(const Float2& position, const STDstring& text, const Float4& color, float fontSize, bool vertical = false) { items.push_back({ OverlayItemType::Text, position, position, color, fontSize, text, vertical }); }
	void AddImage(const Float2& p0, const Float2& p1, Index textureID) { items.push_back({ OverlayItemType::Image, p0, p1, Float4({ 1.f, 1.f, 1.f, 1.f }), 0.f, "", false, textureID }); }
};

#endif
