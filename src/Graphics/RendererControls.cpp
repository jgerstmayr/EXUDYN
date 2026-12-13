/** ***********************************************************************************************
* @brief        The drawing of the buttons, sliders and labels of the render window (#3400) as one list of primitives
*               in pixels of the window, which OpenGL and the raytracer draw (#4127)
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-12
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#include "Graphics/GlfwClientBase.h" //before the bitmap font, which needs the OpenGL headers
#include "Graphics/VisualizationSystemContainer.h"
#include "Graphics/RendererControls.h"
#include "Graphics/ScopePlot.h"
#include "Graphics/GlfwClientBitmapText.h"

namespace RendererControls
{
	void BuildControls(ControlList& controls, Index viewID, Index width, Index height, const Float2& offset, float fontScaling,
		const BitmapFont& font, ScopePlot::Graphics& graphics)
	{
		graphics.Clear();
		if (width <= 0 || height <= 0) { return; }
		EXUstd::WaitAndLockSemaphore(controls.lock);
		std::vector<Control> items;
		for (const Control& control : controls.items)
		{
			if (control.view != viewID) { continue; }
			items.push_back(control);
			if (control.type == ControlType::Label) { controls.labelsDrawn = true; } //the main thread asks for its text (#4101)
		}
		EXUstd::ReleaseSemaphore(controls.lock);
		if (items.empty()) { return; }

		//the middle of the capitals above the bottom of the cell, in pixels of the font, measured on 'H': the text is
		//centered on its capitals, not on the cell, whose room for the descenders is below them (#4123)
		guint rowBottom, rowTop;
		font.GlyphRows((guint)'H' - font.characterOffset, rowBottom, rowTop);
		const float capMiddle = 0.5f * (float)(rowBottom + rowTop);

		//the layout is computed from the top left, as the mouse; the primitives are from the bottom left
		const float H = (float)height;
		auto Rectangle = [&](float x0, float y0, float x1, float y1, const Float4& color)
		{
			if (x1 > x0 && y1 > y0) { graphics.AddRectangle(Float2({ x0, H - y1 }), Float2({ x1, H - y0 }), color); }
		};
		for (const Control& control : items)
		{
			float x0, y0, x1, y1;
			ControlRectangle(control, width, height, offset, x0, y0, x1, y1);
			STDstring text = DisplayedText(control);
			float fontPixels = control.fontSize * fontScaling;
			float scale = fontPixels / (float)font.fontSize;
			Index nCharacters = 0;
			for (unsigned char c : text) { if ((c & 0xC0) != 0x80) { nCharacters++; } } //UTF-8: the bytes that start a character
			float textWidth = scale * (float)font.characterWidth * (float)nCharacters;
			//the text is centered on the element and drawn in full: a text wider than the element runs beyond its frame,
			//shifted into the window if it would leave it; the frame and the mouse area are the location (#4124, #4139)
			float textX = 0.5f * (x0 + x1 - textWidth);
			if (textX + textWidth > (float)width) { textX = (float)width - textWidth; }
			if (textX < 0.f) { textX = 0.f; }
			bool beyondFrame = textX < x0 || textX + textWidth > x1;

			const Float4& back = control.backgroundColor;
			bool isButton = control.type == ControlType::Button;
			bool isSlider = control.type == ControlType::Slider;
			float shade = (control.pressed || (isButton && control.toggle && control.state != 0.)) ? 0.75f : 1.f; //pressed or switched on
			Rectangle(x0, y0, x1, y1, Float4({ shade * back[0], shade * back[1], shade * back[2], back[3] }));
			//the frame: the outer pixels of the background, as four rectangles that do not overlap
			Float4 frame({ 0.45f * back[0], 0.45f * back[1], 0.45f * back[2], EXUstd::Minimum(1.f, back[3] + 0.2f) });
			Rectangle(x0, y0, x1, y0 + 1.f, frame);
			Rectangle(x0, y1 - 1.f, x1, y1, frame);
			Rectangle(x0, y0 + 1.f, x0 + 1.f, y1 - 1.f, frame);
			Rectangle(x1 - 1.f, y0 + 1.f, x1, y1 - 1.f, frame);

			float textCenterY = 0.5f * (y0 + y1);
			if (isSlider) //the track and the knob, in the location of the element
			{
				float xa, xb, yTrack, knob;
				SliderTrack(x0, y0, x1, y1, xa, xb, yTrack, knob);
				const Float4& c = control.color;
				float halfTrack = 0.5f * EXUstd::Maximum(1.f, 0.04f * (y1 - y0));
				Rectangle(xa, yTrack - halfTrack, xb, yTrack + halfTrack, Float4({ c[0], c[1], c[2], 0.5f * c[3] }));
				float xk = xa + (float)control.SliderPosition() * (xb - xa);
				float hk = 0.15f * (y1 - y0);
				Rectangle(xk - knob, yTrack - hk, xk + knob, yTrack + hk, c);
				textCenterY = y0 + 0.3f * (y1 - y0); //the middle between the top and the knob
			}

			if (nCharacters) //the bottom left of the cell of the first character, so that the capitals are centered at textCenterY
			{
				Float2 position({ textX, H - (textCenterY + scale * capMiddle) });
				if (beyondFrame) //a halo in the background color, so that the text is readable on the scene outside the frame
				{
					float d = EXUstd::Maximum(1.f, std::round(fontPixels / 16.f));
					for (float dx : { -d, 0.f, d }) for (float dy : { -d, 0.f, d })
					{
						if (dx != 0.f || dy != 0.f) { graphics.AddText(Float2({ position[0] + dx, position[1] + dy }), text, back, fontPixels); }
					}
				}
				graphics.AddText(position, text, control.color, fontPixels);
			}
		}
	}
}
