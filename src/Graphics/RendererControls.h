/** ***********************************************************************************************
* @brief        The buttons, sliders and labels of the render window
* @details      Details:
*               Elements drawn over the scene like the icon bar, each at a location relative to the window, which
*               SC.renderer.AddButton, AddSlider and AddLabel create. A click or a drag changes the state of an element in the
*               renderer thread, which queues the event; the main (Python) thread calls the one user function of
*               the controls, f(id, data) with data = [state, 0, 0] (#3400). A label takes no mouse; after it is drawn,
*               the main thread calls the user function with its ID, which may set its text (#4101).
*               BuildControls (RendererControls.cpp) gives their drawing as primitives, which OpenGL draws over the
*               frame and the raytracer into the images it makes without a window (#4127).
*               interactive.controls.offset shifts all elements at every frame; CTRL + left drag over an element sets it (#4154).
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-10 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */
#ifndef RENDERERCONTROLS__H
#define RENDERERCONTROLS__H

#include "Utilities/BasicDefinitions.h"
#include "Utilities/BasicFunctions.h"
#include "Graphics/GraphicsData.h" //Float4
#include "Graphics/OverlayGraphics.h" //the primitives of the elements
#include <atomic>
#include <array>
#include <functional>
#include <cstdio> //snprintf
#include <cmath> //log10, pow of the logarithmic slider
#include <vector>
#include <utility> //swap

class BitmapFont;
namespace ScopePlot { class Graphics; }

namespace RendererControls
{
	//! the kinds of elements
	enum class ControlType { Button, Slider, Label };

	//! one button, slider or label
	class Control
	{
	public:
		Index id = -1;								//!< the ID that AddButton, AddSlider or AddLabel returned
		ControlType type = ControlType::Button;
		Index view = 0;								//!< the view (window) it is drawn in
		std::array<std::array<Real, 2>, 2> location = { { { 0., 0. }, { 0.1, 0.05 } } }; //!< [[x0, y0], [x1, y1]] relative to the window, from its top left corner
		STDstring text;								//!< the text, centered; of a slider with format, the text before the value
		float fontSize = 12.f;						//!< in points as window.globalFontSize, scaled with the display scaling
		Float4 color = Float4({ 0.f, 0.f, 0.f, 1.f });				//!< the color of the text
		Float4 backgroundColor = Float4({ 0.85f, 0.87f, 0.9f, 0.8f });	//!< the alpha value is the transparency
		bool toggle = false;						//!< a button: True switches between 0 and 1, False sends 1 when released
		Real state = 0.;							//!< a button: 0 or 1; a slider: its value
		std::array<Real, 2> minMax = { 0., 1. };	//!< the range of a slider
		bool log = false;							//!< a slider: its position is the logarithm of the value, 0 < min (#4103)
		STDstring format = "= {:.3g}";			//!< the value of a slider after its text: {} or {:.Nf}, {:.Ne}, {:.Ng}; empty: no value

		bool pressed = false;						//!< the mouse is pressed on it (drawn darker)

		//! the coordinate of a value of a slider along its track: the value, or with log its decimal logarithm
		Real TrackCoordinate(Real value) const { return log ? std::log10(value) : value; }

		//! the value of a slider at the relative position s in [0, 1] of its track; with log, the decades are equally long
		Real SliderValue(Real s) const
		{
			s = EXUstd::Minimum(1., EXUstd::Maximum(0., s));
			const Real u0 = TrackCoordinate(minMax[0]);
			const Real u = u0 + s * (TrackCoordinate(minMax[1]) - u0);
			if (!log) { return u; }
			return EXUstd::Minimum(minMax[1], EXUstd::Maximum(minMax[0], std::pow(10., u))); //the round-off of pow stays in minMax
		}
		//! the relative position in [0, 1] of the value of a slider
		Real SliderPosition() const
		{
			Real range = TrackCoordinate(minMax[1]) - TrackCoordinate(minMax[0]);
			if (range == 0.) { return 0.; }
			Real offset = TrackCoordinate(state) - TrackCoordinate(minMax[0]);
			return EXUstd::Minimum(1., EXUstd::Maximum(0., offset / range));
		}
	};

	//! the printf format of a Python format string {} or {:.Nf}, {:.Ne}, {:.Ng}, and the texts before and after it;
	//! false for another format
	inline bool ConvertFormat(const STDstring& format, STDstring& before, STDstring& printfFormat, STDstring& after)
	{
		before = format; printfFormat = ""; after = "";
		if (format.empty()) { return true; }
		size_t open = format.find('{');
		size_t close = format.find('}', open == STDstring::npos ? 0 : open);
		if (open == STDstring::npos || close == STDstring::npos) { before = format; printfFormat = "%g"; return true; } //only a text before the value
		before = format.substr(0, open);
		after = format.substr(close + 1);
		STDstring spec = format.substr(open + 1, close - open - 1);
		if (spec.empty() || spec == ":") { printfFormat = "%g"; return true; }
		if (spec.size() >= 4 && spec[0] == ':' && spec[1] == '.')
		{
			STDstring digits = spec.substr(2, spec.size() - 3);
			char kind = spec.back();
			bool allDigits = !digits.empty() && digits.size() <= 2;
			for (char c : digits) { if (c < '0' || c > '9') { allDigits = false; } }
			if (allDigits && (kind == 'f' || kind == 'e' || kind == 'g'))
			{
				printfFormat = "%." + digits + kind;
				return true;
			}
		}
		return false;
	}

	//! the text drawn on an element: the text of a button or label; of a slider the format with its value, after the text
	inline STDstring DisplayedText(const Control& control)
	{
		if (control.type != ControlType::Slider || control.format.empty()) { return control.text; }
		STDstring before, printfFormat, after;
		if (!ConvertFormat(control.format, before, printfFormat, after)) { return control.text; }
		char buffer[64];
		std::snprintf(buffer, sizeof(buffer), printfFormat.c_str(), control.state);
		STDstring text = control.text;
		STDstring value = before + buffer + after;
		if (!text.empty() && text.back() != ' ' && value[0] != ' ') { text += ' '; } //a space between the text and the value
		return text + value;
	}

	//! the pixel rectangle of an element, x0 < x1, y0 < y1 from the top left of the window; offset is the shift of all
	//! elements relative to the window, interactive.controls.offset, added at every frame (#4154)
	inline void ControlRectangle(const Control& control, Index width, Index height, const Float2& offset,
		float& x0, float& y0, float& x1, float& y1)
	{
		x0 = ((float)control.location[0][0] + offset[0]) * (float)width;
		x1 = ((float)control.location[1][0] + offset[0]) * (float)width;
		y0 = ((float)control.location[0][1] + offset[1]) * (float)height;
		y1 = ((float)control.location[1][1] + offset[1]) * (float)height;
		if (x1 < x0) { std::swap(x0, x1); }
		if (y1 < y0) { std::swap(y0, y1); }
	}

	//! the track of a slider in pixels from the top left: from xa to xb at the height yTrack, and the half width of its knob
	inline void SliderTrack(float x0, float y0, float x1, float y1, float& xa, float& xb, float& yTrack, float& knob)
	{
		float h = y1 - y0;
		knob = EXUstd::Maximum(3.f, EXUstd::Minimum(0.12f * h, 0.05f * (x1 - x0)));
		xa = x0 + knob + 0.02f * h;
		xb = x1 - knob - 0.02f * h;
		if (xb < xa) { xb = xa; }
		yTrack = y0 + 0.75f * h;
	}

	//! the elements of a SystemContainer and the user function, shared by the renderer thread and Python
	class ControlList
	{
	public:
		std::atomic_flag lock = ATOMIC_FLAG_INIT;	//!< held while the list is read or changed
		std::vector<Control> items;
		Index nextID = 0;							//!< the ID of the next element
		Index activeID = -1;						//!< the element the mouse is pressed on, -1 for none
		std::function<void(Index, std::vector<Real>)> userFunction; //!< f(id, data); empty: none
		bool labelsDrawn = false;					//!< a label was drawn since the user function was last asked for the texts

		//! the index in items of an ID, -1 if there is none
		Index Find(Index id) const
		{
			for (Index i = 0; i < (Index)items.size(); i++) { if (items[i].id == id) { return i; } }
			return -1;
		}
	};

	//! the drawing of the elements of a view as one list of primitives in pixels of the window from its bottom left
	//! corner, as the scopes, which OpenGL and the raytracer draw: per element its background, a frame of one pixel and
	//! of a slider the track and the knob as rectangles, and the text centered on its capitals; fontScaling is the
	//! display scaling of the font sizes, font the bitmap font of the renderer, offset the shift of all elements relative
	//! to the window; a drawn label sets labelsDrawn
	void BuildControls(ControlList& controls, Index viewID, Index width, Index height, const Float2& offset, float fontScaling,
		const BitmapFont& font, OverlayGraphics& graphics);
}

#endif
