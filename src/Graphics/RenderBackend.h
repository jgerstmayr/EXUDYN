/** ***********************************************************************************************
* @brief        The interface of what draws the scene of a view into its window: the legacy OpenGL renderer or
*               the raytracer, chosen per view (#4183)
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
#ifndef RENDERBACKEND__H
#define RENDERBACKEND__H

#include "Utilities/BasicDefinitions.h"
#include <array>
#include <cmath>
#include <utility>

class OverlayGraphics;
template<class T> class ResizableArray;

//! what draws the scene of a view into the window of the view: the legacy OpenGL renderer (LegacyGLBackend), the
//! modern renderer (ModernBackend) or the raytracer (RaytraceBackend), chosen per view by view*.camera.useRaytracer
//! and the start of the renderer. The renderer calls it with the context of the window current, then draws the
//! pixel overlays over its frame through DrawOverlay, saves the image and swaps the buffers; the read-back of the
//! frame is not its part
class RenderBackend
{
public:
	virtual ~RenderBackend() = default;
	//! create what the backend needs in the context the views share (fonts, display lists), once when the renderer
	//! starts; viewID is the view whose window made the context
	virtual void Initialize(Index viewID) = 0;
	//! the scene of a view with its static overlay into the current context; width and height of the frame buffer
	virtual void RenderView(Index viewID, int width, int height) = 0;
	//! release what Initialize created; the context must be current
	virtual void Shutdown() = 0;
	//! the pixel overlay (scopes, controls, icon bar) over the frame of the current context, in pixels from the
	//! bottom left of the frame buffer of width x height; a backend that draws no overlay leaves it out
	virtual void DrawOverlay(int width, int height, const OverlayGraphics& overlay, bool smoothLines) {}
	//! the item under the mouse of a view, at the pixel (mouseX, mouseY) from the top left of the window: its itemID
	//! (0: none), the depth of its nearest fragment in [0, 1] and that point of its surface in global coordinates,
	//! hasPosition false if there is none; a backend without selection finds nothing
	virtual void SelectItem(Index viewID, Index mouseX, Index mouseY, Index& itemID, float& zDepth,
		std::array<double, 3>& position, bool& hasPosition) { itemID = 0; zDepth = 0.f; hasPosition = false; }

	//! the point p in global coordinates drawn at (ndcX, ndcY) in normalized device coordinates [-1, 1], from
	//! projection and modelView, column-major as OpenGL holds them: with eyeDepth false, depth is the window depth in
	//! [0, 1] of the depth buffer (OpenGL's default depth range, also on Direct3D 11 and Metal, whose shaders map the
	//! clip space of OpenGL to theirs); with eyeDepth true, depth is the z-coordinate of p in eye coordinates; false if
	//! the equations are singular
	static bool UnprojectPoint(const double* projection, const double* modelView, double ndcX, double ndcY,
		double depth, bool eyeDepth, std::array<double, 3>& point)
	{
		double pmv[4][4]; //projection*modelView (row, column)
		for (int row = 0; row < 4; row++)
		{
			for (int col = 0; col < 4; col++)
			{
				pmv[row][col] = 0.;
				for (int k = 0; k < 4; k++) { pmv[row][col] += projection[k * 4 + row] * modelView[col * 4 + k]; }
			}
		}
		//the homogeneous point p = (x, y, z, 1): clip.x = ndcX*clip.w, clip.y = ndcY*clip.w, and clip.z = ndcZ*clip.w
		//or eye.z = depth*eye.w, augmented by the right-hand side
		double a[4][5];
		for (int col = 0; col < 4; col++)
		{
			a[0][col] = pmv[0][col] - ndcX * pmv[3][col];
			a[1][col] = pmv[1][col] - ndcY * pmv[3][col];
			a[2][col] = eyeDepth ? modelView[col * 4 + 2] - depth * modelView[col * 4 + 3] : pmv[2][col] - (2. * depth - 1.) * pmv[3][col];
			a[3][col] = col == 3 ? 1. : 0.;
		}
		for (int row = 0; row < 4; row++) { a[row][4] = row == 3 ? 1. : 0.; }
		for (int col = 0; col < 4; col++) //Gauss-Jordan elimination with partial pivoting
		{
			int pivot = col;
			for (int row = col + 1; row < 4; row++) { if (std::fabs(a[row][col]) > std::fabs(a[pivot][col])) { pivot = row; } }
			if (a[pivot][col] == 0.) { return false; }
			if (pivot != col) { for (int k = 0; k < 5; k++) { std::swap(a[col][k], a[pivot][k]); } }
			for (int row = 0; row < 4; row++)
			{
				if (row == col) { continue; }
				const double factor = a[row][col] / a[col][col];
				for (int k = col; k < 5; k++) { a[row][k] -= factor * a[col][k]; }
			}
		}
		for (int i = 0; i < 3; i++) { point[i] = a[i][4] / a[i][i]; }
		return true;
	}
	//! the frame of a view into an offscreen target of width x height, independent of the window, for an image; the
	//! pixel overlays drawn by DrawOverlay until EndImage go into the target; presentedImage: the last image of
	//! PresentImage instead of the frame (a raytraced view); false if the backend draws no images of its own: the
	//! image is then read from the window
	virtual bool BeginImage(Index viewID, int width, int height, bool presentedImage = false) { return false; }
	//! the pixels of the target of BeginImage: RGB, the rows from the bottom as glReadPixels gives them
	virtual bool EndImage(ResizableArray<uint8_t>& rgb) { return false; }
	//! show an RGBA image of imageWidth x imageHeight pixels, its bottom row first, filling the frame of a view of
	//! windowWidth x windowHeight pixels: the image of the raytracer, drawn by the realtime backend of the run into
	//! its window; a backend that shows none leaves it out
	virtual void PresentImage(Index viewID, const ResizableArray<unsigned char>& pixelsRGBA, Index imageWidth, Index imageHeight, int windowWidth, int windowHeight) {}
};

#endif
