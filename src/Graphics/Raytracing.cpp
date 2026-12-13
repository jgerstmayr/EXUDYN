/** ***********************************************************************************************
* @brief        Implementation of GlfwClient
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2019-05-24 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */

//++++++++++++++++++++++++++++++++++++++++

#include "Graphics/Raytracing.h"

#include <atomic>
#include <thread>
#include <mutex>
#include <exception>
#include <vector>
#include <cstring>
#include <cstdint>

extern bool PyIsRendererActive(bool deprecationWarning);

//! the index of a thread of the raytracer in RaytracerParallelFor, which selects its scratch arrays; 0 in the
//! calling thread (#3438)
static thread_local Index raytracerThreadIndex = 0;

//! call function(task) for task = 0 ... numberOfTasks-1 on numberOfThreads threads of the raytracer's own, the calling
//! thread being thread 0, the tasks taken one after the other as threads become free; the threads do not belong to
//! the TaskManager of the solvers, so the raytracer runs in parallel while a solver runs, from the main thread and from
//! the renderer thread; an exception of a thread is passed on after all threads ended (#3438)
template<class TFunction>
static void RaytracerParallelFor(Index numberOfThreads, Index numberOfTasks, const TFunction& function)
{
	std::atomic<Index> nextTask(0);
	std::exception_ptr exception = nullptr;
	std::mutex exceptionMutex;
	auto worker = [&](Index threadIndex)
	{
		raytracerThreadIndex = threadIndex;
		try
		{
			for (Index task = nextTask++; task < numberOfTasks; task = nextTask++) { function(task); }
		}
		catch (...)
		{
			std::lock_guard<std::mutex> lock(exceptionMutex);
			if (!exception) { exception = std::current_exception(); }
			nextTask = numberOfTasks; //the other threads stop after their current task
		}
	};
	numberOfThreads = EXUstd::Minimum(numberOfThreads, numberOfTasks);
	std::vector<std::thread> threads;
	for (Index i = 1; i < numberOfThreads; i++) { threads.emplace_back(worker, i); }
	worker(0);
	for (auto& thread : threads) { thread.join(); }
	raytracerThreadIndex = 0;
	if (exception) { std::rethrow_exception(exception); }
}

//! call function(yStart, yEnd) for the rows of an image, in blocks of rows on the threads of the raytracer (#3468)
template<class TFunction>
static void RaytracerParallelRows(Index numberOfThreads, Index imageHeight, const TFunction& function)
{
	Index numberOfTasks = EXUstd::Minimum(imageHeight, 4 * EXUstd::Maximum(numberOfThreads, (Index)1));
	if (numberOfTasks < 1) { return; }
	RaytracerParallelFor(numberOfThreads, numberOfTasks, [&](Index task)
		{
			function(task * imageHeight / numberOfTasks, (task + 1) * imageHeight / numberOfTasks);
		});
}

//! one smoothing pass of the shadow values at reduced resolution: target gets the average of the 3x3 neighbourhood of
//! source, each neighbour weighted by the similarity of its depth (1/(1+(dz/tolerance)^2)), so that a shadow does not
//! bleed across silhouettes (#3477), in the inner pixels of each light that casts a shadow, else the value of source; with
//! skipHardBoundaries, a pixel whose neighbourhood contains both 0 and 1 keeps its value; the rows in parallel (#3468)
static void SmoothShadowValues(const ResizableArray<ShadowValue>& source, ResizableArray<ShadowValue>& target,
	const ResizableArray<RTfloat>& depths, Index imageWidth, Index imageHeight, const RaytracingSettings& RTS, bool skipHardBoundaries)
{
	target.SetNumberOfItems(imageWidth * imageHeight);
	RTfloat invTolerance = 1.f / RTS.shadowDepthTolerance;
	RaytracerParallelRows(RTS.numberOfThreadsUsed, imageHeight, [&](Index yStart, Index yEnd)
		{
			for (Index y = yStart; y < yEnd; y++)
			{
				for (Index x = 0; x < imageWidth; x++) { target[y * imageWidth + x] = source[y * imageWidth + x]; }
				if (y == 0 || y == imageHeight - 1) { continue; }
				for (Index lightID = 0; lightID < (Index)RTS.lights.size(); lightID++)
				{
					if (!RTS.lights[lightID].active || !RTS.lights[lightID].shadow) { continue; } //this channel is not smoothed
					for (Index x = 1; x < imageWidth - 1; x++)
					{
						bool containsZero = false;
						bool containsOne = false;
						if (skipHardBoundaries)
						{
							for (Index dy = -1; dy <= 1; dy++)
							{
								for (Index dx = -1; dx <= 1; dx++)
								{
									float value = source[(y + dy) * imageWidth + x + dx][lightID];
									if (value == 0.0f) { containsZero = true; }
									if (value == 1.0f) { containsOne = true; }
								}
							}
						}
						if (!(containsZero && containsOne)) //no hard boundary: the weighted average
						{
							RTfloat depth = depths[y * imageWidth + x];
							RTfloat sum = 0.f;
							RTfloat sumWeights = 0.f;
							for (Index dy = -1; dy <= 1; dy++)
							{
								for (Index dx = -1; dx <= 1; dx++)
								{
									Index i = (y + dy) * imageWidth + x + dx;
									RTfloat dz = (depths[i] - depth) * invTolerance;
									RTfloat weight = 1.f / (1.f + dz * dz);
									sum += weight * source[i][lightID];
									sumWeights += weight;
								}
							}
							target[y * imageWidth + x][lightID] = sum / sumWeights;
						}
					}
				}
			}
		});
}

//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Raytracer raytracer;	//!< currently, use global raytracer to avoid sharing among BasicVisualizationSystemContainer

#define perspectiveFactorLimit (0.001f)

bool rendererDebug = false;
Index nHits = 0;
Index warned = 10000;

Raytracer::Raytracer()
{
	basicVisualizationSystemContainer = NULL;
	//graphicsDataList = NULL;
	visSettings = NULL;
	renderState = NULL;

	bitmapFont = BitmapFont(charBitmap64::fontSize, charBitmap64::nCharacters, charBitmap64::characterOffset,
		charBitmap64::characterWidth, charBitmap64::characterHeight,
		charBitmap64::characterByteWidth, charBitmap64::characterBytes,
		charBitmap64::OpenGLtextBitmap);
}

Raytracer::~Raytracer()
{
	if (fontBitmaps.NumberOfItems() != 0)
	{   //free memory
		for (gchar* item : fontBitmaps)
		{
			delete[] item;
		}
	}
}

//! ray-triangle intersection (Moeller-Trumbore), the geometry only; the shading of the hit is ShadeTriangleHit, called
//! only for a hit closer than the closest one so far (#3468)
inline bool Raytracer::IntersectRayWithTriangleGeometry(const RTVector3D& rayOrigin, const RTVector3D& rayDirection,
	const RTCompactTriangle& triangle, const RaytracingSettings& RTS, RTfloat& t, RTfloat& u, RTfloat& v)
{
	const RTVector3D& v0 = triangle.v0;
	const RTVector3D& edge1 = triangle.edge1; //v1 - v0, computed once per image
	const RTVector3D& edge2 = triangle.edge2; //v2 - v0
	RTVector3D pVec = rayDirection.CrossProduct(edge2);
	RTfloat det = edge1 * pVec;

	if (det * det <= RTS.tolParallel2) { return false; }  // Ray parallel to triangle

	RTVector3D tVec = rayOrigin - v0;
	RTfloat invDet = 1.0f / det; //division is done here, to save time
	u = (tVec * pVec) * invDet;
	if ((u < -RTS.epsilon5) || (u > 1.f+RTS.epsilon5)) { return false; }

	RTVector3D qVec = tVec.CrossProduct(edge1);
	v = (rayDirection * qVec) * invDet;
	if ((v < -RTS.epsilon5) || (u + v > 1.f+RTS.epsilon5) ) { return false; }

	t = (edge2 * qVec) * invDet;
	if (t < RTS.minZ) { return false; }
	return true;
}

//! the shading data of the hit of a triangle at t, u, v
inline void Raytracer::ShadeTriangleHit(const RTVector3D& rayDirection, const GLTriangle& triangle, const RaytracingSettings& RTS,
	RTfloat t, RTfloat u, RTfloat v, IntersectionResult& result)
{
	RTfloat w = 1.0f - u - v;
	result.hit = true;
	result.distance = t;
	result.u = u;
	result.v = v;
	result.normal = triangle.normals[0] * w + triangle.normals[1] * u + triangle.normals[2] * v;
	result.normal.NormalizeSafe();
	result.color = triangle.colors[0] * w + triangle.colors[1] * u + triangle.colors[2] * v;
	result.color[3] = triangle.colors[0][3]; //do not interpolate material index!
	if (EXUvis::IsContourColor(result.color)) { result.color = EXUvis::DecodeContourColor(result.color, *visSettings); } //the value interpolated (#3539)
	RTS.ColorRGBA2MaterialColor(result.color, result.materialIndex, result.alpha);

	result.hitFromBack = (rayDirection * result.normal) > 0.f;

	if (result.hitFromBack) { result.normal = -result.normal; } //adjust, such that nobody notices ...
}

void Raytracer::ApplyTexture(Index texturedIndex, IntersectionResult& result) const
{
	const GLTexturedTriangle& triangle = texturedTriangles[texturedIndex];
	if (triangle.textureID < 0 || triangle.textureID >= (Index)textures.size()) { return; }
	const Texture& texture = textures[triangle.textureID];
	if (!texture.valid) { return; } //removed: the colors of the points
	RTfloat w = 1.f - result.u - result.v;
	Float2 uv = w * triangle.textureCoordinates[0] + result.u * triangle.textureCoordinates[1] + result.v * triangle.textureCoordinates[2];
	Float4 sample = texture.Sample(uv[0], uv[1]);
	if (texture.interpretation == TextureInterpretation::RGBAMask)
	{
		if (sample[3] < 0.5f) { result.Init(); return; } //cut out: the ray passes
	}
	else if (texture.interpretation == TextureInterpretation::RGBA) { result.alpha *= sample[3]; }
	bool replace = texture.HasFlag(TextureFlags::Replace);
	for (Index i = 0; i < 3; i++) { result.color[i] = replace ? sample[i] : result.color[i] * sample[i]; }
}

//! ray-sphere intersection (#2709): the nearer intersection in front of the ray origin, else the farther one (from inside)
void Raytracer::IntersectRayWithSphere(const RTVector3D& rayOrigin, const RTVector3D& rayDirection, const GLSphere& sphere,
	const RaytracingSettings& RTS, IntersectionResult& result)
{
	result.Init();
	//numerically stable in float: not |oc|^2 - r^2, which cancels for a camera far from a small sphere (rings in the image),
	//but the distance of the center from the ray, from the perpendicular part of oc
	RTfloat a = rayDirection * rayDirection;
	if (a == 0.f) { return; }
	RTVector3D oc = rayOrigin - sphere.point;
	RTfloat b = (oc * rayDirection) / a;			//oc + s*rayDirection is closest to the center at s = -b
	RTVector3D perpendicular = oc - b * rayDirection;
	RTfloat discriminant = sphere.radius * sphere.radius - perpendicular * perpendicular;
	if (discriminant < 0.f) { return; }
	RTfloat root = std::sqrt(discriminant / a);
	RTfloat t = -b - root;
	if (t < RTS.minZ) { t = -b + root; }
	if (t < RTS.minZ) { return; }

	result.hit = true;
	result.distance = t;
	result.u = 0.f;
	result.v = 0.f;
	result.normal = (rayOrigin + t * rayDirection - sphere.point) * (1.f / sphere.radius);
	result.color = EXUvis::DecodeContourColor(sphere.color, *visSettings); //(#3539)
	RTS.ColorRGBA2MaterialColor(result.color, result.materialIndex, result.alpha);
	result.hitFromBack = (rayDirection * result.normal) > 0.f;
	if (result.hitFromBack) { result.normal = -result.normal; }
}

//! the item iInd of the search tree: a triangle, or with iInd >= triangles.NumberOfItems() a sphere of graphicsData.glSpheres;
//! true if it is hit closer than closestDistance and not before minDistanceZ, with the shaded hit in result; a triangle is
//! shaded and textured only then (#3468); defined here, after the functions it calls, so that no other translation unit
//! needs them
inline bool Raytracer::IntersectRayWithItem(const RTVector3D& rayOrigin, const RTVector3D& rayDirection, Index iInd,
	const ResizableArray<GLTriangle>& triangles, const RaytracingSettings& RTS, RTfloat closestDistance, RTfloat minDistanceZ,
	IntersectionResult& result)
{
	if (iInd < triangles.NumberOfItems())
	{
		RTfloat t, u, v;
		if (!IntersectRayWithTriangleGeometry(rayOrigin, rayDirection, RTS.compactTriangles[iInd], RTS, t, u, v)) { return false; }
		if (!(t < closestDistance && t * (-rayDirection[2]) >= minDistanceZ)) { return false; }
		ShadeTriangleHit(rayDirection, triangles[iInd], RTS, t, u, v, result);
		if (iInd < triangleTextures.NumberOfItems() && triangleTextures[iInd] >= 0) { ApplyTexture(triangleTextures[iInd], result); }
		return result.hit; //a mask of the texture may cut the hit out
	}
	IntersectRayWithSphere(rayOrigin, rayDirection, graphicsData.glSpheres[iInd - triangles.NumberOfItems()], RTS, result);
	return result.hit && result.distance < closestDistance && result.distance * (-rayDirection[2]) >= minDistanceZ;
}

//! the fraction of light lightID that reaches point along lightDirection: 0 behind an opaque item, the product of (1-alpha)
//! of the transparent items in between (if transparency is rendered, maxTransparencyDepth > 0), 1 without any; each
//! transparent item counted once; the opaque item that blocked the last shadow ray of this thread and light is tested
//! first, as neighbouring pixels and samples are mostly blocked by the same (#3474, #3471)
RTfloat Raytracer::ShadowTransmission(const RTVector3D& point, const RTVector3D& lightDirection, const ResizableArray<GLTriangle>& triangles,
	const RaytracingSettings& RTS, RTfloat maxDistance, Index lightID)
{
	const RTfloat lowest = std::numeric_limits<RTfloat>::lowest();
	const bool transparentShadows = RTS.maxTransparencyDepth > 0;
	IntersectionResult hit;
	Index& lastOccluder = RTS.lastOccluder[raytracerThreadIndex][lightID];
	if (lastOccluder >= 0 && IntersectRayWithItem(point, lightDirection, lastOccluder, triangles, RTS, maxDistance, lowest, hit) &&
		(!transparentShadows || hit.alpha >= 1.f))
	{
		return 0.f;
	}

	constexpr Index maxTransparentItems = 16;
	Index transparentItems[maxTransparentItems];
	Index nTransparentItems = 0;
	RTfloat transmission = 1.f;
	TraverseGrid(point, lightDirection, RTS, maxDistance, [&](Index iInd)
		{
			if (!IntersectRayWithItem(point, lightDirection, iInd, triangles, RTS, maxDistance, lowest, hit)) { return false; }
			if (!transparentShadows || hit.alpha >= 1.f)
			{
				lastOccluder = iInd;
				transmission = 0.f;
				return true;
			}
			for (Index k = 0; k < nTransparentItems; k++) { if (transparentItems[k] == iInd) { return false; } }
			if (nTransparentItems < maxTransparentItems) { transparentItems[nTransparentItems++] = iInd; }
			transmission *= 1.f - EXUstd::Maximum(hit.alpha, 0.f);
			return transmission <= 0.f;
		});
	return transmission;
}

//! the precomputed shadow at a pixel of full resolution, from the four nearest pixels of reduced resolution, weighted
//! bilinearly and by the similarity of their depths to zDepth, which keeps the shadow at silhouettes (#3477)
ShadowValue Raytracer::UpsampleShadow(const RTVector3D& pixelNormalized, RTfloat zDepth) const
{
	//the pixel of reduced resolution xLow has its center at (2*xLow+1)/shadowWidth - 1
	RTfloat fx = 0.5f * ((pixelNormalized[0] + 1.f) * (RTfloat)RTS.shadowWidth - 1.f);
	RTfloat fy = 0.5f * ((pixelNormalized[1] + 1.f) * (RTfloat)RTS.shadowHeight - 1.f);
	Index x0 = EXUstd::Clamp((Index)std::floor(fx), (Index)0, RTS.shadowWidth - 1);
	Index y0 = EXUstd::Clamp((Index)std::floor(fy), (Index)0, RTS.shadowHeight - 1);
	Index x1 = EXUstd::Minimum(x0 + 1, RTS.shadowWidth - 1);
	Index y1 = EXUstd::Minimum(y0 + 1, RTS.shadowHeight - 1);
	RTfloat tx = EXUstd::Clamp(fx - (RTfloat)x0, 0.f, 1.f);
	RTfloat ty = EXUstd::Clamp(fy - (RTfloat)y0, 0.f, 1.f);

	const Index indices[4] = { y0 * RTS.shadowWidth + x0, y0 * RTS.shadowWidth + x1, y1 * RTS.shadowWidth + x0, y1 * RTS.shadowWidth + x1 };
	const RTfloat bilinear[4] = { (1.f - tx) * (1.f - ty), tx * (1.f - ty), (1.f - tx) * ty, tx * ty };
	RTfloat invTolerance = 1.f / RTS.shadowDepthTolerance;

	ShadowValue result = { 0.f, 0.f, 0.f, 0.f };
	RTfloat sumWeights = 0.f;
	for (Index k = 0; k < 4; k++)
	{
		RTfloat dz = (RTS.shadowDepths[indices[k]] - zDepth) * invTolerance;
		RTfloat weight = (bilinear[k] + 1e-4f) / (1.f + dz * dz);
		sumWeights += weight;
		for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++) { result[lightID] += weight * RTS.shadowValues[indices[k]][lightID]; }
	}
	if (!(sumWeights > 1e-20f)) //all four of another depth, e.g. a thin object in front of the background: bilinear
	{
		result = { 0.f, 0.f, 0.f, 0.f };
		sumWeights = 1.f;
		for (Index k = 0; k < 4; k++)
		{
			for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++) { result[lightID] += bilinear[k] * RTS.shadowValues[indices[k]][lightID]; }
		}
	}
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++) { result[lightID] /= sumWeights; }
	return result;
}

//! an angle in [0, 2 pi) from the bits of a point, the same on every platform for the same point; it rotates the samples
//! on the disk of a light from hit to hit, which turns the bands of a fixed pattern into fine noise (#3475)
static RTfloat HashAngle(const RTVector3D& point)
{
	uint32_t h = 2166136261u;
	for (Index i = 0; i < 3; i++)
	{
		uint32_t bits;
		std::memcpy(&bits, &point[i], sizeof(bits));
		h = (h ^ bits) * 16777619u;
		h ^= h >> 15;
	}
	h *= 0x2c1b3c6du;
	h ^= h >> 12;
	return (RTfloat)(h & 0xFFFFFFu) * (2.f * EXUstd::pi_f / 16777216.f);
}

//! the flat search tree (CSR) and the compact triangles, after RTS.searchTree is filled (#3474)
void Raytracer::BuildFlatSearchTree(const ResizableArray<GLTriangle>& triangles)
{
	Index nCells = RTS.searchTree.NumberOfCells();
	RTS.binOffsets.SetNumberOfItems(nCells + 1);
	Index count = 0;
	for (Index g = 0; g < nCells; g++)
	{
		RTS.binOffsets[g] = count;
		count += RTS.searchTree.GetItemsOfBin(g).NumberOfItems();
	}
	RTS.binOffsets[nCells] = count;
	RTS.binItems.SetNumberOfItems(count);
	for (Index g = 0; g < nCells; g++)
	{
		Index offset = RTS.binOffsets[g];
		for (Index item : RTS.searchTree.GetItemsOfBin(g)) { RTS.binItems[offset++] = item; }
	}

	RTS.compactTriangles.SetNumberOfItems(triangles.NumberOfItems());
	for (Index i = 0; i < triangles.NumberOfItems(); i++)
	{
		const GLTriangle& triangle = triangles[i];
		RTS.compactTriangles[i].v0 = triangle.points[0];
		RTS.compactTriangles[i].edge1 = triangle.points[1] - triangle.points[0];
		RTS.compactTriangles[i].edge2 = triangle.points[2] - triangle.points[0];
	}

	for (Index thread = 0; thread < RaytracingSettings::maxNThreads; thread++)
	{
		for (Index light = 0; light < MAX_LIGHTS_GLFW; light++) { RTS.lastOccluder[thread][light] = -1; }
	}
}

//refraction for transparency
RTVector3D Raytracer::Refract(const RTVector3D& I, const RTVector3D& N, RTfloat eta) 
{
	RTfloat cosi = std::clamp(I * N, -1.0f, 1.0f);
	RTfloat etai = 1.0f, etat = eta;
	RTVector3D n = N;
	if (cosi < 0) {
		cosi = -cosi;
	}
	else {
		std::swap(etai, etat);
		n = -N;
	}
	RTfloat etaRatio = etai / etat;
	RTfloat k = 1 - etaRatio * etaRatio * (1 - cosi * cosi);
	if (k < 0) {
		return RTVector3D{ 0, 0, 0 }; // Total internal reflection
	}
	return I * etaRatio + n * (etaRatio * cosi - std::sqrt(k));
}

template<class TVisit>
void Raytracer::TraverseGrid(const RTVector3D& rayOrigin, const RTVector3D& rayDirection, const RaytracingSettings& RTS,
	const RTfloat& cutOffDistance, const TVisit& visit) const
{
	Index stepX = 0, stepY = 0, stepZ = 0;
	RTfloat tDeltaX = 0, tDeltaY = 0, tDeltaZ = 0;
	Index ix = 0, iy = 0, iz = 0;
	RTfloat tMaxX = 0, tMaxY = 0, tMaxZ = 0;

	RTfloat tEntry = 0; //the ray enters the grid at rayOrigin + tEntry*rayDirection
	bool search = RTS.searchTree.GetBinsCrossedByLineInit(rayOrigin, rayDirection, RTS.tempSearchTreeBins[raytracerThreadIndex],
		stepX, stepY, stepZ,
		tDeltaX, tDeltaY, tDeltaZ,
		ix, iy, iz,
		tMaxX, tMaxY, tMaxZ, &tEntry);

	Index sx = RTS.searchTree.SizeX();
	Index sy = RTS.searchTree.SizeY();
	Index sz = RTS.searchTree.SizeZ();

	//a triangle that lies in several cells is tested once per ray: the items tested last, by their index modulo
	//the size (mailboxing); testing it again would give the same hit, which is not closer (#3468)
	constexpr Index mailboxSize = 32;
	Index mailbox[mailboxSize];
	for (Index& item : mailbox) { item = -1; }

	RTfloat tCell = 0; //the cell is entered at tEntry + tCell
	RTfloat cutOffMargin = 20.f*RTS.epsilon;
	const Index* items = RTS.binItems.GetDataPointer();
	const Index* offsets = RTS.binOffsets.GetDataPointer();

	// Traverse until the ray exits the box, or until the cells lie beyond cutOffDistance (#3468)
	while (search && ix >= 0 && ix < sx && iy >= 0 && iy < sy && iz >= 0 && iz < sz)
	{
		if (tEntry + tCell > cutOffDistance * (1.f + 1e-4f) + cutOffMargin) { return; } //a margin for the round-off of t

		Index cell = RTS.searchTree.GlobalIndex(ix, iy, iz);
		for (Index k = offsets[cell]; k < offsets[cell + 1]; k++)
		{
			Index iInd = items[k];
			Index& slot = mailbox[iInd & (mailboxSize - 1)];
			if (slot == iInd) { continue; }
			slot = iInd;
			if (visit(iInd)) { return; }
		}

		tCell = EXUstd::Minimum(tMaxX, EXUstd::Minimum(tMaxY, tMaxZ));
		search = RTS.searchTree.GetBinsCrossedByLineUpdate(
			stepX, stepY, stepZ,
			tDeltaX, tDeltaY, tDeltaZ,
			ix, iy, iz,
			tMaxX, tMaxY, tMaxZ);
	}
}

void Raytracer::IntersectRayWithTriangles(const RTVector3D& rayOrigin, const RTVector3D& rayDirection, RTfloat rayLength,
	const ResizableArray<GLTriangle>& triangles, const RaytracingSettings& RTS, IntersectionResult& closestHit,
	bool returnOnSingleHit, RTfloat minDistanceZ)
{
	IntersectionResult hit;
	closestHit.Init();
	closestHit.distance = rayLength; //for lights, we do not look for anything beyond rayLength

	TraverseGrid(rayOrigin, rayDirection, RTS, closestHit.distance, [&](Index iInd)
		{
			if (IntersectRayWithItem(rayOrigin, rayDirection, iInd, triangles, RTS, closestHit.distance, minDistanceZ, hit))
			{
				closestHit = hit;
				closestHit.triangleIndex = iInd;
				if (returnOnSingleHit || IsStaticTriangle(closestHit.triangleIndex)) { return true; }
			}
			return false;
		});
}


//for screen pixel or for reflection/refraction: compute pixel color of given ray origin and direction
RTVector3D Raytracer::ComputePixelColor(const RTVector3D& rayOrigin, const RTVector3D& rayDirection,
	const ResizableArray<GLTriangle>& triangles, const RaytracingSettings& RTS, RTfloat& zDepth, ShadowValue& shadowValue,
	Index reflectionDepth, Index transparencyDepth, Index shadowMode, const RTVector3D& rayOriginNormalized, RTfloat weight)
{
	IntersectionResult closestHit;
	RTfloat minDistanceZ = std::numeric_limits<RTfloat>::lowest();
	RTfloat maxDistanceTriangle = std::numeric_limits<RTfloat>::max();
	if (RTS.perspectiveFactor > perspectiveFactorLimit && reflectionDepth == 0 && transparencyDepth == 0)
	{
		//a ray from the eye: the triangles between the near and the far plane of the frustum, as OpenGL draws them (#3000)
		minDistanceZ = RTS.zNear;
		maxDistanceTriangle = RTS.zFar / EXUstd::Maximum(-rayDirection[2], 1e-6f);
	}
	else if (RTS.nearFarPlaneOffset[2] == 1.f)
	{
		minDistanceZ = rayOrigin[2] + RTS.nearFarPlaneOffset[0];
		maxDistanceTriangle = rayOrigin[2] + RTS.nearFarPlaneOffset[1];
	}

	if (RTS.useClippingPlane)// && reflectionDepth == 0 && transparencyDepth == 0)
	{
		bool hitFront;

		RTfloat distance;

		hitFront = RTS.clippingPlaneNormal * rayDirection < 0.f;
		if (EGeometry::LinePlaneIntersection(RTS.clippingPlanePoint, -RTS.clippingPlaneNormal,
			rayOrigin, rayDirection, distance))
		{
			RTfloat minDistanceZlocal = hitFront ? EXUstd::Maximum(distance*(-rayDirection[2]), minDistanceZ) : minDistanceZ;
			IntersectRayWithTriangles(rayOrigin, rayDirection,
				EXUstd::Minimum(RTS.maxSceneSize * RTS.zMaxSceneFactor * 2, maxDistanceTriangle),
				triangles, RTS,
				closestHit, false, minDistanceZlocal);
			if (!(closestHit.hit && IsStaticShadedTriangle(closestHit.triangleIndex)) )
			{
				if (hitFront)
				{
					if (closestHit.hit && closestHit.hitFromBack) //fails for wrong normals!
					{
						if (RTS.useClippingPlaneColor == 1)
						{
							return  RTS.clippingPlaneColor;
						}
						else if (RTS.useClippingPlaneColor == 2)
						{
							//special, but this doesnt work well for objects in objects
							return 0.75f * ColorRGBA2RGB(closestHit.color);
						}
						else
						{
							//do regular rendering
						}
					}
					//else: do regular rendering
				}
				else
				{
					if (closestHit.distance > distance)
					{
						closestHit.hit = false; //to use background
					}
				}
			}
		}
		else //orthogonal => just check the side
		{
			IntersectRayWithTriangles(rayOrigin, rayDirection, 
				//RTS.searchTreeBoxMaxRadius * 4, //original, too small for geometries with large aspect
				EXUstd::Minimum(RTS.maxSceneSize * RTS.zMaxSceneFactor * 2, maxDistanceTriangle),
				triangles, RTS,
				closestHit, false, minDistanceZ);

			if (closestHit.hit && !IsStaticShadedTriangle(closestHit.triangleIndex) &&
				(RTS.clippingPlaneNormal * (rayOrigin - RTS.clippingPlanePoint) > 0) )
			{
				closestHit.hit = false;
			}
		}
	}
	else
	{
		IntersectRayWithTriangles(rayOrigin, rayDirection, 
			EXUstd::Minimum(RTS.maxSceneSize * RTS.zMaxSceneFactor * 2, maxDistanceTriangle),
			triangles, RTS,
			closestHit, false, minDistanceZ);
	}

	if (!closestHit.hit)
	{
		shadowValue = { 1.f,1.f,1.f,1.f }; //no shadow at free sight! ( <-> artefacts at boundaries!)
		if (reflectionDepth == 0)
		{
			zDepth = 0.5f * rayDirection[2] * std::numeric_limits<RTfloat>::max(); //add 0.5 to avoid overflow
			if (!RTS.useGradientBackground)
			{
				return RTS.backgroundColor;
			}
			else
			{
				return RTS.backgroundColor * 0.5f * (1.f + rayOriginNormalized[1]) +
					RTS.backgroundColorBottom * 0.5f * (1.f - rayOriginNormalized[1]);
			}
		}
		else { return RTS.backgroundColorReflections; }
	}
	else
	{
		zDepth = rayOrigin[2] + rayDirection[2] * closestHit.distance;
	}
	if (shadowMode == 2 && reflectionDepth == 0 && transparencyDepth == 0)
	{
		shadowValue = UpsampleShadow(rayOriginNormalized, zDepth); //(#3477)
	}
	const GLMaterial& material = (*RTS.materials)[closestHit.materialIndex];

	RTVector3D hitPoint = rayOrigin + rayDirection * closestHit.distance;

	// Ambient base color (could also be black without lights ...)
	RTVector3D shadedColor;
	EXUmath::MultVectorComponents(RTS.ambientLightColor,
		RTVector3D({ closestHit.color[0], closestHit.color[1], closestHit.color[2] }),
		shadedColor);
	shadedColor += material.emission;
	RTfloat otherZ; //unused, dummy

	//shadowMode: 0=normal, 1=precompute shadow (returns shadow in RTVector3D[0]), 2=use computed shadow
	if (shadowMode == 1) { shadowValue = { 0.f, 0.f, 0.f, 0.f }; } //Initialize: 0=shadow, 1=full light

	//for overlay triangles (e.g. colorbar), we only use the basic color value
	if (IsStaticTriangle(closestHit.triangleIndex)) { return RTVector3D({ closestHit.color[0], closestHit.color[1], closestHit.color[2] }); }
	//a face seen from its back, e.g. an inward normal, to check imported meshes (#3275)
	if (RTS.useBackFaceColor && closestHit.hitFromBack && shadowMode != 1) { return RTS.backFaceColor; }

	for (Index lightID = 0; lightID < (Index)RTS.lights.size(); lightID++)
	{
		const RaytracingLight& light = RTS.lights[lightID];
		if (!light.active) { continue; }

		//soft shadows: the light as a disk of samples; a point light of radius lightRadius, a directional light of the
		//angular radius lightRadius (in radians, #3472)
		Index nLightPoints = (light.shadow
			&& light.lightRadius > 0.f
			&& RTS.lightRadiusVariations > 1
			&& shadowMode != 2
			&& reflectionDepth == 0
			&& transparencyDepth == 0) ? RTS.lightRadiusVariations : 1;

		RTfloat factLights = 1.f / (RTfloat)nLightPoints;

		//the direction and distance of the light, and the basis of its disk, once per light and hit, not per sample (#3468)
		RTfloat lightDistance0 = std::numeric_limits<RTfloat>::max();
		RTVector3D lightPos = { light.position[0], light.position[1], light.position[2] };
		RTVector3D lightDir0 = lightPos;
		RTVector3D basisN1, basisN2;
		if (!light.useCameraFrame) //in camera frame, everything is already correct, as model is already converted to sceen/camera coordinates
		{
			//openGL lights transform from the camera to the modelview frame; the lights are not rotated
			Matrix3DF rotationMV = EXUmath::Matrix4DtoMatrix3D(RTS.modelViewRM); //row-major
			lightDir0 = rotationMV * lightPos - light.position[3] * (RTS.translationView);
		}
		RTfloat diskRadius = 0.f; //the angular radius of the disk of the light, seen from the hit
		if (light.position[3] == 0.f) //only direction is used!
		{
			lightDir0.NormalizeSafe();
			lightDistance0 = (lightDir0 - hitPoint).GetL2Norm(); //for attenuation, we still compute distance!
			diskRadius = light.lightRadius;
		}
		else //light is used as position
		{
			lightDir0 -= hitPoint; //now lightDir is the direction
			lightDistance0 = EXUstd::Maximum(1e-5f, lightDir0.GetL2Norm());
			lightDir0 *= 1.f / lightDistance0;
			diskRadius = light.lightRadius / lightDistance0;
		}
		if (nLightPoints > 1) { EXUmath::ComputeOrthogonalBasisVectors(lightDir0, basisN1, basisN2); }

		//the samples: a Fibonacci spiral on the disk, equal areas per sample, rotated by an angle per hit (#3475)
		RTfloat rotation = (nLightPoints > 1) ? HashAngle(hitPoint) : 0.f;
		auto SampleDirection = [&](Index np)
		{
			if (nLightPoints == 1) { return lightDir0; }
			constexpr RTfloat goldenAngle = 2.39996323f; //pi*(3-sqrt(5))
			RTfloat radius = diskRadius * std::sqrt(((RTfloat)np + 0.5f) / (RTfloat)nLightPoints);
			RTfloat phi = (RTfloat)np * goldenAngle + rotation;
			return RTVector3D(lightDir0 + (radius * std::cos(phi)) * basisN1 + (radius * std::sin(phi)) * basisN2);
		};

		//the light that reaches the hit per sample, 0 in shadow (#3471); with adaptiveShadowSamples, the innermost sample and
		//the outermost ones first, and the others only if these do not agree, at the edges of shadows (#3476)
		constexpr Index maxLightSamples = 256;
		std::array<RTfloat, maxLightSamples> transmission;
		nLightPoints = EXUstd::Minimum(nLightPoints, maxLightSamples);
		//a hit of a weak reflected or refracted ray counts as lit, without shadow rays (#3486)
		if (shadowMode != 2 && light.shadow && weight >= RTS.minimumShadowWeight)
		{
			auto Trace = [&](Index np)
			{
				RTVector3D direction = SampleDirection(np);
				transmission[np] = ShadowTransmission(hitPoint + direction * RTS.shadowRayOffset, direction, triangles, RTS, lightDistance0, lightID);
			};
			Index nProbes = RTS.adaptiveShadowSamples;
			if (nLightPoints > 1 && nProbes > 1 && nProbes < nLightPoints)
			{
				Trace(0);
				bool agree = true;
				for (Index k = 1; k < nProbes; k++)
				{
					Trace(nLightPoints - k);
					if (transmission[nLightPoints - k] != transmission[0]) { agree = false; }
				}
				for (Index np = 1; np <= nLightPoints - nProbes; np++)
				{
					if (agree) { transmission[np] = transmission[0]; }
					else { Trace(np); }
				}
			}
			else
			{
				for (Index np = 0; np < nLightPoints; np++) { Trace(np); }
			}
		}
		else
		{
			for (Index np = 0; np < nLightPoints; np++) { transmission[np] = 1.f; }
		}

		for (Index np = 0; np < nLightPoints; np++)
		{
			RTfloat lightDistance = lightDistance0;
			RTVector3D lightDir = SampleDirection(np);
			RTfloat lightFraction = transmission[np];
			if (lightFraction == 0.f) { continue; }

			if (shadowMode == 2)
			{
				factLights = shadowValue[lightID]; //precomputed shadowValue (0=full shadow, 1=full light) influences light factor
			}

			if (shadowMode == 1)
			{
				shadowValue[lightID] += factLights * lightFraction; //for each light computation, we add the fraction of light contribution ( sum(factLights)==1 )
			}
			else
			{
				// Diffuse
				RTfloat diffuseIntensity = std::max(0.0f, closestHit.normal * lightDir);
				RTfloat attenuation = 1.0f / (
					light.constantAttenuation +
					light.linearAttenuation * lightDistance +
					light.quadraticAttenuation * lightDistance * lightDistance
					);

				RTVector3D lightContribution = {
					closestHit.color[0] * light.diffuse * diffuseIntensity * attenuation,
					closestHit.color[1] * light.diffuse * diffuseIntensity * attenuation,
					closestHit.color[2] * light.diffuse * diffuseIntensity * attenuation
				};

				shadedColor += (factLights * lightFraction) * lightContribution;

				// Specular (Phong)
				RTVector3D viewDir = -rayDirection;
				RTVector3D halfVec = (lightDir + viewDir);
				halfVec.NormalizeSafe();

				RTfloat adjustedShininess = std::max(1.0f, material.shininess);
				//RTfloat adjustedShininess = std::max(1.0f, material.shininess * (1.0f - material.roughness)); //for simplification, roughness is not used for now!
				RTfloat specIntensity = std::pow(std::max(0.0f, closestHit.normal * halfVec), adjustedShininess);
				shadedColor += (factLights * lightFraction) * material.specular * light.specular * specIntensity * attenuation;
			}
		}
	}
	if (shadowMode == 1) //return and retrieve computed shadowValue
	{ 
		return RTVector3D({ 0.f,0.f,0.f }); 
	} 

	if (IsStaticShadedTriangle(closestHit.triangleIndex)) 
	{ //we only like to have diffuse and specular effects, but no shadow
		//simple shading with specular component:
		RTVector3D lightDir({ 0.f,0.f,1.f });
		RTfloat intensity = 0.4f + 0.6f * std::max(0.0f, closestHit.normal * lightDir);
		RTVector3D shadedColor({
			closestHit.color[0] * intensity,
			closestHit.color[1] * intensity,
			closestHit.color[2] * intensity });

		shadedColor += RTVector3D(0.6f * std::pow(std::max(0.0f, closestHit.normal * lightDir), 32.f) );

		return shadedColor;
	}

	RTfloat reflRefrOffset = 0.0001f; //a reflected or refracted ray starts this far along its direction from the hit
	//and secondaryRayOffset off the surface on the side it leaves to: the offset along the ray alone lies within the
	//round-off of the hit at a grazing angle, and the ray hit the same surface again - dark pixels on a transparent plane (#4026)
	auto SecondaryOrigin = [&](const RTVector3D& direction)
	{
		RTfloat side = (direction * closestHit.normal >= 0.f) ? RTS.secondaryRayOffset : -RTS.secondaryRayOffset;
		return hitPoint + direction * reflRefrOffset + closestHit.normal * side;
	};
	// Reflection (recursive)
	RTVector3D reflectionColor = RTS.backgroundColorReflections;
	if (material.reflectivity > 0 && reflectionDepth < RTS.maxReflectionDepth )
	{
		RTVector3D reflectDir = rayDirection - 2.0f * (rayDirection * closestHit.normal) * closestHit.normal;
		reflectDir.NormalizeSafe();
		//a rough material blurs the reflection of a visible surface: the reflected rays spread over a cone of angular radius
		//roughness, on the rotated spiral of the soft shadows, and their colors averaged (#3473)
		Index nReflections = (material.roughness > 0.f && RTS.reflectionSamples > 1 && reflectionDepth == 0 && transparencyDepth == 0)
			? RTS.reflectionSamples : 1;
		if (nReflections == 1)
		{
			reflectionColor = ComputePixelColor(SecondaryOrigin(reflectDir), reflectDir, triangles, RTS, otherZ, shadowValue,
				reflectionDepth + 1,
				EXUstd::Maximum(reflectionDepth, transparencyDepth), //for now, transparency not used with reflection
				0, RTVector3D({ 0.f,0.f,0.f }), weight * material.reflectivity);
		}
		else
		{
			RTVector3D basisN1, basisN2;
			EXUmath::ComputeOrthogonalBasisVectors(reflectDir, basisN1, basisN2);
			constexpr RTfloat goldenAngle = 2.39996323f; //pi*(3-sqrt(5))
			RTfloat rotation = HashAngle(hitPoint);
			RTfloat rayWeight = weight * material.reflectivity / (RTfloat)nReflections;
			auto TraceReflection = [&](Index k)
			{
				RTfloat radius = material.roughness * std::sqrt(((RTfloat)k + 0.5f) / (RTfloat)nReflections);
				RTfloat phi = (RTfloat)k * goldenAngle + rotation;
				RTVector3D direction = reflectDir + (radius * std::cos(phi)) * basisN1 + (radius * std::sin(phi)) * basisN2;
				direction.NormalizeSafe();
				if (direction * closestHit.normal <= 0.f) { direction = reflectDir; } //not into the surface
				return ComputePixelColor(SecondaryOrigin(direction), direction, triangles, RTS, otherZ, shadowValue,
					reflectionDepth + 1, EXUstd::Maximum(reflectionDepth, transparencyDepth), 0, RTVector3D({ 0.f,0.f,0.f }), rayWeight);
			};
			reflectionColor = RTVector3D({ 0.f, 0.f, 0.f });
			for (Index k = 0; k < nReflections; k++) { reflectionColor += TraceReflection(k); }
			reflectionColor *= 1.f / (RTfloat)nReflections;
		}
	}

	//Transparency/Refraction
	RTVector3D refractionColor = { 0,0,0 };
	RTfloat alphaUsed = closestHit.alpha;

	if (alphaUsed < 1.0f && transparencyDepth < RTS.maxTransparencyDepth) {
		RTVector3D refractDir = Refract(rayDirection, closestHit.normal, material.ior);
		refractDir.NormalizeSafe();
		if (refractDir.GetL2NormSquared() > 0.0f)
		{  // No total internal reflection
			refractionColor = ComputePixelColor(SecondaryOrigin(refractDir), refractDir,
				triangles, RTS, otherZ, shadowValue, EXUstd::Maximum(reflectionDepth, transparencyDepth), transparencyDepth + 1, 0,
				rayOriginNormalized, weight * (1.f - alphaUsed)); //use original rayOriginNormalized for gradient background in case of pure transparency, if we look through objects (not considering then refraction!)
		}
		else
		{
			refractionColor = RTS.backgroundColor;
		}
	}
	else { alphaUsed = 1.f; } //to keep original color in case that there is no transparency!

	// Combine: reflection + refraction + local shading
	RTVector3D localWithReflection = shadedColor * (1.0f - material.reflectivity) + reflectionColor * material.reflectivity;
	RTVector3D finalColor = localWithReflection * alphaUsed + refractionColor * (1.0f - alphaUsed);

	if (RTS.globalFogDensity > 0.f)
	{
		// distance from camera to hit point
		RTfloat fogDistance = closestHit.distance; (hitPoint - rayOrigin).GetL2Norm();
		fogDistance /= 2.f * RTS.searchTreeBoxMaxRadius; //normalize distance

		// exponential fog factor (more realistic than linear)
		RTfloat fogFactor = std::exp(-RTS.globalFogDensity * fogDistance);
		fogFactor = std::clamp(fogFactor, 0.0f, 1.0f); // ensure in [0, 1]

		// blend final color with fog
		finalColor = finalColor * fogFactor + RTS.globalFogColor * (1.0f - fogFactor);
	}

	return finalColor;
}

void Raytracer::RasterizeLine(const RTVector3D& p0, const RTVector3D& p1, const RTVector4D& color0, const RTVector4D& color1,
						      ResizableArray<RTfloat>& zdepths, ResizableArray<unsigned char>& pixelsRGBA,
							  const RaytracingSettings& RTS, bool isStaticObject, RTfloat nearPlaneZ)
{
	const RTfloat p = isStaticObject ? 0 : RTS.perspectiveFactor;
	bool usePerspective = (p > perspectiveFactorLimit);
	const RTfloat dist = usePerspective ? (RTS.zoom / p) : 0.0f;
	//the eye: at z = dist in front of the focal plane for the model-centric view, at the origin for the camera-centric
	//one, as ToPerspectiveRay puts it; the depth of a line is interpolated with the distance from it (#2951)
	const RTfloat eyeZ = (usePerspective && RTS.modelCentricView) ? dist : 0.0f;
	//DELETE:
	//RTfloat projectionNearMinPlane = RTS.projectionNearMin; //needed for projection, not for the clipping of screen
	//if (RTS.nearFarPlaneOffset[2] == 1.f)
	//{
	//	projectionNearMinPlane = EXUstd::Maximum(RTS.nearFarPlaneOffset[0], RTS.projectionNearMin);
	//}


	auto ModelViewToScreen = [&](const RTVector3D& p_world) -> RTVector3D {
		//must be synchronized with ToPerspectiveRay !
		if (!usePerspective) 
		{
			//orthographic projection
			RTfloat sx = (p_world[0] / (RTS.zoom * RTS.ratio) + 1.f) * 0.5f * RTS.imageWidth;
			RTfloat sy = (p_world[1] / RTS.zoom + 1.f) * 0.5f * RTS.imageHeight;
			return RTVector3D({ sx, sy, p_world[2] });
		}
		else 
		{
			//perspective projection: scale based on distance from eye (dist - z)
			//objects at z=0 have scale 1.0.
			RTfloat scale = dist / EXUstd::Maximum(dist - p_world[2], 1e-6f);
			if (!RTS.modelCentricView)
			{
				//the eye at the origin, the angle of view of the frustum (#3000)
				scale = RTS.zoom / (RTS.tanHalfAngle * EXUstd::Maximum(-p_world[2], 1e-6f));
			}
			RTfloat sx = (p_world[0] * scale / (RTS.zoom * RTS.ratio) + 1.f) * 0.5f * RTS.imageWidth;
			RTfloat sy = (p_world[1] * scale / RTS.zoom + 1.f) * 0.5f * RTS.imageHeight;
			return RTVector3D({ sx, sy, p_world[2] });
		}
	};

	//reverse function to find world coordinates at z_world
	auto ScreenToModelView = [&](RTfloat x_scr, RTfloat y_scr, RTfloat z_world) -> RTVector3D {
		if (!usePerspective) {
			RTfloat mx = RTS.zoom * RTS.ratio * ((x_scr + 0.5f) / (0.5f * RTS.imageWidth) - 1.f);
			RTfloat my = RTS.zoom * ((y_scr + 0.5f) / (0.5f * RTS.imageHeight) - 1.f);
			return RTVector3D({ mx, my, z_world });
		}
		else {
			RTfloat invScale = RTS.modelCentricView ? (dist - z_world) / dist
				: RTS.tanHalfAngle * EXUstd::Maximum(-z_world, 1e-6f) / RTS.zoom; //inverse of ModelViewToScreen (#3000)
			RTfloat mx = RTS.zoom * RTS.ratio * ((x_scr + 0.5f) / (0.5f * RTS.imageWidth) - 1.f) * invScale;
			RTfloat my = RTS.zoom * ((y_scr + 0.5f) / (0.5f * RTS.imageHeight) - 1.f) * invScale;
			return RTVector3D({ mx, my, z_world });
		}
	};

	RTfloat lineWidth = RTS.lineWidth * RTS.AAfactor;

	RTVector3D s0 = ModelViewToScreen(p0);
	RTVector3D s1 = ModelViewToScreen(p1);

	//needs to be excluded, as some lines may be really far away => very costly!
	if ((s0[0] < -RTS.imageWidth || s0[0] >= 2 * RTS.imageWidth
		|| s0[1] < -RTS.imageHeight || s0[1] >= 2 * RTS.imageHeight) ||
	   (s1[0] < -RTS.imageWidth || s1[0] >= 2 * RTS.imageWidth
		|| s1[1] < -RTS.imageHeight || s1[1] >= 2 * RTS.imageHeight) ) { return; }

	RTfloat invW0 = 1.0f;
	RTfloat invW1 = 1.0f;

	if (usePerspective)
	{
		//adjust linear interpolation to correct interpolation of zDepth and color
		RTfloat w0 = eyeZ - s0[2]; //distance from eye to p0
		RTfloat w1 = eyeZ - s1[2]; //distance from eye to p1

		//safety for short distances (usually not relevant)
		if (w0 < 0.001f) { w0 = 0.001f; }
		if (w1 < 0.001f) { w1 = 0.001f; }

		invW0 = 1.0f / w0;
		invW1 = 1.0f / w1;
	}

	//colors divided by W for correct interpolation
	//RTVector4D colorW0 = color0 * invW0;
	//RTVector4D colorW1 = color1 * invW1;

	RTfloat dx = s1[0] - s0[0];
	RTfloat dy = s1[1] - s0[1];
	RTfloat length = std::sqrt(dx * dx + dy * dy);
	if (length < 1e-6f) { return; }

	//steps of at most one pixel, so that the pixels of a line and of a polyline touch; a line shorter than a pixel draws
	//its two end points (#4091)
	int steps = std::max(1, static_cast<int>(std::ceil(length)));
	float diameter = lineWidth / 2.001f;
	int radiusMin = int(diameter*0.5f);
	int radiusMax = std::max(0,int(std::round(diameter - int(diameter * 0.5f)) ) );
	RTfloat z = 0.f;
	RTfloat currentW = 1.f;
	for (int i = 0; i <= steps; ++i)
	{
		RTfloat t = (RTfloat)i / (RTfloat)steps;

		RTfloat x = s0[0] + dx * t;
		RTfloat y = s0[1] + dy * t;

		if (!usePerspective)
		{
			z = s0[2] + (s1[2] - s0[2]) * t; //linear approximation
		}
		else
		{
			//interpolate the reciprocal of W
			RTfloat currentInvW = (1.f - t) * invW0 + t * invW1;
			currentW = 1.0f / currentInvW;
			//perspective-correct world Z
			z = eyeZ - currentW;
		}

		if (RTS.useClippingPlane && !isStaticObject)
		{
			//check if line is in clipping plane
			//RTVector3D p({ x,y,z });
			if (RTS.clippingPlaneNormal * (ScreenToModelView(x,y,z) - RTS.clippingPlanePoint) > 0)
			{
				continue; //skip point
			}
		}

		RTVector4D color = (1.f - t) * color0 + t * color1; //({ 0,0,0,1 }); //linear interpolation of color
		if (EXUvis::IsContourColor(color)) { color = EXUvis::DecodeContourColor(color, *visSettings); } //the value interpolated (#3539)
		//RTVector4D color = ((1.f - t) * colorW0 + t * colorW1) * currentW; //correct color interpolation

		int maxWidth = radiusMin + radiusMax;
		for (int oy = -radiusMax; oy <= radiusMin; ++oy)
		{
			for (int ox = -radiusMax; ox <= radiusMin; ++ox)
			{
				if ((maxWidth >= 3 && (abs(ox)+abs(oy) >= maxWidth+maxWidth%2)) 
					//|| (maxWidth >= 4 && (abs(ox) + abs(oy) >= maxWidth-1)) 
					) {continue; } //avoid much thicker diagonal lines ...
				int px = int(std::round(x)) + ox;
				int py = int(std::round(y)) + oy;

				if (px < 0 || px >= RTS.imageWidth || py < 0 || py >= RTS.imageHeight) { continue; }

				Index pixelIdx = py * RTS.imageWidth + px;
				RTfloat zWithBias = z + RTS.zBiasLines;

				if ((zWithBias > zdepths[pixelIdx] && zWithBias < nearPlaneZ) || isStaticObject)
				{
					zdepths[pixelIdx] = zWithBias;
					Index iRGBA = pixelIdx * RTS.RTcolorDepth;
					RTfloat alpha = color[3];
					for (int c = 0; c < 3; ++c) // RGB channels
					{
						RTfloat existing = pixelsRGBA[iRGBA + c] / 255.f;
						RTfloat newValue = color[c] * alpha + existing * (1.0f - alpha);
						pixelsRGBA[iRGBA + c] = FloatColorToByte(newValue);
					}
				}
			}
		}
	}
}

void Raytracer::RasterizeCharacter(int charIndex, const RTVector3D& posPixels,
	const RTVector4D& color, RTfloat fontFactor, bool alwaysInFront, bool vertical)
{
	RTfloat originZ = posPixels[2];

	int ix = (int)posPixels[0];
	int iy = (int)posPixels[1];

	//std::cout << "ix=" << ix << ", iy=" << iy << ", f=" << fontFactor << "\n";

	// 1. Basic Image Bounds Check for the Origin
	//if (ix < 0 || ix >= RTS.imageWidth || iy < 0 || iy >= RTS.imageHeight) return;
	const RTfloat extent = fontFactor * (RTfloat)(RTfloat)EXUstd::Maximum((Index)bitmapFont.characterWidth, (Index)bitmapFont.characterHeight);
	if (ix < -extent || ix >= RTS.imageWidth + (vertical ? extent : 0.f) || iy < -extent || iy >= RTS.imageHeight) { return; }

	// 2. Visibility Check (Per request: check origin only to avoid artifacts)
	// The reference code implies that larger Z values are "in front" or overwrite 
	// existing pixels (logic: if zWithBias > zdepths[i] -> draw).
	//Index originIdx = iy * RTS.imageWidth + ix;
	RTfloat zWithBias = originZ + RTS.zBiasLines; // Reuse line bias or add a specific text bias

	// If the text origin is behind what's already in the buffer, skip drawing.
	//if (!alwaysInFront && zWithBias <= RTS.zDepths[originIdx])
	//{
	//	return;
	//}

	// 3. Setup Dimensions
	const unsigned char* bitmap = fontBitmaps[charIndex-bitmapFont.characterOffset];
	int srcW = bitmapFont.characterWidth;
	int srcH = bitmapFont.characterHeight;
	int srcLineW = bitmapFont.characterByteWidth * 8; //characters are 8-bit aligned

	// Calculate scaled dimensions
	int dstW = static_cast<int>(srcW * fontFactor+1.f);
	int dstH = static_cast<int>(srcH * fontFactor+1.f);

	// 4. Rasterize the Character Bitmap
	for (int dy = 0; dy < dstH; ++dy)
	{
		for (int dx = 0; dx < dstW; ++dx)
		{
			// Calculate screen coordinates
			int px = vertical ? ix - dy : ix + dx; //vertical: turned by 90 degrees about the origin, reading upwards
			int py = vertical ? iy + dx : iy + dy;

			// Clip against screen boundaries
			if (px < 0 || px >= RTS.imageWidth || py < 0 || py >= RTS.imageHeight) { continue; }

			Index pixelIdx = py * RTS.imageWidth + px;
			if (!alwaysInFront && zWithBias <= RTS.zDepths[pixelIdx]) { continue; }

			// Texture coordinates: the mean of the source pixels covered by the pixel (box filter); the font has 64 px
			// and is drawn mostly at 8 to 20 px, where a single sample per pixel loses thin strokes (#4129)
			int sx0 = EXUstd::Minimum((int)(dx / fontFactor), srcW - 1);
			int sy0 = EXUstd::Minimum((int)(dy / fontFactor), srcH - 1);
			int sx1 = EXUstd::Minimum(EXUstd::Maximum(sx0 + 1, (int)((dx + 1) / fontFactor)), srcW);
			int sy1 = EXUstd::Minimum(EXUstd::Maximum(sy0 + 1, (int)((dy + 1) / fontFactor)), srcH);

			RTfloat texR = 0.f, texG = 0.f, texB = 0.f, texA = 0.f;
			for (int sy = sy0; sy < sy1; ++sy)
			{
				for (int sx = sx0; sx < sx1; ++sx)
				{
					int srcIdx = (sy * srcLineW + sx) * RTS.RTcolorDepth; // RGBA bitmap, 4 bytes per pixel
					texR += bitmap[srcIdx + 0];
					texG += bitmap[srcIdx + 1];
					texB += bitmap[srcIdx + 2];
					texA += bitmap[srcIdx + 3];
				}
			}
			const RTfloat sampleFactor = 1.f / (255.f * (RTfloat)((sx1 - sx0) * (sy1 - sy0))); // normalized to 0..1
			texR *= sampleFactor;
			texG *= sampleFactor;
			texB *= sampleFactor;
			texA *= sampleFactor;

			// Combine Texture Color with Input Tint Color
			// ResultAlpha = TextureAlpha * TintAlpha
			RTfloat finalAlpha = texA * color[3];

			// Optimization: Skip fully transparent pixels
			if (finalAlpha <= 0.001f) { continue; }

			// Calculate final RGB based on Texture * Tint
			RTVector4D finalColor;
			finalColor[0] = texR * color[0];
			finalColor[1] = texG * color[1];
			finalColor[2] = texB * color[2];

			// 5. Blend with Background
			Index iRGBA = pixelIdx * RTS.RTcolorDepth;

			// NOTE: We do NOT update zdepths[pixelIdx] here.
			// Since we validated the Z-position at the origin, we draw the 
			// whole character "flat" on top without modifying the depth buffer.
			// This prevents the character from occluding other geometry 
			// if the character rectangle is large.

			for (int c = 0; c < 3; ++c) // Update RGB channels
			{
				RTfloat existing = RTS.pixelsRGBA[iRGBA + c] / 255.f;
				// Standard Alpha Blending: src * alpha + dst * (1 - alpha)
				RTfloat newValue = finalColor[c] * finalAlpha + existing * (1.0f - finalAlpha);
				RTS.pixelsRGBA[iRGBA + c] = FloatColorToByte(newValue);
			}
		}
	}
}

//! draw a 0-terminated text string with fontSize, including monitor scaling factor; 
//! position p is in modelview coordinates, like in OpenGL DrawString!
//! offset is given relative to character width (X), height (Y) and scene Z-size (Z); offset is not rotated
void Raytracer::DrawString(const char* text, float fontSizeScaled, const RTVector3D& p, const RTVector3D& offset, Float4 color,
	bool transparent, bool alwaysInFront, bool isStaticObject, bool vertical)
{
	float fontScaling = fontSizeScaled / (float)bitmapFont.fontSize;
	fontScaling *= RTS.AAfactor / (float)RTS.imageSizeFactor;

	const RTfloat perspectiveFactor = isStaticObject ? 0 : RTS.perspectiveFactor;
	const RTfloat dist = (perspectiveFactor > perspectiveFactorLimit) ? (RTS.zoom / perspectiveFactor) : 0.0f;
	RTfloat scale = (perspectiveFactor <= perspectiveFactorLimit) ? 1 : dist / EXUstd::Maximum(dist - p[2], 1e-6f);
	if (perspectiveFactor > perspectiveFactorLimit && !RTS.modelCentricView) //the eye at the origin, as the rays (#3000)
	{
		scale = RTS.zoom / (RTS.tanHalfAngle * EXUstd::Maximum(-p[2], 1e-6f));
	}
	fontScaling *= EXUstd::Minimum(20.f, scale);

	auto ModelViewToScreen = [&](const RTVector3D& p_world) -> RTVector3D {
		if (perspectiveFactor <= perspectiveFactorLimit) {
			//orthographic projection
			RTfloat sx = (p_world[0] / (RTS.zoom * RTS.ratio) + 1.f) * 0.5f * RTS.imageWidth;
			RTfloat sy = (p_world[1] / RTS.zoom + 1.f) * 0.5f * RTS.imageHeight;
			return RTVector3D({ sx, sy, p_world[2] });
		}
		else {
			//perspective projection: scale based on distance from eye (dist - z)
			//objects at z=0 have scale 1.0.
			RTfloat sx = (p_world[0] * scale / (RTS.zoom * RTS.ratio) + 1.f) * 0.5f * RTS.imageWidth;
			RTfloat sy = (p_world[1] * scale / RTS.zoom + 1.f) * 0.5f * RTS.imageHeight;
			return RTVector3D({ sx, sy, p_world[2] });
		}
	};

	RTVector3D posPixels = ModelViewToScreen(p);

	if (!transparent) //choose in which sense non-transparent characters are drawn
	{
		float avColor = (3.f) * (color[0] + color[1] + color[2]);
		if (avColor < 0.4) //very dark colors are not visible
		{
			color[0] = EXUstd::Minimum(1.f, color[0] + 1.f - avColor);
			color[1] = EXUstd::Minimum(1.f, color[1] + 1.f - avColor);
			color[2] = EXUstd::Minimum(1.f, color[2] + 1.f - avColor);
		}
	}

	//draw multi-line string character-by-character
	float w = (float)bitmapFont.characterWidth * fontScaling;
	float h = (float)bitmapFont.characterHeight * fontScaling;

	posPixels[0] += offset[0] * w;
	posPixels[1] += offset[1] * h;
	RTfloat zOffset = offset[2] * RTS.searchTree.GetBox().SizeZ();

	float colOff = 0;
	float lineOff = 0;

	guint updatedIndex = 0;
	gchar cUnicode = bitmapFont.GetUnicodeCharacterFromUTF8(text, updatedIndex);

	while (cUnicode != 0)
	{
		//use UTF-8 encoding: https://de.wikipedia.org/wiki/UTF-8
		//accept unicode characters: https://www.utf8-chartable.de/unicode-utf8-table.pl?unicodeinhtml=dec&htmlent=1
		if (cUnicode != (guint)'\n')
		{
			//std::cout << c << ":" << ci << "\n";
			if (cUnicode >= bitmapFont.characterOffset && cUnicode < bitmapFont.nCharacters + bitmapFont.characterOffset) //do not print control characters ...
			{
				//print character
				//std::cout << (char)cUnicode;
				if (vertical) { RasterizeCharacter(cUnicode, Float3({ posPixels[0] - lineOff, posPixels[1] + colOff, p[2] + zOffset }), color, fontScaling, alwaysInFront, true); }
				else { RasterizeCharacter(cUnicode, Float3({ posPixels[0] + colOff, posPixels[1] + lineOff, p[2] + zOffset }), color, fontScaling, alwaysInFront); }
			}
			colOff += w;
		}
		else
		{
			colOff = 0;
			lineOff -= h;
		}
		cUnicode = bitmapFont.GetUnicodeCharacterFromUTF8(text, updatedIndex);
	}
	//std::cout << "\n";

}


//! the primitives of the scopes or of the buttons, sliders and labels, in pixels of the window, into the image: the
//! rectangles blended, the lines and texts as static objects (#3237, #4127)
void Raytracer::DrawPixelGraphics(const ScopePlot::Graphics& pixelGraphics, Index width, Index height, RTfloat nearPlaneZ)
{
	const RTfloat factorX = (RTfloat)RTS.imageWidth / (RTfloat)width; //pixels of the image per pixel of the window
	const RTfloat factorY = (RTfloat)RTS.imageHeight / (RTfloat)height;
	auto ModelView = [&](const Float2& p) {
		return RTVector3D({ RTS.zoom * RTS.ratio * (2.f * p[0] / (RTfloat)width - 1.f), RTS.zoom * (2.f * p[1] / (RTfloat)height - 1.f), 0.f });
	};
	const RTfloat lineWidth = RTS.lineWidth;
	for (const ScopePlot::Item& item : pixelGraphics.items)
	{
		if (item.type == ScopePlot::ItemType::Rectangle)
		{
			Index ix0 = EXUstd::Maximum((Index)0, (Index)std::round(item.p0[0] * factorX));
			Index ix1 = EXUstd::Minimum(RTS.imageWidth, (Index)std::round(item.p1[0] * factorX));
			Index iy0 = EXUstd::Maximum((Index)0, (Index)std::round(item.p0[1] * factorY));
			Index iy1 = EXUstd::Minimum(RTS.imageHeight, (Index)std::round(item.p1[1] * factorY));
			RTfloat alpha = item.color[3];
			for (Index iy = iy0; iy < iy1; iy++)
			{
				for (Index ix = ix0; ix < ix1; ix++)
				{
					Index iRGBA = (iy * RTS.imageWidth + ix) * RTS.RTcolorDepth;
					for (Index k = 0; k < 3; k++)
					{
						RTS.pixelsRGBA[iRGBA + k] = FloatColorToByte(item.color[k] * alpha + RTS.pixelsRGBA[iRGBA + k] / 255.f * (1.f - alpha));
					}
				}
			}
		}
		else if (item.type == ScopePlot::ItemType::Line)
		{
			RTS.lineWidth = item.width / (RTfloat)RTS.imageSizeFactor; //RasterizeLine multiplies it with AAfactor
			RasterizeLine(ModelView(item.p0), ModelView(item.p1), item.color, item.color, RTS.zDepths, RTS.pixelsRGBA, RTS, true, nearPlaneZ);
		}
		else
		{
			DrawString(item.text.c_str(), item.width, ModelView(item.p0), RTVector3D({ 0.f, 0.f, 0.f }), item.color, true, true, true, item.vertical);
		}
	}
	RTS.lineWidth = lineWidth;
}

void Raytracer::CopyVisSettings2RTS(Index viewID)
{
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

	//copy current material information from visSettings (change of material always updates visSettings!)
	basicVisualizationSystemContainer->CopyMaterialsFromVisualizationSettings();

	//Raytracing settings:
	RTS.maxReflectionDepth = EXUstd::Clamp(visSettings->raytracer.maxReflectionDepth, 0, 32);
	RTS.reflectionSamples = EXUstd::Clamp(visSettings->raytracer.reflectionSamples, 1, 256);
	RTS.maxTransparencyDepth = EXUstd::Clamp(visSettings->raytracer.maxTransparencyDepth, 0, 32);
	RTS.keepWindowActive = visSettings->raytracer.keepWindowActive;
	RTS.backgroundColorReflections = ColorRGBA2RGB(visSettings->raytracer.advanced.backgroundColorReflections);
	RTS.backFaceColor = ColorRGBA2RGB(visSettings->raytracer.advanced.backFaceColor);
	RTS.useBackFaceColor = visSettings->raytracer.advanced.backFaceColor[3] > 0.f;
	RTS.ambientLightColor = ColorRGBA2RGB(visSettings->openGL.lightModelAmbient); //previously: raytracer.ambientLightColor);
	RTS.globalFogDensity = visSettings->raytracer.globalFogDensity;
	RTS.globalFogColor = ColorRGBA2RGB(visSettings->raytracer.globalFogColor);
	RTS.lightRadiusVariations = EXUstd::Clamp(visSettings->raytracer.lightRadiusVariations, 0, 256);
	RTS.shadowScalingFactor = EXUstd::Clamp(visSettings->raytracer.advanced.shadowScalingFactor, 0, 16);
	RTS.shadowSmoothingSteps = EXUstd::Clamp(visSettings->raytracer.advanced.shadowSmoothingSteps, 0, 32);
	RTS.adaptiveShadowSamples = EXUstd::Clamp(visSettings->raytracer.advanced.adaptiveShadowSamples, 0, 256);
	RTS.minimumShadowWeight = EXUstd::Clamp(visSettings->raytracer.advanced.minimumShadowWeight, 0.f, 1.f);

	RTS.verbose = visSettings->raytracer.verbose;
	//0: the logical processors; the tiles are balanced dynamically, so all of them pay (#3439, #3445)
	Index numberOfThreads = visSettings->raytracer.numberOfThreads;
	if (numberOfThreads == 0) { numberOfThreads = (Index)std::thread::hardware_concurrency(); }
	RTS.numberOfThreads = EXUstd::Clamp(numberOfThreads, 1, RTS.maxNThreads);
	RTS.tilesPerThread = visSettings->raytracer.advanced.tilesPerThread;
	RTS.imageSizeFactor = EXUstd::Clamp(visSettings->raytracer.imageSizeFactor, 1, 16);
	RTS.zMaxSceneFactor = visSettings->openGL.zMaxSceneFactor;
	RTS.nearFarPlaneOffset = settingsView.camera.nearFarPlaneOffset;

	//RTS.zBiasLines //at raytracer

	//openGL settings:
	RTS.AAfactor = EXUstd::Clamp(visSettings->raytracer.multiSampling,1,4); // 2x supersampling; higher quality
	RTS.showLines = settingsView.scene.showLines || settingsView.scene.showFaceEdges || settingsView.scene.showMeshEdges;
	RTS.useClippingPlane =settingsView.camera.clippingPlaneNormal.GetL2NormSquared() != 0.f; //normal is set with model rotation!
	RTS.clippingPlaneDistance =settingsView.camera.clippingPlaneDistance;
	RTS.clippingPlaneColor = ColorRGBA2RGB(visSettings->openGL.advanced.clippingPlaneColor);
	RTS.useClippingPlaneColor = (Index)visSettings->openGL.advanced.clippingPlaneColor[3];
	RTS.globalMaxAlpha = settingsView.scene.facesTransparent ? visSettings->openGL.faceTransparencyGlobal : 1.f;

	//visibility settings:
	RTS.lineWidth = EXUstd::Clamp(visSettings->openGL.lineWidth,0.f,16.f);
	RTS.zBiasLines = visSettings->openGL.advanced.polygonOffset;
	RTS.perspectiveFactor = settingsView.camera.perspective;
	RTS.modelCentricView = settingsView.camera.modelCentricView;
	RTS.useGradientBackground = visSettings->general.useGradientBackground;

	RTS.backgroundColor = ColorRGBA2RGB(visSettings->general.backgroundColor);
	RTS.backgroundColorBottom = ColorRGBA2RGB(visSettings->general.backgroundColorBottom);

	for (Index lightID = 0; lightID < (Index)RTS.lights.size(); lightID++)
	{
		const VSettingsLight& settingsLight = GetSettingsLight(lightID, *visSettings);
		
		RTS.lights[lightID].active = settingsLight.enable;
		RTS.lights[lightID].shadow = settingsLight.shadow > 0;
		RTS.lights[lightID].diffuse = settingsLight.diffuse;
		RTS.lights[lightID].specular = settingsLight.specular;
		RTS.lights[lightID].constantAttenuation = settingsLight.constantAttenuation;
		RTS.lights[lightID].linearAttenuation = settingsLight.linearAttenuation;
		RTS.lights[lightID].quadraticAttenuation = settingsLight.quadraticAttenuation;
		RTS.lights[lightID].position = settingsLight.position;
		RTS.lights[lightID].lightRadius = settingsLight.lightRadius;
		RTS.lights[lightID].useCameraFrame = settingsLight.useCameraFrame;
	}

}

bool inSoftwareRenderer = false;
//! software renderer used instead of OpenGL renderer
void Raytracer::SensorTraceLines(VisualizationSystemContainerBase* visualizationSystemContainer, const VisualizationSettings& visSettings,
	ResizableArray<GLLine>& lines, Index viewID)
{
	lines.SetNumberOfItems(0);
	const VSettingsTraces& traces = visSettings.sensors.traces;
	if (!traces.showPositionTrace && !traces.showVectors && !traces.showTriads) { return; }
	if (SystemHiddenInView(viewID, traces.sensorsMbsNumber, visSettings)) { return; } //view[viewID].scene.hideMbs (#3442)

	const ArrayIndex& positionSensors = traces.listOfPositionSensors;
	const ArrayIndex& vectorSensors = traces.listOfVectorSensors;
	const ArrayIndex& triadSensors = traces.listOfTriadSensors;
	Index positionsShowEvery = EXUstd::Maximum(1, traces.positionsShowEvery); //max in order to avoid crash in case of 0 or negative numbers
	Index vectorsShowEvery = EXUstd::Maximum(1, traces.vectorsShowEvery);
	Index triadsShowEvery = EXUstd::Maximum(1, traces.triadsShowEvery);
	const ArrayFloat& edgeColors = traces.traceColors;
	bool showVectors = traces.showVectors && (positionSensors.NumberOfItems() == vectorSensors.NumberOfItems());
	bool showTriads = traces.showTriads && (positionSensors.NumberOfItems() == triadSensors.NumberOfItems());
	float vectorScaling = traces.vectorScaling;
	float triadSize = traces.triadSize;

	Vector3DList positions;
	Vector3DList vectors;
	Matrix3DList triads;
	Vector values;
	GLLine line;
	auto Add = [&lines, &line, &traces](const Float3& p0, const Float3& p1, const Float4& color, Index sensorNumber)
	{
		line.itemID = Index2ItemID(sensorNumber, ItemType::Sensor, traces.sensorsMbsNumber); //the sensor that drew the line
		line.point1 = p0; line.point2 = p1; line.color1 = color; line.color2 = color;
		lines.Append(line);
	};

	//if there is no list of position sensors, all sensors are taken as long as there are any
	Index i = 0;
	bool further = true;
	while ((positionSensors.NumberOfItems() > 0 && i < positionSensors.NumberOfItems()) || (positionSensors.NumberOfItems() == 0 && further))
	{
		Float4 color({ 0.f, 0.f, 0.f, 1.f });
		if (edgeColors.NumberOfItems() >= (i + 1) * 4)
		{
			for (Index j = 0; j < 4; j++) { color[j] = edgeColors[i * 4 + j]; }
		}
		Index positionSensorIndex = i < positionSensors.NumberOfItems() ? positionSensors[i] : i;
		Index vectorSensorIndex = (i < vectorSensors.NumberOfItems() && showVectors) ? vectorSensors[i] : -1;
		Index triadSensorIndex = (i < triadSensors.NumberOfItems() && showTriads) ? triadSensors[i] : -1;

		further = visualizationSystemContainer->GetSensorsPositionsVectorsLists(traces.sensorsMbsNumber, positionSensorIndex,
			vectorSensorIndex, triadSensorIndex, positions, vectors, triads, values, traces);

		auto P = [&positions](Index j) { return Float3({ (float)positions[j][0], (float)positions[j][1], (float)positions[j][2] }); };
		Index n = positions.NumberOfItems();
		if (traces.showPositionTrace)
		{
			Index jLast = -1;
			for (Index j = 0; j < n; j++)
			{
				if (j % positionsShowEvery == 0 || j == n - 1)
				{
					if (jLast != -1) { Add(P(jLast), P(j), color, positionSensorIndex); }
					jLast = j;
				}
			}
		}
		for (Index j = 0; j < n; j++)
		{
			if (j < vectors.NumberOfItems() && (j % vectorsShowEvery == 0 || j == vectors.NumberOfItems() - 1))
			{
				const Vector3D& v = vectors[j];
				Add(P(j), P(j) + vectorScaling * Float3({ (float)v[0], (float)v[1], (float)v[2] }), color, vectorSensorIndex);
			}
			if (j < triads.NumberOfItems() && (j % triadsShowEvery == 0 || j == triads.NumberOfItems() - 1))
			{
				const Matrix3D& m = triads[j];
				for (Index k = 0; k < 3; k++)
				{
					Float4 axisColor({ k == 0 ? 1.f : 0.f, k == 1 ? 1.f : 0.f, k == 2 ? 1.f : 0.f, color[3] });
					Add(P(j), P(j) + triadSize * Float3({ (float)m(0, k), (float)m(1, k), (float)m(2, k) }), axisColor, triadSensorIndex);
				}
			}
		}
		i++;
	}
}

void Raytracer::SoftwareRenderer(Index viewID, VisualizationSystemContainerBase* basicVisualizationSystemContainerInit, 
	const RenderStateMachine& stateMachine, bool storeImage, bool isCalledFromMainThread)
{
	if (inSoftwareRenderer) { std::cout << "ALREADY IN SoftwareRenderer!!!!!"; return; }
	inSoftwareRenderer = true;

	Real tStart = EXUstd::GetTimeInSeconds();

	basicVisualizationSystemContainer = basicVisualizationSystemContainerInit;
	visSettings = &basicVisualizationSystemContainer->GetVisualizationSettings();

	renderState = &basicVisualizationSystemContainer->GetRenderState(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings); //requires visSettings!

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++
	//INIT
	//do this before CopyVisSettings2RTS!
	RTS.materials = basicVisualizationSystemContainer->GetGraphicsMaterialList();

	//RaytracingSettings RTS initialized at very start!
	CopyVisSettings2RTS(viewID);
	//we have to sync the size; but use renderState size if size is changed in settings!
	
	if (!PyIsRendererActive(false))
	{
		//active renderer: we use renderState, as user may have resized window; 
		//offline raytracer: use visSettings, as renderState did not get any update
		renderState->currentWindowSize[0] = GetSettingsView(viewID, *visSettings).window.renderWindowSize[0];
		renderState->currentWindowSize[1] = GetSettingsView(viewID, *visSettings).window.renderWindowSize[1];
	}
	
	RTS.isCalledFromMainThread = isCalledFromMainThread;

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++
	//copy renderState settings
	RTS.displayScaling = renderState->displayScaling;
	RTS.zoom = EXUstd::Maximum(renderState->zoom, 1e-7f); //avoid division by zero!
	Index width = renderState->currentWindowSize[0];
	Index height = renderState->currentWindowSize[1];

	if (height == 0) { height = 1; }
	if (width == 0) { width = 1; }
	RTS.ratio = width / (RTfloat)height; //cannot be zero or div by zero!

	//RTS.modelViewRM = renderState->modelRotation.GetTransposed(); //DOES NOT INCLUDE trackMarker; row-major
	renderState->GetRotationTranslationFWithMarker(RTS.rotationView, RTS.translationView,
		basicVisualizationSystemContainer, settingsView, false);

	HomogeneousTransformationF modelView(RTS.rotationView, -RTS.translationView); //neg. translation to compensate for centerPoint shift
	RTS.modelViewRM = modelView.GetHT44();
	RTS.projectionNearMin = renderState->GetProjectionNearMin();
	if (RTS.perspectiveFactor > perspectiveFactorLimit) //the frustum of OpenGL (#3000)
	{
		renderState->ComputePerspectiveFrustum(settingsView, RTS.zMaxSceneFactor, RTS.translationView, RTS.zoom,
			RTS.eyeZ, RTS.zNear, RTS.zFar, RTS.tanHalfAngle);
	}

	RTfloat translationViewZ = RTS.translationView[2]; //used to correct Z-offset in static objects

	//std::cout << "MV=" << RTS.modelViewRM << "\n";
	//std::cout << "RV=" << RTS.rotationView << "\n";
	//std::cout << "TV=" << RTS.translationView << "\n";

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++
	//setup image size!
	RTS.imageWidth = EXUstd::Maximum(4,(RTS.AAfactor*width) / RTS.imageSizeFactor);
	RTS.imageHeight = EXUstd::Maximum(4, (RTS.AAfactor*height) / RTS.imageSizeFactor);

	//++++++++++++++++++++++++++++++++++++++++++++++++++++
	//initialize texts if they do not exist
	if (fontBitmaps.NumberOfItems() == 0)
	{
		fontBitmaps.SetNumberOfItems(bitmapFont.nCharacters);
		for (unsigned int iChar = 0; iChar < bitmapFont.nCharacters; iChar++)
		{
			//these are the unscaled (high resolution) bitmaps (=textures) for each character:
			fontBitmaps[iChar] = bitmapFont.GetRGBAFontCharacter(iChar, true);
		}
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++
	//setup triangles and lines to draw
	graphicsData.FlushData();

	//this could be parallelized:
	//transform points and normals and compute bounding box:
	Box3DBase<RTfloat> box3D;
	Index cntWrongNormals = 0;
	static bool warnedWrongNormals = false;
	ResizableArray<GLTriangle> triangles6Split;	//the 6-node triangles of a GraphicsData, split with the settings of now (#2709)
	ResizableArray<GLTriangle> texturedAsPlain;
	triangleTextures.SetNumberOfItems(0);
	texturedTriangles.SetNumberOfItems(0);
	textures.clear();
	const bool showTextures = visSettings->openGL.showTextures;
ResizableArray<GLLine> triangles6Edges;
	ResizableArray<GLLine> lines3Split;			//the quadratic lines, split likewise
	const ResizableArray<GraphicsData*>& systemsGraphicsData = basicVisualizationSystemContainer->GetGraphicsDataList();
	for (Index system = 0; system < systemsGraphicsData.NumberOfItems(); system++)
	{
		if (SystemHiddenInView(viewID, system, *visSettings)) { continue; } //view[viewID].scene.hideMbs (#3442)
		GraphicsData* data = systemsGraphicsData[system];
		EXUvis::SplitTriangles6(data->glTriangles6, *visSettings, triangles6Split, &triangles6Edges,
			settingsView.scene.showFaceEdges, settingsView.scene.showMeshEdges);
		texturedAsPlain.SetNumberOfItems(0); //the textured triangles as plain ones, with their texture in triangleTextures (#3034)
		for (const GLTriangle& trig : data->glTexturedTriangles) { texturedAsPlain.Append(trig); }
		Index iTextured = 0;
		for (const ResizableArray<GLTriangle>* triangleList : { &data->glTriangles, &triangles6Split, &texturedAsPlain })
		for (const GLTriangle& trig : *triangleList)
		{
			Index textureIndex = -1;
			if (triangleList == &texturedAsPlain)
			{
				const GLTexturedTriangle& textured = data->glTexturedTriangles[iTextured++];
				if (showTextures)
				{
					textureIndex = texturedTriangles.Append(textured);
					Index id = textured.textureID;
					if (id >= (Index)textures.size()) { textures.resize(id + 1); }
					if (textures[id].version == 0) { textures[id] = textureStore.GetCopy(id); } //copied once per image
				}
			}
			bool isSplit = (triangleList == &triangles6Split); //its edges are the curved ones below
			GLTriangle trigNew(trig);

			for (Index i = 0; i < 3; i++)
			{
				TransformVertexRM(trig.points[i], RTS.modelViewRM, trigNew.points[i]);
				trigNew.normals[i] = RTS.rotationView * trig.normals[i];
				CHECKandTHROW(!trigNew.points[i].HasInvalid(), "SoftwareRenderer: triangle points contain invalid (nan) coordinates - check your geometry!", ExudynValueError);
				box3D.Add(trigNew.points[i]);
			}
			Float3 n = EGeometry::ComputeTriangleNormalTemplate<RTfloat, std::array<Float3, 3>>(trig.points);
			if (n * trig.normals[0] < 0.) { cntWrongNormals++; }

			if ((!trig.isFiniteElement && settingsView.scene.showFaces) ||
				(trig.isFiniteElement && settingsView.scene.showMeshFaces))
			{
				Index index = graphicsData.glTriangles.Append(trigNew);
				if (textureIndex != -1 || triangleTextures.NumberOfItems() != 0)
				{
					while (triangleTextures.NumberOfItems() < index) { triangleTextures.Append(-1); } //the triangles before have none
					triangleTextures.Append(textureIndex);
				}
			}
			if (!isSplit && (settingsView.scene.showFaceEdges || settingsView.scene.showMeshEdges))
			{
				if ((trigNew.isFiniteElement && settingsView.scene.showMeshEdges)
					|| (!trigNew.isFiniteElement && settingsView.scene.showFaceEdges))
				{
					for (Index i = 0; i < 3; i++)
					{
						if (trigNew.hiddenEdges & (1 << i)) { continue; } //e.g. the diagonal of a quadrilateral (#4014)
						GLLine lineNew;
						lineNew.color1 = visSettings->openGL.faceEdgesColor;
						lineNew.color2 = visSettings->openGL.faceEdgesColor;
						lineNew.point1 = trigNew.points[i];
						lineNew.point2 = trigNew.points[(i + 1) % 3];
						graphicsData.glLines.Append(lineNew);
					}
				}
			}
		}
		for (const GLLine& line : triangles6Edges) //only those of the triangles whose edges are shown
		{
			GLLine lineNew(line);
			lineNew.color1 = visSettings->openGL.faceEdgesColor;
			lineNew.color2 = visSettings->openGL.faceEdgesColor;
			TransformVertexRM(line.point1, RTS.modelViewRM, lineNew.point1);
			TransformVertexRM(line.point2, RTS.modelViewRM, lineNew.point2);
			graphicsData.glLines.Append(lineNew);
		}
		for (const GLSphere& sphere : data->glSpheres) //drawn as spheres, not as points (#2709)
		{
			if (sphere.radius <= 0.f || EXUvis::SphereResolution(sphere, *visSettings) < 1 || !settingsView.scene.showFaces) { continue; }
			GLSphere sphereNew(sphere);
			TransformVertexRM(sphere.point, RTS.modelViewRM, sphereNew.point);
			Float3 surfacePoint;
			TransformVertexRM(sphere.point + Float3({ sphere.radius, 0.f, 0.f }), RTS.modelViewRM, surfacePoint);
			sphereNew.radius = (surfacePoint - sphereNew.point).GetL2Norm();
			CHECKandTHROW(!sphereNew.point.HasInvalid(), "SoftwareRenderer: sphere centers contain invalid (nan) coordinates - check your geometry!", ExudynValueError);
			box3D.Add(sphereNew.point + Float3({ sphereNew.radius, sphereNew.radius, sphereNew.radius }));
			box3D.Add(sphereNew.point - Float3({ sphereNew.radius, sphereNew.radius, sphereNew.radius }));
			graphicsData.glSpheres.Append(sphereNew);
		}
		if (RTS.showLines)
		{
			EXUvis::SplitLines3(data->glLines3, *visSettings, lines3Split);
			for (const ResizableArray<GLLine>* lineList : { &data->glLines, &lines3Split })
			for (const GLLine& line : *lineList)
			{
				GLLine lineNew(line);
				TransformVertexRM(line.point1, RTS.modelViewRM, lineNew.point1);
				TransformVertexRM(line.point2, RTS.modelViewRM, lineNew.point2);
				graphicsData.glLines.Append(lineNew);
			}
			//a circle in the xy-plane is drawn as the lines of its segments, as OpenGL draws it (#2844)
			for (const GLCircleXY& circle : data->glCirclesXY)
			{
				float nSeg = (float)circle.numberOfSegments;
				if (nSeg == 0.f) { nSeg = (float)visSettings->general.circleTiling; }
				GLLine lineNew;
				lineNew.itemID = circle.itemID;
				lineNew.color1 = circle.color;
				lineNew.color2 = circle.color;
				Float3 point1 = circle.point + Float3({ 0.f, circle.radius, 0.f });
				for (Index i = 1; i <= (Index)nSeg; i++)
				{
					float phi = 2.f*EXUstd::pi_f*(float)i / nSeg;
					Float3 point2 = circle.point + Float3({ circle.radius*std::sin(phi), circle.radius*std::cos(phi), 0.f });
					TransformVertexRM(point1, RTS.modelViewRM, lineNew.point1);
					TransformVertexRM(point2, RTS.modelViewRM, lineNew.point2);
					graphicsData.glLines.Append(lineNew);
					point1 = point2;
				}
			}
		}
	}
	if (RTS.showLines) //the sensor traces, as the OpenGL renderer draws them (#2877)
	{
		ResizableArray<GLLine> traceLines;
		SensorTraceLines(basicVisualizationSystemContainer, *visSettings, traceLines, viewID);
		for (const GLLine& line : traceLines)
		{
			GLLine lineNew(line);
			TransformVertexRM(line.point1, RTS.modelViewRM, lineNew.point1);
			TransformVertexRM(line.point2, RTS.modelViewRM, lineNew.point2);
			graphicsData.glLines.Append(lineNew);
		}
	}
	if (cntWrongNormals && !warnedWrongNormals && RTS.verbose)
	{
		warnedWrongNormals = true;
		PrintDelayed("********\nWARNING: Raytracer: There are "+EXUstd::ToString(cntWrongNormals)+" wrong normals in the geometry\n********");
	}

	//std::cout << "#trigs=" << graphicsData.glTriangles.NumberOfItems() << "\n";

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//add static overlay (status, Exudyn, coordinate system, contour bar, ...)
	Index nTrigsDynamic = graphicsData.glTriangles.NumberOfItems();
	GetGraphicsDataStatic(viewID, basicVisualizationSystemContainer, graphicsData, stateMachine, false);

	float offsetZ = EXUstd::Maximum(box3D.PMaxZ(), 0.f);
	for (Index j = nTrigsDynamic; j < graphicsData.glTriangles.NumberOfItems(); j++)
	{
		GLTriangle& trig = graphicsData.glTriangles[j];
		for (Index i = 0; i < 3; i++)
		{
			if (trig.itemID == itemIDstaticObjectWithoutZoff)
			{
				//should be always zero, except for trackMarker
				trig.points[i][2] -= translationViewZ; //correct Z, as we compute Z for static objects due to transformation ...
			}
			else if (RTS.perspectiveFactor == 0)
			{
				trig.points[i][2] += offsetZ * 0.999f; //we must bring these objects to the front
			}
			box3D.Add(trig.points[i]);
		}
	}
	//offsetZ = EXUstd::Maximum(box3D.PMaxZ(), 0.f); //update, if needed later

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


	if (!box3D.Empty() || storeImage) //may be empty at beginning!
	{
		//std::cout << "box3D.Empty()=" << box3D.Empty() << "\n";

		if (box3D.Empty()) { box3D.Add(RTVector3D({ 0,0,0 }) ); } //add a single point
		if (box3D.SizeX() * box3D.SizeY() * box3D.SizeZ() == 0.f) { box3D.Increase(1.f); }

		box3D.InflateFactor(1.f + RTS.epsilon * 10); //inflate to avoid strange boundary effects

		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		// some settings which require bounding box or transformation:
		//anyway, we have some offset in the origin!
		RTS.searchTreeBoxMaxRadius = box3D.Radius(); //searchTree not initialized here!
		//RTS.maxSceneSize = EXUstd::Maximum((box3D.PMax() - box3D.PMin())[2], visSettings->general.minSceneSize); //makes problems with long cylinders starting at [0,0,0] in x-direction
		RTS.maxSceneSize = EXUstd::Maximum(2.f*(RTS.searchTreeBoxMaxRadius+box3D.Center().GetL2Norm()), visSettings->general.minSceneSize); //modified to include center displacement!
		RTS.shadowRayOffset = 1e-3f * 2.f * RTS.searchTreeBoxMaxRadius; //relative to the scene, not 0.01 for every scene (#3470)
		RTS.secondaryRayOffset = 1e-5f * 2.f * RTS.searchTreeBoxMaxRadius; //about ten times the round-off of a hit (#4026)
		RTS.shadowDepthTolerance = 2e-3f * 2.f * RTS.searchTreeBoxMaxRadius; //(#3477)

		RTS.zBiasLines = (RTfloat)visSettings->raytracer.advanced.zBiasLines * 2.f * RTS.searchTreeBoxMaxRadius; //relative to sceen size
		RTS.tolParallel = RTS.epsilon * 2.f * RTS.searchTreeBoxMaxRadius; //fixed for now
		RTS.tolParallel2 = RTS.tolParallel * RTS.tolParallel * 1e-4f; //factor 1e-4 due to small triangles in spheres!
		//avoid this, as the user may get confused by that: box3D.InflateFactor(1.002f);

		RTS.clippingPlaneNormal = GetSettingsView(viewID, *visSettings).camera.clippingPlaneNormal;
		RTS.clippingPlaneNormal.NormalizeSafe();
		RTS.clippingPlanePoint = RTS.clippingPlaneDistance * RTS.clippingPlaneNormal;
		RTS.clippingPlaneNormal = RTS.rotationView * RTS.clippingPlaneNormal;
		TransformVertexRM(RTS.clippingPlanePoint, RTS.modelViewRM, RTS.clippingPlanePoint);
		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++



		Index factST = EXUstd::Clamp(visSettings->raytracer.advanced.searchTreeFactor, 1, 128); //additional factor for testing ...
		Index sx, sy, sz;
		SearchTreeBase<RTfloat>::ComputeSearchTreeBinCounts((graphicsData.glTriangles.NumberOfItems() + graphicsData.glSpheres.NumberOfItems())*factST, box3D, sx, sy, sz);

		//std::cout << "sizes=" << sx << "," << sy << "," << sz << "\n";

		RTS.searchTree.ResetSearchTree(2*sx,2*sy,sz, box3D);
		//RTS.hasSearchTree = true;

		for (Index i = 0; i < graphicsData.glTriangles.NumberOfItems(); ++i)
		{
			const GLTriangle& triangle = graphicsData.glTriangles[i];
			Box3DBase<RTfloat> tBox;
			for (Index i = 0; i < 3; i++) { tBox.Add(triangle.points[i]); }

			RTS.searchTree.AddItemTriangle(tBox, i, triangle.points[0], triangle.points[1], triangle.points[2]);
		}
		for (Index i = 0; i < graphicsData.glSpheres.NumberOfItems(); ++i) //spheres after the triangles (#2709)
		{
			const GLSphere& sphere = graphicsData.glSpheres[i];
			Box3DBase<RTfloat> sBox;
			sBox.Add(sphere.point + Float3({ sphere.radius, sphere.radius, sphere.radius }));
			sBox.Add(sphere.point - Float3({ sphere.radius, sphere.radius, sphere.radius }));
			RTS.searchTree.AddItem(sBox, graphicsData.glTriangles.NumberOfItems() + i);
		}
		BuildFlatSearchTree(graphicsData.glTriangles);

		//std::cout << "searchTree box=" << RTS.searchTree.GetBox() << "\n";
		//std::cout << "box3D=" << box3D << "\n";
		//std::cout << "W*H*D=" << RTS.imageWidth << "," << RTS.imageHeight << "," << RTS.RTcolorDepth << "\n";

		RTS.pixelsRGBA.SetNumberOfItems(RTS.imageWidth * RTS.imageHeight * RTS.RTcolorDepth);
		RTS.pixelsRGBA.SetAll(0);
		//NOTE: zDepths are used to add lines accordingly (without fogs, etc.); 
		//      however, zDepths are measured from model-perspective; +Z is in direction pointing to eye/camera
		RTS.zDepths.SetNumberOfItems(RTS.imageWidth * RTS.imageHeight);
		RTS.zDepths.SetAll(0);

		RTVector3D rayDirection({ 0,0,-1 }); //general ray direction; in unrotated config, z-axis points to viewer
		RTfloat zOrigin = RTS.searchTree.GetBox().PMaxZ(); //always outside of box

		//RTfloat zSize = RTS.searchTree.GetBox().SizeZ();   
		//!convert 
		auto ToModelView = [&](Index x, Index y, Index width, Index height) -> RTVector3D {
			RTfloat fx = static_cast<RTfloat>(x);
			RTfloat fy = static_cast<RTfloat>(y);

			RTfloat screenX = ((2.f * fx + 1.f) / width - 1.f) * RTS.zoom * RTS.ratio;
			RTfloat screenY = ((2.f * fy + 1.f) / height - 1.f) * RTS.zoom;

			return RTVector3D({ screenX, screenY, zOrigin });
			};
		auto ToPerspectiveRay = [&](Index x, Index y, Index width, Index height, RTfloat perspectiveFactor,
			RTfloat maxSceneSize, RTfloat zoom, RTfloat zMaxSceneFactor) -> std::pair<RTVector3D, RTVector3D>
			{
				// get the screen-space coordinate at z=0 (the 'ortho' position); x/y in pixels, pointOnPlane in screen coords
				RTVector3D pointOnPlane = ToModelView(x, y, width, height);

				if (perspectiveFactor <= perspectiveFactorLimit) {
					// ORTHOGRAPHIC projection
					RTVector3D rayOrigin = pointOnPlane;
					// Start ray far enough back to see the whole scene
					rayOrigin[2] = zMaxSceneFactor * maxSceneSize;
					RTVector3D rayDir = { 0.0f, 0.0f, -1.0f };
					return { rayOrigin, rayDir };
				}
				else {
					// PERSPECTIVE projection
					RTVector3D rayOrigin;
					RTVector3D rayDir;
					RTfloat distance = EXUstd::Maximum(1e-6f, zoom / perspectiveFactor); //distance may not be zero to makeup a meaningful rayDir

					if (settingsView.camera.modelCentricView) 
					{
						// physical Zoom: move the eye back, look at the focal plane (Z=0)
						rayOrigin = { 0.0f, 0.0f, distance };

						pointOnPlane[2] = 0.0f; // target the focal plane
						rayDir = pointOnPlane - rayOrigin;
					}
					else 
					{
						//the eye at the origin; the angle of view of the frustum, independent of the size of the scene (#3000)
						rayOrigin = { 0.0f, 0.0f, 0.0f };
						RTfloat scale = RTS.tanHalfAngle / zoom; //pointOnPlane is in [-zoom, zoom] vertically
						rayDir = { pointOnPlane[0] * scale, pointOnPlane[1] * scale, -1.f };
					}

					rayDir.NormalizeSafe();
					return { rayOrigin, rayDir };
				}
			};


		//DELETE: //provisional computation of rayOrigin[2]:
		//auto [rayOrigin, rayDir] = ToPerspectiveRay(0, 0, RTS.shadowWidth, RTS.shadowHeight, RTS.perspectiveFactor,
		//	RTS.maxSceneSize,
		//	RTS.zoom, RTS.zMaxSceneFactor);
		
		//used lateron for RasterizeLine:
		//NOTE: nearPlane is defined from perspective of camera (goes [0,0,-1]), however
		//      zDepths are given from perspective of model (opposite direction, +Z!)
		RTfloat nearPlaneZ = std::numeric_limits<RTfloat>::max(); //used for cutting view at screen
		//the near plane of the lines lies projectionNearMin in front of the eye, which is at z = zoom/perspective for the
		//model-centric view and at the origin for the camera-centric one, as in ToPerspectiveRay; at -projectionNearMin
		//for both, the model-centric view cut every line in front of the focal plane - the sensor traces (#2951)
		if (RTS.perspectiveFactor > perspectiveFactorLimit)
		{
			nearPlaneZ = RTS.eyeZ - RTS.zNear; //zDepths grow towards the eye; the near plane of the frustum (#3000)
		}
		else if (RTS.nearFarPlaneOffset[2] == 1.f) { nearPlaneZ = -RTS.nearFarPlaneOffset[0]; } //negative nearPlane gives larger zDepth! 

		//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		if (false)
		{
			Index numberOfTreeItems;
			float averageFill;
			Index numberOfZeros;
			Index maxFill;
			Index numberOf10average;
			RTS.searchTree.GetStatistics(numberOfTreeItems, averageFill, numberOfZeros, maxFill, numberOf10average);

			std::cout << "statistics:" << numberOfTreeItems << ", " << averageFill << ", " << numberOfZeros << ", " << maxFill << ", " << numberOf10average << "\n";
		}

		//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//threads of the raytracer's own, independent of the solvers' TaskManager, so that it also runs in parallel while a
		//solver runs and from the renderer thread; the tiles are balanced dynamically (#3438, #3439)
		RTS.numberOfThreadsUsed = RTS.numberOfThreads;
		if (RTS.verbose && RTS.numberOfThreadsUsed > 1) { PrintDelayed("Raytracer: multi-threading with " + EXUstd::ToString(RTS.numberOfThreadsUsed) + " threads"); }

		Real tStartRT = EXUstd::GetTimeInSeconds();

		Index nBoxes = RTS.numberOfThreadsUsed*RTS.tilesPerThread;

		//determine tiling in 2D: find grid dimensions close to square
		Index tilesX = EXUstd::Maximum(1, (Index)std::sqrt(nBoxes));
		while (nBoxes % tilesX != 0) { --tilesX; }
		//tilesX = 1;
		Index tilesY = EXUstd::Maximum(nBoxes / tilesX, 1);

		//Real complexity = ((Real)RTS.imageHeight * (Real)RTS.imageWidth * (Real)graphicsData.glTriangles.NumberOfItems()) / 
		//	EXUstd::Maximum(1., (Real)RTS.searchTree.NumberOfCells()* sqrt((Real)RTS.numberOfThreadsUsed) );
		//if (RTS.verbose) { PrintDelayed("complexity: " + EXUstd::ToString(complexity)); }

		//shadowMode: 0=normal, 1=precompute shadow (returns shadow in RTVector3D[0]), 2=use computed shadow
		//the precomputation only if a light casts soft shadows, a light with a radius; otherwise the hard shadow at full
		//resolution (#3469, #3472); if factor is <=1, precomputation makes no sense
		bool softShadowLight = false;
		for (const RaytracingLight& light : RTS.lights)
		{
			if (light.active && light.shadow && light.lightRadius > 0.f) { softShadowLight = true; }
		}
		RTS.preComputeShadow = softShadowLight && RTS.lightRadiusVariations > 1 && (RTS.shadowScalingFactor * RTS.AAfactor) > 1;

		if (RTS.preComputeShadow)
		{
			Index factorScaling = RTS.shadowScalingFactor * RTS.AAfactor;
			RTS.shadowWidth = RTS.imageWidth / (factorScaling);
			RTS.shadowHeight = RTS.imageHeight / (factorScaling);

			RTS.shadowValues.SetNumberOfItems(RTS.shadowWidth * RTS.shadowHeight);
			RTS.shadowValues.SetAll({ 1.f, 1.f, 1.f, 1.f});
			RTS.shadowDepths.SetNumberOfItems(RTS.shadowWidth * RTS.shadowHeight);
			RTS.shadowDepths.SetAll(0.f); //a pixel cut by the clipping plane returns before its depth is set

			//! precompute shadows:
			RaytracerParallelFor(RTS.numberOfThreadsUsed, nBoxes, [this, &ToPerspectiveRay,
				&tilesX, &tilesY, &tStartRT, &nBoxes](Index index)
				{
					Index tileWidth = RTS.shadowWidth / tilesX;
					Index tileHeight = RTS.shadowHeight / tilesY;

					Index tx = (Index)index % tilesX;
					Index ty = (Index)index / tilesX;

					// Compute tile bounds
					Index xStart = tx * tileWidth;
					Index xEnd = (tx == tilesX - 1) ? RTS.shadowWidth : xStart + tileWidth;

					Index yStart = ty * tileHeight;
					Index yEnd = (ty == tilesY - 1) ? RTS.shadowHeight : yStart + tileHeight;

					const Index computeShadow = 1;
					for (Index y = yStart; y < yEnd; ++y)
					{
						for (Index x = xStart; x < xEnd; ++x)
						{
							RTVector3D rayOrigin0 = RTVector3D({ (2.f * x + 1.f) / RTS.shadowWidth - 1.f,
								((2.f * y + 1.f) / RTS.shadowHeight - 1.f), 0.f });

							Index iPix = (y * RTS.shadowWidth + x);
							auto [rayOrigin, rayDir] = ToPerspectiveRay(x, y, RTS.shadowWidth, RTS.shadowHeight, RTS.perspectiveFactor,
								RTS.maxSceneSize,//RTS.searchTree.GetBox().SizeZ(), 
								RTS.zoom, RTS.zMaxSceneFactor);

							//in this mode, color[3] becomes the shadow value
							ComputePixelColor(rayOrigin, rayDir, graphicsData.glTriangles, RTS, RTS.shadowDepths[iPix], RTS.shadowValues[iPix], 0, 0, computeShadow, rayOrigin0);
						}
					}
				});
			//each pass from one array into the other, which are then swapped; the result is in RTS.shadowValues (#3468); the
			//full resolution takes the values where the final pass hits, by UpsampleShadow (#3477)
			for (Index i = 0; i < RTS.shadowSmoothingSteps; i++)
			{
				SmoothShadowValues(RTS.shadowValues, RTS.smoothShadowValues, RTS.shadowDepths, RTS.shadowWidth, RTS.shadowHeight, RTS, true);
				RTS.shadowValues.Swap(RTS.smoothShadowValues);
			}
		}

		//! final rendering:
		//std::cout << "final rendering\n";
		//std::cout << "#trigs=" << graphicsData.glTriangles.NumberOfItems() << "\n";
		//std::cout << "RTS.preComputeShadow=" << RTS.preComputeShadow << "\n";

		RaytracerParallelFor(RTS.numberOfThreadsUsed, nBoxes, [this, &ToPerspectiveRay,
			&tilesX, &tilesY, &tStartRT, &nBoxes](Index index)
			{
				if (raytracerThreadIndex == 0) //the calling thread
				{
					if (EXUstd::GetTimeInSeconds() - tStartRT > 0.5)
					{
						if (RTS.keepWindowActive && ! RTS.isCalledFromMainThread)
						{
							GlfwPollEvents(); //avoid strange timeouts by catching glfw window callbacks in main thread
						}
						if (RTS.verbose) //main thread
						{
							PrintDelayed("\rrendering: " + EXUstd::ToString(std::round((Real)index / (Real)nBoxes * 100.)) + "%", false, true);
						}
					}
				}
				Index tileWidth = RTS.imageWidth / tilesX;
				Index tileHeight = RTS.imageHeight / tilesY;

				Index tx = (Index)index % tilesX;
				Index ty = (Index)index / tilesX;

				// Compute tile bounds
				Index xStart = tx * tileWidth;
				Index xEnd = (tx == tilesX - 1) ? RTS.imageWidth : xStart + tileWidth;

				Index yStart = ty * tileHeight;
				Index yEnd = (ty == tilesY - 1) ? RTS.imageHeight : yStart + tileHeight;

				//Real val = 0;
				RTVector3D color;
				ShadowValue shadowValue = { 1.f, 1.f, 1.f, 1.f};
				Index shadowMode = RTS.preComputeShadow ? 2 : 0;
				for (Index y = yStart; y < yEnd; ++y)
				{
					for (Index x = xStart; x < xEnd; ++x)
					{
						RTVector3D rayOrigin0 = RTVector3D({ ((2.f * x + 1.f) / RTS.imageWidth - 1.f),
							((2.f * y + 1.f) / RTS.imageHeight - 1.f), 0.f });

						Index iPix = (y * RTS.imageWidth + x);
						Index i = iPix * RTS.RTcolorDepth;
						auto [rayOrigin, rayDir] = ToPerspectiveRay(x, y, RTS.imageWidth, RTS.imageHeight, RTS.perspectiveFactor,
							RTS.maxSceneSize, RTS.zoom, RTS.zMaxSceneFactor);

						color = ComputePixelColor(rayOrigin, rayDir, graphicsData.glTriangles, RTS, RTS.zDepths[iPix], shadowValue, 0, 0, shadowMode, rayOrigin0);

						for (Index j = 0; j < 3; j++)
						{
							RTS.pixelsRGBA[i + j] = FloatColorToByte(color[j]);
						}
						RTS.pixelsRGBA[i + 3] = 255;
					}
				}
			});
		RTS.numberOfThreadsUsed = 1;


		//line overlay:
		if (RTS.showLines) //otherwise, requires to adapt line drawing
		{
			for (const auto& line : graphicsData.glLines)
			{
				RTVector3D p0 = line.point1;
				RTVector3D p1 = line.point2;
				Float4 color0 = line.color1;
				Float4 color1 = line.color2;

				bool isStaticObject = line.itemID == itemIDstaticObject;
				//if (RTS.perspectiveFactor == 0 || isStaticObject)
				{
					RasterizeLine(p0, p1, color0, color1, RTS.zDepths, RTS.pixelsRGBA, RTS, isStaticObject, nearPlaneZ);
				}
			}
		}

		if (visSettings->raytracer.advanced.showText)
		{
			//RTfloat scaleFactor = 2.f * RTS.zoom / (float)RTS.imageHeight; //height cannot be zero
			RTfloat zOffset = visSettings->general.textAlwaysInFront ? 0 : visSettings->general.textOffsetFactor;
			float globalFontSize = GetSettingsView(viewID, *visSettings).window.globalFontSize;
			bool alwaysInFront = true;
			RTVector3D pos;
			const ResizableArray<GraphicsData*>& systemsGraphicsData = basicVisualizationSystemContainer->GetGraphicsDataList();
			for (Index system = 0; system < systemsGraphicsData.NumberOfItems(); system++)
			{
				if (SystemHiddenInView(viewID, system, *visSettings)) { continue; } //(#3442)
				const GraphicsData* data = systemsGraphicsData[system];
				for (const GLText& text : data->glTexts)
				{
					TransformVertexRM(text.point, RTS.modelViewRM, pos);
					float fontSizeScaled = text.fontSize ? text.fontSize * RTS.displayScaling : globalFontSize * RTS.displayScaling;

					DrawString(text.text, fontSizeScaled,
						pos, RTVector3D({ text.offsetX , text.offsetY, zOffset }), text.color,
						!visSettings->general.textHasBackground, visSettings->general.textAlwaysInFront);
				}
			}
			for (const GLText& text : graphicsData.glTexts)
			{
				pos = text.point;
				alwaysInFront = visSettings->general.textAlwaysInFront || (text.itemID != itemIDstaticObject);
				if (text.itemID != itemIDstaticObject)
				{
					TransformVertexRM(text.point, RTS.modelViewRM, pos);
				}
				float fontSizeScaled = text.fontSize ? text.fontSize * RTS.displayScaling : globalFontSize * RTS.displayScaling;

				DrawString(text.text, fontSizeScaled,
					pos, RTVector3D({ text.offsetX , text.offsetY, zOffset }), text.color,
					!visSettings->general.textHasBackground, alwaysInFront, text.itemID == itemIDstaticObject);
			}
			//DrawString("This is a Demo 123", 12 * RTS.displayScaling, Float3({ 0,0,1 }), RTVector3D(0), Float4({ 0,0,0,1 }), true, true);
		}
		//over everything, as OpenGL draws them (#3237); in the window always, as OpenGL does not draw them over the
		//raytraced frame, in the images made without the window with controls.showInImages (#4144)
		if (settingsView.window.showScopes && (visSettings->interactive.controls.showInImages || !RTS.isCalledFromMainThread))
		{
			ScopePlot::Graphics scopeGraphics;
			float fontSize = settingsView.window.globalFontSize * RTS.displayScaling; //scaled by sensors.scopes.fontSizeFactor
			ScopePlot::BuildScopes(*basicVisualizationSystemContainer, viewID, width, height, fontSize, scopeGraphics);
			if (ScopePlot::MessageIsNew(scopeGraphics.message)) { PrintDelayed(scopeGraphics.message); }
			DrawPixelGraphics(scopeGraphics, width, height, nearPlaneZ);
		}
		//the buttons, sliders and labels over the scopes, as OpenGL draws them; in the window OpenGL draws them over the
		//raytraced frame, so only the images made without it, RedrawAndGetImage(useRaytracer=True), get them here (#4127)
		if (visSettings->interactive.controls.showInImages && RTS.isCalledFromMainThread)
		{
			ScopePlot::Graphics controlGraphics;
			RendererControls::BuildControls(basicVisualizationSystemContainer->GetRendererControls(), viewID, width, height,
				visSettings->interactive.controls.offset, RTS.displayScaling, bitmapFont, controlGraphics);
			DrawPixelGraphics(controlGraphics, width, height, nearPlaneZ);
		}


		//std::cout << "lines=" << cntLines << "\n";
		Real tEnd = EXUstd::GetTimeInSeconds();
		if (RTS.verbose) 
		{
			STDstring s = "";
			s = "raytracer: timing=" + EXUstd::ToString(tEnd - tStartRT);
			if (RTS.verbose > 1)
			{
				PrintDelayed(", nTrigs" + EXUstd::ToString(graphicsData.glTriangles.NumberOfItems())
					+ ", sTree=" + EXUstd::ToString(RTS.searchTree.NumberOfCellsXYZ())
					+ ", sBox=" + EXUstd::ToString(RTS.searchTree.GetBox())
				);
			}
			PrintDelayed(s);
		}
		if (rendererDebug)
		{ 
			//std::cout << "nTrigs" << graphicsData.glTriangles.NumberOfItems() << ", box3D=" << box3D << "\n";
			PrintDelayed(" tPre=" + EXUstd::ToString(tStartRT-tStart) 
				+ "  nRT=" + EXUstd::ToString(nHits / 1e6) + "M, nRT/s=" 
				+ EXUstd::ToString(nHits / 1e6 / EXUstd::Maximum(1e-6, tEnd - tStartRT)) 
				+ "M/s");

			//without searchTree, 1 thread: 100M/S; with searchTree: 57M/s
			nHits = 0;
		}

		Index finalImageWidth = 0;
		Index finalImageHeight = 0;
		ResizableArray<unsigned char>* finalImageData = NULL;

		if (RTS.AAfactor >= 1) //multisampling requires to scale final image
		{
			Index aaImageWidth = RTS.imageWidth / RTS.AAfactor;
			Index aaImageHeight = RTS.imageHeight / RTS.AAfactor;
			RTS.finalImageAA.SetNumberOfItems(aaImageWidth * aaImageHeight * RTS.RTcolorDepth);
			RTfloat sFactor = (RTfloat)(RTS.AAfactor * RTS.AAfactor)* 255.f;

			const float kernel[3][3] = {
					{ 1.f, 2.f, 1.f },
					{ 2.f, 4.f, 2.f },
					{ 1.f, 2.f, 1.f }
				};
			const float kernelSum = 16.f;
			if (RTS.AAfactor == 3) { sFactor = kernelSum * 255.f; }

			for (Index y = 0; y < aaImageHeight; ++y)
			{
				for (Index x = 0; x < aaImageWidth; ++x)
				{
					Index loIdx = (y * aaImageWidth + x) * RTS.RTcolorDepth;
					RTfloat r = 0, g = 0, b = 0;
					for (Index dy = 0; dy < (Index)RTS.AAfactor; ++dy)
					{
						for (Index dx = 0; dx < (Index)RTS.AAfactor; ++dx)
						{
							Index sx = x * (Index)RTS.AAfactor + dx;
							Index sy = y * (Index)RTS.AAfactor + dy;
							Index hiIdx = (sy * RTS.imageWidth + sx) * RTS.RTcolorDepth;
							RTfloat weight = 1.f;
							if (RTS.AAfactor == 3) { weight = kernel[dy][dx]; }
							r += weight * (int)(RTS.pixelsRGBA[hiIdx + 0]);
							g += weight * (int)(RTS.pixelsRGBA[hiIdx + 1]);
							b += weight * (int)(RTS.pixelsRGBA[hiIdx + 2]);
						}
					}
					
					RTS.finalImageAA[loIdx + 0] = FloatColorToByte(r / sFactor);
					RTS.finalImageAA[loIdx + 1] = FloatColorToByte(g / sFactor);
					RTS.finalImageAA[loIdx + 2] = FloatColorToByte(b / sFactor);
					RTS.finalImageAA[loIdx + 3] = 255;
				}
			}
			//RedrawAndGetImage runs in the Python thread, where no OpenGL context is current; macOS crashes on the GL call (#2876)
			if (!RTS.isCalledFromMainThread) { DrawImageRGBA(RTS.finalImageAA, aaImageWidth, aaImageHeight, width, height); }
			finalImageWidth = aaImageWidth;
			finalImageHeight = aaImageHeight;
			finalImageData = &RTS.finalImageAA;
		}
		else
		{
			if (!RTS.isCalledFromMainThread) { DrawImageRGBA(RTS.pixelsRGBA, RTS.imageWidth, RTS.imageHeight, width, height); } //(#2876)
			finalImageWidth = RTS.imageWidth;
			finalImageHeight = RTS.imageHeight;
			finalImageData = &RTS.pixelsRGBA;
		}

		if (storeImage)
		{
			//copy image into according buffer
			const Index nrChannels = 3; //for image output, only RGB

			SlimVectorBase<Index, 2>* imageSize = basicVisualizationSystemContainer->GetImageDataSize(viewID);
			(*imageSize)[0] = finalImageWidth; //only needed for SaveImageAsData
			(*imageSize)[1] = finalImageHeight;

			ResizableArray<uint8_t>* pixelImageStore = basicVisualizationSystemContainer->ImageData(viewID);
			pixelImageStore->SetNumberOfItems(finalImageWidth* finalImageHeight* nrChannels);

			for (Index i = 0; i < finalImageHeight; i++)
			{
				for (Index j = 0; j < finalImageWidth; j++)
				{
					for (Index k = 0; k < nrChannels; k++)
					{
						(*pixelImageStore)[(finalImageHeight - i - 1) * finalImageWidth * nrChannels + j * nrChannels + k] =
							(uint8_t)(*finalImageData)[i * finalImageWidth * RTS.RTcolorDepth + j * RTS.RTcolorDepth + k];
					}
				}
			}
		}
	}
	inSoftwareRenderer = false;

}




//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#include "System/versionCpp.h"

//! write static overlay text and objects for render view
//! this is used in GlfwClient and in Raytracer and does not need GLFWClient
//! zOffset is added in GlfwClient such that it is put on top!
//! the distance of the major ticks of the ruler: 1, 2 or 5 times a power of 10, at least minimumPixels apart (#2244)
Real RulerTickSpacing(Real unitsPerPixel, Real minimumPixels)
{
	Real target = unitsPerPixel * minimumPixels;
	if (!(target > 0.)) { return 1.; }
	Real power = std::pow(10., std::floor(std::log10(target)));
	for (Real factor : { 1., 2., 5., 10. })
	{
		if (factor * power >= target * (1. - 1e-12)) { return factor * power; }
	}
	return 10. * power;
}

//! a ruler along the bottom and the left border, in model units of the orthographic view: major ticks with labels and four
//! minor ticks between them; the labels are the coordinates of the view (as the mouse coordinates) or, with
//! showCoordinates=false, the distance from the left or bottom end; the mouse position is marked (#2244)
void AddRuler(VisualizationSystemContainerBase* container, GraphicsData& graphicsData, const RenderState& state,
	float fontSize, const Float4& color, bool showCoordinates, bool markMouse, Index itemID)
{
	const Index width = state.currentWindowSize[0];
	const Index height = state.currentWindowSize[1];
	if (width <= 0 || height <= 0 || !(state.zoom > 0.f)) { return; }
	const Real scaling = state.displayScaling > 0.f ? state.displayScaling : 1.;
	const Real unitsPerPixel = 2. * (Real)state.zoom / (Real)height;
	const Real spacing = RulerTickSpacing(unitsPerPixel, 80. * scaling);
	const Real majorLength = 10. * scaling; //pixels
	const Real minorLength = 5. * scaling;
	const Real cornerPixels = 2.5 * fontSize * scaling; //no label near the corner, where the two rulers meet

	//pixel (from bottom/left) to the 3D modelview coordinates of the overlay
	auto Point = [&](Real px, Real py) { return Vector3D({ (Real)container->PixelsToModelViewCoordinates2D((float)px, (float)py, width, height, state.zoom)[0],
		(Real)container->PixelsToModelViewCoordinates2D((float)px, (float)py, width, height, state.zoom)[1], 0. }); };
	auto Label = [](Real value, Real step)
	{
		char buffer[32];
		int digits = (int)EXUstd::Maximum(0., -std::floor(std::log10(step) + 1e-9));
		if (std::fabs(value) < 1e-9 * step) { value = 0.; }
		snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
		return STDstring(buffer);
	};

	//the coordinates of the view at the bottom left corner; with showCoordinates=false the rulers start at 0
	Vector2D corner({ 0., 0. });
	if (showCoordinates) { corner = container->PixelsToOpenGLCoordinates2D(0., (double)height, state); } //y of the pixels from the top
	for (Index direction = 0; direction < 2; direction++) //0: horizontal ruler at the bottom, 1: vertical at the left
	{
		Index pixels = direction == 0 ? width : height;
		Real start = corner[direction];
		graphicsData.AddLine(direction == 0 ? Point(0, 0.5) : Point(0.5, 0), direction == 0 ? Point(width, 0.5) : Point(0.5, height),
			color, color, itemID);
		Real minor = spacing / 5.;
		Index first = (Index)std::ceil(start / minor - 1e-9);
		for (Index k = first; (k * minor - start) / unitsPerPixel <= (Real)pixels; k++)
		{
			Real value = k * minor;
			Real p = (value - start) / unitsPerPixel; //pixel along the ruler
			bool major = (k % 5 == 0);
			Real length = major ? majorLength : minorLength;
			graphicsData.AddLine(direction == 0 ? Point(p, 0) : Point(0, p), direction == 0 ? Point(p, length) : Point(length, p),
				color, color, itemID);
			if (major && p > cornerPixels && p < (Real)pixels - cornerPixels)
			{
				STDstring text = Label(value, spacing);
				if (direction == 0) { graphicsData.AddText(Point(p, length), color, text, fontSize * fontSmallFactor, -0.5f * (float)text.size(), 0.2f, itemID); }
				else { graphicsData.AddText(Point(length + 2. * scaling, p), color, text, fontSize * fontSmallFactor, 0.f, -0.3f, itemID); }
			}
		}
	}
	if (markMouse) //the mouse position on both rulers
	{
		Float4 markColor({ 0.3f, 0.9f, 0.3f, 1.f });
		Real px = (state.openGLcoordinates[0] - corner[0]) / unitsPerPixel;
		Real py = (state.openGLcoordinates[1] - corner[1]) / unitsPerPixel;
		graphicsData.AddLine(Point(px, 0), Point(px, 2. * majorLength), markColor, markColor, itemID);
		graphicsData.AddLine(Point(0, py), Point(2. * majorLength, py), markColor, markColor, itemID);
	}
}

const GraphicsData* ItemColorBarData(VisualizationSystemContainerBase* basicVisualizationSystemContainer)
{
	if (basicVisualizationSystemContainer->GetVisualizationSettings().contour.outputVariable != OutputVariableType::_None) { return nullptr; }
	ResizableArray<GraphicsData*>& graphicsDataList = basicVisualizationSystemContainer->GetGraphicsDataList();
	if (graphicsDataList.NumberOfItems() == 0 || graphicsDataList[0]->GetItemColorBarTitle() == nullptr) { return nullptr; }
	return graphicsDataList[0];
}

void GetGraphicsDataStatic(Index viewID, VisualizationSystemContainerBase* basicVisualizationSystemContainer,
	GraphicsData& graphicsData, const RenderStateMachine& stateMachine, bool flushData)
{
	VisualizationSettings* visSettings = &basicVisualizationSystemContainer->GetVisualizationSettings();
	RenderState* state = &basicVisualizationSystemContainer->GetRenderState(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

	if (flushData) { graphicsData.FlushData(); } //erase old data

	Matrix3DF rotationMV;
	Float3 translationMV;
	//get modelview transformation for this renderState
	//DELETE: state->GetRotationTranslationF(rotationMV, translationMV, false); //false=row-major
	state->GetRotationTranslationFWithMarker(rotationMV, translationMV,
		basicVisualizationSystemContainer, settingsView, false);

	Index drawCoordinateSystem = settingsView.scene.drawCoordinateSystem;

	Index itemID = itemIDstaticObject; //for raytracer, static objects are not transformed and always on top!
	float fontSize = settingsView.window.globalFontSize;
	float fontSizeScaled = fontSize * state->displayScaling; //for dimensions relative to font size; fontSize is scaled in DrawString functions later on!
	
	int width = state->currentWindowSize[0];
	int height = state->currentWindowSize[1];
	float zoom = state->zoom;

	const int textIndentPixels = 10; //left indentation for text
	const int textBottomPixels = 6; //bottom indentation for text
	Float4 textColor = visSettings->general.textColor;

	Index computationMessageNumberOfLines = 0; //compute offset for contour plot

	Index precision = EXUstd::Maximum(0, EXUstd::Minimum(visSettings->general.rendererPrecision-1, 16)); //reduce precision for smaller sceens

	// lambda function to convert float to string using captured precision and internal buffer
	auto F2Str = [&](double val) {
		const Index nCharMax = 24;
		char buf[nCharMax];
		snprintf(buf, nCharMax, "%7.*g", precision, val);
		return STDstring(buf);
		};

	//compute common coordinates in MODELVIEW:
	Float3 pTopLeft3D = basicVisualizationSystemContainer->PixelsToModelViewCoordinates((float)textIndentPixels,
		(float)(height), width, height, zoom); //fixed position, very top left window position
	Float3 pBottomRight3D = basicVisualizationSystemContainer->PixelsToModelViewCoordinates((float)width,
		(float)textBottomPixels, width, height, zoom); //fixed position, very bottom right window position
	Float3 pBottomLeft3D({ pTopLeft3D[0], pBottomRight3D[1], 0 });

	Float2 onePixel = basicVisualizationSystemContainer->PixelsToModelViewCoordinates2D(1, 1, width, height, zoom) -
		basicVisualizationSystemContainer->PixelsToModelViewCoordinates2D(0, 0, width, height, zoom);

	if (settingsView.window.showComputationInfo)
	{
		graphicsData.AddText(pTopLeft3D, textColor, "EXUDYN", fontSize * fontLargeFactor, 0, -0.95f, itemID);

		std::string message = basicVisualizationSystemContainer->GetComputationMessage(visSettings->general.showSolverInformation,
			visSettings->general.showSolutionInformation, visSettings->general.showSolverTime);
		if (visSettings->general.renderWindowString.size() != 0)
		{
			message = visSettings->general.renderWindowString + '\n' + message;
		}
		computationMessageNumberOfLines = EXUstd::Count(message, '\n');

		graphicsData.AddText(pTopLeft3D, textColor, message.c_str(), fontSize, 0, -(fontLargeFactor+0.85f), itemID);

		//+++++++++++++++++++
		//Exudyn version bottom-leftmost:
		STDstring versionString = STDstring("version ") + EXUstd::exudynVersion;
		graphicsData.AddText(pBottomRight3D, textColor, versionString.c_str(), fontSize * fontSmallFactor,
			-(float)versionString.size() - 1, 0, itemID);
	}

	//	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	STDstring statusMessage = stateMachine.rendererMessage;

	if (settingsView.window.showMouseCoordinates)
	{
		if (statusMessage.size() != 0) { statusMessage += "\n"; }

		Vector2D centerPoint({ (double)state->centerPoint[0], (double)state->centerPoint[1] });
		//float height = (float)state->currentWindowSize[1];
		//float factor = 2.f * state->zoom / height;
		//Vector2D lastPressedCoords = factor * Vector2D({ stateMachine.lastMousePressedX - 0.5 * state->currentWindowSize[0],
		//	-1. * (stateMachine.lastMousePressedY - 0.5 * state->currentWindowSize[1]) }) + centerPoint;

		Vector2D lastPressedCoords = basicVisualizationSystemContainer->PixelsToOpenGLCoordinates2D(
			stateMachine.lastMousePressedX, stateMachine.lastMousePressedY, *state);

		if (basicVisualizationSystemContainer->IsAxisAlignedView(*state) && 
			settingsView.camera.perspective == 0 &&
			settingsView.camera.trackMarker < 0)
		{
			statusMessage += STDstring("mouse=(") + F2Str(state->openGLcoordinates[0]) + "," + F2Str(state->openGLcoordinates[1]) + ")";

			if (stateMachine.hasLastMousePressed)
			{
				statusMessage += ", last=(" + F2Str(lastPressedCoords[0]) + "," + F2Str(lastPressedCoords[1]) + "), dist=" +
					F2Str((state->openGLcoordinates - lastPressedCoords).GetL2Norm());
			}
			if (!settingsView.camera.useRaytracer)
			{
				float ratio = width / (float)height;
				Float4 colorCrossline = Float4({ 0.f,0.f,0.f,1.f });
				Vector3D pCenter({ state->openGLcoordinates[0] - centerPoint[0], state->openGLcoordinates[1] - centerPoint[1], 0. });
				Vector3D dX({ 2. * (Real)(state->zoom * ratio),0.,0. });
				Vector3D dY({ 0., 2. * (Real)state->zoom,0. });
				Real offCenter = 8. / (Real)state->currentWindowSize[1]; //do not show exact center

				for (Index i = 0; i < 1+Index(stateMachine.hasLastMousePressed); i++)
				{
					if (i == 1)
					{
						colorCrossline = Float4({ 0.3f,0.9f,0.3f,1.f });
						pCenter = Vector3D({ lastPressedCoords[0] - centerPoint[0], lastPressedCoords[1] - centerPoint[1], 0. });
					}
					graphicsData.AddLine(pCenter + offCenter * dX, pCenter + dX, colorCrossline, colorCrossline, itemID);
					graphicsData.AddLine(pCenter - offCenter * dX, pCenter - dX, colorCrossline, colorCrossline, itemID);
					graphicsData.AddLine(pCenter + offCenter * dY, pCenter + dY, colorCrossline, colorCrossline, itemID);
					graphicsData.AddLine(pCenter - offCenter * dY, pCenter - dY, colorCrossline, colorCrossline, itemID);
				}
			}
		}
		else
		{
			statusMessage += STDstring("mouse coordinates only shown in axis-aligned view with perspective=0 and not tracked marker");
		}

	}
	if (settingsView.window.showRenderStateInfo)
	{
		if (statusMessage.size() != 0) { statusMessage += "\n"; }

		//includes marker information
		Vector3D rotationVector = state->GetRotationVector(basicVisualizationSystemContainer, settingsView, true);
		//translationMV = state->centerPoint if trackMarker is deactivated!
		statusMessage += STDstring("modelview: zoom=") + F2Str(state->zoom) + 
			", rot=[" + F2Str(rotationVector[0]) + "," + F2Str(rotationVector[1]) + "," + F2Str(rotationVector[2]) + "]" +
			", center=[" + F2Str(translationMV[0]) + "," + F2Str(translationMV[1]) + "]";
	}


	if (statusMessage.size() != 0)
	{
		graphicsData.AddText(pBottomLeft3D, textColor, statusMessage.c_str(), fontSize* fontSmallFactor,
			0, (float)EXUstd::Count(statusMessage, '\n'), itemID);
	}

	//the ruler, in orthographic views only (#2244)
	if (settingsView.window.showRuler && settingsView.camera.perspective == 0)
	{
		bool coordinates = basicVisualizationSystemContainer->IsAxisAlignedView(*state) && settingsView.camera.trackMarker < 0;
		AddRuler(basicVisualizationSystemContainer, graphicsData, *state, fontSize, textColor, coordinates,
			coordinates && settingsView.window.showMouseCoordinates && !settingsView.camera.useRaytracer, itemID);
	}

	const GraphicsData* itemColorBar = ItemColorBarData(basicVisualizationSystemContainer); //the pressure of journal bearings (#4117)
	if (visSettings->contour.advanced.showColorBar && (visSettings->contour.outputVariable != OutputVariableType::_None || itemColorBar))
	{
		Float3 p0 = basicVisualizationSystemContainer->PixelsToModelViewCoordinates((float)textIndentPixels,
			(float)height - fontSizeScaled * (fontLargeFactor*1.5f + 1.54f*(3.f + (float)computationMessageNumberOfLines)), //values for compatibility with previous modes
			width, height, zoom, 0); //offsetZ added later!

		float dBasic = 1.6f * 2.f * fontSizeScaled * zoom / ((float)height); //field is 1.6 characters high

		float minVal = 0;
		float maxVal = 1;
		ResizableArray<GraphicsData*>* graphicsDataList = &basicVisualizationSystemContainer->GetGraphicsDataList();
		STDstring contourStr;
		if (itemColorBar)
		{
			minVal = itemColorBar->GetItemColorBarMinValue();
			maxVal = itemColorBar->GetItemColorBarMaxValue();
			contourStr = STDstring(itemColorBar->GetItemColorBarTitle());
		}
		else
		{
			if (graphicsDataList)
			{
				minVal = graphicsDataList->GetItem(0)->GetContourCurrentMinValue();
				maxVal = graphicsDataList->GetItem(0)->GetContourCurrentMaxValue();
			}
			contourStr = STDstring("contour plot: ") + GetOutputVariableTypeString(visSettings->contour.outputVariable) +
				"\ncomponent=" + EXUstd::ToString(visSettings->contour.outputVariableComponent);
		}
		contourStr += "\nmin=" + EXUstd::Num2String(minVal, visSettings->contour.advanced.colorBarPrecision) + ",max=" + EXUstd::Num2String(maxVal, visSettings->contour.advanced.colorBarPrecision);

		graphicsData.AddText(p0, textColor, contourStr.c_str(), fontSize,
			0, 0, itemID);
		p0 += Float3({ 0.f,-2.5f * dBasic,0.f });

		//now draw boxes for contour plot colors and add texts
		float n = (float)visSettings->contour.advanced.colorBarTiling;
		float alphaTransparency = (float)visSettings->contour.alphaTransparency;
		float range = maxVal - minVal;
		const float sizeX = 1.25f * dBasic;
		const float sizeY = dBasic;

		Float3 dX = Float3({ sizeX,0.f,0.f });
		Float3 dY = Float3({ 0.f,sizeY,0.f });

		for (float i = 0; i < n; i++)
		{
			float value = i / n * range + minVal;

			Float4 colorQuad = basicVisualizationSystemContainer->ColorBarColor(minVal, maxVal, value, alphaTransparency); //alpha=1
			Float4 colorLine = Float4({ 0.1f,0.1f,0.1f,1.f });

			std::array<Float3, 4> points = { p0, p0 - dY, p0 + dX - dY, p0 + dX };
			std::array<Float4, 4> colors = { colorQuad, colorQuad, colorQuad, colorQuad };
			graphicsData.AddQuad(points, colors, itemID);

			graphicsData.AddLine(p0, p0 + dX, colorLine, colorLine, itemID);
			graphicsData.AddLine(p0, p0 - dY, colorLine, colorLine, itemID);
			graphicsData.AddLine(p0 + dX, p0 + dX - dY, colorLine, colorLine, itemID);
			graphicsData.AddLine(p0 - dY, p0 + dX - dY, colorLine, colorLine, itemID);

			graphicsData.AddText(p0 + Float3({ 1.2f * sizeX,-0.85f * sizeY,0 }), textColor, 
				EXUstd::Num2String(value, visSettings->contour.advanced.colorBarPrecision).c_str(), fontSize * fontSmallFactor,
				0, (float)EXUstd::Count(statusMessage, '\n'), itemID);

			p0 += Float3({ 0.f,-sizeY,0.f });
		}
	}

	if (drawCoordinateSystem) //draw coordinate system (any settings)
	{
		float dPixels = fontSize * state->displayScaling * visSettings->general.coordinateSystemSize;
		float textOffset = 0.25; //relative to font size

		Float3 p0 = basicVisualizationSystemContainer->PixelsToModelViewCoordinates(1*dPixels, 1*dPixels, width, height, zoom);
		float d = onePixel[0] * dPixels;
		//std::cout << "d=" << d << ",rot=" << rotationMV << "\n";

		Float3 p1 = p0 + rotationMV * Float3({ d,  0.f,0.f });
		Float3 p2 = p0 + rotationMV * Float3({ 0.f,  d,0.f });
		Float3 p3 = p0 + rotationMV * Float3({ 0.f,0.f,  d });

		GLLine line;
		Float4 colorCS({ 0.3f,0.3f,0.3f,1 });

		bool cs3Dpossible = !(settingsView.camera.perspective && settingsView.camera.useRaytracer);

		if (drawCoordinateSystem == 1 ||
			(drawCoordinateSystem >= 2 && !cs3Dpossible) )
		{
			line.color1 = colorCS;
			line.color2 = colorCS;
			line.itemID = itemID;
			line.point1 = p0;
			line.point2 = p1;
			graphicsData.glLines.Append(line); //line is only visible if no faces shown
			line.point2 = p2;
			graphicsData.glLines.Append(line);
			line.point2 = p3;
			graphicsData.glLines.Append(line);
		}

		if (drawCoordinateSystem >= 2 && cs3Dpossible)
		{
			Real radius = (Real)d * 0.05;
			Index tiling = 24;
			Real factLength = 1.;
			EXUvis::DrawArrow(Vector3D({ (Real)p0[0], (Real)p0[1], (Real)p0[2] }),
				factLength * Vector3D({ (Real)(p1 - p0)[0], (Real)(p1 - p0)[1], (Real)(p1 - p0)[2] }), //make arrow a little bit longer than line to hide line
				radius, EXUvis::red, graphicsData, itemIDstaticObjectShaded, tiling);
			EXUvis::DrawArrow(Vector3D({ (Real)p0[0], (Real)p0[1], (Real)p0[2] }),
				factLength * Vector3D({ (Real)(p2 - p0)[0], (Real)(p2 - p0)[1], (Real)(p2 - p0)[2] }),
				radius, EXUvis::green, graphicsData, itemIDstaticObjectShaded, tiling);
			EXUvis::DrawArrow(Vector3D({ (Real)p0[0], (Real)p0[1], (Real)p0[2] }),
				factLength * Vector3D({ (Real)(p3 - p0)[0], (Real)(p3 - p0)[1], (Real)(p3 - p0)[2] }),
				radius, EXUvis::blue, graphicsData, itemIDstaticObjectShaded, tiling);
		}

		if (drawCoordinateSystem == 1 || drawCoordinateSystem >= 3 || (drawCoordinateSystem == 2 && !cs3Dpossible) )
		{
			graphicsData.AddText(p1, colorCS, "X(0)", fontSize, textOffset, textOffset, itemID);
			graphicsData.AddText(p2, colorCS, "Y(1)", fontSize, textOffset, textOffset, itemID);
			graphicsData.AddText(p3, colorCS, "Z(2)", fontSize, textOffset, textOffset, itemID);
		}
	}
	if (settingsView.scene.drawWorldBasis) //draw world basis coordinate system (at [0,0,0] in scene)
	{

		//compensate for center point shift:
		Vector3D p0({ -(Real)translationMV[0], -(Real)translationMV[1], -(Real)translationMV[2] });
		Matrix3D rot3D;
		rot3D.CopyFrom(rotationMV);

		EXUvis::DrawOrthonormalBasis(p0, rot3D, settingsView.scene.worldBasisSize,
			0.005* settingsView.scene.worldBasisSize, graphicsData, itemIDstaticObjectWithoutZoff);
	}

	if (visSettings->openGL.advanced.showBoundingBox && !settingsView.camera.perspective) //does not work with perspective
	{
		//draw bounding box
		//NOTE: state->boundingBox uses screen coordinates
		//NOTE: state->boundingBox is only updated on ZoomAll or at startup!

		Float4 colorBB({ 0.9f,0.2f,0.2f, 1 });

		Box3DF box = state->boundingBox;
		Float3 p0 = -translationMV + box.Center(); //compensate for center point shift
		Float3 dX = Float3({ 0.5f * box.SizeX(), 0.f, 0.f });
		Float3 dY = Float3({ 0.f, 0.5f * box.SizeY(), 0.f });
		Float3 dZ = Float3({ 0.f, 0.f, 0.5f * box.SizeZ() });

		for (Index i=0; i <= 2; i++)
		{
			RTfloat fact1 = (i != 1) ? -1.f : 1.f;
			RTfloat fact2 = (i == 0) ? -1.f : 1.f;
			
			//NOTE: only flat rectangle is visible due to hidden lines, drawn in sceen coordinates!!
			graphicsData.AddLine(p0 - dX + dY + fact1 * dZ, p0 + dX + dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
			graphicsData.AddLine(p0 - dX - dY + fact1 * dZ, p0 + dX - dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
			graphicsData.AddLine(p0 + dX - dY + fact1 * dZ, p0 + dX + dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
			graphicsData.AddLine(p0 - dX - dY + fact1 * dZ, p0 - dX + dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
		}

	}

}


//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++



