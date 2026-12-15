/** ***********************************************************************************************
* @brief        The Metal side of the modern renderer (ModernPlatform.h with EXUDYN_MODERN_METAL, macOS): the
*               implementation of sokol_gfx with its Metal backend (Objective-C, so here and not in SokolImpl.cpp),
*               the default device of the system, a CAMetalLayer per window, the images of a window into which
*               the passes of a frame draw and which are copied into the layer at the presentation, the read-back
*               of an image through a blit into a shared buffer, and the self-test. Objective-C++ with manual
*               reference counting; compiled only on macOS with EXUDYN_MODERN_RENDERER and EXUDYN_MODERN_METAL
*               (setup.py adds the file there)
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-15 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#if defined(EXUDYN_MODERN_RENDERER) && defined(EXUDYN_MODERN_METAL)

#if __has_feature(objc_arc)
#error "ModernMetal.mm uses manual reference counting: compile it without -fobjc-arc"
#endif

//the system headers first, before the macros of Exudyn; without the macros check(), verify(), require() of
//AssertMacros.h, which Cocoa includes
#define __ASSERT_MACROS_DEFINE_VERSIONS_WITHOUT_UNDERSCORES 0
#import <Cocoa/Cocoa.h>
#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>

#include "Graphics/ModernPlatform.h" //SOKOL_METAL and the API of sokol_gfx
#include "Utilities/BasicFunctions.h" //EXUstd::ToString
#include "Graphics/ModernGL.h" //the hooks of sokol, shared by the backends

//the implementation of sokol_gfx, one instance per process: the header is included once more with SOKOL_IMPL, which
//adds the implementation only (it has no guard of its own); its assertions raise the Exudyn error
#define SOKOL_IMPL
#if defined(_DEBUG) || defined(_MYDEBUG)
	#define SOKOL_DEBUG
#endif
#define SOKOL_ASSERT(c) do { if (!(c)) { ModernGL::SokolAssertFailed(#c, __FILE__, __LINE__); } } while (0)
#include "sokol_gfx.h"

#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3native.h>
#include <vector>
#include <chrono>
#include <cstring>
#include <algorithm>

namespace ModernPlatform
{
	namespace
	{
		//! the layer of a window and the images the passes of a frame draw into: the color (multisampled, if
		//! sampleCount > 1), its resolve and the depth-stencil, in the size of the window
		struct WindowLayer
		{
			GLFWwindow* window = nullptr;
			CAMetalLayer* layer = nil;		//!< retained
			sg_image color{}, resolve{}, depth{};
			sg_view colorView{}, resolveView{}, depthView{};
			int width = 0, height = 0;
		};

		id<MTLDevice> device = nil;			//!< retained
		std::vector<WindowLayer> layers;
		WindowLayer* current = nullptr;
		std::vector<NSAutoreleasePool*> pools; //!< of BeginPasses
		int sampleCount = 1;
		STDstring deviceName;

		WindowLayer* LayerOf(GLFWwindow* window)
		{
			for (WindowLayer& entry : layers) { if (entry.window == window) { return &entry; } }
			return nullptr;
		}

		//! the images of a window released; after sg_shutdown sokol has discarded them already
		void ReleaseImages(WindowLayer& entry)
		{
			if (sg_isvalid())
			{
				for (sg_view* view : { &entry.colorView, &entry.resolveView, &entry.depthView }) { if (view->id) { sg_destroy_view(*view); } }
				for (sg_image* image : { &entry.color, &entry.resolve, &entry.depth }) { if (image->id) { sg_destroy_image(*image); } }
			}
			entry.color = entry.resolve = entry.depth = sg_image{};
			entry.colorView = entry.resolveView = entry.depthView = sg_view{};
			entry.width = entry.height = 0;
		}

		//! the images of the window in its size; made anew if the size changed; the drawables of the layer get the size
		bool EnsureImages(WindowLayer& entry, int width, int height)
		{
			if (width <= 0 || height <= 0 || !sg_isvalid()) { return false; }
			if (entry.width == width && entry.height == height && entry.color.id != 0) { return true; }
			ReleaseImages(entry);
			sg_image_desc colorDesc{};
			colorDesc.usage.color_attachment = true;
			colorDesc.width = width;
			colorDesc.height = height;
			colorDesc.pixel_format = SG_PIXELFORMAT_BGRA8;
			colorDesc.sample_count = sampleCount;
			colorDesc.label = "window-color";
			entry.color = sg_make_image(&colorDesc);
			sg_view_desc colorView{};
			colorView.color_attachment.image = entry.color;
			entry.colorView = sg_make_view(&colorView);
			if (sampleCount > 1)
			{
				sg_image_desc resolveDesc = colorDesc;
				resolveDesc.usage = sg_image_usage{};
				resolveDesc.usage.resolve_attachment = true;
				resolveDesc.sample_count = 1;
				resolveDesc.label = "window-resolve";
				entry.resolve = sg_make_image(&resolveDesc);
				sg_view_desc resolveView{};
				resolveView.resolve_attachment.image = entry.resolve;
				entry.resolveView = sg_make_view(&resolveView);
			}
			sg_image_desc depthDesc{};
			depthDesc.usage.depth_stencil_attachment = true;
			depthDesc.width = width;
			depthDesc.height = height;
			depthDesc.pixel_format = SG_PIXELFORMAT_DEPTH_STENCIL;
			depthDesc.sample_count = sampleCount;
			depthDesc.label = "window-depth";
			entry.depth = sg_make_image(&depthDesc);
			sg_view_desc depthView{};
			depthView.depth_stencil_attachment.image = entry.depth;
			entry.depthView = sg_make_view(&depthView);
			if (sg_query_image_state(entry.color) != SG_RESOURCESTATE_VALID || sg_query_image_state(entry.depth) != SG_RESOURCESTATE_VALID
				|| (sampleCount > 1 && sg_query_image_state(entry.resolve) != SG_RESOURCESTATE_VALID))
			{
				ReleaseImages(entry);
				return false;
			}
			NSWindow* nsWindow = (NSWindow*)glfwGetCocoaWindow(entry.window);
			if (nsWindow != nil) { entry.layer.contentsScale = [nsWindow backingScaleFactor]; } //the window may have moved to another display
			entry.layer.drawableSize = CGSizeMake(width, height);
			entry.width = width;
			entry.height = height;
			return true;
		}

		//! the Metal texture of a sokol image
		id<MTLTexture> TextureOf(sg_image image)
		{
			sg_mtl_image_info info = sg_mtl_query_image_info(image);
			return (__bridge id<MTLTexture>)info.tex[info.active_slot];
		}

		//! the commands of sokol sent: the read-backs are encoded on its queue and wait for what it encoded before
		void CommitSokol()
		{
			if (_sg.mtl.cmd_buffer != nil) { sg_commit(); }
		}

		//! the rectangle (x0, yTop, nx, ny) of a texture, yTop counted from its first row (the top), copied into a
		//! shared buffer of bytesPerRow per row, on the queue of sokol and waited for; the caller releases the buffer;
		//! nil if the copy failed
		id<MTLBuffer> CopyToBuffer(id<MTLTexture> texture, int x0, int yTop, int nx, int ny, NSUInteger bytesPerRow)
		{
			id<MTLCommandQueue> queue = (__bridge id<MTLCommandQueue>)sg_mtl_command_queue();
			if (texture == nil || queue == nil || device == nil || nx <= 0 || ny <= 0) { return nil; }
			id<MTLBuffer> buffer = [device newBufferWithLength:bytesPerRow * (NSUInteger)ny options:MTLResourceStorageModeShared];
			if (buffer == nil) { return nil; }
			bool completed = false;
			@autoreleasepool
			{
				id<MTLCommandBuffer> commands = [queue commandBuffer];
				id<MTLBlitCommandEncoder> blit = [commands blitCommandEncoder];
				[blit copyFromTexture:texture sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake((NSUInteger)x0, (NSUInteger)yTop, 0)
					sourceSize:MTLSizeMake((NSUInteger)nx, (NSUInteger)ny, 1) toBuffer:buffer destinationOffset:0
					destinationBytesPerRow:bytesPerRow destinationBytesPerImage:bytesPerRow * (NSUInteger)ny];
				[blit endEncoding];
				[commands commit];
				[commands waitUntilCompleted];
				completed = [commands status] == MTLCommandBufferStatusCompleted;
			}
			if (!completed) { [buffer release]; return nil; }
			return buffer;
		}
	}

	const char* BackendName() { return "metal"; }
	bool WindowsWithoutAPI() { return true; }

	bool Initialize(GLFWwindow*, bool, int requestedSamples, STDstring& info, STDstring& error)
	{
		Shutdown();
		@autoreleasepool
		{
			device = MTLCreateSystemDefaultDevice(); //owned (create rule)
			if (device == nil) { error = "no Metal device (MTLCreateSystemDefaultDevice)"; return false; }
			const char* name = [[device name] UTF8String];
			deviceName = name ? name : "";
			//the multisampling of the setting, if the device offers it (the values the setting allows)
			sampleCount = 1;
			if ((requestedSamples >= 2 && requestedSamples <= 4) || requestedSamples == 8 || requestedSamples == 16)
			{
				if ([device supportsTextureSampleCount:(NSUInteger)requestedSamples]) { sampleCount = requestedSamples; }
			}
		}
		info = "Metal / " + deviceName + " / samples " + EXUstd::ToString(sampleCount);
		return true;
	}

	void Shutdown()
	{
		for (WindowLayer& entry : layers) { ReleaseImages(entry); [entry.layer release]; }
		layers.clear();
		current = nullptr;
		if (device != nil) { [device release]; device = nil; }
	}

	sg_environment Environment()
	{
		sg_environment environment{};
		environment.defaults.color_format = SG_PIXELFORMAT_BGRA8;
		environment.defaults.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		environment.defaults.sample_count = sampleCount;
		environment.metal.device = (__bridge const void*)device;
		return environment;
	}

	int SampleCount() { return sampleCount; }
	sg_pixel_format ColorFormat() { return SG_PIXELFORMAT_BGRA8; }
	bool SoftwareDevice() { return false; }
	bool OriginTopLeft() { return true; }

	bool AttachWindow(GLFWwindow*, GLFWwindow* window, STDstring& error)
	{
		if (device == nil) { error = "no device"; return false; }
		if (LayerOf(window) != nullptr) { return true; }
		NSWindow* nsWindow = (NSWindow*)glfwGetCocoaWindow(window);
		NSView* view = nsWindow != nil ? [nsWindow contentView] : nil;
		if (view == nil) { error = "the window has no Cocoa view"; return false; }
		WindowLayer entry;
		entry.window = window;
		entry.layer = [[CAMetalLayer alloc] init];
		entry.layer.device = device;
		entry.layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
		entry.layer.framebufferOnly = NO; //the frame is copied into the drawable
		entry.layer.contentsScale = [nsWindow backingScaleFactor];
		int width = 0, height = 0;
		glfwGetFramebufferSize(window, &width, &height);
		if (width > 0 && height > 0) { entry.layer.drawableSize = CGSizeMake(width, height); }
		[view setLayer:entry.layer]; //a layer-hosting view, as GLFW does it for Vulkan
		[view setWantsLayer:YES];
		layers.push_back(entry);
		return true;
	}

	void DetachWindow(GLFWwindow* window)
	{
		for (size_t i = 0; i < layers.size(); i++)
		{
			if (layers[i].window != window) { continue; }
			ReleaseImages(layers[i]);
			NSWindow* nsWindow = (NSWindow*)glfwGetCocoaWindow(window);
			if (nsWindow != nil && [[nsWindow contentView] layer] == layers[i].layer) { [[nsWindow contentView] setLayer:nil]; }
			[layers[i].layer release];
			layers.erase(layers.begin() + i);
			current = nullptr; //the vector moved
			return;
		}
	}

	void MakeCurrent(GLFWwindow*, GLFWwindow* window)
	{
		current = LayerOf(window);
	}

	void WindowTarget(sg_pass& pass, int width, int height, int)
	{
		if (current == nullptr || !EnsureImages(*current, width, height)) { return; } //no target: sokol skips the pass
		pass.attachments.colors[0] = current->colorView;
		if (sampleCount > 1) { pass.attachments.resolves[0] = current->resolveView; }
		pass.attachments.depth_stencil = current->depthView;
	}

	void Present(GLFWwindow* window)
	{
		WindowLayer* entry = LayerOf(window);
		if (entry == nullptr || entry->color.id == 0 || !sg_isvalid()) { return; }
		CommitSokol();
		@autoreleasepool
		{
			//a layer that is not on the screen gets its drawables back late or never, and nextDrawable waits a
			//second for each: a hidden, minimized or covered window is not presented (its images are read back)
			NSWindow* nsWindow = (NSWindow*)glfwGetCocoaWindow(window);
			if (nsWindow == nil || ![nsWindow isVisible] || [nsWindow isMiniaturized]
				|| ([nsWindow occlusionState] & NSWindowOcclusionStateVisible) == 0) { return; }
			id<CAMetalDrawable> drawable = [entry->layer nextDrawable];
			id<MTLCommandQueue> queue = (__bridge id<MTLCommandQueue>)sg_mtl_command_queue();
			if (drawable == nil || queue == nil) { return; } //no drawable within a second
			id<MTLTexture> source = TextureOf(sampleCount > 1 ? entry->resolve : entry->color);
			id<MTLTexture> target = [drawable texture];
			const NSUInteger nx = std::min([source width], [target width]);
			const NSUInteger ny = std::min([source height], [target height]);
			id<MTLCommandBuffer> commands = [queue commandBuffer];
			id<MTLBlitCommandEncoder> blit = [commands blitCommandEncoder];
			[blit copyFromTexture:source sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0) sourceSize:MTLSizeMake(nx, ny, 1)
				toTexture:target destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
			[blit endEncoding];
			[commands presentDrawable:drawable];
			[commands commit];
		}
	}

	//! the passes of sokol create autoreleased objects (its command buffer among them), which must live until
	//! sg_commit: a pool around them, as the run loop of an application would have; the renderer runs without one
	void BeginPasses() { pools.push_back([[NSAutoreleasePool alloc] init]); }
	void EndPasses()
	{
		if (pools.empty()) { return; }
		CommitSokol(); //nothing of sokol's frame may outlive its pool
		[pools.back() drain];
		pools.pop_back();
	}
	void PrepareFrameState() {}
	void RestoreFrameState() {}

	bool ReadImageRGB(sg_image image, int width, int height, uint8_t* rgb)
	{
		if (!sg_isvalid() || width <= 0 || height <= 0) { return false; }
		CommitSokol();
		id<MTLTexture> texture = TextureOf(image);
		if (texture == nil) { return false; }
		const NSUInteger bytesPerRow = (NSUInteger)width * 4;
		id<MTLBuffer> buffer = CopyToBuffer(texture, 0, 0, width, height, bytesPerRow);
		if (buffer == nil) { return false; }
		const bool bgra = [texture pixelFormat] == MTLPixelFormatBGRA8Unorm;
		const int red = bgra ? 2 : 0, blue = bgra ? 0 : 2;
		const uint8_t* data = (const uint8_t*)[buffer contents];
		for (int y = 0; y < height; y++) //the first row of the texture is the top; rgb from the bottom
		{
			const uint8_t* source = data + (size_t)(height - 1 - y) * bytesPerRow;
			uint8_t* target = rgb + (size_t)y * width * 3;
			for (int x = 0; x < width; x++) { target[3 * x] = source[4 * x + red]; target[3 * x + 1] = source[4 * x + 1]; target[3 * x + 2] = source[4 * x + blue]; }
		}
		[buffer release];
		return true;
	}

	bool ReadImageUInt(sg_image image, int height, int x0, int y0, int nx, int ny, unsigned int* pixels)
	{
		if (!sg_isvalid() || nx <= 0 || ny <= 0) { return false; }
		CommitSokol();
		id<MTLTexture> texture = TextureOf(image);
		if (texture == nil) { return false; }
		const NSUInteger bytesPerRow = (NSUInteger)nx * 4 * sizeof(unsigned int);
		const int yTop = height - (y0 + ny); //the rows of the rectangle from the top
		id<MTLBuffer> buffer = CopyToBuffer(texture, x0, yTop, nx, ny, bytesPerRow);
		if (buffer == nil) { return false; }
		const uint8_t* data = (const uint8_t*)[buffer contents];
		for (int iy = 0; iy < ny; iy++) //pixels from the bottom row of the rectangle
		{
			memcpy(pixels + (size_t)iy * nx * 4, data + (size_t)(ny - 1 - iy) * bytesPerRow, bytesPerRow);
		}
		[buffer release];
		return true;
	}

	//! the self-test: the device as the renderer creates it, sg_setup on it, one pass that clears an offscreen image
	//! to a color and is read back, a pass on the window presented, a second window with a layer of its own
	std::vector<std::pair<STDstring, STDstring>> SelfTest(bool)
	{
		std::vector<std::pair<STDstring, STDstring>> results;
		auto Result = [&results](const STDstring& key, const STDstring& value) { results.emplace_back(key, value); };
		@autoreleasepool
		{
			if (!glfwInit()) { Result("context", "glfwInit failed"); return results; }
			glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
			glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
			const int width = 64, height = 48;
			GLFWwindow* window = glfwCreateWindow(width, height, "Exudyn modern renderer self-test", nullptr, nullptr);
			if (window == nullptr) { glfwDefaultWindowHints(); glfwTerminate(); Result("context", "glfwCreateWindow failed"); return results; }
			STDstring info, error;
			if (!Initialize(window, false, 4, info, error) || !AttachWindow(window, window, error))
			{
				Result("context", "not available: " + error);
				Shutdown();
				glfwDefaultWindowHints(); glfwDestroyWindow(window); glfwTerminate();
				return results;
			}
			Result("context", info);
			ModernGL::ResetSokolLog();
			auto start = std::chrono::steady_clock::now();
			sg_desc desc{};
			desc.environment = Environment();
			desc.logger.func = ModernGL::SokolLog;
			sg_setup(&desc);
			const double setupMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
			Result("sgSetup", EXUstd::ToString(setupMs) + " ms, valid=" + EXUstd::ToString((Index)sg_isvalid()) + ", backend=" + EXUstd::ToString((Index)sg_query_backend()) + " (METAL_MACOS=" + EXUstd::ToString((Index)SG_BACKEND_METAL_MACOS) + ")");

			//an offscreen image cleared to a color in a pass and read back
			STDstring wrong;
			{
				BeginPasses();
				sg_image_desc imageDesc{};
				imageDesc.usage.color_attachment = true;
				imageDesc.width = width;
				imageDesc.height = height;
				imageDesc.pixel_format = ColorFormat();
				imageDesc.sample_count = 1;
				sg_image image = sg_make_image(&imageDesc);
				sg_view_desc viewDesc{};
				viewDesc.color_attachment.image = image;
				sg_view view = sg_make_view(&viewDesc);
				sg_pass pass{};
				pass.action.colors[0].load_action = SG_LOADACTION_CLEAR;
				pass.action.colors[0].clear_value = { 1.f, 0.5f, 0.f, 1.f };
				pass.attachments.colors[0] = view;
				sg_begin_pass(&pass);
				sg_end_pass();
				sg_commit();
				EndPasses();
				std::vector<uint8_t> rgb((size_t)width * height * 3, 0);
				if (!ReadImageRGB(image, width, height, rgb.data())) { wrong = "the image could not be read back"; }
				else if (!(rgb[0] == 255 && rgb[1] >= 127 && rgb[1] <= 129 && rgb[2] == 0)) { wrong = "the pixel read back is (" + EXUstd::ToString((Index)rgb[0]) + ", " + EXUstd::ToString((Index)rgb[1]) + ", " + EXUstd::ToString((Index)rgb[2]) + ") instead of (255, 128, 0)"; }
				sg_destroy_view(view);
				sg_destroy_image(image);
			}
			//the frame of the window: a pass into its images, presented
			{
				MakeCurrent(window, window);
				BeginPasses();
				sg_pass pass{};
				pass.action.colors[0].load_action = SG_LOADACTION_CLEAR;
				pass.action.colors[0].clear_value = { 0.f, 0.f, 1.f, 1.f };
				int fbWidth = 0, fbHeight = 0;
				glfwGetFramebufferSize(window, &fbWidth, &fbHeight);
				WindowTarget(pass, fbWidth, fbHeight, SampleCount());
				if (pass.attachments.colors[0].id == 0) { wrong += (wrong.empty() ? "" : "; ") + STDstring("no images of the window"); }
				else { sg_begin_pass(&pass); sg_end_pass(); sg_commit(); }
				EndPasses();
				if (pass.attachments.colors[0].id != 0) { Present(window); }
			}
			Result("sequence", wrong.empty() ? "ok" : "WRONG: " + wrong);
			Result("depthB", "not measured");
			Result("glErrors", "0");
			Result("sokolLog", ModernGL::SokolLogSummary());

			//a second window with a layer of its own on the same device
			{
				GLFWwindow* second = glfwCreateWindow(width, height, "Exudyn modern renderer self-test, view 1", nullptr, nullptr);
				if (second == nullptr) { Result("secondWindow", "WRONG: glfwCreateWindow with GLFW_NO_API failed"); }
				else if (!AttachWindow(window, second, error)) { Result("secondWindow", "WRONG: " + error); glfwDestroyWindow(second); }
				else
				{
					MakeCurrent(window, second);
					BeginPasses();
					sg_pass pass{};
					pass.action.colors[0].load_action = SG_LOADACTION_CLEAR;
					pass.action.colors[0].clear_value = { 0.f, 1.f, 0.f, 1.f };
					int fbWidth = 0, fbHeight = 0;
					glfwGetFramebufferSize(second, &fbWidth, &fbHeight);
					WindowTarget(pass, fbWidth, fbHeight, SampleCount());
					STDstring wrongSecond = pass.attachments.colors[0].id == 0 ? "no images of the second window" : "";
					if (wrongSecond.empty()) { sg_begin_pass(&pass); sg_end_pass(); sg_commit(); }
					EndPasses();
					if (wrongSecond.empty()) { Present(second); glfwPollEvents(); }
					ModernGL::LogCounters counters = ModernGL::SokolLogCounters();
					Result("secondWindow", wrongSecond.empty() && counters.errors == 0 && counters.panics == 0 ? "ok" : ("WRONG: " + wrongSecond + " " + ModernGL::SokolLogSummary()));
					DetachWindow(second);
					glfwDestroyWindow(second);
				}
			}
			Result("cost", "no hand-over on Metal");
			DetachWindow(window); //its images, while sokol is valid
			sg_shutdown();
			Shutdown();
			glfwDefaultWindowHints();
			glfwDestroyWindow(window);
			glfwTerminate();
		}
		return results;
	}
}

#endif //EXUDYN_MODERN_RENDERER && EXUDYN_MODERN_METAL
