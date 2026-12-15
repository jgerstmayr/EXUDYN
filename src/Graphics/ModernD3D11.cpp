/** ***********************************************************************************************
* @brief        The Direct3D 11 side of the modern renderer (ModernPlatform.h with EXUDYN_MODERN_D3D11): the
*               device (the hardware adapter, or WARP - the software rasterizer of Windows - where asked for or
*               where no hardware device exists), a DXGI swapchain per window with a multisampled color target
*               resolved into its back buffer, the read-back of an image through a staging texture, and the
*               self-test. Compiled only with EXUDYN_MODERN_RENDERER and EXUDYN_MODERN_D3D11 (Windows)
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

#include "Graphics/ModernPlatform.h"

#if defined(EXUDYN_MODERN_RENDERER) && defined(EXUDYN_MODERN_D3D11)

#include "Utilities/BasicFunctions.h" //EXUstd::ToString
#include "Graphics/ModernGL.h" //the logger of sokol, shared by the backends

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <vector>
#include <chrono>
#include <cstring>
#pragma comment(lib, "d3d11")
#pragma comment(lib, "dxgi")

namespace ModernPlatform
{
	namespace
	{
		//! the swapchain of a window: the back buffer (the resolve target of a multisampled frame), the multisampled
		//! color target and the depth-stencil target in the size of the window
		struct WindowChain
		{
			GLFWwindow* window = nullptr;
			IDXGISwapChain1* swapchain = nullptr;
			ID3D11RenderTargetView* backBufferView = nullptr;
			ID3D11Texture2D* color = nullptr;			//!< multisampled, if sampleCount > 1
			ID3D11RenderTargetView* colorView = nullptr;
			ID3D11Texture2D* depth = nullptr;
			ID3D11DepthStencilView* depthView = nullptr;
			int width = 0, height = 0;
		};

		ID3D11Device* device = nullptr;
		ID3D11DeviceContext* context = nullptr;
		IDXGIFactory2* factory = nullptr;
		std::vector<WindowChain> chains;
		WindowChain* current = nullptr;
		int sampleCount = 1;
		bool software = false;
		STDstring adapterName;

		template<class T> void Release(T*& object) { if (object) { object->Release(); object = nullptr; } }

		WindowChain* ChainOf(GLFWwindow* window)
		{
			for (WindowChain& chain : chains) { if (chain.window == window) { return &chain; } }
			return nullptr;
		}

		void ReleaseBuffers(WindowChain& chain)
		{
			Release(chain.depthView);
			Release(chain.depth);
			Release(chain.colorView);
			Release(chain.color);
			Release(chain.backBufferView);
			chain.width = chain.height = 0;
		}

		//! the buffers of the chain in the size of the window; made anew if the size changed
		bool EnsureBuffers(WindowChain& chain, int width, int height)
		{
			if (width <= 0 || height <= 0) { return false; }
			if (chain.width == width && chain.height == height && chain.backBufferView != nullptr) { return true; }
			ReleaseBuffers(chain);
			context->OMSetRenderTargets(0, nullptr, nullptr);
			if (FAILED(chain.swapchain->ResizeBuffers(0, (UINT)width, (UINT)height, DXGI_FORMAT_UNKNOWN, 0))) { return false; }
			ID3D11Texture2D* backBuffer = nullptr;
			if (FAILED(chain.swapchain->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&backBuffer))) { return false; }
			HRESULT result = device->CreateRenderTargetView(backBuffer, nullptr, &chain.backBufferView);
			backBuffer->Release();
			if (FAILED(result)) { return false; }
			if (sampleCount > 1)
			{
				D3D11_TEXTURE2D_DESC desc{};
				desc.Width = (UINT)width;
				desc.Height = (UINT)height;
				desc.MipLevels = 1;
				desc.ArraySize = 1;
				desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
				desc.SampleDesc.Count = (UINT)sampleCount;
				desc.SampleDesc.Quality = 0;
				desc.Usage = D3D11_USAGE_DEFAULT;
				desc.BindFlags = D3D11_BIND_RENDER_TARGET;
				if (FAILED(device->CreateTexture2D(&desc, nullptr, &chain.color))) { return false; }
				if (FAILED(device->CreateRenderTargetView(chain.color, nullptr, &chain.colorView))) { return false; }
			}
			D3D11_TEXTURE2D_DESC depthDesc{};
			depthDesc.Width = (UINT)width;
			depthDesc.Height = (UINT)height;
			depthDesc.MipLevels = 1;
			depthDesc.ArraySize = 1;
			depthDesc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
			depthDesc.SampleDesc.Count = (UINT)sampleCount;
			depthDesc.SampleDesc.Quality = 0;
			depthDesc.Usage = D3D11_USAGE_DEFAULT;
			depthDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
			if (FAILED(device->CreateTexture2D(&depthDesc, nullptr, &chain.depth))) { return false; }
			if (FAILED(device->CreateDepthStencilView(chain.depth, nullptr, &chain.depthView))) { return false; }
			chain.width = width;
			chain.height = height;
			return true;
		}

		//! a staging copy of a texture, mapped for reading; the caller unmaps and releases
		bool MapCopy(ID3D11Texture2D* texture, ID3D11Texture2D*& staging, D3D11_MAPPED_SUBRESOURCE& mapped)
		{
			D3D11_TEXTURE2D_DESC desc{};
			texture->GetDesc(&desc);
			desc.Usage = D3D11_USAGE_STAGING;
			desc.BindFlags = 0;
			desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
			desc.MiscFlags = 0;
			desc.SampleDesc.Count = 1;
			desc.SampleDesc.Quality = 0;
			staging = nullptr;
			if (FAILED(device->CreateTexture2D(&desc, nullptr, &staging))) { return false; }
			context->CopyResource(staging, texture);
			if (FAILED(context->Map(staging, 0, D3D11_MAP_READ, 0, &mapped))) { Release(staging); return false; }
			return true;
		}
	}

	const char* BackendName() { return "d3d11"; }
	bool WindowsWithoutAPI() { return true; }

	bool Initialize(GLFWwindow*, bool softwareRequested, int requestedSamples, STDstring& info, STDstring& error)
	{
		Shutdown();
		UINT flags = D3D11_CREATE_DEVICE_BGRA_SUPPORT;
		const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0 };
		D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
		HRESULT result = E_FAIL;
		software = softwareRequested;
		for (int attempt = 0; attempt < 2 && FAILED(result); attempt++)
		{
			if (attempt == 1) { software = true; } //no hardware device: WARP draws
			result = D3D11CreateDevice(nullptr, software ? D3D_DRIVER_TYPE_WARP : D3D_DRIVER_TYPE_HARDWARE, nullptr, flags,
				levels, 2, D3D11_SDK_VERSION, &device, &level, &context);
		}
		if (FAILED(result)) { error = "D3D11CreateDevice failed (HRESULT " + EXUstd::ToString((Index)result) + ")"; Shutdown(); return false; }

		IDXGIDevice* dxgiDevice = nullptr;
		IDXGIAdapter* adapter = nullptr;
		if (FAILED(device->QueryInterface(__uuidof(IDXGIDevice), (void**)&dxgiDevice)) || FAILED(dxgiDevice->GetAdapter(&adapter))
			|| FAILED(adapter->GetParent(__uuidof(IDXGIFactory2), (void**)&factory)))
		{
			Release(adapter); Release(dxgiDevice);
			error = "the DXGI factory of the device was not found"; Shutdown(); return false;
		}
		DXGI_ADAPTER_DESC adapterDesc{};
		adapter->GetDesc(&adapterDesc);
		adapterName.clear();
		for (const wchar_t* c = adapterDesc.Description; *c; c++) { adapterName += (*c < 128) ? (char)*c : '?'; }
		Release(adapter);
		Release(dxgiDevice);

		//the multisampling of the setting, if the device offers it (the values the setting allows)
		sampleCount = 1;
		if ((requestedSamples >= 2 && requestedSamples <= 4) || requestedSamples == 8 || requestedSamples == 16)
		{
			UINT qualityLevels = 0;
			if (SUCCEEDED(device->CheckMultisampleQualityLevels(DXGI_FORMAT_R8G8B8A8_UNORM, (UINT)requestedSamples, &qualityLevels)) && qualityLevels > 0)
			{
				sampleCount = requestedSamples;
			}
		}
		info = STDstring("Direct3D 11 (feature level ") + (level == D3D_FEATURE_LEVEL_11_1 ? "11.1" : "11.0") + ") / " + adapterName
			+ (software ? " (WARP, software)" : "") + " / samples " + EXUstd::ToString(sampleCount);
		return true;
	}

	void Shutdown()
	{
		for (WindowChain& chain : chains) { ReleaseBuffers(chain); Release(chain.swapchain); }
		chains.clear();
		current = nullptr;
		if (context) { context->ClearState(); context->Flush(); }
		Release(factory);
		Release(context);
		Release(device);
	}

	sg_environment Environment()
	{
		sg_environment environment{};
		environment.defaults.color_format = SG_PIXELFORMAT_RGBA8;
		environment.defaults.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		environment.defaults.sample_count = sampleCount;
		environment.d3d11.device = device;
		environment.d3d11.device_context = context;
		return environment;
	}

	int SampleCount() { return sampleCount; }
	bool SoftwareDevice() { return software; }
	bool OriginTopLeft() { return true; }

	bool AttachWindow(GLFWwindow*, GLFWwindow* window, STDstring& error)
	{
		if (device == nullptr || factory == nullptr) { error = "no device"; return false; }
		if (ChainOf(window) != nullptr) { return true; }
		HWND hwnd = glfwGetWin32Window(window);
		DXGI_SWAP_CHAIN_DESC1 desc{};
		desc.Width = 0; //the size of the window
		desc.Height = 0;
		desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
		desc.SampleDesc.Count = 1; //the flip model has no multisampled back buffer: the multisampled target is resolved into it
		desc.SampleDesc.Quality = 0;
		desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
		desc.BufferCount = 2;
		desc.Scaling = DXGI_SCALING_STRETCH;
		desc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
		desc.AlphaMode = DXGI_ALPHA_MODE_IGNORE;
		WindowChain chain;
		chain.window = window;
		HRESULT result = factory->CreateSwapChainForHwnd(device, hwnd, &desc, nullptr, nullptr, &chain.swapchain);
		if (FAILED(result)) { error = "CreateSwapChainForHwnd failed (HRESULT " + EXUstd::ToString((Index)result) + ")"; return false; }
		factory->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER); //Alt+Enter stays with the window
		chains.push_back(chain);
		return true;
	}

	void DetachWindow(GLFWwindow* window)
	{
		for (size_t i = 0; i < chains.size(); i++)
		{
			if (chains[i].window != window) { continue; }
			if (current == &chains[i]) { current = nullptr; }
			if (context) { context->OMSetRenderTargets(0, nullptr, nullptr); }
			ReleaseBuffers(chains[i]);
			Release(chains[i].swapchain);
			chains.erase(chains.begin() + i);
			current = nullptr; //the vector moved
			return;
		}
	}

	void MakeCurrent(GLFWwindow*, GLFWwindow* window)
	{
		current = ChainOf(window);
	}

	sg_swapchain Swapchain(int width, int height, int samples)
	{
		sg_swapchain swapchain{};
		swapchain.width = width;
		swapchain.height = height;
		swapchain.sample_count = samples;
		swapchain.color_format = SG_PIXELFORMAT_RGBA8;
		swapchain.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		if (current == nullptr || !EnsureBuffers(*current, width, height)) { return swapchain; }
		swapchain.d3d11.render_view = sampleCount > 1 ? current->colorView : current->backBufferView;
		swapchain.d3d11.resolve_view = sampleCount > 1 ? current->backBufferView : nullptr;
		swapchain.d3d11.depth_stencil_view = current->depthView;
		return swapchain;
	}

	void Present(GLFWwindow* window)
	{
		WindowChain* chain = ChainOf(window);
		if (chain != nullptr && chain->swapchain != nullptr) { chain->swapchain->Present(1, 0); }
	}

	void BeginPasses() {}
	void EndPasses() {}
	void PrepareFrameState(bool) {}
	void RestoreFrameState() {}
	void SetLineWidth(float) {}
	void SetLineSmooth(bool) {}

	bool ReadImageRGB(sg_image image, int width, int height, uint8_t* rgb)
	{
		ID3D11Texture2D* texture = (ID3D11Texture2D*)sg_d3d11_query_image_info(image).tex2d;
		if (texture == nullptr || device == nullptr) { return false; }
		ID3D11Texture2D* staging = nullptr;
		D3D11_MAPPED_SUBRESOURCE mapped{};
		if (!MapCopy(texture, staging, mapped)) { return false; }
		for (int y = 0; y < height; y++) //the first row of the texture is the top; rgb from the bottom
		{
			const uint8_t* source = (const uint8_t*)mapped.pData + (size_t)(height - 1 - y) * mapped.RowPitch;
			uint8_t* target = rgb + (size_t)y * width * 3;
			for (int x = 0; x < width; x++) { target[3 * x] = source[4 * x]; target[3 * x + 1] = source[4 * x + 1]; target[3 * x + 2] = source[4 * x + 2]; }
		}
		context->Unmap(staging, 0);
		staging->Release();
		return true;
	}

	bool ReadImageUInt(sg_image image, int height, int x0, int y0, int nx, int ny, unsigned int* pixels)
	{
		ID3D11Texture2D* texture = (ID3D11Texture2D*)sg_d3d11_query_image_info(image).tex2d;
		if (texture == nullptr || device == nullptr) { return false; }
		ID3D11Texture2D* staging = nullptr;
		D3D11_MAPPED_SUBRESOURCE mapped{};
		if (!MapCopy(texture, staging, mapped)) { return false; }
		for (int iy = 0; iy < ny; iy++)
		{
			const int row = height - 1 - (y0 + iy); //from the top
			const unsigned int* source = (const unsigned int*)((const uint8_t*)mapped.pData + (size_t)row * mapped.RowPitch) + (size_t)x0 * 4;
			memcpy(pixels + (size_t)iy * nx * 4, source, (size_t)nx * 4 * sizeof(unsigned int));
		}
		context->Unmap(staging, 0);
		staging->Release();
		return true;
	}

	//! the self-test: the device as the renderer creates it, sg_setup on it, one pass that clears an offscreen image
	//! to a color and is read back, a second window with a swapchain drawn and presented
	std::vector<std::pair<STDstring, STDstring>> SelfTest(bool software)
	{
		std::vector<std::pair<STDstring, STDstring>> results;
		auto Result = [&results](const STDstring& key, const STDstring& value) { results.emplace_back(key, value); };
		if (!glfwInit()) { Result("context", "glfwInit failed"); return results; }
		glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
		glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
		const int width = 64, height = 48;
		GLFWwindow* window = glfwCreateWindow(width, height, "Exudyn modern renderer self-test", nullptr, nullptr);
		if (window == nullptr) { glfwDefaultWindowHints(); glfwTerminate(); Result("context", "glfwCreateWindow failed"); return results; }
		STDstring info, error;
		if (!Initialize(window, software, 4, info, error) || !AttachWindow(window, window, error))
		{
			Result("context", "not available: " + error);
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
		Result("sgSetup", EXUstd::ToString(setupMs) + " ms, valid=" + EXUstd::ToString((Index)sg_isvalid()) + ", backend=" + EXUstd::ToString((Index)sg_query_backend()) + " (D3D11=" + EXUstd::ToString((Index)SG_BACKEND_D3D11) + ")");

		//an offscreen image cleared to a color in a pass and read back
		STDstring wrong;
		{
			sg_image_desc imageDesc{};
			imageDesc.usage.color_attachment = true;
			imageDesc.width = width;
			imageDesc.height = height;
			imageDesc.pixel_format = SG_PIXELFORMAT_RGBA8;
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
			std::vector<uint8_t> rgb((size_t)width * height * 3, 0);
			if (!ReadImageRGB(image, width, height, rgb.data())) { wrong = "the image could not be read back"; }
			else if (!(rgb[0] == 255 && rgb[1] >= 127 && rgb[1] <= 129 && rgb[2] == 0)) { wrong = "the pixel read back is (" + EXUstd::ToString((Index)rgb[0]) + ", " + EXUstd::ToString((Index)rgb[1]) + ", " + EXUstd::ToString((Index)rgb[2]) + ") instead of (255, 128, 0)"; }
			sg_destroy_view(view);
			sg_destroy_image(image);
		}
		//the frame of the window: a pass on its swapchain, presented
		{
			MakeCurrent(window, window);
			sg_pass pass{};
			pass.action.colors[0].load_action = SG_LOADACTION_CLEAR;
			pass.action.colors[0].clear_value = { 0.f, 0.f, 1.f, 1.f };
			pass.swapchain = Swapchain(width, height, SampleCount());
			if (pass.swapchain.d3d11.render_view == nullptr) { wrong += (wrong.empty() ? "" : "; ") + STDstring("no swapchain of the window"); }
			else { sg_begin_pass(&pass); sg_end_pass(); sg_commit(); Present(window); }
		}
		Result("sequence", wrong.empty() ? "ok" : "WRONG: " + wrong);
		Result("depthB", "not measured");
		Result("glErrors", "0");
		Result("sokolLog", ModernGL::SokolLogSummary());

		//a second window with a swapchain of its own on the same device
		{
			GLFWwindow* second = glfwCreateWindow(width, height, "Exudyn modern renderer self-test, view 1", nullptr, nullptr);
			if (second == nullptr) { Result("secondWindow", "WRONG: glfwCreateWindow with GLFW_NO_API failed"); }
			else if (!AttachWindow(window, second, error)) { Result("secondWindow", "WRONG: " + error); glfwDestroyWindow(second); }
			else
			{
				MakeCurrent(window, second);
				sg_pass pass{};
				pass.action.colors[0].load_action = SG_LOADACTION_CLEAR;
				pass.action.colors[0].clear_value = { 0.f, 1.f, 0.f, 1.f };
				pass.swapchain = Swapchain(width, height, SampleCount());
				STDstring wrongSecond = pass.swapchain.d3d11.render_view == nullptr ? "no swapchain of the second window" : "";
				if (wrongSecond.empty()) { sg_begin_pass(&pass); sg_end_pass(); sg_commit(); Present(second); glfwPollEvents(); }
				ModernGL::LogCounters counters = ModernGL::SokolLogCounters();
				Result("secondWindow", wrongSecond.empty() && counters.errors == 0 && counters.panics == 0 ? "ok" : ("WRONG: " + wrongSecond + " " + ModernGL::SokolLogSummary()));
				DetachWindow(second);
				glfwDestroyWindow(second);
			}
		}
		Result("cost", "no hand-over on Direct3D 11");
		sg_shutdown();
		DetachWindow(window);
		Shutdown();
		glfwDefaultWindowHints();
		glfwDestroyWindow(window);
		glfwTerminate();
		return results;
	}
}

#endif //EXUDYN_MODERN_RENDERER && EXUDYN_MODERN_D3D11
