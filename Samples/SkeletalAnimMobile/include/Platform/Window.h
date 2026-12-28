// Platform/Window.h
#pragma once

#include <string>
#include <Platform/NativeWindowHandle.h>

struct WindowDesc
{
    std::string title = "Engine";
    int width = 1280;
    int height = 720;

    bool resizable = true;
    bool highDPI = true;
    bool maximized = false;
};

struct SafeAreaRect
{
    int x = 0;
    int y = 0;
    int width = 0;
    int height = 0;
};

class IWindow
{
public:
    virtual ~IWindow() = default;

    // Logical window size (points; matches ImGui & touch coordinate space).
    virtual int GetWidth() const = 0;
    virtual int GetHeight() const = 0;

    // Physical drawable pixel size (for SwapChain / GPU viewport on 2x/3x Retina displays).
    virtual int GetPixelWidth() const { return GetWidth(); }
    virtual int GetPixelHeight() const { return GetHeight(); }
    virtual float GetDisplayScale() const { return 1.0f; }
    virtual SafeAreaRect GetSafeArea() const { return SafeAreaRect{0, 0, GetWidth(), GetHeight()}; }

    virtual bool ShouldClose() const = 0;
    virtual void SetShouldClose(bool value) = 0;
    virtual void SetTitle(const char* title) = 0;

    virtual NativeWindowHandle GetNativeHandle() const = 0;
};
