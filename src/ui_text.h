#pragma once
// ===========================================================================
//  ui_text.h —— 二维文字叠加与字符串格式化（Win32 GDI）
//  负责人：⑤ 陈昕烨
//  输入：帧缓冲 + 待叠加的 UTF-8 字符串列表（内容、位置、字号、颜色）
//  输出：把文字像素按 alpha 混合进帧缓冲（原位修改）
//  关键：sfmt() 的 vsnprintf 封装；overlayText() 的流程
//        帧缓冲→DIBSection→GDI TextOutW（描边+正文）→读回按 alpha 混合。
//  说明：任务书允许 OpenGL/GDI 只承担"窗口、交互、二维投影与像素输出"，
//        这里把文字画到帧缓冲上属于二维叠加，不参与任何三维计算。
// ===========================================================================
#include "CGPipeline.h"

#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

inline std::string sfmt(const char* f, ...)
{
    char buf[2048];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return std::string(buf);
}

#ifdef _WIN32
inline void overlayText(FrameBuffer& fb, const std::vector<std::string>& lines,
                        int x, int y, int lineH, int ptSize = 17,
                        unsigned char r = 236, unsigned char g = 242,
                        unsigned char b = 248, float alpha = 0.92f)
{
    if (lines.empty() || fb.width <= 0) return;
    BITMAPINFO bi;
    ZeroMemory(&bi, sizeof(bi));
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = fb.width;
    bi.bmiHeader.biHeight = -fb.height;          // top-down
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    bi.bmiHeader.biCompression = BI_RGB;

    void* bits = nullptr;
    HDC dc = CreateCompatibleDC(nullptr);
    HBITMAP bmp = CreateDIBSection(dc, &bi, DIB_RGB_COLORS, &bits, nullptr, 0);
    if (!bmp || !bits) { DeleteDC(dc); return; }
    SelectObject(dc, bmp);

    unsigned char* p = (unsigned char*)bits;
    for (int i = 0; i < fb.width * fb.height; ++i) {
        const Vec3& c = fb.color[(size_t)i];
        p[i * 4 + 0] = (unsigned char)(std::min(1.0f, std::max(0.0f, c.z)) * 255.0f);
        p[i * 4 + 1] = (unsigned char)(std::min(1.0f, std::max(0.0f, c.y)) * 255.0f);
        p[i * 4 + 2] = (unsigned char)(std::min(1.0f, std::max(0.0f, c.x)) * 255.0f);
        p[i * 4 + 3] = 255;
    }

    HFONT font = CreateFontW(ptSize, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                             DEFAULT_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
                             CLEARTYPE_QUALITY, DEFAULT_PITCH, L"Microsoft YaHei");
    HFONT oldFont = (HFONT)SelectObject(dc, font);
    SetBkMode(dc, TRANSPARENT);

    for (size_t i = 0; i < lines.size(); ++i) {
        const std::string& s = lines[i];
        wchar_t wbuf[512];
        const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), wbuf, 511);
        if (n <= 0) continue;
        wbuf[n] = 0;
        SetTextColor(dc, RGB(8, 10, 14));                       // 描边
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                TextOutW(dc, x + dx, y + (int)i * lineH + dy, wbuf, n);
        SetTextColor(dc, RGB(r, g, b));
        TextOutW(dc, x, y + (int)i * lineH, wbuf, n);
    }

    for (int i = 0; i < fb.width * fb.height; ++i) {
        Vec3 c(p[i * 4 + 2] / 255.0f, p[i * 4 + 1] / 255.0f, p[i * 4 + 0] / 255.0f);
        fb.color[(size_t)i] = fb.color[(size_t)i] * (1.0f - alpha) + c * alpha;
    }

    SelectObject(dc, oldFont);
    DeleteObject(font);
    DeleteObject(bmp);
    DeleteDC(dc);
}
#else
inline void overlayText(FrameBuffer&, const std::vector<std::string>&, int, int, int, int = 17,
                        unsigned char = 236, unsigned char = 242, unsigned char = 248, float = 0.92f) {}
#endif
