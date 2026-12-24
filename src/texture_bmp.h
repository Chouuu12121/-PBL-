#pragma once
// ===========================================================================
//  texture_bmp.h —— 极简 BMP 纹理读取（24/32 位、BI_RGB 不压缩，无第三方库）
//  负责人：③ 陈煜坤
//
//  【模块说明】
//  输入：BMP 文件路径（assets/textures/*.bmp，由 ambientCG 的 CC0 贴图转成 24 位 BMP）
//  输出：Texture2D（RGB 浮点颜色 + 宽高），可直接交给 Texture2D::sample 采样
//  关键函数（删除后应能独立重写）：
//    loadBMP() —— 读 14 字节文件头 + 40 字节信息头拿到数据偏移/宽/高/位深，
//                 按行读 BGR（每行 4 字节对齐），并把 BMP 的“下到上”行序
//                 翻转成纹理的行序，写入 Texture2D::pixels
//  说明：BMP 不压缩、不带通道变换，最适合用来演示“从图片建立纹理”这一步；
//        图片本身来自 https://ambientcg.com（CC0），仅做过缩放与格式转换。
// ===========================================================================
#include "CGPipeline.h"

#include <cstdio>
#include <string>
#include <vector>

namespace bmp
{
// 小端读取（BMP 所有多字节字段都是小端）
inline unsigned int rdU32(const unsigned char* p)
{
    return (unsigned int)p[0] | ((unsigned int)p[1] << 8) |
           ((unsigned int)p[2] << 16) | ((unsigned int)p[3] << 24);
}
inline int rdI32(const unsigned char* p) { return (int)rdU32(p); }
inline int rdU16(const unsigned char* p)
{
    return (int)p[0] | ((int)p[1] << 8);
}

// 把 BMP 读进 Texture2D；失败返回 false（调用方保留原纹理）
inline bool loadBMP(const std::string& path, Texture2D& tex)
{
    FILE* fp = fopen(path.c_str(), "rb");
    if (!fp) return false;

    unsigned char hdr[54];
    if (fread(hdr, 1, 54, fp) != 54 || hdr[0] != 'B' || hdr[1] != 'M') {
        fclose(fp);
        return false;
    }
    const int dataOfs = rdI32(hdr + 10);
    const int w       = rdI32(hdr + 18);
    int       h       = rdI32(hdr + 22);          // 正数=下到上，负数=上到下
    const int bpp     = rdU16(hdr + 28);
    const int comp    = rdI32(hdr + 30);
    if (comp != 0 || (bpp != 24 && bpp != 32) || w <= 0 || h == 0) {
        fclose(fp);
        return false;
    }
    const bool bottomUp = (h > 0);
    if (!bottomUp) h = -h;

    const int bytesPerPx = bpp / 8;
    const int rowBytes   = w * bytesPerPx;
    const int padding    = (4 - (rowBytes % 4)) % 4;   // BMP 每行按 4 字节对齐
    std::vector<unsigned char> row((size_t)rowBytes + (size_t)padding);

    tex.width = w;
    tex.height = h;
    tex.pixels.assign((size_t)w * (size_t)h, Vec3(0.0f, 0.0f, 0.0f));

    if (fseek(fp, dataOfs, SEEK_SET) != 0) {
        fclose(fp);
        return false;
    }
    for (int y = 0; y < h; ++y) {
        if (fread(row.data(), 1, row.size(), fp) != row.size()) break;
        const int dstY = bottomUp ? (h - 1 - y) : y;
        for (int x = 0; x < w; ++x) {
            const unsigned char b = row[(size_t)x * bytesPerPx + 0];
            const unsigned char g = row[(size_t)x * bytesPerPx + 1];
            const unsigned char r = row[(size_t)x * bytesPerPx + 2];
            tex.pixels[(size_t)dstY * w + x] = Vec3((float)r / 255.0f,
                                                    (float)g / 255.0f,
                                                    (float)b / 255.0f);
        }
    }
    fclose(fp);
    return true;
}
} // namespace bmp
