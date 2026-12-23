#pragma once
// ===========================================================================
//  png_writer.h —— 极简 PNG 编码器（不依赖任何第三方库 / 无需 zlib）
//  负责人：⑤ 陈昕烨
//  输入：渲染完成的 FrameBuffer（线性 RGB 浮点）
//  输出：8 位真彩色 PNG 文件
//  关键：crc32buf()（查表 CRC32）、chunk()（长度+类型+数据+CRC 的块结构）、
//        savePNG() 的 IHDR/IDAT/IEND 组装；IDAT 用 deflate 的"存储(不压缩)"
//        块封装 zlib 流（2 字节头 + 每块 4 字节长度/取反 + adler32 校验），
//        体积略大但实现极简，任何看图软件都能打开。
//  说明：图片像素数据完全由本工程的 CPU 渲染结果提供。
// ===========================================================================
#include "CGPipeline.h"

#include <cstdio>
#include <cstring>
#include <vector>

namespace pngw
{
inline unsigned int crcTable[256];
inline bool crcReady = false;

inline void makeCrcTable()
{
    for (unsigned int n = 0; n < 256; ++n) {
        unsigned int c = n;
        for (int k = 0; k < 8; ++k)
            c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        crcTable[n] = c;
    }
    crcReady = true;
}

inline unsigned int crc32buf(const unsigned char* buf, size_t len)
{
    if (!crcReady) makeCrcTable();
    unsigned int c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) c = crcTable[(c ^ buf[i]) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

inline void put32(std::vector<unsigned char>& v, unsigned int x)
{
    v.push_back((unsigned char)(x >> 24));
    v.push_back((unsigned char)(x >> 16));
    v.push_back((unsigned char)(x >> 8));
    v.push_back((unsigned char)x);
}

inline void chunk(FILE* fp, const char* type, const std::vector<unsigned char>& data)
{
    std::vector<unsigned char> len;
    put32(len, (unsigned int)data.size());
    fwrite(len.data(), 1, len.size(), fp);
    fwrite(type, 1, 4, fp);
    if (!data.empty()) fwrite(data.data(), 1, data.size(), fp);

    std::vector<unsigned char> crcbuf(4 + data.size());
    memcpy(crcbuf.data(), type, 4);
    if (!data.empty()) memcpy(crcbuf.data() + 4, data.data(), data.size());
    std::vector<unsigned char> crc;
    put32(crc, crc32buf(crcbuf.data(), crcbuf.size()));
    fwrite(crc.data(), 1, 4, fp);
}

// 把帧缓冲写成 PNG（8 位 RGB）
inline bool savePNG(const FrameBuffer& fb, const char* path)
{
    if (fb.width <= 0 || fb.height <= 0) return false;
    FILE* fp = fopen(path, "wb");
    if (!fp) return false;

    static const unsigned char sig[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };
    fwrite(sig, 1, 8, fp);

    // ---- IHDR ----
    {
        std::vector<unsigned char> d;
        put32(d, (unsigned)fb.width);
        put32(d, (unsigned)fb.height);
        d.push_back(8);   // bit depth
        d.push_back(2);   // color type: truecolor RGB
        d.push_back(0);   // compression
        d.push_back(0);   // filter
        d.push_back(0);   // interlace
        chunk(fp, "IHDR", d);
    }

    // ---- 原始扫描线数据（每行前加滤波字节 0）----
    std::vector<unsigned char> raw;
    raw.reserve((size_t)fb.height * ((size_t)fb.width * 3 + 1));
    for (int y = 0; y < fb.height; ++y) {
        raw.push_back(0);
        for (int x = 0; x < fb.width; ++x) {
            const Vec3& c = fb.color[(size_t)y * fb.width + x];
            raw.push_back((unsigned char)(std::min(1.0f, std::max(0.0f, c.x)) * 255.0f));
            raw.push_back((unsigned char)(std::min(1.0f, std::max(0.0f, c.y)) * 255.0f));
            raw.push_back((unsigned char)(std::min(1.0f, std::max(0.0f, c.z)) * 255.0f));
        }
    }

    // ---- zlib 流：2 字节头 + 存储型 deflate 块 + adler32 ----
    std::vector<unsigned char> z;
    z.push_back(0x78);
    z.push_back(0x01);
    size_t pos = 0;
    while (pos < raw.size()) {
        const size_t blockLen = std::min<size_t>(65535, raw.size() - pos);
        const bool last = (pos + blockLen >= raw.size());
        z.push_back(last ? 1 : 0);
        z.push_back((unsigned char)(blockLen & 0xFF));
        z.push_back((unsigned char)(blockLen >> 8));
        z.push_back((unsigned char)(~blockLen & 0xFF));
        z.push_back((unsigned char)((~blockLen >> 8) & 0xFF));
        z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + blockLen);
        pos += blockLen;
    }
    {
        unsigned int a = 1, b = 0;
        for (size_t i = 0; i < raw.size(); ++i) {
            a = (a + raw[i]) % 65521u;
            b = (b + a) % 65521u;
        }
        put32(z, (b << 16) | a);
    }
    chunk(fp, "IDAT", z);
    chunk(fp, "IEND", std::vector<unsigned char>());
    fclose(fp);
    return true;
}
} // namespace pngw
