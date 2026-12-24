#pragma once
// ===========================================================================
//  bspline.h —— 双三次均匀 B 样条自由曲面（展厅中央展台）
//  负责人：① 顾光辉
//
//  【模块说明】
//  输入：(nu×nv) 控制点网格 cp[i*nv+j]、两个方向的采样密度 samplesU/V
//  输出：世界空间三角网格（含解析法线与 UV）+ 侧裙，成为实体展台
//  关键函数（删除后应能独立重写）：
//    bsplineBasis() —— 均匀三次 B 样条 4 个基函数 B0..B3 及其导数
//    eval()         —— 张量积求值 S(u,v) = ΣΣ B_a(tu)·B_b(tv)·P_{i+a,j+b}
//    normal01()     —— 解析法线 (dS/du)×(dS/dv)，比差分更平滑；y<0 时翻转
//    buildMesh()    —— 网格采样 + 双三角形化（顶点带 UV 与顶点色）
//    buildSkirt()   —— 沿边界落地的侧裙，外法线由"背离中心"判定
//  任务书要求"自由曲面由课程算法自动生成、不可下载"：
//  这里用 (nu x nv) 控制网格 + 均匀三次 B 样条基函数求值，
//  采样密度 samplesU/samplesV 可调（命令行 --platform N 或运行时按键）。
//  曲面法线由解析偏导 du x dv 求得，而不是差分，保证光照平滑。
// ===========================================================================
#include "CGPipeline.h"

#include <cmath>
#include <vector>

// 均匀三次 B 样条四个基函数
inline void bsplineBasis(float t, float b[4], float db[4])
{
    const float t2 = t * t, t3 = t2 * t;
    b[0] = (1.0f - 3.0f * t + 3.0f * t2 - t3) / 6.0f;
    b[1] = (4.0f - 6.0f * t2 + 3.0f * t3) / 6.0f;
    b[2] = (1.0f + 3.0f * t + 3.0f * t2 - 3.0f * t3) / 6.0f;
    b[3] = t3 / 6.0f;

    db[0] = (-3.0f + 6.0f * t - 3.0f * t2) / 6.0f;
    db[1] = (-12.0f * t + 9.0f * t2) / 6.0f;
    db[2] = (3.0f + 6.0f * t - 9.0f * t2) / 6.0f;
    db[3] = (3.0f * t2) / 6.0f;
}

struct BSplineSurface {
    int nu = 7, nv = 7;              // 控制点个数（两个方向）
    std::vector<Vec3> cp;            // 控制点，cp[i*nv + j]

    // u01/v01 ∈ [0,1] 映射到样条参数域 [0, nu-3] x [0, nv-3]
    Vec3 eval01(float u01, float v01) const
    {
        return eval(u01 * (float)(nu - 3), v01 * (float)(nv - 3));
    }

    Vec3 eval(float u, float v) const
    {
        u = clampi(u, 0.0f, (float)(nu - 3) - 1e-4f);
        v = clampi(v, 0.0f, (float)(nv - 3) - 1e-4f);
        const int i0 = (int)std::floor(u), j0 = (int)std::floor(v);
        const float tu = u - (float)i0, tv = v - (float)j0;
        float bu[4], db[4], bv[4], dbv[4];
        bsplineBasis(tu, bu, db);
        bsplineBasis(tv, bv, dbv);
        Vec3 p(0, 0, 0);
        for (int a = 0; a < 4; ++a)
            for (int b = 0; b < 4; ++b) {
                const int i = std::min(i0 + a, nu - 1);
                const int j = std::min(j0 + b, nv - 1);
                p = p + cp[(size_t)i * nv + j] * (bu[a] * bv[b]);
            }
        return p;
    }

    // 解析法线：dS/du x dS/dv
    Vec3 normal01(float u01, float v01) const
    {
        const float u = clampi(u01 * (float)(nu - 3), 0.0f, (float)(nu - 3) - 1e-4f);
        const float v = clampi(v01 * (float)(nv - 3), 0.0f, (float)(nv - 3) - 1e-4f);
        const int i0 = (int)std::floor(u), j0 = (int)std::floor(v);
        const float tu = u - (float)i0, tv = v - (float)j0;
        float bu[4], dbu[4], bv[4], dbv[4];
        bsplineBasis(tu, bu, dbu);
        bsplineBasis(tv, bv, dbv);

        Vec3 du(0, 0, 0), dv(0, 0, 0);
        for (int a = 0; a < 4; ++a)
            for (int b = 0; b < 4; ++b) {
                const int i = std::min(i0 + a, nu - 1);
                const int j = std::min(j0 + b, nv - 1);
                const Vec3& P = cp[(size_t)i * nv + j];
                du = du + P * (dbu[a] * bv[b]);
                dv = dv + P * (bu[a] * dbv[b]);
            }
        Vec3 n = du.cross(dv);
        if (n.y < 0.0f) n = -n;                    // 统一朝上
        return n.normalize();
    }

    // 采样生成三角网格（世界空间，含顶点色）
    void buildMesh(int samplesU, int samplesV, const Vec3& color,
                   std::vector<Vertex>& out) const
    {
        if (samplesU < 2) samplesU = 2;
        if (samplesV < 2) samplesV = 2;

        struct P { Vec3 p, n; };
        std::vector<P> grid((size_t)(samplesU + 1) * (samplesV + 1));
        for (int i = 0; i <= samplesU; ++i)
            for (int j = 0; j <= samplesV; ++j) {
                const float u = (float)i / (float)samplesU;
                const float v = (float)j / (float)samplesV;
                P& q = grid[(size_t)i * (samplesV + 1) + j];
                q.p = eval01(u, v);
                q.n = normal01(u, v);
            }

        auto emit = [&](const P& a, const P& b, const P& c, float ua, float va,
                        float ub, float vb, float uc, float vc) {
            out.push_back(Vertex{ a.p, a.n, Vec2(ua, va), color });
            out.push_back(Vertex{ b.p, b.n, Vec2(ub, vb), color });
            out.push_back(Vertex{ c.p, c.n, Vec2(uc, vc), color });
        };

        for (int i = 0; i < samplesU; ++i)
            for (int j = 0; j < samplesV; ++j) {
                const float u0 = (float)i / samplesU, u1 = (float)(i + 1) / samplesU;
                const float v0 = (float)j / samplesV, v1 = (float)(j + 1) / samplesV;
                const P& a = grid[(size_t)i * (samplesV + 1) + j];
                const P& b = grid[(size_t)(i + 1) * (samplesV + 1) + j];
                const P& c = grid[(size_t)(i + 1) * (samplesV + 1) + j + 1];
                const P& d = grid[(size_t)i * (samplesV + 1) + j + 1];
                // 绕序必须与解析法线 normal01()（dS/du × dS/dv，统一朝上）一致，
                // 否则背面剔除会把整个曲面当作背面全部丢掉，展台变成空壳
                emit(a, c, b, u0, v0, u1, v1, u1, v0);
                emit(a, d, c, u0, v0, u0, v1, u1, v1);
            }
    }

    // 侧裙：把曲面边界落地面，使展台成为实体（否则曲面看起来是一张悬空的薄片）
    void buildSkirt(int samplesU, int samplesV, const Vec3& color,
                    std::vector<Vertex>& out) const
    {
        std::vector<Vec3> boundary;
        for (int i = 0; i <= samplesU; ++i) boundary.push_back(eval01((float)i / samplesU, 0.0f));
        for (int j = 1; j <= samplesV; ++j) boundary.push_back(eval01(1.0f, (float)j / samplesV));
        for (int i = samplesU - 1; i >= 0; --i) boundary.push_back(eval01((float)i / samplesU, 1.0f));
        for (int j = samplesV - 1; j >= 1; --j) boundary.push_back(eval01(0.0f, (float)j / samplesV));

        Vec3 center(0, 0, 0);
        for (const Vec3& p : boundary) center = center + p;
        center = center * (1.0f / (float)boundary.size());

        for (size_t i = 0; i < boundary.size(); ++i) {
            const Vec3 a = boundary[i];
            const Vec3 b = boundary[(i + 1) % boundary.size()];
            const Vec3 a0(a.x, 0.0f, a.z), b0(b.x, 0.0f, b.z);
            if ((a - b).length() < 1e-5f) continue;

            // 外法线：水平方向，背离展台中心
            Vec3 n = (b - a).cross(Vec3(0, -1, 0));
            if (n.length() < 1e-6f) continue;
            n = n.normalize();
            const Vec3 mid = (a + b) * 0.5f;
            if (n.dot(Vec3(mid.x - center.x, 0.0f, mid.z - center.z)) < 0.0f) n = -n;

            out.push_back(Vertex{ a,  n, Vec2(0, 1), color });
            out.push_back(Vertex{ b,  n, Vec2(1, 1), color });
            out.push_back(Vertex{ b0, n, Vec2(1, 0), color });
            out.push_back(Vertex{ a,  n, Vec2(0, 1), color });
            out.push_back(Vertex{ b0, n, Vec2(1, 0), color });
            out.push_back(Vertex{ a0, n, Vec2(0, 0), color });
        }
    }

private:
    static float clampi(float v, float lo, float hi)
    {
        return v < lo ? lo : (v > hi ? hi : v);
    }
};

// ---------------------------------------------------------------------------
//  构造展厅中央的"穹顶展台"控制网：中间高、四周落到地面附近
// ---------------------------------------------------------------------------
inline BSplineSurface makePlatformSurface()
{
    BSplineSurface s;
    s.nu = 7; s.nv = 7;
    s.cp.resize((size_t)s.nu * s.nv);
    for (int i = 0; i < s.nu; ++i)
        for (int j = 0; j < s.nv; ++j) {
            const float u = (float)i / (float)(s.nu - 1);
            const float v = (float)j / (float)(s.nv - 1);
            const float x = -2.9f + 5.8f * u;
            const float z = -2.4f + 4.8f * v;
            // 穹顶高度场：中心 1.15，边缘 0.10
            const float r2 = (u - 0.5f) * (u - 0.5f) * 3.6f + (v - 0.5f) * (v - 0.5f) * 3.0f;
            const float y = 0.10f + 1.05f * std::exp(-1.45f * r2);
            s.cp[(size_t)i * s.nv + j] = Vec3(x, y, z);
        }
    return s;
}
