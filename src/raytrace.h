#pragma once
// ===========================================================================
//  raytrace.h —— 同机位 CPU 光线追踪（含一次间接光）
//  负责人：⑥ 周彦廷
//
//  【模块说明】
//  输入：Scene（世界空间三角形 + 材质号）、Camera（与光栅化完全一致的
//        eye/target/fovy/aspect）、RTParams（光源、环境光、间接光开关）
//  输出：整张光追 FrameBuffer（线性 RGB + 色调映射）；tracePixel 可返回
//        单像素颜色与 TraceDebug（镜面点/反射方向/命中物体/t/RGB）
//  关键函数（删除后应能独立重写）：
//    buildNode()       —— BVH 递归构建：求包围盒、按最大质心跨度轴
//                         nth_element 划分、叶子 ≤4 三角形
//    triIntersect()    —— Möller-Trumbore：e1×e2 判平行、重心坐标 u/v
//                         判界内、t 判区间，返回 t/b1/b2
//    hitBox()          —— 光线-AABB slab 法，三分量求交区间取并
//    intersect()/occluded() —— 遍历 BVH（手工栈），最近命中 / 任意遮挡
//    primaryRay()      —— 与光栅化同机位的像素射线（NDC→相机空间）
//    traceRay()        —— 直接光（环境光+漫反射+Blinn-Phong+阴影射线）
//                         + 一次镜面反射间接光（递归 1 层、按 reflectivity
//                         混合），支持开关间接光做"一次间接光"对照
//  要求：与光栅化使用同一场景状态、同一相机位置、同一投影参数。
//  实现：BVH 加速 + Möller-Trumbore 求交 + 点光源直接光（带阴影射线）
//        + 一次镜面反射间接光（可开关，用于"一次间接光"对照）。
//  全部为 C++ 标准库实现，无第三方库。
// ===========================================================================
#include "CGPipeline.h"
#include "scene.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

struct Ray {
    Vec3 o, d;
};

struct RTTri {
    Vec3 p0, p1, p2;
    Vec3 n0, n1, n2;
    Vec2 uv0, uv1, uv2;
    int  mat = 0;
    Vec3 bmin, bmax;
    Vec3 cen;
};

struct BVHNode {
    Vec3 bmin, bmax;
    int left = -1, right = -1;   // 内部节点：子节点下标
    int start = 0, count = 0;    // 叶子：三角形区间
    bool isLeaf() const { return left < 0; }
};

struct HitInfo {
    float t = 1e30f;
    int   tri = -1;
    float b1 = 0.0f, b2 = 0.0f;
};

// 诊断信息（实验三记录用）
struct TraceDebug {
    bool  valid = false;
    Vec3  mirrorPoint;      // 镜面上的点
    Vec3  mirrorNormal;     // 镜面命中点处、朝向入射射线的法线
    Vec3  reflectDir;       // 反射射线方向
    int   hitMat = -1;      // 反射命中的物体（材质号）
    float hitT = 0.0f;      // 反射命中距离
    Vec3  linearRGB;        // 最终线性 RGB
};

class RTScene {
public:
    std::vector<RTTri> tris;
    std::vector<int> order;
    std::vector<BVHNode> nodes;

    void build(const Scene& sc)
    {
        tris.clear();
        tris.reserve(sc.triMat.size());
        for (size_t i = 0; i < sc.triMat.size(); ++i) {
            RTTri t;
            const Vertex& a = sc.tris[i * 3 + 0];
            const Vertex& b = sc.tris[i * 3 + 1];
            const Vertex& c = sc.tris[i * 3 + 2];
            t.p0 = a.position; t.p1 = b.position; t.p2 = c.position;
            t.n0 = a.normal;   t.n1 = b.normal;   t.n2 = c.normal;
            t.uv0 = a.uv;      t.uv1 = b.uv;      t.uv2 = c.uv;
            t.mat = sc.triMat[i];
            t.bmin = Vec3(std::min(t.p0.x, std::min(t.p1.x, t.p2.x)),
                          std::min(t.p0.y, std::min(t.p1.y, t.p2.y)),
                          std::min(t.p0.z, std::min(t.p1.z, t.p2.z)));
            t.bmax = Vec3(std::max(t.p0.x, std::max(t.p1.x, t.p2.x)),
                          std::max(t.p0.y, std::max(t.p1.y, t.p2.y)),
                          std::max(t.p0.z, std::max(t.p1.z, t.p2.z)));
            t.cen = (t.p0 + t.p1 + t.p2) * (1.0f / 3.0f);
            tris.push_back(t);
        }
        order.resize(tris.size());
        for (size_t i = 0; i < order.size(); ++i) order[i] = (int)i;
        nodes.clear();
        nodes.reserve(tris.size() * 2 / 3 + 8);
        if (!tris.empty()) buildNode(0, (int)tris.size());
        printf("[RT] BVH 建立完成: triangles=%d nodes=%d\n", (int)tris.size(), (int)nodes.size());
    }

    // 最近命中（Möller-Trumbore，双面求交）
    bool intersect(const Ray& r, float tmin, float tmax, HitInfo& hit) const
    {
        bool any = false;
        float best = tmax;
        int stack[96];
        int sp = 0;
        if (nodes.empty()) return false;
        stack[sp++] = 0;
        while (sp > 0) {
            const BVHNode& n = nodes[stack[--sp]];
            if (!hitBox(n, r, best)) continue;
            if (n.isLeaf()) {
                for (int i = n.start; i < n.start + n.count; ++i) {
                    const int ti = order[i];
                    float t, b1, b2;
                    if (triIntersect(tris[ti], r, tmin, best, t, b1, b2)) {
                        best = t; hit.t = t; hit.tri = ti; hit.b1 = b1; hit.b2 = b2;
                        any = true;
                    }
                }
            }
            else {
                if (sp + 2 <= 96) { stack[sp++] = n.left; stack[sp++] = n.right; }
            }
        }
        return any;
    }

    // 阴影射线：是否有任意遮挡
    bool occluded(const Ray& r, float tmin, float tmax) const
    {
        if (nodes.empty()) return false;
        int stack[96];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const BVHNode& n = nodes[stack[--sp]];
            if (!hitBox(n, r, tmax)) continue;
            if (n.isLeaf()) {
                for (int i = n.start; i < n.start + n.count; ++i) {
                    float t, b1, b2;
                    if (triIntersect(tris[order[i]], r, tmin, tmax, t, b1, b2)) return true;
                }
            }
            else if (sp + 2 <= 96) { stack[sp++] = n.left; stack[sp++] = n.right; }
        }
        return false;
    }

private:
    static bool triIntersect(const RTTri& tri, const Ray& r, float tmin, float tmax,
                             float& tOut, float& b1Out, float& b2Out)
    {
        const Vec3 e1 = tri.p1 - tri.p0;
        const Vec3 e2 = tri.p2 - tri.p0;
        const Vec3 pv = r.d.cross(e2);
        const float det = e1.dot(pv);
        if (std::fabs(det) < 1e-9f) return false;
        const float invDet = 1.0f / det;
        const Vec3 tv = r.o - tri.p0;
        const float u = tv.dot(pv) * invDet;
        if (u < -1e-5f || u > 1.0f + 1e-5f) return false;
        const Vec3 qv = tv.cross(e1);
        const float v = r.d.dot(qv) * invDet;
        if (v < -1e-5f || u + v > 1.0f + 1e-5f) return false;
        const float t = e2.dot(qv) * invDet;
        if (t < tmin || t > tmax) return false;
        tOut = t; b1Out = u; b2Out = v;
        return true;
    }

    // 光线-AABB（slab 法）
    static bool hitBox(const BVHNode& n, const Ray& r, float tmax)
    {
        float t0 = 1e-4f, t1 = tmax;
        for (int a = 0; a < 3; ++a) {
            const float o = (a == 0) ? r.o.x : (a == 1 ? r.o.y : r.o.z);
            const float d = (a == 0) ? r.d.x : (a == 1 ? r.d.y : r.d.z);
            const float lo = (a == 0) ? n.bmin.x : (a == 1 ? n.bmin.y : n.bmin.z);
            const float hi = (a == 0) ? n.bmax.x : (a == 1 ? n.bmax.y : n.bmax.z);
            if (std::fabs(d) < 1e-9f) {
                if (o < lo || o > hi) return false;
                continue;
            }
            float ta = (lo - o) / d, tb = (hi - o) / d;
            if (ta > tb) std::swap(ta, tb);
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            if (t0 > t1) return false;
        }
        return true;
    }

    int buildNode(int start, int count)
    {
        BVHNode node;
        node.bmin = Vec3(1e30f, 1e30f, 1e30f);
        node.bmax = Vec3(-1e30f, -1e30f, -1e30f);
        Vec3 cmin = node.bmin, cmax = node.bmax;
        for (int i = start; i < start + count; ++i) {
            const RTTri& t = tris[order[i]];
            node.bmin = Vec3(std::min(node.bmin.x, t.bmin.x), std::min(node.bmin.y, t.bmin.y), std::min(node.bmin.z, t.bmin.z));
            node.bmax = Vec3(std::max(node.bmax.x, t.bmax.x), std::max(node.bmax.y, t.bmax.y), std::max(node.bmax.z, t.bmax.z));
            cmin = Vec3(std::min(cmin.x, t.cen.x), std::min(cmin.y, t.cen.y), std::min(cmin.z, t.cen.z));
            cmax = Vec3(std::max(cmax.x, t.cen.x), std::max(cmax.y, t.cen.y), std::max(cmax.z, t.cen.z));
        }
        const int self = (int)nodes.size();
        nodes.push_back(node);

        if (count <= 4) {
            nodes[self].start = start;
            nodes[self].count = count;
            return self;
        }
        // 最大质心跨度轴
        const Vec3 ext = cmax - cmin;
        int axis = 0;
        if (ext.y > ext.x) axis = 1;
        if (ext.z > (axis == 0 ? ext.x : ext.y)) axis = 2;
        const int mid = start + count / 2;
        std::nth_element(order.begin() + start, order.begin() + mid, order.begin() + start + count,
            [&](int a, int b) {
                const Vec3& ca = tris[a].cen;
                const Vec3& cb = tris[b].cen;
                const float va = (axis == 0) ? ca.x : (axis == 1 ? ca.y : ca.z);
                const float vb = (axis == 0) ? cb.x : (axis == 1 ? cb.y : cb.z);
                return va < vb;
            });
        const int l = buildNode(start, mid - start);
        const int rr = buildNode(mid, start + count - mid);
        nodes[self].left = l;
        nodes[self].right = rr;
        nodes[self].start = start;
        nodes[self].count = count;
        return self;
    }
};

// ---------------------------------------------------------------------------
//  光追参数
// ---------------------------------------------------------------------------
struct RTParams {
    Vec3  lightPos{ hall::LIGHT_POS };
    Vec3  lightColor{ 1.0f, 0.96f, 0.90f };
    float lightIntensity = 3.4f;
    Vec3  ambient{ 0.24f, 0.25f, 0.29f };
    bool  enableDirect = true;
    bool  enableIndirect = true;   // 一次间接光（镜面反射）
    int   maxDepth = 1;            // 间接光的递归层数：1 = 只做一次
};

// 与光栅化完全一致的相机射线（同一 eye/target/fovy/aspect）
inline Ray primaryRay(const Camera& cam, int w, int h, int px, int py)
{
    const Vec3 f = (cam.target - cam.eye).normalize();
    const Vec3 s = f.cross(cam.up).normalize();
    const Vec3 u = s.cross(f);
    const float aspect = (float)w / (float)h;
    const float tanHalf = std::tan(cam.fovy * 0.5f * CG_PI / 180.0f);
    const float ndcX = ((float)px + 0.5f) / (float)w * 2.0f - 1.0f;
    const float ndcY = 1.0f - ((float)py + 0.5f) / (float)h * 2.0f;
    Ray r;
    r.o = cam.eye;
    r.d = (s * (ndcX * aspect * tanHalf) + u * (ndcY * tanHalf) + f).normalize();
    return r;
}

// 背景（无遮挡时）：深灰渐变
inline Vec3 rtBackground(const Ray& r)
{
    const float k = 0.5f + 0.5f * std::max(-1.0f, std::min(1.0f, r.d.y));
    return Vec3(0.045f, 0.05f, 0.062f) + Vec3(0.05f, 0.055f, 0.07f) * k;
}

// 追踪一条射线并返回线性 RGB
inline Vec3 traceRay(const RTScene& rt, const Scene& sc, const RTParams& p,
                     const Ray& ray, int depth, TraceDebug* dbg)
{
    HitInfo hit;
    if (!rt.intersect(ray, 1e-4f, 1e30f, hit))
        return rtBackground(ray);

    const RTTri& tri = rt.tris[hit.tri];
    const Material& mat = sc.mats[tri.mat];

    // 插值几何量
    const float w0 = 1.0f - hit.b1 - hit.b2;
    Vec3 P = tri.p0 * w0 + tri.p1 * hit.b1 + tri.p2 * hit.b2;
    Vec3 N = (tri.n0 * w0 + tri.n1 * hit.b1 + tri.n2 * hit.b2).normalize();
    const Vec2 uv = tri.uv0 * w0 + tri.uv1 * hit.b1 + tri.uv2 * hit.b2;
    if (N.dot(ray.d) > 0.0f) N = -N;            // 双面：法线朝向射线

    Vec3 albedo = mat.albedo;
    if (mat.texture >= 0 && mat.texture < (int)sc.textures.size())
        albedo = sc.textures[mat.texture].sample(uv) * mat.albedo;

    // ---- 直接光照 ----
    Vec3 color(0, 0, 0);
    if (p.enableDirect) {
        color = p.ambient * albedo;
        const Vec3 Lv = p.lightPos - P;
        const float dist = Lv.length();
        if (dist > 1e-5f) {
            const Vec3 L = Lv * (1.0f / dist);
            const float ndl = std::max(0.0f, N.dot(L));
            const float atten = p.lightIntensity / (1.0f + 0.04f * dist * dist);

            // 阴影射线
            bool vis = true;
            if (ndl > 0.0f) {
                Ray sr;
                sr.o = P + N * 0.02f;
                sr.d = L;
                vis = !rt.occluded(sr, 0.02f, dist - 0.05f);
            }
            const Vec3 V = -ray.d;
            const Vec3 H = (L + V).normalize();
            const float spec = std::pow(std::max(0.0f, N.dot(H)), std::max(1.0f, mat.shininess));
            const Vec3 local = albedo * ndl + p.lightColor * (0.35f * spec);
            color = color + local * p.lightColor * (atten * (vis ? 1.0f : 0.0f));
        }
    }
    else {
        color = albedo * 0.65f;     // 关闭直接光时只看间接光贡献
    }

    // ---- 一次间接光：镜面反射 ----
    if (p.enableIndirect && depth > 0 && mat.reflectivity > 0.001f) {
        const float k = std::min(1.0f, mat.reflectivity);
        Vec3 rd = ray.d - N * (2.0f * ray.d.dot(N));
        Ray r2;
        r2.o = P + N * 0.02f;
        r2.d = rd.normalize();

        TraceDebug local;
        const Vec3 refl = traceRay(rt, sc, p, r2, depth - 1, dbg ? &local : nullptr);
        color = color * (1.0f - k) + refl * k;

        if (dbg) {
            HitInfo h2;
            const bool any = rt.intersect(r2, 1e-4f, 1e30f, h2);
            dbg->valid = true;
            dbg->mirrorPoint = P;
            dbg->mirrorNormal = N;
            dbg->reflectDir = r2.d;
            dbg->hitMat = any ? rt.tris[h2.tri].mat : -1;
            dbg->hitT = any ? h2.t : -1.0f;
            dbg->linearRGB = color;
        }
    }
    return color;
}

// 渲染整张光追图（与光栅化同机位）
inline FrameBuffer raytraceImage(const Scene& sc, const RTScene& rt, const Camera& cam,
                                 int w, int h, const RTParams& p,
                                 int dbgPx = -1, int dbgPy = -1, TraceDebug* dbgOut = nullptr)
{
    FrameBuffer fb(w, h);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const Ray r = primaryRay(cam, w, h, x, y);
            const bool isDbg = (x == dbgPx && y == dbgPy);
            Vec3 c = traceRay(rt, sc, p, r, p.maxDepth, isDbg ? dbgOut : nullptr);
            // 轻微色调映射，避免高光过曝
            c = Vec3(1.0f - std::exp(-c.x * 1.05f),
                     1.0f - std::exp(-c.y * 1.05f),
                     1.0f - std::exp(-c.z * 1.05f));
            fb.color[(size_t)y * w + x] = c;
        }
    return fb;
}

// 对单像素做一次完整追踪（实验三/二中用于取"该像素的线性 RGB"）
inline Vec3 tracePixel(const Scene& sc, const RTScene& rt, const Camera& cam,
                       int w, int h, int px, int py, const RTParams& p, TraceDebug* dbg)
{
    const Ray r = primaryRay(cam, w, h, px, py);
    return traceRay(rt, sc, p, r, p.maxDepth, dbg);
}
