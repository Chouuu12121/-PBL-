#pragma once
// ===========================================================================
//  nav.h —— 三次贝塞尔漫游路线 + 二维叠加显示
//  负责人：⑤ 陈昕烨
//
//  【模块说明】
//  输入：路线全局参数 s∈[0,1)、半径/高度；帧缓冲 + RenderResult（含
//        view/proj 矩阵）用于把 3D 点投到屏幕；当前相机与场景参数
//  输出：任意 s 处的相机位置（eye，配合 target 组成位姿）；
//        叠加到帧缓冲上的 2D 像素（路线俯视小地图、停留点 A、相机朝向
//        箭头、进度条）——全部是 2D 绘制，符合"系统 API 只做二维输出"
//  关键函数（删除后应能独立重写）：
//    BezierSeg::eval() —— 三次贝塞尔 B(t) = (1-t)³P0 + 3(1-t)²tP1 +
//                         3(1-t)t²P2 + t³P3
//    makeLoopRoute()   —— 用 k = 4/3·tan(π/8)·R 把圆近似成 4 段首尾相切的
//                         三次贝塞尔闭合环线
//    projectPoint()    —— 世界点 clip = P·proj·view，透视除法后映射到像素
//                         （含 y 翻转），w≤0 判在相机后方
//    draw2d::*         —— Bresenham 直线/矩形/十字标记 + 中点画圆/中点椭圆
//                         （只写颜色缓冲，圆用于停留点与相机标记，椭圆用于展台轮廓）
//    drawMinimap()     —— 世界 x,z∈[-10,10] → 小地图像素的线性映射
//  路线：四段三次贝塞尔首尾相切，拼成绕过中央展台的闭合环线
//        （等价于用 4 段三次贝塞尔逼近一个圆，k = 4/3 * tan(pi/8) * R）
//  叠加：以二维线段/矩形在帧缓冲上绘制——路线俯视小地图、停留点 A、
//        相机位置与朝向标记（全部是 2D 绘制，符合"系统 API 只做二维输出"的边界）
// ===========================================================================
#include "CGPipeline.h"
#include "scene.h"

#include <cmath>
#include <vector>

struct BezierSeg {
    Vec3 p[4];
    Vec3 eval(float t) const
    {
        const float it = 1.0f - t;
        return p[0] * (it * it * it) + p[1] * (3.0f * it * it * t)
             + p[2] * (3.0f * it * t * t) + p[3] * (t * t * t);
    }
};

struct Route {
    std::vector<BezierSeg> segs;

    Vec3 eval(float s) const           // s ∈ [0,1) 全局参数
    {
        if (segs.empty()) return Vec3(0, 1.6f, 0);
        s = s - std::floor(s);
        const int n = (int)segs.size();
        const float f = s * (float)n;
        int i = (int)std::floor(f);
        if (i >= n) i = n - 1;
        return segs[i].eval(f - (float)i);
    }
};

// 闭合环线：半径 R、高度 y
inline Route makeLoopRoute(float R, float y)
{
    Route r;
    const float k = (4.0f / 3.0f) * std::tan(CG_PI / 8.0f) * R;   // 圆 -> 三次贝塞尔
    for (int i = 0; i < 4; ++i) {
        const float a0 = CG_PI * 0.5f * (float)i;
        const float a1 = CG_PI * 0.5f * (float)(i + 1);
        BezierSeg s;
        s.p[0] = Vec3(R * std::cos(a0), y, R * std::sin(a0));
        s.p[3] = Vec3(R * std::cos(a1), y, R * std::sin(a1));
        s.p[1] = s.p[0] + Vec3(-std::sin(a0), 0, std::cos(a0)) * k;
        s.p[2] = s.p[3] - Vec3(-std::sin(a1), 0, std::cos(a1)) * k;
        r.segs.push_back(s);
    }
    return r;
}

// 停留点 A 在路线上的参数（约 55.2°；实际驻足位姿见 hall::STOP_A_EYE）
const float STOP_A_PARAM = 55.2f / 360.0f;

// ---------------------------------------------------------------------------
//  二维绘图原语（只写帧缓冲颜色，不碰三维管线）
// ---------------------------------------------------------------------------
namespace draw2d
{
inline void px(FrameBuffer& fb, int x, int y, const Vec3& c, float a = 1.0f)
{
    if (!fb.inside(x, y)) return;
    Vec3& d = fb.color[(size_t)fb.index(x, y)];
    d = d * (1.0f - a) + c * a;
}

inline void line(FrameBuffer& fb, int x0, int y0, int x1, int y1, const Vec3& c, float a = 1.0f)
{
    int dx = std::abs(x1 - x0), dy = std::abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;
    for (int guard = 0; guard < 100000; ++guard) {
        px(fb, x0, y0, c, a);
        if (x0 == x1 && y0 == y1) break;
        const int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx) { err += dx; y0 += sy; }
    }
}

inline void rect(FrameBuffer& fb, int x0, int y0, int x1, int y1, const Vec3& c, float a = 1.0f)
{
    line(fb, x0, y0, x1, y0, c, a);
    line(fb, x1, y0, x1, y1, c, a);
    line(fb, x1, y1, x0, y1, c, a);
    line(fb, x0, y1, x0, y0, c, a);
}

inline void fillRect(FrameBuffer& fb, int x0, int y0, int x1, int y1, const Vec3& c, float a = 1.0f)
{
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) px(fb, x, y, c, a);
}

inline void cross(FrameBuffer& fb, int x, int y, int r, const Vec3& c, float a = 1.0f)
{
    line(fb, x - r, y, x + r, y, c, a);
    line(fb, x, y - r, x, y + r, c, a);
}

// 中点画圆：八分对称，每步只做整数增量运算，避免三角函数与浮点误差积累
inline void circle(FrameBuffer& fb, int cx, int cy, int r, const Vec3& c, float a = 1.0f)
{
    if (r <= 0) { px(fb, cx, cy, c, a); return; }
    int x = 0, y = r;
    int d = 1 - r;                       // 判别式初值
    auto plot8 = [&](int dx, int dy) {
        px(fb, cx + dx, cy + dy, c, a);
        px(fb, cx - dx, cy + dy, c, a);
        px(fb, cx + dx, cy - dy, c, a);
        px(fb, cx - dx, cy - dy, c, a);
        px(fb, cx + dy, cy + dx, c, a);
        px(fb, cx - dy, cy + dx, c, a);
        px(fb, cx + dy, cy - dx, c, a);
        px(fb, cx - dy, cy - dx, c, a);
    };
    while (x <= y) {
        plot8(x, y);
        if (d < 0) d += 2 * x + 3;
        else { d += 2 * (x - y) + 5; --y; }
        ++x;
    }
}

// 中点椭圆：λ 上半段按斜率 |dy/dx| > 1 分两段推进（展台俯视轮廓是椭圆）
inline void ellipse(FrameBuffer& fb, int cx, int cy, int rx, int ry, const Vec3& c,
                    float a = 1.0f)
{
    if (rx <= 0 || ry <= 0) return;
    if (rx == ry) { circle(fb, cx, cy, rx, c, a); return; }

    auto plot4 = [&](int dx, int dy) {
        px(fb, cx + dx, cy + dy, c, a);
        px(fb, cx - dx, cy + dy, c, a);
        px(fb, cx + dx, cy - dy, c, a);
        px(fb, cx - dx, cy - dy, c, a);
    };
    const double rx2 = (double)rx * rx, ry2 = (double)ry * ry;

    // 第一段：切线斜率 |dy/dx| <= 1，x 每步 +1
    int x = 0, y = ry;
    double d1 = ry2 - rx2 * ry + 0.25 * rx2;
    double dx = 2.0 * ry2 * x, dy = 2.0 * rx2 * y;
    while (dx < dy) {
        plot4(x, y);
        ++x; dx += 2.0 * ry2;
        if (d1 < 0.0) {
            d1 += ry2 + dx;
        } else {
            --y; dy -= 2.0 * rx2;
            d1 += ry2 + dx - dy;
        }
    }
    // 第二段：|dy/dx| > 1，y 每步 -1
    double d2 = ry2 * ((double)x + 0.5) * ((double)x + 0.5)
              + rx2 * ((double)(y - 1)) * ((double)(y - 1)) - rx2 * ry2;
    while (y >= 0) {
        plot4(x, y);
        --y; dy -= 2.0 * rx2;
        if (d2 > 0.0) {
            d2 += rx2 - dy;
        } else {
            ++x; dx += 2.0 * ry2;
            d2 += rx2 + dx - dy;
        }
    }
}
// Cohen-Sutherland 二维线段裁剪：4 位区域码（左/右/上/下）+ 逐边求交
//   返回 false = 整段在裁剪矩形外；否则把 (x0,y0)-(x1,y1) 改写成框内那一段
//   与"逐像素裁剪"（FrameBuffer::inside）的区别：它在光栅化之前改变几何，
//   求交时算出的参数比例正是属性插值要用的 t
inline bool clipSegment(int& x0, int& y0, int& x1, int& y1,
                        int xmin, int ymin, int xmax, int ymax)
{
    auto encode = [&](int x, int y) {
        int c = 0;
        if (x < xmin)      c |= 1;    // 左
        else if (x > xmax) c |= 2;    // 右
        if (y < ymin)      c |= 4;    // 上
        else if (y > ymax) c |= 8;    // 下
        return c;
    };
    int c0 = encode(x0, y0), c1 = encode(x1, y1);
    for (int guard = 0; guard < 8; ++guard) {
        if ((c0 | c1) == 0)  return true;    // 两端都在框内：整段保留
        if ((c0 & c1) != 0)  return false;   // 两端同侧：整段丢弃
        const int c = c0 ? c0 : c1;          // 取框外那个端点求交
        float x = 0.0f, y = 0.0f;
        if (c & 1) {                          // 与左边界求交
            x = (float)xmin;
            y = (float)y0 + (float)(y1 - y0) * (float)(xmin - x0) / (float)(x1 - x0);
        }
        else if (c & 2) {                     // 与右边界求交
            x = (float)xmax;
            y = (float)y0 + (float)(y1 - y0) * (float)(xmax - x0) / (float)(x1 - x0);
        }
        else if (c & 4) {                     // 与上边界求交
            y = (float)ymin;
            x = (float)x0 + (float)(x1 - x0) * (float)(ymin - y0) / (float)(y1 - y0);
        }
        else {                                // 与下边界求交
            y = (float)ymax;
            x = (float)x0 + (float)(x1 - x0) * (float)(ymax - y0) / (float)(y1 - y0);
        }
        const int xi = (int)std::lround(x), yi = (int)std::lround(y);
        if (c == c0) { x0 = xi; y0 = yi; c0 = encode(x0, y0); }
        else         { x1 = xi; y1 = yi; c1 = encode(x1, y1); }
    }
    return true;
}
} // namespace draw2d

// 世界点 -> 屏幕像素（返回 false 表示在相机后方）
inline bool projectPoint(const RenderResult& R, const Vec3& world, float& sx, float& sy)
{
    const Vec4 clip = R.proj * (R.view * Vec4(world, 1.0f));
    if (clip.w <= 1e-5f) return false;
    const float inv = 1.0f / clip.w;
    const float ndcX = clip.x * inv, ndcY = clip.y * inv;
    sx = (ndcX * 0.5f + 0.5f) * (float)R.fb.width;
    sy = (1.0f - (ndcY * 0.5f + 0.5f)) * (float)R.fb.height;
    return true;
}

// ---------------------------------------------------------------------------
//  3D 视图叠加：路线（画在地面上方 5cm）+ 停留点 A 标记
// ---------------------------------------------------------------------------
inline void drawRouteOverlay(FrameBuffer& fb, const RenderResult& R, const Route& route,
                             const Vec3& camEye)
{
    const Vec3 routeCol(0.20f, 0.85f, 0.85f);
    const int N = 220;
    float prevX = 0, prevY = 0;
    bool prevOk = false;
    for (int i = 0; i <= N; ++i) {
        const Vec3 w = route.eval((float)i / (float)N) + Vec3(0, -1.5f, 0);  // 画在地面
        float sx, sy;
        const bool ok = projectPoint(R, w, sx, sy);
        if (ok && prevOk) {
            // 先做二维线段裁剪（Cohen-Sutherland），框外部分不参与 Bresenham 行走
            int ax = (int)prevX, ay = (int)prevY, bx = (int)sx, by = (int)sy;
            if (draw2d::clipSegment(ax, ay, bx, by, 0, 0, fb.width - 1, fb.height - 1))
                draw2d::line(fb, ax, ay, bx, by, routeCol, 0.85f);
        }
        prevOk = ok; prevX = sx; prevY = sy;
    }
    // 停留点 A
    float ax, ay;
    if (projectPoint(R, hall::STOP_A_TARGET, ax, ay))
        draw2d::cross(fb, (int)ax, (int)ay, 9, Vec3(1.0f, 0.85f, 0.2f), 0.9f);
    // 相机位置标记
    float cx, cy;
    if (projectPoint(R, camEye + Vec3(0, 0.0f, 0), cx, cy))
        draw2d::cross(fb, (int)cx, (int)cy, 4, Vec3(1.0f, 0.3f, 0.3f), 0.9f);
}

// ---------------------------------------------------------------------------
//  二维俯视小地图：展厅布局 + 路线 + 相机位置/朝向 + 关键物体
// ---------------------------------------------------------------------------
inline void drawMinimap(FrameBuffer& fb, const Route& route, const Vec3& camEye,
                        const Vec3& camTarget, const SceneParams& p, float sParam)
{
    const int W = 196, H = 196;
    const int ox = fb.width - W - 14, oy = 14;
    const int pad = 10;

    draw2d::fillRect(fb, ox, oy, ox + W, oy + H, Vec3(0.03f, 0.035f, 0.05f), 0.80f);
    draw2d::rect(fb, ox, oy, ox + W, oy + H, Vec3(0.55f, 0.72f, 0.85f), 0.95f);

    // 世界 x,z ∈ [-10,10] -> 地图像素
    const float scale = (float)(W - 2 * pad) / 20.0f;
    auto toMap = [&](float x, float z) {
        return Vec2(ox + pad + (x + 10.0f) * scale,
                    oy + pad + (z + 10.0f) * scale);
    };

    // 地面边框
    Vec2 a = toMap(-10, -10), b = toMap(10, 10);
    draw2d::rect(fb, (int)a.x, (int)a.y, (int)b.x, (int)b.y, Vec3(0.35f, 0.45f, 0.55f), 0.8f);

    // 镜面墙
    Vec2 m0 = toMap(hall::MIRROR_X, -8.6f), m1 = toMap(hall::MIRROR_X, 8.6f);
    draw2d::line(fb, (int)m0.x, (int)m0.y, (int)m1.x, (int)m1.y, Vec3(0.55f, 0.85f, 1.0f), 0.95f);

    // 展台范围（中点椭圆算法，直接给出椭圆轮廓，不再用折线拼）
    {
        Vec2 c0 = toMap(0.0f, 0.0f);
        draw2d::ellipse(fb, (int)c0.x, (int)c0.y,
                        (int)(2.2f * scale), (int)(1.8f * scale),
                        Vec3(0.85f, 0.82f, 0.55f), 0.8f);
    }

    // 三件展品
    auto dot = [&](const Vec3& w, const Vec3& c, int r) {
        Vec2 q = toMap(w.x, w.z);
        for (int dy = -r; dy <= r; ++dy)
            for (int dx = -r; dx <= r; ++dx)
                if (dx * dx + dy * dy <= r * r)
                    draw2d::px(fb, (int)q.x + dx, (int)q.y + dy, c, 0.95f);
    };
    dot(hall::BUNNY_BASE, Vec3(0.95f, 0.78f, 0.45f), 3);       // #1
    dot(p.teapotBase, Vec3(0.95f, 0.95f, 0.98f), 3);           // #2
    dot(Vec3(0, 0, 0), Vec3(0.6f, 0.7f, 0.85f), 3);            // #3
    dot(p.blockPos, Vec3(0.95f, 0.42f, 0.32f), 3);             // 挡光块
    dot(p.lightPos, Vec3(1.0f, 0.95f, 0.4f), 2);               // 光源（俯视投影）

    // 路线（裁剪到小地图面板内，避免压到面板边框外）
    const int N = 120;
    Vec2 prev;
    bool prevOk = false;
    for (int i = 0; i <= N; ++i) {
        const Vec3 w = route.eval((float)i / (float)N);
        Vec2 q = toMap(w.x, w.z);
        if (prevOk) {
            int ax = (int)prev.x, ay = (int)prev.y, bx = (int)q.x, by = (int)q.y;
            if (draw2d::clipSegment(ax, ay, bx, by, ox + 1, oy + 1, ox + W - 1, oy + H - 1))
                draw2d::line(fb, ax, ay, bx, by, Vec3(0.20f, 0.85f, 0.85f), 0.9f);
        }
        prev = q; prevOk = true;
    }

    // 相机位置 + 朝向（箭头可能伸到面板外，同样先裁剪）
    Vec2 c = toMap(camEye.x, camEye.z);
    Vec3 dir = (camTarget - camEye).normalize();
    Vec2 tip = toMap(camEye.x + dir.x * 2.2f, camEye.z + dir.z * 2.2f);
    {
        int ax = (int)c.x, ay = (int)c.y, bx = (int)tip.x, by = (int)tip.y;
        if (draw2d::clipSegment(ax, ay, bx, by, ox + 1, oy + 1, ox + W - 1, oy + H - 1))
            draw2d::line(fb, ax, ay, bx, by, Vec3(1.0f, 0.35f, 0.35f), 0.95f);
    }
    for (int dy = -3; dy <= 3; ++dy)
        for (int dx = -3; dx <= 3; ++dx)
            if (dx * dx + dy * dy <= 9)
                draw2d::px(fb, (int)c.x + dx, (int)c.y + dy, Vec3(1.0f, 0.35f, 0.35f), 0.95f);

    // 停留点 A（中点画圆：外圈 + 十字）
    Vec2 sa = toMap(hall::STOP_A_EYE.x, hall::STOP_A_EYE.z);
    draw2d::circle(fb, (int)sa.x, (int)sa.y, 5, Vec3(1.0f, 0.85f, 0.2f), 0.95f);
    draw2d::cross(fb, (int)sa.x, (int)sa.y, 2, Vec3(1.0f, 0.85f, 0.2f), 0.95f);

    // 路线进度条
    const int bx0 = ox + pad, bx1 = ox + W - pad, by = oy + H - 12;
    draw2d::line(fb, bx0, by, bx1, by, Vec3(0.4f, 0.45f, 0.5f), 0.9f);
    const int bx = bx0 + (int)((bx1 - bx0) * (sParam - std::floor(sParam)));
    draw2d::line(fb, bx, by - 4, bx, by + 4, Vec3(0.2f, 0.9f, 0.9f), 1.0f);
}
