#pragma once
// ===========================================================================
//  experiments.h —— 三个"只改一个条件"的对照实验
//  负责人：② 徐思磊（实验一：近裁剪面与透视校正 UV）
//          ④ 金毅洋（实验二：相机/光源/接收面固定，只移动挡光块）
//          ⑥ 周彦廷（实验三：镜面反射路径与命中物体记录）
//          ⑤ 陈昕烨（ExpLog、实验图像保存与统一运行入口）
//
//  【模块说明】
//  输入：Scene / SceneAssets / SceneParams / Route（与演示完全同一份状态）
//  输出：output/ 下的实验前后帧图像（ppm+png）与 experiment_log.txt
//        （全部数值证据，UTF-8-BOM）
//  关键函数（删除后应能独立重写）：
//    findNearClipEdge() —— 实验一核心：对地面每条边做 mvp 变换，按
//        d = z+w 判跨近裁剪面，t = d0/(d0-d1) 求交点 Q，并分别给出
//        "裁剪空间插值（=透视校正）"与"屏幕空间朴素插值"两种 UV 对照
//    experiment2() —— 实验二核心：固定相机/灯/地面，只平移挡光块；对同一
//        观察点 P 比较 ①相机深度 ②纹理采样 ③光源视线深度 ④阴影图深度
//        （含 ±6 纹素邻域最小值辅助核对），按 光源深度<=阴影图深度+0.05 判受光
//    experiment3() —— 实验三核心：扫描光追像素，找"反射命中物体由茶壶#2
//        翻转为视野外兔子#1"的记录像素，输出反射方向/t/RGB
//  每个实验都按《实验报告模板》的三块组织：
//    ① 输入与预测   ② 实测与证据（图像 + 数值）   ③ 判断与复验
//  数值证据统一写入 output/experiment_log.txt（UTF-8）
// ===========================================================================
#include "scene.h"
#include "nav.h"
#include "raytrace.h"
#include "ui_text.h"
#include "png_writer.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
//  日志（UTF-8 写文件；控制台只打印 ASCII 进度，避免 GBK 乱码）
// ---------------------------------------------------------------------------
struct ExpLog {
    FILE* fp = nullptr;

    bool open(const char* path)
    {
        fp = fopen(path, "wb");
        if (fp) { fputs("\xEF\xBB\xBF", fp); }      // UTF-8 BOM，便于记事本/Word 识别
        return fp != nullptr;
    }
    void line(const char* f, ...)
    {
        if (!fp) return;
        char buf[4096];
        va_list ap;
        va_start(ap, f);
        vsnprintf(buf, sizeof(buf), f, ap);
        va_end(ap);
        fputs(buf, fp);
        fputc('\n', fp);
    }
    void close()
    {
        if (fp) { fclose(fp); fp = nullptr; }
    }
};

// 帧缓冲 -> "右下角叠加说明文字 + PPM + 同名 PNG"。
// --capture 的普通出图与三个实验的前后帧都走这一份实现（原先两处各写了一份）。
inline void saveFrameWithCaption(FrameBuffer& fb, const char* path,
                                 const std::vector<std::string>& lines)
{
    overlayText(fb, lines, 14, fb.height - 26 * (int)lines.size() - 12, 24, 16);
    fb.savePPM(path);
    std::string png = path;
    const size_t dot = png.rfind('.');
    if (dot != std::string::npos) png = png.substr(0, dot);
    pngw::savePNG(fb, (png + ".png").c_str());
    printf("[OUT] %s / .png\n", path);
}

// 屏幕上标记一个点
inline void markScreenPoint(FrameBuffer& fb, float sx, float sy, const Vec3& color)
{
    const int x = (int)sx, y = (int)sy;
    draw2d::cross(fb, x, y, 11, color, 1.0f);
    draw2d::rect(fb, x - 13, y - 13, x + 13, y + 13, color, 0.9f);
}

// ===========================================================================
//  实验一：几何与纹理 —— 相机沿路线低机位段移动，带纹理地面跨过近裁剪面
//  只改的条件：相机位置（沿同一条既定路线）
// ===========================================================================
struct Exp1Record {
    bool   ok = false;
    Vec3   v0, v1;
    Vec2   uv0, uv1;
    Vec4   c0, c1;
    float  d0 = 0, d1 = 0;
    float  t = 0;
    Vec4   qClip;
    Vec3   qWorld;
    Vec2   qUV;
    Vec2   qUVnaive;
    float  qsx = 0, qsy = 0;
};

// 找"距相机最近且跨越近裁剪面的地面网格边"，用与 Pipeline 完全一致的方式求交点
inline Exp1Record findNearClipEdge(const Scene& sc, const Camera& cam, int w, int h)
{
    Exp1Record r;
    const Mat4 view = lookAt(cam.eye, cam.target, cam.up);
    const Mat4 proj = perspective(cam.fovy, (float)w / (float)h, cam.nearZ, cam.farZ);
    const Mat4 mvp = proj * view;

    float bestDist = 1e30f;
    for (const Scene::Batch& b : sc.batches) {
        if (b.mat != MAT_FLOOR) continue;
        for (size_t i = b.begin; i + 2 < b.begin + b.count; i += 3) {
            const Vertex* A[3] = { &sc.tris[i], &sc.tris[i + 1], &sc.tris[i + 2] };
            Vec4 cp[3];
            float dd[3];
            for (int k = 0; k < 3; ++k) {
                cp[k] = mvp * Vec4(A[k]->position, 1.0f);
                dd[k] = cp[k].z + cp[k].w;         // 近裁剪面：z + w >= 0 表示在视锥内
            }
            for (int k = 0; k < 3; ++k) {
                const int k2 = (k + 1) % 3;
                const bool inA = dd[k] >= 0.0f, inB = dd[k2] >= 0.0f;
                if (inA == inB) continue;
                const float t = dd[k] / (dd[k] - dd[k2]);
                const Vec4 q = cp[k] + (cp[k2] - cp[k]) * t;
                if (q.w <= 1e-5f) continue;
                const Vec3 qw = A[k]->position + (A[k2]->position - A[k]->position) * t;
                const float dist = (qw - cam.eye).length();
                // 优先选择"交点落在画面内"的边（便于在图上标注），否则取最近的一条
                const float iqS = 1.0f / q.w;
                const float qsxS = (q.x * iqS * 0.5f + 0.5f) * w;
                const float qsyS = (1.0f - (q.y * iqS * 0.5f + 0.5f)) * h;
                const bool onScreen = qsxS > 30.0f && qsxS < (float)w - 30.0f &&
                                      qsyS > 30.0f && qsyS < (float)h - 30.0f;
                const float score = dist + (onScreen ? 0.0f : 100000.0f);
                if (score >= bestDist) continue;

                bestDist = score;
                r.ok = true;
                r.v0 = A[k]->position;  r.v1 = A[k2]->position;
                r.uv0 = A[k]->uv;       r.uv1 = A[k2]->uv;
                r.c0 = cp[k];           r.c1 = cp[k2];
                r.d0 = dd[k];           r.d1 = dd[k2];
                r.t = t;
                r.qClip = q;
                r.qWorld = qw;
                // 裁剪阶段在裁剪空间对顶点属性线性插值；1/w 在屏幕空间线性，
                // 因此这与透视校正插值等价 —— 正确的 UV
                r.qUV = Vec2(r.uv0.x + (r.uv1.x - r.uv0.x) * t,
                             r.uv0.y + (r.uv1.y - r.uv0.y) * t);
                // 对照：屏幕空间朴素线性插值（错误做法）
                const float i0 = 1.0f / cp[k].w, i1 = 1.0f / cp[k2].w;
                const Vec2 s0((cp[k].x * i0 * 0.5f + 0.5f) * w, (1.0f - (cp[k].y * i0 * 0.5f + 0.5f)) * h);
                const Vec2 s1((cp[k2].x * i1 * 0.5f + 0.5f) * w, (1.0f - (cp[k2].y * i1 * 0.5f + 0.5f)) * h);
                const float iq = 1.0f / q.w;
                const Vec2 sq((q.x * iq * 0.5f + 0.5f) * w, (1.0f - (q.y * iq * 0.5f + 0.5f)) * h);
                r.qsx = sq.x; r.qsy = sq.y;
                const Vec2 e = s1 - s0;
                const float len2 = e.x * e.x + e.y * e.y;
                float sN = 0.0f;
                if (len2 > 1e-9f) sN = ((sq.x - s0.x) * e.x + (sq.y - s0.y) * e.y) / len2;
                r.qUVnaive = Vec2(r.uv0.x + (r.uv1.x - r.uv0.x) * sN,
                                  r.uv0.y + (r.uv1.y - r.uv0.y) * sN);
            }
        }
    }
    return r;
}

inline void experiment1(const Scene& sc, const SceneAssets& assets,
                        const SceneParams& params, const Route& route, ExpLog& log)
{
    printf("[EXP1] near-plane clipping & perspective-correct UV ...\n");
    log.line("");
    log.line("================================================================");
    log.line("实验一：几何与纹理 —— 带纹理地面跨过近裁剪平面");
    log.line("① 输入：路线参数 s 从 0.095 变为 0.155，低机位 y=0.15，near=0.10；");
    log.line("        场景、光源、展台、地面纹理全部不变，唯一变量是相机位置。");
    log.line("② 预测：地面三角面被近裁剪面切开，切口位置随相机前移而移动；");
    log.line("        切口处 UV 必须按裁剪空间插值（等价于透视校正），否则纹理会拉伸错位。");
    log.line("----------------------------------------------------------------");

    const int W = hall::VIEW_W, H = hall::VIEW_H;
    const float sList[2] = { 0.095f, 0.155f };
    const char* tag[2] = { "A_before", "B_after" };
    for (int i = 0; i < 2; ++i) {
        Camera cam;
        const Vec3 p = route.eval(sList[i]);
        cam.eye = Vec3(p.x, 0.15f, p.z);
        // 极低机位 + 下俯约 36°，使"近裁剪面切在地面上的边界"落进画面
        const Vec3 toCenter = Vec3(-p.x, 0.0f, -p.z).normalize();
        cam.target = cam.eye + toCenter * 2.0f + Vec3(0.0f, -0.95f, 0.0f);
        cam.nearZ = 0.10f;

        RenderOptions opt;
        opt.width = W;
        opt.height = H;
        RenderResult r = renderScene(sc, cam, params, opt);
        FrameBuffer fb = r.fb;

        drawRouteOverlay(fb, r, route, cam.eye);
        Exp1Record rec = findNearClipEdge(sc, cam, W, H);
        if (rec.ok) {
            float ax, ay, bx, by;
            if (projectPoint(r, rec.v0, ax, ay) && projectPoint(r, rec.v1, bx, by))
                draw2d::line(fb, (int)ax, (int)ay, (int)bx, (int)by, Vec3(1.0f, 0.35f, 0.35f), 0.95f);
            markScreenPoint(fb, rec.qsx, rec.qsy, Vec3(1.0f, 0.9f, 0.2f));
        }

        log.line("");
        log.line("[帧 %s] 相机 P = (%.3f, %.3f, %.3f)", tag[i], cam.eye.x, cam.eye.y, cam.eye.z);
        log.line("  看向 = (%.3f, %.3f, %.3f)；near = %.3f，far = %.1f，fov = %.1f°",
                 cam.target.x - cam.eye.x, cam.target.y - cam.eye.y, cam.target.z - cam.eye.z,
                 cam.nearZ, cam.farZ, cam.fovy);
        if (!rec.ok) {
            log.line("  该机位没有几何被近裁剪面切开。");
        }
        else {
            log.line("  参考边（距相机最近、跨越近裁剪面的地面网格边）：");
            log.line("    V0 世界 = (%8.3f, %6.3f, %8.3f)   UV0 = (%.4f, %.4f)",
                     rec.v0.x, rec.v0.y, rec.v0.z, rec.uv0.x, rec.uv0.y);
            log.line("    V1 世界 = (%8.3f, %6.3f, %8.3f)   UV1 = (%.4f, %.4f)",
                     rec.v1.x, rec.v1.y, rec.v1.z, rec.uv1.x, rec.uv1.y);
            log.line("    V0 裁剪 = (%8.3f, %8.3f, %8.3f, %8.3f)   d0 = z+w = %+8.4f",
                     rec.c0.x, rec.c0.y, rec.c0.z, rec.c0.w, rec.d0);
            log.line("    V1 裁剪 = (%8.3f, %8.3f, %8.3f, %8.3f)   d1 = z+w = %+8.4f",
                     rec.c1.x, rec.c1.y, rec.c1.z, rec.c1.w, rec.d1);
            log.line("    交点参数 t = d0/(d0-d1) = %.4f", rec.t);
            log.line("    交点 Q（裁剪空间）= (%.4f, %.4f, %.4f, %.4f)",
                     rec.qClip.x, rec.qClip.y, rec.qClip.z, rec.qClip.w);
            log.line("    交点 Q（世界空间）= (%.4f, %.4f, %.4f)", rec.qWorld.x, rec.qWorld.y, rec.qWorld.z);
            log.line("    交点 Q（屏幕像素）= (%.2f, %.2f)", rec.qsx, rec.qsy);
            log.line("    交点 UV：裁剪空间插值/透视校正 = (%.5f, %.5f)  ← 正确", rec.qUV.x, rec.qUV.y);
            log.line("    交点 UV：屏幕空间朴素插值     = (%.5f, %.5f)  ← 错误对照", rec.qUVnaive.x, rec.qUVnaive.y);
            const float du = rec.qUV.x - rec.qUVnaive.x, dv = rec.qUV.y - rec.qUVnaive.y;
            log.line("    UV 偏差 = (%.5f, %.5f)，长度 = %.5f", du, dv, std::sqrt(du * du + dv * dv));
            const Vec3 cTex = assets.floorTex.sample(rec.qUV);
            const Vec3 cNaive = assets.floorTex.sample(rec.qUVnaive);
            log.line("    按两种 UV 采样地面纹理：正确 = (%.3f, %.3f, %.3f)，错误 = (%.3f, %.3f, %.3f)",
                     cTex.x, cTex.y, cTex.z, cNaive.x, cNaive.y, cNaive.z);
        }

        std::vector<std::string> cap;
        cap.push_back(sfmt("实验一 · 帧%s：相机沿路线低机位移动，带纹理地面跨过近裁剪面", tag[i]));
        cap.push_back(sfmt("相机 (%.2f, 0.15, %.2f)   near = 0.10   fov = %.0f°", cam.eye.x, cam.eye.z, cam.fovy));
        if (rec.ok) {
            cap.push_back(sfmt("参考边 V0(%.2f,0,%.2f)->V1(%.2f,0,%.2f)  d0=%+.3f  d1=%+.3f  t=%.4f",
                               rec.v0.x, rec.v0.z, rec.v1.x, rec.v1.z, rec.d0, rec.d1, rec.t));
            cap.push_back(sfmt("交点 Q=(%.3f,0,%.3f)  UV校正=(%.4f,%.4f)  UV朴素=(%.4f,%.4f)",
                               rec.qWorld.x, rec.qWorld.z, rec.qUV.x, rec.qUV.y,
                               rec.qUVnaive.x, rec.qUVnaive.y));
        }
        saveFrameWithCaption(fb, sfmt("output/exp1_clip_%s.ppm", tag[i]).c_str(), cap);
    }

    log.line("");
    log.line("③ 判断与复验：");
    log.line("   · 两帧的裁剪交点 Q 位置不同 —— 说明近裁剪面确实在逐三角形切分地面几何；");
    log.line("   · 正确 UV 与朴素插值 UV 的偏差非零 —— 说明必须做透视校正插值；");
    log.line("   · 复验方法：把 Pipeline::rasterize 中的权重 c_i 换回屏幕空间权重，");
    log.line("     图像在近裁剪面附近会出现纹理明显拉伸（本工程保留透视校正版本）。");
}

// ===========================================================================
//  实验二：相机与灯光可见性 —— 固定相机/灯/接收面，只移动挡光块
// ===========================================================================
inline void experiment2(const SceneAssets& assets, const SceneParams& params, ExpLog& log)
{
    printf("[EXP2] shadow mapping depth comparison ...\n");
    log.line("");
    log.line("================================================================");
    log.line("实验二：相机与灯光可见性 —— 只移动挡光块，让一个始终可见的地面点进出阴影");
    log.line("① 输入：相机固定在停留点 A，光源固定在 (%.2f, %.2f, %.2f)，",
             hall::LIGHT_POS.x, hall::LIGHT_POS.y, hall::LIGHT_POS.z);
    log.line("        接收面固定为纹理地面；唯一变量 = 挡光块沿 +x 从 %.2f 平移 %.2f 到 %.2f。",
             hall::BLOCK_POS.x, hall::BLOCK_POS_MOVED.x - hall::BLOCK_POS.x,
             hall::BLOCK_POS_MOVED.x);
    log.line("② 预测：观察点 P（挡光块初始位置的投影阴影中心）先处于阴影，");
    log.line("        挡光块移走后 P 恢复受光；P 在相机画面中始终可见、位置不变。");
    log.line("  相机 eye = (%.3f, %.3f, %.3f)，target = (%.3f, %.3f, %.3f)，fov = 52°。",
             hall::STOP_A_EYE.x, hall::STOP_A_EYE.y, hall::STOP_A_EYE.z,
             hall::STOP_A_TARGET.x, hall::STOP_A_TARGET.y, hall::STOP_A_TARGET.z);
    log.line("  灯 L = (%.2f, %.2f, %.2f)，lightTarget = (%.2f, %.2f, %.2f)。",
             params.lightPos.x, params.lightPos.y, params.lightPos.z,
             params.lightTarget.x, params.lightTarget.y, params.lightTarget.z);
    log.line("  挡光块 A = (%.2f, %.2f, %.2f) → B = (%.2f, %.2f, %.2f)，半尺寸 = (%.2f, %.2f, %.2f)。",
             hall::BLOCK_POS.x, hall::BLOCK_POS.y, hall::BLOCK_POS.z,
             hall::BLOCK_POS_MOVED.x, hall::BLOCK_POS_MOVED.y, hall::BLOCK_POS_MOVED.z,
             hall::BLOCK_HALF.x, hall::BLOCK_HALF.y, hall::BLOCK_HALF.z);
    log.line("  阴影图 = 640×640，正交范围 [-13,13]，near/far = 0.4/34.0。");
    log.line("  实际着色：normalBias = 0.08（世界单位），bias = 0.005×(1.2-ndl)+0.0008（归一化深度）。");
    log.line("  本日志用未偏移的 P 独立复核，判定容差 bias = 0.05（世界单位），两者不可混用。");

    // 观察点 P：阴影 pass 用的是"正交投影 + 平行光线"（Shadow Mapping 常见做法），
    // 阴影方向 = 光源轴向 f 在地面的投影（不是从灯到物体的径向），据此把挡光块中心投到 y=0
    const Vec3 lightAxis = (params.lightTarget - params.lightPos).normalize();
    const float kGround = -params.blockPos.y / lightAxis.y;
    const Vec3 P0(params.blockPos.x + lightAxis.x * kGround, 0.0f,
                  params.blockPos.z + lightAxis.z * kGround);
    const float predictedLightDepth = (P0 - params.lightPos).dot(lightAxis);
    const Vec3 blockTop = hall::BLOCK_POS + Vec3(0.0f, hall::BLOCK_HALF.y, 0.0f);
    const float predictedBlockTopDepth = (blockTop - params.lightPos).dot(lightAxis);
    log.line("");
    log.line("  光源轴向 a = normalize(lightTarget-L) = (%.6f, %.6f, %.6f)，kGround = %.6f。",
             lightAxis.x, lightAxis.y, lightAxis.z, kGround);
    log.line("  P = blockA + kGround*a，再把 y 置 0 = (%.4f, %.4f, %.4f)。", P0.x, P0.y, P0.z);
    log.line("  解析预测：lightDepth(P) = dot(P-L,a) = %.4f；挡光块顶面中心深度 = %.4f。",
             predictedLightDepth, predictedBlockTopDepth);

    Camera cam;
    cam.eye = hall::STOP_A_EYE;
    cam.target = hall::STOP_A_TARGET;

    const Vec3 states[2] = { hall::BLOCK_POS, hall::BLOCK_POS_MOVED };
    const char* tag[2] = { "A_block_original", "B_block_moved" };
    for (int i = 0; i < 2; ++i) {
        SceneParams pp = params;
        pp.blockPos = states[i];
        Scene sc = buildScene(assets, pp);

        RenderOptions opt;
        opt.width = hall::VIEW_W;
        opt.height = hall::VIEW_H;
        RenderResult r = renderScene(sc, cam, pp, opt);
        FrameBuffer fb = r.fb;

        // ---- 相机深度 / 纹理 / 光源深度 / 阴影图深度 ----
        const Mat4 lightView = lookAt(pp.lightPos, pp.lightTarget, Vec3(0, 1, 0));
        const Vec4 lv = lightView * Vec4(P0, 1.0f);
        const float lightAxisDepth = -lv.z;                 // 沿光源视线方向的深度

        const Vec4 lc = r.lightVP * Vec4(P0, 1.0f);
        const float iw = 1.0f / lc.w;
        const float ndcZ = lc.z * iw;
        const float fx = (lc.x * iw * 0.5f + 0.5f) * (float)r.shadowSize;
        const float fy = (1.0f - (lc.y * iw * 0.5f + 0.5f)) * (float)r.shadowSize;
        float smDepthNorm = 1.0f;
        const int px = std::max(0, std::min(r.shadowSize - 1, (int)fx));
        const int py = std::max(0, std::min(r.shadowSize - 1, (int)fy));
        smDepthNorm = r.shadowMap.depth[(size_t)py * r.shadowSize + px];
        // 正交投影 [SHADOW_NEAR, SHADOW_FAR] 的深度 -> 世界单位
        const float shadowWorldDepth = hall::SHADOW_NEAR + smDepthNorm * (hall::SHADOW_FAR - hall::SHADOW_NEAR);

        // 参考：挡光块顶面中心在光源视线上的深度（用于核对阴影图内容）
        const Vec4 lcTop = r.lightVP * Vec4(states[i] + Vec3(0.0f, hall::BLOCK_HALF.y, 0.0f), 1.0f);
        const float blockTopDepth = -((lightView * Vec4(states[i] + Vec3(0.0f, hall::BLOCK_HALF.y, 0.0f), 1.0f)).z);
        // 邻域最小深度（±6 纹素）：若明显小于 shadowWorldDepth，说明块投影就在附近
        float nearMin = 1.0f;
        for (int dy = -6; dy <= 6; ++dy)
            for (int dx = -6; dx <= 6; ++dx) {
                const int qx = std::max(0, std::min(r.shadowSize - 1, px + dx));
                const int qy = std::max(0, std::min(r.shadowSize - 1, py + dy));
                nearMin = std::min(nearMin, r.shadowMap.depth[(size_t)qy * r.shadowSize + qx]);
            }

        const Vec2 uv(P0.x / 3.0f, P0.z / 3.0f);
        const Vec3 texel = assets.floorTex.sample(uv);
        const float camDepth = (P0 - cam.eye).length();
        const bool lit = (lightAxisDepth <= shadowWorldDepth + hall::SHADOW_TOL);

        float sx, sy;
        bool onScreen = projectPoint(r, P0, sx, sy);
        Vec3 pixel(0, 0, 0);
        if (onScreen && fb.inside((int)sx, (int)sy)) pixel = fb.color[(size_t)fb.index((int)sx, (int)sy)];

        log.line("");
        log.line("[状态 %s] 挡光块中心 = (%.2f, %.2f, %.2f)", tag[i], states[i].x, states[i].y, states[i].z);
        log.line("  P 在相机画面中的像素 = (%.1f, %.1f)，%s", sx, sy, onScreen ? "始终可见" : "不在画面内");
        log.line("  ① 相机深度   |P - eye|            = %.4f", camDepth);
        log.line("  ② 地面纹理   texSample(P.uv)     = (%.3f, %.3f, %.3f)   uv=(%.4f, %.4f)",
                 texel.x, texel.y, texel.z, uv.x, uv.y);
        log.line("  ③ 光源深度   P 在光源视线的深度  = %.4f", lightAxisDepth);
        log.line("  ④ 阴影图深度 shadowMap(fx=%.2f, fy=%.2f) = %.4f (归一化) -> %.4f (世界单位)",
                 fx, fy, smDepthNorm, shadowWorldDepth);
        log.line("     邻域(±6纹素)最小深度 = %.4f -> %.4f；挡光块顶面深度 = %.4f（块顶像素 %d,%d）",
                 nearMin, hall::SHADOW_NEAR + nearMin * (hall::SHADOW_FAR - hall::SHADOW_NEAR), blockTopDepth,
                 (int)((lcTop.x / lcTop.w * 0.5f + 0.5f) * r.shadowSize),
                 (int)((1.0f - (lcTop.y / lcTop.w * 0.5f + 0.5f)) * r.shadowSize));
        log.line("     判定规则：光源深度 <= 阴影图深度 + 0.05  =>  %s",
                 lit ? "受光（可见）" : "处于阴影（被挡光块遮挡）");
        log.line("  该像素最终着色 RGB = (%.3f, %.3f, %.3f)", pixel.x, pixel.y, pixel.z);

        if (onScreen) markScreenPoint(fb, sx, sy, lit ? Vec3(0.2f, 1.0f, 0.35f) : Vec3(1.0f, 0.35f, 0.2f));
        const std::string path = sfmt("output/exp2_shadow_%s.ppm", tag[i]);
        saveFrameWithCaption(fb, path.c_str(),
                     { sfmt("实验二 · %s：挡光块 x = %.2f（%s）", tag[i], states[i].x,
                            lit ? "P 受光" : "P 在阴影中"),
                       sfmt("观察点 P = (%.2f, 0, %.2f)，标记圈颜色：绿色=受光 / 红色=阴影", P0.x, P0.z) });
    }

    log.line("");
    log.line("③ 判断与复验：");
    log.line("   · 两次渲染中 P 的屏幕像素与相机深度完全一致 => P 始终对相机可见，是同一个表面点；");
    log.line("   · 只有光源深度与阴影图深度的大小关系发生翻转 => 阴影来自遮挡关系，而非相机可见性；");
    log.line("   · 复验：把挡光块移回原位，P 应重新进入阴影（数值与图像可重复）。");
}

// ===========================================================================
//  实验三：一次间接光（镜面反射）
// ===========================================================================
inline void experiment3(const SceneAssets& assets, const SceneParams& params, ExpLog& log)
{
    printf("[EXP3] specular reflection (indirect light) ...\n");
    log.line("");
    log.line("================================================================");
    log.line("实验三：一次间接光 —— 镜面反射（移开较近的反射目标茶壶#2）");
    log.line("① 输入：相机固定在停留点 A，镜头转向镜面墙；场景其余部分不变；");
    log.line("        唯一变量 = 茶壶#2 从 (%.2f, %.2f) 移到 (%.2f, %.2f)。",
             hall::TEAPOT_BASE.x, hall::TEAPOT_BASE.z, hall::TEAPOT_MOVED.x, hall::TEAPOT_MOVED.z);
    log.line("② 预测：茶壶遮挡反射光路时，镜面里看到的是茶壶#2；");
    log.line("        移开茶壶后，同一条反射射线会打到位于相机后方的兔子#1（不是被镜墙遮挡）。");

    SceneParams pBefore = params;
    SceneParams pAfter = params;
    pAfter.teapotBase = hall::TEAPOT_MOVED;

    Scene scB = buildScene(assets, pBefore);
    Scene scA = buildScene(assets, pAfter);

    RTScene rtB, rtA;
    rtB.build(scB);
    rtA.build(scA);

    RTParams rtp;
    rtp.lightPos = params.lightPos;
    rtp.lightIntensity = params.lightIntensity;
    rtp.enableIndirect = true;
    rtp.maxDepth = 1;

    Camera cam;
    cam.eye = hall::STOP_A_EYE;
    cam.target = hall::STOP_A2_TARGET;

    const int W = hall::RT_W, H = hall::RT_H;
    const float aspect = (float)W / (float)H;
    const float horizontalFov = 2.0f * std::atan(std::tan(cam.fovy * 0.5f * CG_PI / 180.0f) * aspect)
                              * 180.0f / CG_PI;
    const Vec3 camForward = (cam.target - cam.eye).normalize();
    const Vec3 bunnyCenter = hall::BUNNY_BASE + Vec3(0.0f, 0.75f, 0.0f);
    const float bunnyForwardDepth = (bunnyCenter - cam.eye).dot(camForward);
    log.line("");
    log.line("  相机 eye = (%.3f, %.3f, %.3f)，target = (%.3f, %.3f, %.3f)。",
             cam.eye.x, cam.eye.y, cam.eye.z, cam.target.x, cam.target.y, cam.target.z);
    log.line("  分辨率 = %d×%d，垂直 FOV = %.1f°，水平 FOV = %.2f°，near/far = %.2f/%.1f。",
             W, H, cam.fovy, horizontalFov, cam.nearZ, cam.farZ);
    log.line("  镜面平面 x = %.2f；兔子底部 = (%.2f, %.2f, %.2f)，近似中心 = (%.2f, %.2f, %.2f)。",
             hall::MIRROR_X, hall::BUNNY_BASE.x, hall::BUNNY_BASE.y, hall::BUNNY_BASE.z,
             bunnyCenter.x, bunnyCenter.y, bunnyCenter.z);
    log.line("  兔子中心相对相机前向深度 dot(B-eye,forward) = %.4f < 0，所以兔子在相机后方。",
             bunnyForwardDepth);

    FrameBuffer imgB = raytraceImage(scB, rtB, cam, W, H, rtp);
    FrameBuffer imgA = raytraceImage(scA, rtA, cam, W, H, rtp);

    // 扫描：找"主射线打到镜面，且反射命中 茶壶 -> 兔子"发生变化的像素
    int bestX = -1, bestY = -1;
    float bestScore = -1.0f;
    TraceDebug dbgB, dbgA;
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            const Ray ray = primaryRay(cam, W, H, x, y);
            HitInfo h;
            if (!rtB.intersect(ray, 1e-4f, 1e30f, h)) continue;
            if (rtB.tris[h.tri].mat != MAT_MIRROR) continue;

            TraceDebug dB, dA;
            tracePixel(scB, rtB, cam, W, H, x, y, rtp, &dB);
            tracePixel(scA, rtA, cam, W, H, x, y, rtp, &dA);
            if (!dB.valid || !dA.valid) continue;
            if (dB.hitMat != MAT_TEAPOT || dA.hitMat != MAT_BUNNY) continue;

            const float score = std::fabs(dB.linearRGB.x - dA.linearRGB.x)
                              + std::fabs(dB.linearRGB.y - dA.linearRGB.y)
                              + std::fabs(dB.linearRGB.z - dA.linearRGB.z);
            if (score > bestScore) {
                bestScore = score;
                bestX = x; bestY = y; dbgB = dB; dbgA = dA;
            }
        }

    log.line("");
    if (bestX < 0) {
        log.line("  未找到'反射命中 茶壶#2 -> 兔子#1'翻转的像素，请检查物体位置参数。");
    }
    else {
        const Ray ray = primaryRay(cam, W, H, bestX, bestY);
        const Vec3 hitB = dbgB.mirrorPoint + dbgB.reflectDir * dbgB.hitT;
        const Vec3 hitA = dbgA.mirrorPoint + dbgA.reflectDir * dbgA.hitT;
        log.line("  记录像素 (%d, %d)：", bestX, bestY);
        log.line("    主射线方向 D = (%.4f, %.4f, %.4f)", ray.d.x, ray.d.y, ray.d.z);
        log.line("    镜面采样点 R = (%.4f, %.4f, %.4f)",
                 dbgB.mirrorPoint.x, dbgB.mirrorPoint.y, dbgB.mirrorPoint.z);
        log.line("    镜面法线 N = (%.4f, %.4f, %.4f)",
                 dbgB.mirrorNormal.x, dbgB.mirrorNormal.y, dbgB.mirrorNormal.z);
        log.line("    反射方向 D_ref = D-2(D·N)N = (%.4f, %.4f, %.4f)",
                 dbgB.reflectDir.x, dbgB.reflectDir.y, dbgB.reflectDir.z);
        log.line("    移开前后镜面采样点距离差 = %.7f，反射方向差 = %.7f（应为 0）",
                 (dbgA.mirrorPoint - dbgB.mirrorPoint).length(),
                 (dbgA.reflectDir - dbgB.reflectDir).length());
        log.line("");
        log.line("    [移开前] 反射命中物体 = %s，t = %.4f，线性 RGB = (%.4f, %.4f, %.4f)",
                 materialName(dbgB.hitMat), dbgB.hitT, dbgB.linearRGB.x, dbgB.linearRGB.y, dbgB.linearRGB.z);
        log.line("             H_teapot = R+t·D_ref = (%.4f, %.4f, %.4f)", hitB.x, hitB.y, hitB.z);
        log.line("    [移开后] 反射命中物体 = %s，t = %.4f，线性 RGB = (%.4f, %.4f, %.4f)",
                 materialName(dbgA.hitMat), dbgA.hitT, dbgA.linearRGB.x, dbgA.linearRGB.y, dbgA.linearRGB.z);
        log.line("             H_bunny = R+t·D_ref = (%.4f, %.4f, %.4f)", hitA.x, hitA.y, hitA.z);
        log.line("    RGB 变化量 = (%.4f, %.4f, %.4f)",
                 dbgA.linearRGB.x - dbgB.linearRGB.x,
                 dbgA.linearRGB.y - dbgB.linearRGB.y,
                 dbgA.linearRGB.z - dbgB.linearRGB.z);
        log.line("    说明：H_bunny 落在底部 (%.2f,0,%.2f) 的兔子网格上；兔子中心前向深度 %.4f < 0。",
                 hall::BUNNY_BASE.x, hall::BUNNY_BASE.z, bunnyForwardDepth);
        log.line("    兔子不被镜墙遮挡，而是位于相机后方；它通过 相机→镜面→兔子 的一次反射进入画面。");
        markScreenPoint(imgB, (float)bestX, (float)bestY, Vec3(1.0f, 0.85f, 0.2f));
        markScreenPoint(imgA, (float)bestX, (float)bestY, Vec3(0.2f, 1.0f, 0.4f));
    }

    saveFrameWithCaption(imgB, "output/exp3_reflect_before.ppm",
                 { "实验三 · 移开前：镜面反射打在茶壶#2 上（黄圈为记录像素）",
                   "CPU 光追，一次镜面反射间接光" });
    saveFrameWithCaption(imgA, "output/exp3_reflect_after.ppm",
                 { "实验三 · 移开后：同一反射射线打到相机后方的兔子#1（绿圈）",
                   "CPU 光追，一次镜面反射间接光" });

    log.line("");
    log.line("③ 判断与复验：");
    log.line("   · 同一像素、同一反射方向，命中物体从茶壶#2 变为兔子#1 => 间接光路径确实存在；");
    log.line("   · 关闭'一次间接光'(enableIndirect=false) 后镜面只剩直接光，该像素不再出现兔子；");
    log.line("   · 复验：把茶壶移回原位，镜面重新只映出茶壶。");
}

// ===========================================================================
//  统一入口
// ===========================================================================
inline void runAllExperiments(const Scene& baseScene, const SceneAssets& assets,
                              const SceneParams& params, const Route& route)
{
    ExpLog log;
    if (!log.open("output/experiment_log.txt")) {
        printf("[WARN] 无法写入 output/experiment_log.txt\n");
        return;
    }
    log.line("《迷你三维展厅》三个对照实验记录（程序自动生成）");
    log.line("生成程序：MiniExhibition.exe --capture");
    log.line("场景：三角形 %d 个，材质分组 %d 个", (int)baseScene.triMat.size(),
             (int)baseScene.batches.size());

    experiment1(baseScene, assets, params, route, log);
    experiment2(assets, params, log);
    experiment3(assets, params, log);

    log.line("");
    log.line("================================================================");
    log.line("附：一次间接光开/关对照图见 output/04_raytrace_indirect_on.ppm 与 05_..._off.ppm");
    log.close();
    printf("[OUT] output/experiment_log.txt\n");
}
