// ===========================================================================
//  main.cpp —— 《迷你三维展厅》主程序（入口 / 窗口 / 批量出图）
//  负责人：⑤ 陈昕烨（漫游交互、HUD 与按键调度、PNG 输出流程）
//          ④ 金毅洋（B/L 按键的灯光与挡光块状态机、buildScene 重建）
//          ⑥ 周彦廷（T 键的同机位光追调用与结果替换）
//
//  【模块说明】
//  输入：命令行参数（--capture/--info/--platform/--assets）与键盘消息
//  输出：窗口画面（StretchDIBits 上屏）或 output/ 下的整套图像与
//        experiment_log.txt；控制台打印进度与耗时
//  关键部分（删除后应能独立重写）：
//    WndProc()         —— 消息循环里的按键状态机：空格漫游开关、↑↓沿路线
//                         移动、1/2/3 三个预设机位、G/S/B/L 状态切换、
//                         T 同机位光追、F 截图；所有改状态的按键都要
//                         "renderApp + presentBuffer" 才会看到效果
//    runCapture()      —— 批量出图流水线（全景/三着色/深度图/光追/三实验）
//    presentBuffer()   —— FrameBuffer(BGR 内存序) -> StretchDIBits 上屏
//  运行方式：
//    MiniExhibition.exe                 窗口交互漫游（键盘操作，见输出了提示）
//    MiniExhibition.exe --capture       批量出图 + 跑完三个对照实验（写 output/）
//    MiniExhibition.exe --info          打印各模型包围盒/朝向信息
//    MiniExhibition.exe --platform 48   指定自由曲面采样密度
//
//  程序边界（任务书）：窗口、键鼠、二维叠加与像素输出用 Windows GDI；
//  三维变换 / 裁剪 / 光栅化 / 深度 / 光照 / 纹理 / 阴影 / 射线求交全部 CPU 自写。
// ===========================================================================
#include "scene.h"
#include "nav.h"
#include "raytrace.h"
#include "experiments.h"
#include "ui_text.h"
#include "png_writer.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <direct.h>
#endif

// ---------------------------------------------------------------------------
//  通用工具
// ---------------------------------------------------------------------------
static void ensureDir(const char* d)
{
#ifdef _WIN32
    _mkdir(d);
#else
    (void)d;
#endif
}

// 阴影图可视化：深度 -> 灰度（近处亮，远处暗）
static FrameBuffer visualizeDepth(const FrameBuffer& sm)
{
    FrameBuffer out(sm.width, sm.height);
    for (int i = 0; i < sm.width * sm.height; ++i) {
        const float d = sm.depth[(size_t)i];
        const float g = (d >= 1.0f) ? 0.0f : (1.0f - std::min(1.0f, d));
        out.color[(size_t)i] = Vec3(g, g, g);
    }
    return out;
}

// ---------------------------------------------------------------------------
//  应用状态
// ---------------------------------------------------------------------------
struct App {
    SceneAssets assets;
    SceneParams params;
    Scene scene;
    Route route;
    Camera cam;
    ShadingMode shading = ShadingMode::PHONG;
    bool shadowOn = true;
    bool roam = false;
    float sParam = STOP_A_PARAM;
    float eyeHeight = 1.60f;
    int platformSamples = 34;
    FrameBuffer frame;
    RenderResult last;
    bool needRender = true;
    // 【性能优化，不要求重写】光源深度图缓存：相机移动时灯与挡光块都没变，
    // 阴影 pass 的结果可以整帧复用；只有换场景/换灯/移动挡光块才置 false
    bool shadowCached = false;

    void resetCamFromRoute()
    {
        Vec3 p = route.eval(sParam);
        cam.eye = Vec3(p.x, eyeHeight, p.z);
        if (roam) {
            // 漫游 = 绕中央展台转圈看展品：视线始终指向展厅中心（原点上方展品中部）。
            // 相机沿环线匀速移动，target 固定在中心，视线随位置连续扫过展台，
            // 转弯弧段方向自然过渡，不出现前进方向或钉死停留点带来的跳跃。
            cam.target = Vec3(0.0f, 1.0f, 0.0f);
        } else {
            // 手动模式（↑↓/机位预设）保持原有朝向逻辑，不影响既有调用。
            cam.target = hall::STOP_A_TARGET;
        }
    }
};

static void renderApp(App& app, int w = hall::VIEW_W, int h = hall::VIEW_H,
                      int shadowSize = hall::SHADOW_SIZE)
{
    RenderOptions opt;
    opt.width = w;
    opt.height = h;
    opt.shading = app.shading;
    opt.enableShadow = app.shadowOn;
    // 交互预览用稍小的阴影图（省的是顶点/阴影 pass 的固定开销），批量出图保持 640
    opt.shadowSize = shadowSize;
    // 相机在动、灯和挡光块没变时，复用上一帧的光源深度图，省掉整个阴影 pass
    opt.shadowSource = app.shadowCached ? &app.last.shadowMap : nullptr;
    auto t0 = std::chrono::high_resolution_clock::now();
    app.last = renderScene(app.scene, app.cam, app.params, opt);
    app.shadowCached = true;
    auto t1 = std::chrono::high_resolution_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    drawRouteOverlay(app.last.fb, app.last, app.route, app.cam.eye);
    drawMinimap(app.last.fb, app.route, app.cam.eye, app.cam.target, app.params, app.sParam);

    const char* shName = (app.shading == ShadingMode::FLAT) ? "Flat"
                       : (app.shading == ShadingMode::GOURAUD ? "Gouraud" : "Phong");
    const std::vector<std::string> hud = {
        "迷你三维展厅 · 经典几何藏品展",
        sfmt("机位 (%.2f, %.2f, %.2f)   着色 %s   阴影 %s   渲染 %.0f ms (%dx%d)",
            app.cam.eye.x, app.cam.eye.y, app.cam.eye.z, shName,
            app.shadowOn ? "开" : "关", ms, w, h),
        "空格 自动漫游 | ↑↓ 沿路线移动 | 1 停留点A | 2 转向镜面墙 | 3 低机位(实验一)",
        "G 着色模式 | S 阴影开关 | B 挡光块 | L 光源 | D 光源深度图 | T 同机位光追 | F 截图 | Esc 退出"
    };
    overlayText(app.last.fb, hud, 14, 12, 24);
    app.frame = app.last.fb;
}

// ---------------------------------------------------------------------------
//  模型朝向自检
// ---------------------------------------------------------------------------
static void printModelInfo(const SceneAssets& a)
{
    const char* names[3] = { "stanford-bunny", "teapot", "armadillo" };
    const MeshData* ms[3] = { &a.bunny, &a.teapot, &a.armadillo };
    for (int i = 0; i < 3; ++i) {
        Vec3 bmin, bmax;
        meshBounds(*ms[i], bmin, bmax);
        printf("[INFO] %-16s tris=%6d bbox=(%.3f,%.3f,%.3f)~(%.3f,%.3f,%.3f) size=(%.3f,%.3f,%.3f)\n",
               names[i], ms[i]->triCount(),
               bmin.x, bmin.y, bmin.z, bmax.x, bmax.y, bmax.z,
               bmax.x - bmin.x, bmax.y - bmin.y, bmax.z - bmin.z);
    }
    printf("[INFO] 展台中心高度 y=%.3f\n", a.platform.eval01(0.5f, 0.5f).y);
}

// ---------------------------------------------------------------------------
//  批量出图
// ---------------------------------------------------------------------------
// 指定机位渲染一张图并叠加说明文字（--capture 里的一次性机位都用它，
// 免得每张图都重复写 "建 Camera + 填 RenderOptions + renderScene + 取 fb"）
static void renderShot(const Scene& sc, const SceneParams& p, const Vec3& eye, const Vec3& target,
                       const RenderOptions& opt, const char* path,
                       const std::vector<std::string>& caption)
{
    Camera c;
    c.eye = eye;
    c.target = target;
    FrameBuffer fb = renderScene(sc, c, p, opt).fb;
    saveFrameWithCaption(fb, path, caption);
}

static int runCapture(App& app)
{
    ensureDir("output");
    const int W = hall::VIEW_W, H = hall::VIEW_H;

    // ---- 0. 全景：一次看全展厅要素（三件展品 / 展台 / 挡光块 / 纹理地面 / 镜面墙）----
    {
        RenderOptions opt;
        opt.width = W;
        opt.height = H;
        renderShot(app.scene, app.params, Vec3(-7.6f, 5.4f, 8.2f), Vec3(0.8f, 0.8f, -1.4f),
                   opt, "output/00_overview.ppm",
                   { "展厅全景（要素总览）：地面纹理 / B样条展台 / 兔子#1 / 茶壶#2 / 犰狳#3 / 挡光块 / 镜面墙" });
    }

    // ---- 1. 停留点 A 主视图（Phong + 阴影）----
    app.cam.eye = hall::STOP_A_EYE;
    app.cam.target = hall::STOP_A_TARGET;
    renderApp(app, W, H);
    {
        FrameBuffer fb = app.frame;
        saveFrameWithCaption(fb, "output/01_main_view_A.ppm",
                             { "停留点 A：Phong 着色 + Shadow Mapping 阴影",
                               "展台(B样条自由曲面) / 兔子#1 / 茶壶#2 / 犰狳#3 / 挡光块 / 纹理地面" });
    }

    // ---- 1b. 镜面反射视图（与按 2 键的机位一致，便于和光追图对照）----
    {
        RenderOptions opt;
        opt.width = W;
        opt.height = H;
        opt.shading = app.shading;
        opt.enableShadow = app.shadowOn;
        renderShot(app.scene, app.params, hall::STOP_A_EYE, hall::STOP_A2_TARGET, opt,
                   "output/01b_mirror_view.ppm",
                   { "停留点 A 转向镜面墙：光栅化管线的平面反射 pass（半分辨率 + 世界空间裁剪面）",
                     "与 04/05 同机位 CPU 光追的镜面反射结果对照" });
    }

    // ---- 2. 三种着色模式对照 ----
    const ShadingMode modes[3] = { ShadingMode::FLAT, ShadingMode::GOURAUD, ShadingMode::PHONG };
    const char* mname[3] = { "Flat", "Gouraud", "Phong" };
    for (int i = 0; i < 3; ++i) {
        app.shading = modes[i];
        renderApp(app, W, H);
        FrameBuffer fb = app.frame;
        saveFrameWithCaption(fb, sfmt("output/02_shading_%s.ppm", mname[i]).c_str(),
                    { sfmt("着色模式：%s（同一机位、同一场景）", mname[i]) });
    }
    app.shading = ShadingMode::PHONG;

    // ---- 3. 光源深度图（阴影贴图）----
    renderApp(app, W, H);
    {
        FrameBuffer sm = visualizeDepth(app.last.shadowMap);
        saveFrameWithCaption(sm, "output/03_light_depth_map.ppm",
                    { "Shadow Mapping 光源深度图（近亮远暗，640×640）" });
    }

    // ---- 4. 同机位 CPU 光追（含/不含一次间接光）----
    RTScene rt;
    rt.build(app.scene);
    RTParams rtp;
    rtp.lightPos = app.params.lightPos;
    rtp.lightIntensity = app.params.lightIntensity;
    {
        Camera c;
        c.eye = hall::STOP_A_EYE;
        c.target = hall::STOP_A_TARGET;
        auto t0 = std::chrono::high_resolution_clock::now();
        FrameBuffer rt1 = raytraceImage(app.scene, rt, c, hall::RT_W, hall::RT_H, rtp);
        auto t1 = std::chrono::high_resolution_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        RTParams off = rtp;
        off.enableIndirect = false;
        FrameBuffer rt0 = raytraceImage(app.scene, rt, c, hall::RT_W, hall::RT_H, off);

        saveFrameWithCaption(rt1, "output/04_raytrace_indirect_on.ppm",
                    { "CPU 光追（同机位）· 一次间接光：开", sfmt("480×360, %.0f ms", ms) });
        saveFrameWithCaption(rt0, "output/05_raytrace_indirect_off.ppm",
                    { "CPU 光追（同机位）· 一次间接光：关" });
    }

    // ---- 5. 三个对照实验 ----
    runAllExperiments(app.scene, app.assets, app.params, app.route);

    printf("\n[完成] 全部图像已输出到 output/ 目录\n");
    return 0;
}

// ---------------------------------------------------------------------------
//  窗口交互
// ---------------------------------------------------------------------------
#ifdef _WIN32
static App*   g_app = nullptr;
static HWND   g_hwnd = nullptr;
static bool   g_showRaytrace = false;
static bool   g_showDepthMap = false;     // D 键：把光源深度图直接显示在窗口里
// 交互预览渲染分辨率：与窗口客户区一致（900x660），1:1 上屏，不再放大模糊。
// 实测单帧耗时几乎与分辨率无关（固定开销在顶点/裁剪/阴影 pass），
// 所以用原生分辨率既清晰又不额外付费；阴影图用 448 省一点阴影 pass 时间。
static int    g_viewW = hall::VIEW_W;
static int    g_viewH = hall::VIEW_H;
static int    g_viewShadow = hall::SHADOW_SIZE_FAST;

static void presentBuffer(const FrameBuffer& fb)
{
    if (fb.width <= 0) return;
    BITMAPINFO bi;
    ZeroMemory(&bi, sizeof(bi));
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = fb.width;
    bi.bmiHeader.biHeight = -fb.height;
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    bi.bmiHeader.biCompression = BI_RGB;

    static std::vector<unsigned char> buf;
    buf.resize((size_t)fb.width * fb.height * 4);
    for (int i = 0; i < fb.width * fb.height; ++i) {
        const Vec3& c = fb.color[(size_t)i];
        buf[(size_t)i * 4 + 0] = (unsigned char)(std::min(1.0f, std::max(0.0f, c.z)) * 255.0f);
        buf[(size_t)i * 4 + 1] = (unsigned char)(std::min(1.0f, std::max(0.0f, c.y)) * 255.0f);
        buf[(size_t)i * 4 + 2] = (unsigned char)(std::min(1.0f, std::max(0.0f, c.x)) * 255.0f);
        buf[(size_t)i * 4 + 3] = 255;
    }
    RECT rc;
    GetClientRect(g_hwnd, &rc);
    HDC dc = GetDC(g_hwnd);
    SetStretchBltMode(dc, HALFTONE);
    StretchDIBits(dc, 0, 0, rc.right - rc.left, rc.bottom - rc.top,
                  0, 0, fb.width, fb.height, buf.data(), &bi, DIB_RGB_COLORS, SRCCOPY);
    ReleaseDC(g_hwnd, dc);
}

// 交互渲染 + 上屏：D 键打开时改为显示光源深度图（任务书要求“彩色画面和光源深度图都能看”）
static void presentCurrent(App& app)
{
    if (g_showDepthMap) presentBuffer(visualizeDepth(app.last.shadowMap));
    else                presentBuffer(app.frame);
}

static void renderAndPresent(App& app)
{
    renderApp(app, g_viewW, g_viewH, g_viewShadow);
    presentCurrent(app);
}

// ---------------------------------------------------------------------------
//  三个机位预设（1/2/3 键）：fromRoute=true 表示"按路线参数 s 重建相机"
// ---------------------------------------------------------------------------
struct CamPreset {
    Vec3  eye, target;      // fromRoute=false 时用
    float sParam, eyeH;     // 路线参数与眼高
    bool  fromRoute;
    const char* tip;
};

static const CamPreset kPresets[3] = {
    { hall::STOP_A_EYE,  hall::STOP_A_TARGET,  STOP_A_PARAM, 1.60f, false, "停留点 A" },
    { hall::STOP_A_EYE,  hall::STOP_A2_TARGET, STOP_A_PARAM, 1.60f, false, "转向镜面墙" },
    { Vec3(0, 0, 0),     Vec3(0, 0, 0),        0.11f,        0.55f, true,  "低机位（实验一）" },
};

static void applyPreset(App& app, int i)
{
    const CamPreset& pr = kPresets[i];
    app.sParam = pr.sParam;
    app.eyeHeight = pr.eyeH;
    if (pr.fromRoute) app.resetCamFromRoute();
    else { app.cam.eye = pr.eye; app.cam.target = pr.target; }
    printf("[KEY] %d -> %s\n", i + 1, pr.tip);
}

static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp){
    App* app = g_app;
    switch (msg) {
    case WM_KEYDOWN:
        if (!app) break;
        switch (wp) {
        case VK_ESCAPE: PostQuitMessage(0); break;
        case VK_SPACE:
            app->roam = !app->roam;
            printf("[KEY] SPACE -> 自动漫游 %s\n", app->roam ? "开" : "关");
            break;
        case VK_UP:
            app->sParam += 0.006f; app->resetCamFromRoute();
            printf("[KEY] UP -> s=%.3f\n", app->sParam);
            break;
        case VK_DOWN:
            app->sParam -= 0.006f; app->resetCamFromRoute();
            printf("[KEY] DOWN -> s=%.3f\n", app->sParam);
            break;
        case '1': case '2': case '3':
            applyPreset(*app, wp - '1');
            break;
        case 'G':
            app->shading = (app->shading == ShadingMode::FLAT) ? ShadingMode::GOURAUD
                         : (app->shading == ShadingMode::GOURAUD ? ShadingMode::PHONG
                                                                 : ShadingMode::FLAT);
            printf("[KEY] G -> 着色 %s\n",
                   app->shading == ShadingMode::FLAT ? "Flat"
                 : app->shading == ShadingMode::GOURAUD ? "Gouraud" : "Phong");
            break;
        case 'S':
            app->shadowOn = !app->shadowOn;
            printf("[KEY] S -> 阴影 %s\n", app->shadowOn ? "开" : "关");
            break;
        case 'D':
            g_showDepthMap = !g_showDepthMap;
            printf("[KEY] D -> 光源深度图 %s\n", g_showDepthMap ? "显示" : "关闭");
            break;
        case 'B':
            app->params.blockPos = (app->params.blockPos.x < 2.6f)
                                 ? hall::BLOCK_POS_MOVED : hall::BLOCK_POS;
            app->scene = buildScene(app->assets, app->params);
            app->shadowCached = false;          // 场景变了：光源深度图必须重算
            printf("[KEY] B -> 挡光块 x=%.2f\n", app->params.blockPos.x);
            break;
        case 'L': {
            static int li = 0;
            li = (li + 1) % 3;
            const Vec3 lp[3] = { hall::LIGHT_POS,
                                 Vec3(2.8f, 5.2f, 1.2f),
                                 Vec3(-2.4f, 3.2f, 1.0f) };
            app->params.lightPos = lp[li];
            app->scene = buildScene(app->assets, app->params);
            app->shadowCached = false;          // 换灯：光源深度图必须重算
            printf("[KEY] L -> 光源 #%d (%.1f, %.1f, %.1f)\n", li, lp[li].x, lp[li].y, lp[li].z);
            break;
        }
        case 'T': {
            // 同机位光追（低分辨率，直接替换当前画面）
            printf("[RT] 开始同机位光追 ...\n");
            RTScene rt;
            rt.build(app->scene);
            RTParams rtp;
            rtp.lightPos = app->params.lightPos;
            rtp.lightIntensity = app->params.lightIntensity;
            FrameBuffer rtfb = raytraceImage(app->scene, rt, app->cam, 400, 300, rtp);
            g_showRaytrace = true;
            g_app->frame = rtfb;
            presentBuffer(app->frame);          // 立即显示光追结果
            return 0;
        }
        case 'F': {
            ensureDir("output");
            app->frame.savePPM("output/screenshot.ppm");
            pngw::savePNG(app->frame, "output/screenshot.png");
            printf("[OUT] output/screenshot.png\n");
            return 0;
        }
        default: break;
        }
        // 关键修复：任何状态改变的按键都要"重新渲染 + 立即上屏"，
        // 否则只会重画旧帧，看起来像按键没反应（此前只有空格能用就是这个原因）
        renderAndPresent(*app);
        return 0;

    case WM_ERASEBKGND:
        return 1;                       // 背景由渲染结果覆盖，避免闪白

    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(hwnd, &ps);
        (void)dc;
        EndPaint(hwnd, &ps);
        if (app && app->frame.width > 0) presentCurrent(*app);
        return 0;
    }
    case WM_SIZE:
        InvalidateRect(hwnd, nullptr, FALSE);
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProc(hwnd, msg, wp, lp);
}

static int runWindow(App& app)
{
    g_app = &app;
    WNDCLASSA wc;
    ZeroMemory(&wc, sizeof(wc));
    wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandle(nullptr);
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = "MiniExhibitionWnd";
    RegisterClassA(&wc);

    RECT rc = { 0, 0, 900, 660 };
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
    g_hwnd = CreateWindowA("MiniExhibitionWnd", "MiniExhibition",
                           WS_OVERLAPPEDWINDOW, 80, 40,
                           rc.right - rc.left, rc.bottom - rc.top,
                           nullptr, nullptr, wc.hInstance, nullptr);
    if (!g_hwnd) { printf("创建窗口失败\n"); return -1; }
    SetWindowTextW(g_hwnd, L"迷你三维展厅 · 经典几何藏品展");
    ShowWindow(g_hwnd, SW_SHOW);
    UpdateWindow(g_hwnd);

    printf("窗口已打开：空格自动漫游 / 1 停留点A / 2 镜面墙 / 3 低机位 / G 着色 / S 阴影 / B 挡光块 / L 光源 / D 光源深度图 / T 光追 / F 截图 / Esc 退出\n");
    printf("交互预览渲染 %dx%d，与窗口客户区 1:1 上屏（不再放大模糊）；--capture 出图为 900x660\n", g_viewW, g_viewH);

    app.cam.eye = hall::STOP_A_EYE;
    app.cam.target = hall::STOP_A_TARGET;
    renderAndPresent(app);

    MSG msg;
    DWORD last = GetTickCount();
    while (true) {
        while (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) return 0;
            TranslateMessage(&msg);
            DispatchMessage(&msg);
        }
        const DWORD now = GetTickCount();
        const DWORD dt = now - last;
        if (app.roam && dt >= 33) {
            last = now;
            // 匀速推进：用固定每帧步长，而不是按真实 dt 累积。
            // 渲染一帧耗时 275~501ms 且忽快忽慢，按 dt 累积会让 sParam 步进
            // 忽大忽小，表现为位置一顿一顿/微瞬移。固定步长保证全程匀速连续。
            app.sParam += 0.0012f;
            if (app.sParam >= 1.0f) app.sParam -= 1.0f;   // 环线闭合取模
            app.resetCamFromRoute();
            renderAndPresent(app);
        }
        else {
            MsgWaitForMultipleObjects(0, nullptr, FALSE, 20, QS_ALLINPUT);
        }
    }
}
#else
static int runWindow(App&) { return 0; }
#endif

// ---------------------------------------------------------------------------
//  入口
// ---------------------------------------------------------------------------
int main(int argc, char** argv)
{
#ifdef _WIN32
    SetConsoleOutputCP(65001);      // 控制台按 UTF-8 输出，避免中文乱码
    setvbuf(stdout, nullptr, _IONBF, 0);   // 无缓冲：重定向时也能实时看到进度
#endif
    std::string assetsDir = "assets";
    std::string mode = "window";
    int platformSamples = 34;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--capture") mode = "capture";
        else if (a == "--info") mode = "info";
        else if (a == "--assets" && i + 1 < argc) assetsDir = argv[++i];
        else if (a == "--platform" && i + 1 < argc) platformSamples = atoi(argv[++i]);
    }

    App app;
    app.platformSamples = platformSamples;

    if (!loadSceneAssets(assetsDir, app.assets, platformSamples)) {
        printf("资源加载失败，请确认 assets/ 下存在 stanford-bunny.obj / teapot.obj / armadillo.obj\n");
        return 1;
    }
    if (mode == "info") { printModelInfo(app.assets); return 0; }

    app.params.platformSamples = platformSamples;
    app.route = makeLoopRoute(8.4f, 1.70f);
    app.scene = buildScene(app.assets, app.params);
    printf("[SCENE] 三角形总数 = %d, 材质分组 = %d\n",
           (int)app.scene.triMat.size(), (int)app.scene.batches.size());

    if (mode == "capture") return runCapture(app);
    return runWindow(app);
}
