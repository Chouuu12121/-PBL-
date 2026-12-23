#pragma once
// ===========================================================================
//  scene.h —— 展厅场景装配、程序化纹理、光栅化渲染入口
//  负责人：① 顾光辉（模型摆放 / 变换 / 场景装配）
//          ③ 陈煜坤（材质表、程序化大理石纹理、地面网格 UV 平铺）
//          ④ 金毅洋（光源 / 挡光块 / 阴影 pass 的两趟渲染流程）
//
//  【模块说明】
//  输入：SceneAssets（3 件 OBJ + 展台曲面 + 纹理）、SceneParams
//        （光源位置/强度、挡光块位置、茶壶位置、展台采样密度）
//  输出：Scene{世界空间三角形数组 + 每三角形材质号 + 材质表}；
//        renderScene() 产出 RenderResult{颜色帧缓冲、光源深度图、
//        view/proj/lightVP 矩阵}——供 2D 叠加与 CPU 光追共用
//  关键函数（删除后应能独立重写）：
//    makeMarbleTexture() —— 多层正弦叠加生成大理石纹 + 瓷砖缝
//    addFloorGrid()      —— 接影面分块网格，UV 按世界坐标平铺
//    addBox()/addQuad()  —— 程序生成立方体（挡光块）与墙面四边形
//    buildScene()        —— 按"材质批次"装配全部几何（triMat 与 batch 对齐）
//    renderScene()       —— 阴影 pass（光源视角正交投影、depthOnly）+
//                           主 pass（相机透视投影、Blinn-Phong+纹理+阴影）
//  场景要素（对照任务书）：
//    3 个 OBJ 展品：斯坦福兔子 #1 / 犹他茶壶 #2 / 犰狳 #3
//    1 块自由曲面：中央 B 样条穹顶展台（程序生成，不可下载）
//    1 块带纹理接影面：大理石纹理地面 floor
//    1 个可移动挡光物：挡光块 block
//    1 盏可调点光源：light（产生阴影图）
//    1 面镜面墙：mirror（CPU 光追里显示镜面反射）
// ===========================================================================
#include "CGPipeline.h"
#include "bspline.h"
#include "obj_loader.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
//  展厅布局常量（实验一/二/三 的机位、物体位置都依赖这些常量）
// ---------------------------------------------------------------------------
namespace hall
{
const float FLOOR_HALF = 10.0f;      // 地面 x,z ∈ [-10,10]
const float WALL_H     = 6.0f;       // 墙高
const float MIRROR_X   = 9.52f;      // 镜面墙所在 x

// 展品底部中心位置
const Vec3 BUNNY_BASE(-3.60f, 0.0f, -2.80f);   // #1 斯坦福兔子（视野外物体，E3 用）
const Vec3 TEAPOT_BASE(6.00f, 0.0f, 2.40f);    // #2 犹他茶壶（较近的反射目标，E3 用）
const Vec3 TEAPOT_MOVED(1.60f, 0.0f, 7.60f);   // E3 中移开后茶壶的位置

// 停留观察点 A：相机位姿（漫游与光追共用）
const Vec3 STOP_A_EYE(4.794f, 1.70f, 6.897f);
const Vec3 STOP_A_TARGET(0.00f, 0.95f, -0.30f);   // 朝展台看（E2 用）
const Vec3 STOP_A2_TARGET(9.52f, 1.45f, 4.33f);   // 同一驻足点，镜头转向镜面墙（E3 用）

// 光源 / 挡光块
const Vec3 LIGHT_POS(-3.00f, 4.60f, 5.00f);       // 相机左前上方的吊灯
const Vec3 LIGHT_TARGET(0.50f, 0.60f, 1.00f);     // 光源朝向（阴影 pass 的正交轴）
const Vec3 BLOCK_POS(2.00f, 0.65f, 4.00f);        // 初始位置（投出阴影）
const Vec3 BLOCK_POS_MOVED(3.60f, 0.65f, 4.00f);  // 沿 +x 平移后（阴影离开观察点）
const Vec3 BLOCK_HALF(0.28f, 0.65f, 0.28f);       // 细高挡光柱，阴影清楚且不被自身遮住
} // namespace hall

// ---------------------------------------------------------------------------
//  材质
// ---------------------------------------------------------------------------
enum MaterialId {
    MAT_FLOOR = 0,     // 纹理地面（接影面）
    MAT_PLATFORM,      // B 样条展台
    MAT_BUNNY,         // #1
    MAT_TEAPOT,        // #2
    MAT_ARMADILLO,     // #3
    MAT_BLOCK,         // 挡光块
    MAT_WALL,          // 普通墙面
    MAT_MIRROR,        // 镜面墙
    MAT_COUNT
};

inline const char* materialName(int m)
{
    static const char* names[MAT_COUNT] = {
        "floor", "platform", "bunny#1", "teapot#2", "armadillo#3",
        "block", "wall", "mirror"
    };
    return (m >= 0 && m < MAT_COUNT) ? names[m] : "unknown";
}

struct Material {
    Vec3 albedo{ 0.8f, 0.8f, 0.8f };
    int  texture = -1;        // 纹理下标，-1 表示纯色
    float reflectivity = 0.0f;// 光追里的镜面反射比例
    float shininess = 64.0f;  // 光栅化高光指数
};

// ---------------------------------------------------------------------------
//  资源：三件 OBJ + 展台曲面 + 程序化地面纹理（只加载一次）
// ---------------------------------------------------------------------------
struct SceneAssets {
    MeshData bunny, teapot, armadillo;
    BSplineSurface platform;
    Texture2D floorTex;
    bool ok = false;
};

// 程序化大理石纹理（不依赖任何图片文件，任务书允许程序生成）
inline Texture2D makeMarbleTexture(int size)
{
    Texture2D tex(size, size);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const float u = (float)x / (float)size;
            const float v = (float)y / (float)size;

            // 用几层正弦叠加近似大理石纹脉
            float t = 0.0f, amp = 1.0f, f = 2.3f;
            for (int o = 0; o < 5; ++o) {
                t += amp * std::sin(CG_PI * 2.0f * (u * f + 0.55f * std::sin(v * f * 1.6f) + 0.21f * o));
                amp *= 0.52f;
                f *= 1.87f;
            }
            const float vein = 0.5f + 0.5f * std::sin(t * 1.6f + v * 3.0f);
            const float k = std::pow(vein, 0.65f);
            Vec3 light(0.79f, 0.80f, 0.81f);
            Vec3 dark(0.52f, 0.54f, 0.58f);
            Vec3 c = dark * (1.0f - k) + light * k;

            // 瓷砖缝：每 1/4 贴图一条暗缝
            auto seam = [](float s) {
                const float k = s * 4.0f - std::floor(s * 4.0f);
                return (k < 0.012f || k > 0.988f) ? 1.0f : 0.0f;
            };
            const float g = std::max(seam(u), seam(v));
            c = c * (1.0f - 0.45f * g);
            tex.pixels[(size_t)y * size + x] = c;
        }
    return tex;
}

inline bool loadSceneAssets(const std::string& dir, SceneAssets& a, int platformSamples)
{
    printf("[ASSETS] 模型目录: %s\n", dir.c_str());
    const bool b1 = loadOBJ(dir + "/stanford-bunny.obj", a.bunny);
    const bool b2 = loadOBJ(dir + "/teapot.obj", a.teapot);
    const bool b3 = loadOBJ(dir + "/armadillo.obj", a.armadillo);
    printf("[ASSETS] bunny tris=%d  teapot tris=%d  armadillo tris=%d\n",
           a.bunny.triCount(), a.teapot.triCount(), a.armadillo.triCount());

    a.platform = makePlatformSurface();
    a.floorTex = makeMarbleTexture(256);
    (void)platformSamples;
    a.ok = b1 && b2 && b3;
    return a.ok;
}

// ---------------------------------------------------------------------------
//  场景参数（实验通过改这里的单变量来对照）
// ---------------------------------------------------------------------------
struct SceneParams {
    Vec3  lightPos{ hall::LIGHT_POS };
    Vec3  lightTarget{ hall::LIGHT_TARGET };
    float lightIntensity = 3.2f;
    Vec3  blockPos{ hall::BLOCK_POS };
    Vec3  teapotBase{ hall::TEAPOT_BASE };
    bool  showBlock = true;
    int   platformSamples = 34;      // 自由曲面采样密度（可调）
};

// ---------------------------------------------------------------------------
//  场景：世界空间三角形集合 + 材质分组
// ---------------------------------------------------------------------------
struct Scene {
    std::vector<Vertex> tris;         // 每 3 个顶点一个三角形
    std::vector<int>    triMat;       // 每个三角形的材质号（光追用）
    std::vector<Material> mats;
    std::vector<Texture2D> textures;

    struct Batch { int mat; size_t begin, count; };
    std::vector<Batch> batches;

    BSplineSurface platform;
    float platformTopY = 1.0f;
    Vec3  blockCenter{ hall::BLOCK_POS };

    void beginBatch(int mat)
    {
        Batch b{ mat, tris.size(), 0 };
        batches.push_back(b);
    }
    void endBatch()
    {
        Batch& b = batches.back();
        b.count = tris.size() - b.begin;
        const int nTri = (int)(b.count / 3);
        for (int i = 0; i < nTri; ++i) triMat.push_back(b.mat);
    }
};

// 立方体（面法向独立，用于挡光块）
inline void addBox(std::vector<Vertex>& out, const Vec3& c, const Vec3& h, const Vec3& color)
{
    auto face = [&](const Vec3& n, const Vec3& a, const Vec3& b, const Vec3& d, const Vec3& e) {
        out.push_back(Vertex{ a, n, Vec2(0, 0), color });
        out.push_back(Vertex{ b, n, Vec2(1, 0), color });
        out.push_back(Vertex{ d, n, Vec2(1, 1), color });
        out.push_back(Vertex{ a, n, Vec2(0, 0), color });
        out.push_back(Vertex{ d, n, Vec2(1, 1), color });
        out.push_back(Vertex{ e, n, Vec2(0, 1), color });
    };
    const Vec3 p000(c.x - h.x, c.y - h.y, c.z - h.z), p111(c.x + h.x, c.y + h.y, c.z + h.z);
    face(Vec3(1, 0, 0),  Vec3(p111.x, p000.y, p000.z), Vec3(p111.x, p111.y, p000.z), Vec3(p111.x, p111.y, p111.z), Vec3(p111.x, p000.y, p111.z));
    face(Vec3(-1, 0, 0), Vec3(p000.x, p000.y, p111.z), Vec3(p000.x, p111.y, p111.z), Vec3(p000.x, p111.y, p000.z), Vec3(p000.x, p000.y, p000.z));
    face(Vec3(0, 1, 0),  Vec3(p000.x, p111.y, p000.z), Vec3(p000.x, p111.y, p111.z), Vec3(p111.x, p111.y, p111.z), Vec3(p111.x, p111.y, p000.z));
    face(Vec3(0, -1, 0), Vec3(p000.x, p000.y, p111.z), Vec3(p000.x, p000.y, p000.z), Vec3(p111.x, p000.y, p000.z), Vec3(p111.x, p000.y, p111.z));
    face(Vec3(0, 0, 1),  Vec3(p000.x, p000.y, p111.z), Vec3(p111.x, p000.y, p111.z), Vec3(p111.x, p111.y, p111.z), Vec3(p000.x, p111.y, p111.z));
    face(Vec3(0, 0, -1), Vec3(p111.x, p000.y, p000.z), Vec3(p000.x, p000.y, p000.z), Vec3(p000.x, p111.y, p000.z), Vec3(p111.x, p111.y, p000.z));
}

// 四边形（墙）
inline void addQuad(std::vector<Vertex>& out, const Vec3& a, const Vec3& b,
                    const Vec3& c, const Vec3& d, const Vec3& color, Vec2 uvScale = Vec2(1, 1))
{
    const Vec3 n = (b - a).cross(c - a).normalize();
    const Vec3 n2 = n.dot((c - a).cross(d - a)) > 0.0f ? n : -n;
    out.push_back(Vertex{ a, n2, Vec2(0, 0), color });
    out.push_back(Vertex{ b, n2, Vec2(uvScale.x, 0), color });
    out.push_back(Vertex{ c, n2, Vec2(uvScale.x, uvScale.y), color });
    out.push_back(Vertex{ a, n2, Vec2(0, 0), color });
    out.push_back(Vertex{ c, n2, Vec2(uvScale.x, uvScale.y), color });
    out.push_back(Vertex{ d, n2, Vec2(0, uvScale.y), color });
}

// 程序化地面网格（接影面）：分成 NxN 个四边形，UV 按世界坐标平铺
inline void addFloorGrid(std::vector<Vertex>& out, float half, int n, float uvPerUnit)
{
    const Vec3 color(1, 1, 1);
    const Vec3 nUp(0, 1, 0);
    auto emit = [&](float x, float z) {
        out.push_back(Vertex{ Vec3(x, 0, z), nUp, Vec2(x * uvPerUnit, z * uvPerUnit), color });
    };
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            const float x0 = -half + 2.0f * half * i / n, x1 = -half + 2.0f * half * (i + 1) / n;
            const float z0 = -half + 2.0f * half * j / n, z1 = -half + 2.0f * half * (j + 1) / n;
            emit(x0, z0); emit(x0, z1); emit(x1, z1);
            emit(x0, z0); emit(x1, z1); emit(x1, z0);
        }
}

// ---------------------------------------------------------------------------
//  装配整个场景
// ---------------------------------------------------------------------------
inline Scene buildScene(const SceneAssets& assets, const SceneParams& p)
{
    Scene sc;
    sc.platform = assets.platform;
    sc.textures.push_back(assets.floorTex);

    sc.mats.resize(MAT_COUNT);
    sc.mats[MAT_FLOOR].albedo = Vec3(0.92f, 0.92f, 0.93f);
    sc.mats[MAT_FLOOR].texture = 0;
    sc.mats[MAT_FLOOR].shininess = 96.0f;
    sc.mats[MAT_FLOOR].reflectivity = 0.10f;

    sc.mats[MAT_PLATFORM].albedo = Vec3(0.62f, 0.60f, 0.56f);
    sc.mats[MAT_PLATFORM].shininess = 24.0f;
    sc.mats[MAT_BUNNY].albedo = Vec3(0.88f, 0.74f, 0.52f);
    sc.mats[MAT_BUNNY].shininess = 48.0f;
    sc.mats[MAT_TEAPOT].albedo = Vec3(0.90f, 0.91f, 0.93f);
    sc.mats[MAT_TEAPOT].shininess = 96.0f;
    sc.mats[MAT_ARMADILLO].albedo = Vec3(0.55f, 0.60f, 0.66f);
    sc.mats[MAT_ARMADILLO].shininess = 40.0f;
    sc.mats[MAT_BLOCK].albedo = Vec3(0.78f, 0.36f, 0.28f);
    sc.mats[MAT_BLOCK].shininess = 20.0f;
    sc.mats[MAT_WALL].albedo = Vec3(0.62f, 0.66f, 0.71f);
    sc.mats[MAT_WALL].shininess = 12.0f;
    sc.mats[MAT_MIRROR].albedo = Vec3(0.24f, 0.27f, 0.32f);
    sc.mats[MAT_MIRROR].shininess = 320.0f;
    sc.mats[MAT_MIRROR].reflectivity = 0.88f;

    // ---- 地面（纹理接影面）----
    sc.beginBatch(MAT_FLOOR);
    addFloorGrid(sc.tris, hall::FLOOR_HALF, 20, 1.0f / 3.0f);
    sc.endBatch();

    // ---- 四周墙 ----
    sc.beginBatch(MAT_WALL);
    {
        const float h = hall::WALL_H, f = hall::FLOOR_HALF;
        const Vec3 c = sc.mats[MAT_WALL].albedo;
        addQuad(sc.tris, Vec3(-f, 0, -f), Vec3(-f, h, -f), Vec3(-f, h, f), Vec3(-f, 0, f), c); // 左墙
        addQuad(sc.tris, Vec3(f, 0, -f), Vec3(f, 0, f), Vec3(f, h, f), Vec3(f, h, -f), c);     // 右墙（镜面后）
        addQuad(sc.tris, Vec3(-f, 0, -f), Vec3(f, 0, -f), Vec3(f, h, -f), Vec3(-f, h, -f), c); // 后墙
        addQuad(sc.tris, Vec3(-f, 0, f), Vec3(-f, h, f), Vec3(f, h, f), Vec3(f, 0, f), c);     // 前墙
        addQuad(sc.tris, Vec3(-f, h, -f), Vec3(f, h, -f), Vec3(f, h, f), Vec3(-f, h, f), c);   // 天花板
    }
    sc.endBatch();

    // ---- 镜面墙（右墙上的一块抛光面板 + 深色画框，供光追显示镜面反射）----
    sc.beginBatch(MAT_WALL);
    addQuad(sc.tris, Vec3(9.60f, 0.05f, -4.60f), Vec3(9.60f, 0.05f, 5.60f),
            Vec3(9.60f, 4.20f, 5.60f), Vec3(9.60f, 4.20f, -4.60f),
            Vec3(0.28f, 0.30f, 0.34f));
    sc.endBatch();

    sc.beginBatch(MAT_MIRROR);
    {
        const float x = hall::MIRROR_X;
        addQuad(sc.tris, Vec3(x, 0.25f, -4.30f), Vec3(x, 0.25f, 5.30f),
                Vec3(x, 4.00f, 5.30f), Vec3(x, 4.00f, -4.30f), sc.mats[MAT_MIRROR].albedo);
    }
    sc.endBatch();

    // ---- 中央 B 样条展台（自由曲面）----
    sc.platformTopY = assets.platform.eval01(0.5f, 0.5f).y;
    sc.beginBatch(MAT_PLATFORM);
    assets.platform.buildMesh(p.platformSamples, p.platformSamples,
                              sc.mats[MAT_PLATFORM].albedo, sc.tris);
    assets.platform.buildSkirt(p.platformSamples, p.platformSamples,
                               sc.mats[MAT_PLATFORM].albedo, sc.tris);
    sc.endBatch();

    // ---- 展品 #1 兔子 ----
    sc.beginBatch(MAT_BUNNY);
    bakeMesh(assets.bunny, placeMesh(assets.bunny, hall::BUNNY_BASE, 1.50f, 28.0f),
             sc.mats[MAT_BUNNY].albedo, sc.tris);
    sc.endBatch();

    // ---- 展品 #2 茶壶 ----
    sc.beginBatch(MAT_TEAPOT);
    bakeMesh(assets.teapot, placeMesh(assets.teapot, p.teapotBase, 1.80f, -35.0f),
             sc.mats[MAT_TEAPOT].albedo, sc.tris);
    sc.endBatch();

    // ---- 展品 #3 犰狳（摆在自由曲面展台上）----
    sc.beginBatch(MAT_ARMADILLO);
    bakeMesh(assets.armadillo,
             placeMesh(assets.armadillo, Vec3(0.0f, sc.platformTopY - 0.06f, 0.0f), 1.15f, 155.0f),
             sc.mats[MAT_ARMADILLO].albedo, sc.tris);
    sc.endBatch();

    // ---- 可移动挡光块 ----
    if (p.showBlock) {
        sc.blockCenter = p.blockPos;
        sc.beginBatch(MAT_BLOCK);
        addBox(sc.tris, p.blockPos, hall::BLOCK_HALF, sc.mats[MAT_BLOCK].albedo);
        sc.endBatch();
    }
    return sc;
}

// ---------------------------------------------------------------------------
//  相机 / 渲染
// ---------------------------------------------------------------------------
struct Camera {
    Vec3 eye{ 0, 1.6f, 7.0f };
    Vec3 target{ 0, 1.0f, 0 };
    Vec3 up{ 0, 1, 0 };
    float fovy = 52.0f;
    float nearZ = 0.10f;      // 近裁剪面（实验一的关键参数）
    float farZ = 90.0f;
};

struct RenderOptions {
    int width = 800;
    int height = 600;
    ShadingMode shading = ShadingMode::PHONG;
    bool enableShadow = true;
    Vec3 ambient{ 0.24f, 0.25f, 0.29f };
    int shadowSize = 640;
    Vec3 clearColor{ 0.055f, 0.06f, 0.075f };
};

struct RenderResult {
    FrameBuffer fb;
    FrameBuffer shadowMap;
    Mat4 view, proj, lightVP;
    Camera cam;
    int shadowSize = 0;
};

inline RenderResult renderScene(const Scene& sc, const Camera& cam,
                                const SceneParams& p, const RenderOptions& opt)
{
    RenderResult R;
    R.cam = cam;
    R.fb.resize(opt.width, opt.height);
    R.fb.clear(opt.clearColor);
    R.fb.clearDepth(1.0f);

    // ---- 阴影 pass：光源视角的正交投影 ----
    const int ss = opt.shadowSize;
    R.shadowSize = ss;
    R.shadowMap.resize(ss, ss);
    R.shadowMap.clearDepth(1.0f);
    R.shadowMap.clear(Vec3(0, 0, 0));

    const Mat4 lightView = lookAt(p.lightPos, p.lightTarget, Vec3(0, 1, 0));
    const Mat4 lightProj = ortho(-13.0f, 13.0f, -13.0f, 13.0f, 0.4f, 34.0f);
    R.lightVP = lightProj * lightView;
    {
        RenderState st;
        st.depthOnly = true;
        Pipeline pipe(R.shadowMap, st);
        for (const Scene::Batch& b : sc.batches) {
            Uniforms u;
            u.view = lightView;
            u.projection = lightProj;
            u.cameraPos = p.lightPos;
            u.lightVP = R.lightVP;
            u.enableShadow = false;
            std::vector<Vertex> verts(sc.tris.begin() + b.begin, sc.tris.begin() + b.begin + b.count);
            pipe.renderDrawCall(verts, PrimitiveType::TRIANGLES, u);
        }
    }

    // ---- 主 pass ----
    R.view = lookAt(cam.eye, cam.target, cam.up);
    R.proj = perspective(cam.fovy, (float)opt.width / (float)opt.height, cam.nearZ, cam.farZ);
    {
        RenderState st;
        st.depthTest = true;
        Pipeline pipe(R.fb, st);
        for (const Scene::Batch& b : sc.batches) {
            const Material& m = sc.mats[b.mat];
            Uniforms u;
            u.view = R.view;
            u.projection = R.proj;
            u.cameraPos = cam.eye;
            u.ambient = opt.ambient;
            Light L;
            L.position = p.lightPos;
            L.color = Vec3(1.0f, 0.96f, 0.90f);
            L.intensity = p.lightIntensity;
            u.lights.push_back(L);
            u.shading = opt.shading;
            u.shininess = m.shininess;
            u.texture = (m.texture >= 0) ? &sc.textures[m.texture] : nullptr;
            u.lightVP = R.lightVP;
            u.shadowMap = &R.shadowMap;
            // 墙面不参与阴影接收：大面积掠射面用阴影图容易产生自阴影条纹，
            // 而本场景中墙面也不承担展示投影的任务，直接关闭更干净
            u.enableShadow = opt.enableShadow && (b.mat != MAT_WALL);
            u.shadowBias = 0.005f;
            u.normalBias = 0.08f;

            std::vector<Vertex> verts(sc.tris.begin() + b.begin, sc.tris.begin() + b.begin + b.count);
            pipe.renderDrawCall(verts, PrimitiveType::TRIANGLES, u);
        }
    }
    return R;
}
