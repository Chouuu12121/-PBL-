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
    MAT_WALL,          // 普通墙面（第二张纹理：竖砖纹）
    MAT_CEILING,       // 天花板（纯色：贴图在掠射角下会剧烈走样，保持素色）
    MAT_MIRROR,        // 镜面墙
    MAT_FRAME,         // 镜面的深色画框（纯色，不占用砖纹）
    MAT_COUNT
};

inline const char* materialName(int m)
{
    static const char* names[MAT_COUNT] = {
        "floor", "platform", "bunny#1", "teapot#2", "armadillo#3",
        "block", "wall", "ceiling", "mirror", "frame"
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
    Texture2D floorTex;      // 纹理 0：大理石地面
    Texture2D wallTex;       // 纹理 1：竖砖墙面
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

// 程序化竖砖墙面纹理（第二张贴图）：错缝排列的砖块 + 灰缝 + 颗粒噪声
// 与地面的大理石纹理一起满足任务书"至少两张纹理"的要求
inline Texture2D makeBrickTexture(int size)
{
    Texture2D tex(size, size);
    const int rows = 6, cols = 4;                 // 一张贴图内 4 列 6 行砖
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const float u = (float)x / (float)size;
            const float v = (float)y / (float)size;

            const int row = (int)std::floor(v * (float)rows);
            const float rowF = v * (float)rows - (float)row;
            const float shift = (row & 1) ? 0.5f : 0.0f;      // 隔行错缝半块
            const float uu = u * (float)cols + shift;
            const float colF = uu - std::floor(uu);

            // 灰缝：水平缝较宽，竖直缝稍窄
            const float mh = 0.045f, mv = 0.030f;
            const bool seam = (rowF < mh || rowF > 1.0f - mh ||
                               colF < mv || colF > 1.0f - mv);

            // 每块砖一个固定色相扰动（用行号/列号做哈希，保证可复现）
            const int col = (int)std::floor(uu);
            const float hsh = std::sin((float)(row * 37 + col * 91) * 12.9898f) * 43758.5453f;
            const float rnd = hsh - std::floor(hsh);
            const float grain = 0.5f + 0.5f * std::sin(x * 0.9f + y * 1.7f);

            Vec3 brick(0.55f + 0.12f * rnd, 0.33f + 0.07f * rnd, 0.27f + 0.05f * rnd);
            brick = brick * (0.92f + 0.14f * grain);
            const Vec3 mortarCol(0.70f, 0.69f, 0.66f);
            tex.pixels[(size_t)y * size + x] = seam ? mortarCol : brick;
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
    a.wallTex = makeBrickTexture(256);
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

    struct Batch {
        int mat;
        size_t begin, count;
        Vec3 bmin{ 0, 0, 0 }, bmax{ 0, 0, 0 };   // 世界空间 AABB（主 pass 视锥粗剔除用）
    };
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
        // 记下该批次的世界空间包围盒（视锥粗剔除只需要 6 次点积）
        if (b.count > 0) {
            b.bmin = b.bmax = tris[b.begin].position;
            for (size_t i = b.begin; i < b.begin + b.count; ++i) {
                const Vec3& q = tris[i].position;
                b.bmin = Vec3(std::min(b.bmin.x, q.x), std::min(b.bmin.y, q.y),
                              std::min(b.bmin.z, q.z));
                b.bmax = Vec3(std::max(b.bmax.x, q.x), std::max(b.bmax.y, q.y),
                              std::max(b.bmax.z, q.z));
            }
        }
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
    sc.textures.push_back(assets.floorTex);   // 纹理 0：大理石地面
    sc.textures.push_back(assets.wallTex);    // 纹理 1：竖砖墙面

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
    sc.mats[MAT_WALL].texture = 1;            // 第二张纹理：竖砖纹
    sc.mats[MAT_WALL].shininess = 12.0f;
    sc.mats[MAT_CEILING].albedo = Vec3(0.48f, 0.50f, 0.54f);
    sc.mats[MAT_CEILING].shininess = 8.0f;
    sc.mats[MAT_MIRROR].albedo = Vec3(0.24f, 0.27f, 0.32f);
    sc.mats[MAT_MIRROR].shininess = 320.0f;
    sc.mats[MAT_MIRROR].reflectivity = 0.88f;
    sc.mats[MAT_FRAME].albedo = Vec3(0.28f, 0.30f, 0.34f);
    sc.mats[MAT_FRAME].shininess = 40.0f;

    // ---- 地面（纹理接影面）----
    // 网格密度 20×20 是实验一的基准（参考边的裁剪参数 t 由该网格决定，不能随意改）
    sc.beginBatch(MAT_FLOOR);
    addFloorGrid(sc.tris, hall::FLOOR_HALF, 20, 1.0f / 3.0f);
    sc.endBatch();

    // ---- 四周墙（UV 按墙面尺寸平铺砖纹：8×2.5）----
    sc.beginBatch(MAT_WALL);
    {
        const float h = hall::WALL_H, f = hall::FLOOR_HALF;
        const Vec3 c = sc.mats[MAT_WALL].albedo;
        const Vec2 uvWall(8.0f, 2.5f);
        addQuad(sc.tris, Vec3(-f, 0, -f), Vec3(-f, h, -f), Vec3(-f, h, f), Vec3(-f, 0, f), c, uvWall); // 左墙
        addQuad(sc.tris, Vec3(f, 0, -f), Vec3(f, 0, f), Vec3(f, h, f), Vec3(f, h, -f), c, uvWall);     // 右墙（镜面后）
        addQuad(sc.tris, Vec3(-f, 0, -f), Vec3(f, 0, -f), Vec3(f, h, -f), Vec3(-f, h, -f), c, uvWall); // 后墙
        addQuad(sc.tris, Vec3(-f, 0, f), Vec3(-f, h, f), Vec3(f, h, f), Vec3(f, 0, f), c, uvWall);     // 前墙
    }
    sc.endBatch();

    // ---- 天花板（素色，避免砖纹在掠射角下的走样）----
    sc.beginBatch(MAT_CEILING);
    addQuad(sc.tris, Vec3(-hall::FLOOR_HALF, hall::WALL_H, -hall::FLOOR_HALF),
            Vec3(hall::FLOOR_HALF, hall::WALL_H, -hall::FLOOR_HALF),
            Vec3(hall::FLOOR_HALF, hall::WALL_H, hall::FLOOR_HALF),
            Vec3(-hall::FLOOR_HALF, hall::WALL_H, hall::FLOOR_HALF),
            sc.mats[MAT_CEILING].albedo);
    sc.endBatch();

    // ---- 镜面墙（右墙上的一块抛光面板 + 深色画框，供光追显示镜面反射）----
    sc.beginBatch(MAT_FRAME);
    addQuad(sc.tris, Vec3(9.60f, 0.05f, -4.60f), Vec3(9.60f, 0.05f, 5.60f),
            Vec3(9.60f, 4.20f, 5.60f), Vec3(9.60f, 4.20f, -4.60f),
            sc.mats[MAT_FRAME].albedo);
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

    // 【性能优化，不要求重写】复用上一帧的光源深度图：
    // 相机在动但灯/挡光块没变时，光源视角的深度图与上一帧完全一样，不必重算
    const FrameBuffer* shadowSource = nullptr;
};

struct RenderResult {
    FrameBuffer fb;
    FrameBuffer shadowMap;
    Mat4 view, proj, lightVP;
    Camera cam;
    int shadowSize = 0;
};

// ---------------------------------------------------------------------------
//  视锥粗剔除（性能优化，不要求重写）
//  从 projection*view 的 4 行直接取 6 个平面（内侧满足 a·p + d >= 0），
//  再用批次的 AABB 做 6 次点积判断——整批在视锥外就整批跳过顶点处理
// ---------------------------------------------------------------------------
struct ViewFrustum {
    Vec4 plane[6];      // 左 右 下 上 近 远
};

inline ViewFrustum makeFrustum(const Mat4& vp)
{
    const Vec4 r0(vp.m[0][0], vp.m[0][1], vp.m[0][2], vp.m[0][3]);
    const Vec4 r1(vp.m[1][0], vp.m[1][1], vp.m[1][2], vp.m[1][3]);
    const Vec4 r2(vp.m[2][0], vp.m[2][1], vp.m[2][2], vp.m[2][3]);
    const Vec4 r3(vp.m[3][0], vp.m[3][1], vp.m[3][2], vp.m[3][3]);
    ViewFrustum f;
    f.plane[0] = r3 + r0;   // 左：x >= -w
    f.plane[1] = r3 - r0;   // 右：x <=  w
    f.plane[2] = r3 + r1;   // 下：y >= -w
    f.plane[3] = r3 - r1;   // 上：y <=  w
    f.plane[4] = r3 + r2;   // 近：z >= -w
    f.plane[5] = r3 - r2;   // 远：z <=  w
    return f;
}

inline bool aabbInFrustum(const ViewFrustum& f, const Vec3& mn, const Vec3& mx)
{
    for (int i = 0; i < 6; ++i) {
        const Vec4& pl = f.plane[i];
        // 取 AABB 在该平面法向上最"正"的角点；连它都在平面外，整盒必在外
        const Vec3 q(pl.x >= 0.0f ? mx.x : mn.x,
                     pl.y >= 0.0f ? mx.y : mn.y,
                     pl.z >= 0.0f ? mx.z : mn.z);
        if (pl.x * q.x + pl.y * q.y + pl.z * q.z + pl.w < 0.0f) return false;
    }
    return true;
}

// 镜面墙中心（世界坐标）：反射 pass 用它判断镜面是否落在当前画面里
inline Vec3 mirrorCenterWorld()
{
    return Vec3(hall::MIRROR_X, 2.1f, 0.5f);
}

// ---------------------------------------------------------------------------
//  主 pass / 反射 pass 共用的 uniform 组装（材质、灯、阴影图、纹理）
// ---------------------------------------------------------------------------
inline Uniforms makeBatchUniforms(const Scene& sc, const Scene::Batch& b, const SceneParams& p,
                                  const RenderOptions& opt, const RenderResult& R,
                                  const Mat4& view, const Mat4& proj, const Vec3& eye)
{
    const Material& m = sc.mats[b.mat];
    Uniforms u;
    u.view = view;
    u.projection = proj;
    u.cameraPos = eye;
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
    // 墙面/天花板不参与阴影接收：大面积掠射面用阴影图容易产生自阴影条纹，
    // 而本场景中它们也不承担展示投影的任务，直接关闭更干净
    u.enableShadow = opt.enableShadow && (b.mat != MAT_WALL && b.mat != MAT_CEILING);
    u.shadowBias = 0.005f;
    u.normalBias = 0.08f;
    return u;
}

// ---------------------------------------------------------------------------
//  镜面反射 pass（半分辨率平面反射，镜面墙 x = MIRROR_X）
//  【演示加分项，不列入删码考核】只需要讲清三步：
//  1) 镜面掩码：只把 MAT_MIRROR 画到临时缓冲，与主缓冲深度比较，
//     深度一致的像素才是这一帧真正看得到的镜面（被展品挡住的部分不算）
//  2) 镜像相机：eye/target 对镜面平面做镜像，半分辨率渲染全场景；
//     打开世界空间裁剪面（只保留 x <= MIRROR_X 一侧），关闭背面剔除
//  3) 合成：镜面像素 = 反射色 * reflectivity + 镜面本色 * (1 - reflectivity)
// ---------------------------------------------------------------------------
inline void renderMirrorPass(const Scene& sc, const Camera& cam, const SceneParams& p,
                             const RenderOptions& opt, RenderResult& R)
{
    const float MX = hall::MIRROR_X;
    const Vec3 forward = (cam.target - cam.eye).normalize();

    // 性能保护：相机不在镜面前方、或镜面中心不在画面内时整个 pass 跳过
    bool mirrorOnScreen = false;
    {
        const Vec4 clip = R.proj * (R.view * Vec4(mirrorCenterWorld(), 1.0f));
        if (clip.w > 1e-5f) {
            const float inv = 1.0f / clip.w;
            const float sx = (clip.x * inv * 0.5f + 0.5f) * (float)opt.width;
            const float sy = (1.0f - (clip.y * inv * 0.5f + 0.5f)) * (float)opt.height;
            mirrorOnScreen = (sx >= 0.0f && sx <= (float)opt.width &&
                              sy >= 0.0f && sy <= (float)opt.height);
        }
    }
    if (!mirrorOnScreen || forward.x <= 0.0f || cam.eye.x >= MX - 0.05f) return;

    // ---- 1) 镜面掩码 ----
    FrameBuffer mask(opt.width, opt.height);
    mask.clearDepth(1.0f);
    {
        RenderState st;
        st.depthOnly = true;                // 只要覆盖与深度
        st.cullBackFace = false;
        Pipeline mp(mask, st);
        for (const Scene::Batch& b : sc.batches)
            if (b.mat == MAT_MIRROR) {
                std::vector<Vertex> verts(sc.tris.begin() + b.begin,
                                          sc.tris.begin() + b.begin + b.count);
                mp.renderDrawCall(verts, PrimitiveType::TRIANGLES,
                                  makeBatchUniforms(sc, b, p, opt, R, R.view, R.proj, cam.eye));
            }
    }

    // ---- 2) 镜像相机 ----
    const int rw = std::max(64, opt.width / 2);
    const int rh = std::max(64, opt.height / 2);
    FrameBuffer refl(rw, rh);
    refl.clear(opt.clearColor);
    refl.clearDepth(1.0f);

    const Vec3 reflEye(2.0f * MX - cam.eye.x, cam.eye.y, cam.eye.z);
    const Vec3 reflTarget(2.0f * MX - cam.target.x, cam.target.y, cam.target.z);
    const Mat4 reflView = lookAt(reflEye, reflTarget, cam.up);
    const Mat4 reflProj = perspective(cam.fovy, (float)rw / (float)rh, cam.nearZ, cam.farZ);
    const ViewFrustum reflFrustum = makeFrustum(reflProj * reflView);
    {
        RenderState st;
        st.depthTest = true;
        st.cullBackFace = false;      // 镜像相机的左右手系翻转，必须关剔除
        Pipeline rp(refl, st);
        for (const Scene::Batch& b : sc.batches) {
            if (b.mat == MAT_MIRROR) continue;                     // 不把镜面本身画进反射
            if (!aabbInFrustum(reflFrustum, b.bmin, b.bmax)) continue;   // 粗剔除
            Uniforms u = makeBatchUniforms(sc, b, p, opt, R, reflView, reflProj, reflEye);
            u.enableShadow = false;                 // 反射图不重算阴影，省一半开销
            u.useClip = true;
            u.clipNormal = Vec3(-1.0f, 0.0f, 0.0f);
            u.clipD = -(MX - 0.01f);                // 只保留 x <= MX - 0.01
            std::vector<Vertex> verts(sc.tris.begin() + b.begin,
                                      sc.tris.begin() + b.begin + b.count);
            rp.renderDrawCall(verts, PrimitiveType::TRIANGLES, u);
        }
    }

    // ---- 3) 合成：把反射图水平翻转后贴回镜面像素 ----
    //  镜像视图是右手系相机，得到的图像相对真实镜像是左右反的，
    //  因此按 x -> rw-1-x 取样（这里不比较深度，只取颜色）
    const Vec3 mirAlbedo = sc.mats[MAT_MIRROR].albedo;
    const float k = std::min(0.92f, sc.mats[MAT_MIRROR].reflectivity);
    for (int y = 0; y < opt.height; ++y)
        for (int x = 0; x < opt.width; ++x) {
            const int idx = R.fb.index(x, y);
            const float d = mask.depth[(size_t)idx];
            if (d >= 1.0f) continue;                                        // 没有镜面
            if (std::fabs(d - R.fb.depth[(size_t)idx]) > 2e-4f) continue;    // 被挡住
            int hx = (int)(((float)x + 0.5f) / (float)opt.width * (float)rw);
            int hy = (int)(((float)y + 0.5f) / (float)opt.height * (float)rh);
            hx = std::min(rw - 1, std::max(0, hx));
            hy = std::min(rh - 1, std::max(0, hy));
            const Vec3 c = refl.color[(size_t)hy * rw + (rw - 1 - hx)];
            R.fb.color[(size_t)idx] = c * k + mirAlbedo * (1.0f - k);
        }
}

inline RenderResult renderScene(const Scene& sc, const Camera& cam,
                                const SceneParams& p, const RenderOptions& opt)
{
    RenderResult R;
    R.cam = cam;
    R.fb.resize(opt.width, opt.height);
    R.fb.clear(opt.clearColor);
    R.fb.clearDepth(1.0f);

    // ---- 阴影 pass：光源视角的正交投影 ----
    // 【性能优化，不要求重写】相机移动不影响光源视角的深度图，
    // 交互时可以把上一帧的深度图直接搬过来，省掉整个阴影 pass
    const Mat4 lightView = lookAt(p.lightPos, p.lightTarget, Vec3(0, 1, 0));
    const Mat4 lightProj = ortho(-13.0f, 13.0f, -13.0f, 13.0f, 0.4f, 34.0f);
    R.lightVP = lightProj * lightView;
    if (opt.shadowSource && opt.shadowSource->width > 0) {
        R.shadowMap = *opt.shadowSource;
        R.shadowSize = R.shadowMap.width;
    }
    else {
        const int ss = opt.shadowSize;
        R.shadowSize = ss;
        R.shadowMap.resize(ss, ss);
        R.shadowMap.clearDepth(1.0f);
        R.shadowMap.clear(Vec3(0, 0, 0));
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

    // 【性能优化，不要求重写】批次级视锥粗剔除：
    // 兔子 / 犰狳这类整批在画面外的几何，直接跳过顶点处理与裁剪
    const ViewFrustum frustum = makeFrustum(R.proj * R.view);
    {
        RenderState st;
        st.depthTest = true;
        st.cullBackFace = true;          // 主 pass 打开背面剔除
        Pipeline pipe(R.fb, st);
        for (const Scene::Batch& b : sc.batches) {
            if (!aabbInFrustum(frustum, b.bmin, b.bmax)) continue;
            std::vector<Vertex> verts(sc.tris.begin() + b.begin,
                                      sc.tris.begin() + b.begin + b.count);
            pipe.renderDrawCall(verts, PrimitiveType::TRIANGLES,
                                makeBatchUniforms(sc, b, p, opt, R, R.view, R.proj, cam.eye));
        }
    }

    // ---- 镜面反射 pass（实现在 renderMirrorPass）----
    renderMirrorPass(sc, cam, p, opt, R);
    return R;
}
