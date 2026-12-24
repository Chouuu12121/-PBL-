#pragma once
// ===========================================================================
//  CGPipeline.h —— 参考 OpenGL 可编程管线的软件光栅化框架
//                  （C++17，单头文件，无第三方依赖）
//
//  管线顺序（与 OpenGL 一致）：
//
//    顶点数据
//      -> 顶点着色器      vertexShader()
//      -> 图元组装        primitiveAssembly()
//      -> 裁剪            clipPrimitives()      [4D 齐次裁剪空间]
//      -> 透视除法        perspectiveDivide()
//      -> 视口变换        viewportTransform()
//      -> 光栅化          rasterize()
//      -> 片元着色器      fragmentShader()
//      -> 片元测试与混合  perFragmentOperations()
//      -> 帧缓冲          FrameBuffer
//
//  完整实现：顶点变换、4D 齐次裁剪（含可选世界空间裁剪面）、视口变换、
//  光栅化（透视校正插值）、背面剔除、纹理采样（双线性）、Blinn-Phong 光照、
//  深度消隐、Shadow Mapping 阴影（Flat/Gouraud/Phong 三种着色都参与阴影计算）。
//
//  ----------------------- 模块负责人标注 -----------------------
//  §0 基础数学（Vec2/3/4、Mat4、lookAt、perspective、ortho、normalMatrix）
//      —— 课程框架公共部分，全组共用（提问找 ② 徐思磊 / ① 顾光辉）
//  §1 顶点/片元数据结构（Vertex、Varying、Fragment）—— ② 徐思磊
//  §2 纹理采样 Texture2D（双线性 + REPEAT/CLAMP）—— ③ 陈煜坤
//      Uniforms / RenderState / ShadingMode —— ③ 陈煜坤（shading 字段）/ ④ 金毅洋（阴影字段）
//  §3 帧缓冲 FrameBuffer（颜色 + 深度 + write/inside/index）—— ② 徐思磊
//  §4 管线核心（vertexShader、primitiveAssembly、clipPrimitives、
//      perspectiveDivide、viewportTransform、rasterize、perFragmentOperations）
//      —— ② 徐思磊【重点：4D 齐次裁剪 + 透视校正重心插值 + 屏幕线性深度 + 背面剔除】
//  §5 三种着色（shadeVertex 顶点光照、fragmentShader 的 Flat/Gouraud/Phong）
//      —— ③ 陈煜坤【重点：三种着色的区别与 Blinn-Phong，三种都算阴影】
//  §6 阴影 shadowFactor（光源深度图采样 + 偏移 + PCF 3x3）—— ④ 金毅洋
//  自测方法（任务书要求）：删除任一"重点"函数后，能不借助资料把它重写出来。
// ===========================================================================
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <algorithm>

// ===========================================================================
//  0. 基础数学：向量与 4x4 矩阵
//     约定：行主序 m[row][col]，点按列向量参与运算 p' = M * p
// ===========================================================================
static const float CG_PI = 3.14159265358979f;

struct Vec2 {
    float x = 0.0f, y = 0.0f;
    Vec2() {}
    Vec2(float xx, float yy) : x(xx), y(yy) {}
    Vec2 operator+(const Vec2& v) const { return Vec2(x + v.x, y + v.y); }
    Vec2 operator-(const Vec2& v) const { return Vec2(x - v.x, y - v.y); }
    Vec2 operator*(float s) const { return Vec2(x * s, y * s); }
};

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    Vec3() {}
    Vec3(float xx, float yy, float zz) : x(xx), y(yy), z(zz) {}
    Vec3 operator+(const Vec3& v) const { return Vec3(x + v.x, y + v.y, z + v.z); }
    Vec3 operator-(const Vec3& v) const { return Vec3(x - v.x, y - v.y, z - v.z); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator*(const Vec3& v) const { return Vec3(x * v.x, y * v.y, z * v.z); }
    float dot(const Vec3& v) const { return x * v.x + y * v.y + z * v.z; }
    Vec3 cross(const Vec3& v) const {
        return Vec3(y * v.z - z * v.y, z * v.x - x * v.z, x * v.y - y * v.x);
    }
    float length() const { return std::sqrt(x * x + y * y + z * z); }
    Vec3 normalize() const {
        const float len = length();
        return (len > 1e-8f) ? Vec3(x / len, y / len, z / len) : Vec3(0.0f, 0.0f, 0.0f);
    }
};

struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 0.0f;
    Vec4() {}
    Vec4(float xx, float yy, float zz, float ww) : x(xx), y(yy), z(zz), w(ww) {}
    Vec4(const Vec3& v, float ww) : x(v.x), y(v.y), z(v.z), w(ww) {}
    Vec3 xyz() const { return Vec3(x, y, z); }
    Vec4 operator+(const Vec4& v) const { return Vec4(x + v.x, y + v.y, z + v.z, w + v.w); }
    Vec4 operator-(const Vec4& v) const { return Vec4(x - v.x, y - v.y, z - v.z, w - v.w); }
    Vec4 operator*(float s) const { return Vec4(x * s, y * s, z * s, w * s); }
};

struct Mat4 {
    float m[4][4];

    Mat4() {
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) m[i][j] = (i == j) ? 1.0f : 0.0f;
    }

    static Mat4 identity() { return Mat4(); }

    static Mat4 translate(float tx, float ty, float tz) {
        Mat4 r;
        r.m[0][3] = tx; r.m[1][3] = ty; r.m[2][3] = tz;
        return r;
    }

    static Mat4 scale(float sx, float sy, float sz) {
        Mat4 r;
        r.m[0][0] = sx; r.m[1][1] = sy; r.m[2][2] = sz;
        return r;
    }

    static Mat4 rotateX(float deg) {
        const float a = deg * CG_PI / 180.0f, c = std::cos(a), s = std::sin(a);
        Mat4 r;
        r.m[1][1] = c; r.m[1][2] = -s;
        r.m[2][1] = s; r.m[2][2] = c;
        return r;
    }

    static Mat4 rotateY(float deg) {
        const float a = deg * CG_PI / 180.0f, c = std::cos(a), s = std::sin(a);
        Mat4 r;
        r.m[0][0] = c; r.m[0][2] = s;
        r.m[2][0] = -s; r.m[2][2] = c;
        return r;
    }

    static Mat4 rotateZ(float deg) {
        const float a = deg * CG_PI / 180.0f, c = std::cos(a), s = std::sin(a);
        Mat4 r;
        r.m[0][0] = c; r.m[0][1] = -s;
        r.m[1][0] = s; r.m[1][1] = c;
        return r;
    }

    Mat4 operator*(const Mat4& b) const {
        Mat4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                float s = 0.0f;
                for (int k = 0; k < 4; ++k) s += m[i][k] * b.m[k][j];
                r.m[i][j] = s;
            }
        return r;
    }

    // 点/向量变换：p' = M * p（不自动做透视除法，交给 perspectiveDivide）
    Vec4 operator*(const Vec4& v) const {
        return Vec4(m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3] * v.w,
                    m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3] * v.w,
                    m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3] * v.w,
                    m[3][0] * v.x + m[3][1] * v.y + m[3][2] * v.z + m[3][3] * v.w);
    }

    // 方向变换：只取左上 3x3，忽略平移
    Vec3 transformDir(const Vec3& v) const {
        return Vec3(m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                    m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                    m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z);
    }

    Mat4 transposed() const {
        Mat4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) r.m[i][j] = m[j][i];
        return r;
    }

    // 4x4 求逆：增广矩阵 + 高斯-约当消元
    Mat4 inverse() const {
        double a[4][8];
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) a[i][j] = m[i][j];
            for (int j = 0; j < 4; ++j) a[i][4 + j] = (i == j) ? 1.0 : 0.0;
        }
        for (int col = 0; col < 4; ++col) {
            int pivot = col;
            for (int r = col + 1; r < 4; ++r)
                if (std::fabs(a[r][col]) > std::fabs(a[pivot][col])) pivot = r;
            if (std::fabs(a[pivot][col]) < 1e-12) return Mat4();   // 奇异矩阵
            if (pivot != col)
                for (int j = 0; j < 8; ++j) std::swap(a[col][j], a[pivot][j]);

            const double inv = 1.0 / a[col][col];
            for (int j = 0; j < 8; ++j) a[col][j] *= inv;

            for (int r = 0; r < 4; ++r) {
                if (r == col) continue;
                const double f = a[r][col];
                if (f == 0.0) continue;
                for (int j = 0; j < 8; ++j) a[r][j] -= f * a[col][j];
            }
        }
        Mat4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) r.m[i][j] = (float)a[i][4 + j];
        return r;
    }
};

// 视图矩阵：eye 看向 center，up 为上方向
inline Mat4 lookAt(const Vec3& eye, const Vec3& center, const Vec3& up) {
    const Vec3 f = (center - eye).normalize();
    const Vec3 s = f.cross(up).normalize();
    const Vec3 u = s.cross(f);

    Mat4 r;
    r.m[0][0] =  s.x; r.m[0][1] =  s.y; r.m[0][2] =  s.z; r.m[0][3] = -s.dot(eye);
    r.m[1][0] =  u.x; r.m[1][1] =  u.y; r.m[1][2] =  u.z; r.m[1][3] = -u.dot(eye);
    r.m[2][0] = -f.x; r.m[2][1] = -f.y; r.m[2][2] = -f.z; r.m[2][3] =  f.dot(eye);
    return r;
}

// 透视投影：fovy 垂直视角（度），aspect 宽高比，near/far 近远裁剪面距离
inline Mat4 perspective(float fovy, float aspect, float near, float far) {
    const float t = 1.0f / std::tan(fovy * 0.5f * CG_PI / 180.0f);
    Mat4 r;
    r.m[0][0] = t / aspect;
    r.m[1][1] = t;
    r.m[2][2] = (far + near) / (near - far);
    r.m[2][3] = (2.0f * far * near) / (near - far);
    r.m[3][2] = -1.0f;
    r.m[3][3] = 0.0f;
    return r;
}

// 正交投影
inline Mat4 ortho(float l, float r_, float b, float t, float near, float far) {
    Mat4 r;
    r.m[0][0] = 2.0f / (r_ - l);
    r.m[0][3] = -(r_ + l) / (r_ - l);
    r.m[1][1] = 2.0f / (t - b);
    r.m[1][3] = -(t + b) / (t - b);
    r.m[2][2] = -2.0f / (far - near);
    r.m[2][3] = -(far + near) / (far - near);
    return r;
}

// 法线矩阵：transpose(inverse(model))，保证非均匀缩放下法线方向正确
inline Mat4 normalMatrix(const Mat4& model) {
    return model.inverse().transposed();
}

// ===========================================================================
//  1. 着色器数据：顶点输入 / 顶点输出（Varying）/ 片元输出
// ===========================================================================

// 顶点属性（相当于 glVertexAttribPointer 提供的数据）
struct Vertex {
    Vec3 position;                 // 模型空间位置
    Vec3 normal{ 0.0f, 0.0f, 1.0f };   // 模型空间法向
    Vec2 uv{ 0.0f, 0.0f };             // 纹理坐标
    Vec3 color{ 1.0f, 1.0f, 1.0f };    // 顶点色
};

// 顶点着色器输出：从顶点阶段插值传递到片元阶段的数据
struct Varying {
    Vec4 clipPos;        // 裁剪空间坐标（未做透视除法）
    Vec3 worldPos;       // 世界空间位置
    Vec3 normal;         // 世界空间法向
    Vec2 uv;
    Vec3 color;

    // —— Flat 着色：整个三角形共用的“面法向”（几何法向）——
    Vec3 flatNormal{ 0.0f, 0.0f, 1.0f };
    // —— Gouraud 着色：在顶点阶段算好的光照颜色，逐片元插值 ——
    Vec3 litColor{ 0.0f, 0.0f, 0.0f };

    // —— 以下字段由后续固定功能阶段填写 ——
    Vec3 ndc;            // 透视除法后的规范化设备坐标
    Vec2 screen;         // 视口坐标（像素）
    float invW = 1.0f;   // 1/w，透视校正插值用
};

// 片元着色器输出
struct Fragment {
    Vec3 color{ 0.0f, 0.0f, 0.0f };
    float depth = 1.0f;      // [0,1]，越大越远
    float alpha = 1.0f;
};

// ===========================================================================
//  2. 资源：纹理、光源、uniform
// ===========================================================================
// 【负责人 ③ 陈煜坤】纹理资源与采样
//   输入：归一化 UV（任意范围，wrap 决定环绕行为）
//   输出：双线性插值后的 RGB 颜色
//   关键：sample() 的 uv→纹素坐标换算、texel() 的 REPEAT/CLAMP 环绕、
//         4 邻域加权——删除后应能独立重写
// ===========================================================================
class Texture2D {
public:
    enum class Wrap { REPEAT, CLAMP_TO_EDGE };

    int width = 0, height = 0;
    std::vector<Vec3> pixels;
    Wrap wrapU = Wrap::REPEAT;
    Wrap wrapV = Wrap::REPEAT;

    Texture2D() {}
    Texture2D(int w, int h) : width(w), height(h), pixels((size_t)w * h, Vec3(1, 1, 1)) {}

    // 阶段5 纹理采样：uv -> 纹素坐标 -> 环绕 -> 双线性插值
    Vec3 sample(const Vec2& uv) const {
        if (width <= 0 || height <= 0 || pixels.empty()) return Vec3(1.0f, 1.0f, 1.0f);

        // 1) uv[0,1] 映射到连续纹素坐标（以纹素中心为基准）
        const float u = uv.x * (float)width  - 0.5f;
        const float v = uv.y * (float)height - 0.5f;

        // 2) 左下纹素索引与插值小数部分
        const int x0 = (int)std::floor(u);
        const int y0 = (int)std::floor(v);
        const float fx = u - (float)x0;
        const float fy = v - (float)y0;

        // 3) 取 4 个邻域纹素（环绕在取纹素时处理）
        const Vec3 c00 = texel(x0,     y0);
        const Vec3 c10 = texel(x0 + 1, y0);
        const Vec3 c01 = texel(x0,     y0 + 1);
        const Vec3 c11 = texel(x0 + 1, y0 + 1);

        // 4) 双线性插值：先 x 方向，再 y 方向
        const Vec3 c0 = c00 * (1.0f - fx) + c10 * fx;
        const Vec3 c1 = c01 * (1.0f - fx) + c11 * fx;
        return c0 * (1.0f - fy) + c1 * fy;
    }

private:
    // 环绕：REPEAT 取模（负值回绕），CLAMP_TO_EDGE 夹紧到边界
    int wrapIndex(int i, int n, Wrap w) const {
        if (w == Wrap::REPEAT) {
            int r = i % n;
            if (r < 0) r += n;
            return r;
        }
        if (i < 0) return 0;
        if (i > n - 1) return n - 1;
        return i;
    }

    Vec3 texel(int x, int y) const {
        x = wrapIndex(x, width,  wrapU);
        y = wrapIndex(y, height, wrapV);
        return pixels[(size_t)y * (size_t)width + (size_t)x];
    }
};

struct Light {
    Vec3 position{ 0.0f, 0.0f, 0.0f };
    Vec3 color{ 1.0f, 1.0f, 1.0f };
    float intensity = 1.0f;
};

class FrameBuffer;   // 阴影贴图复用帧缓冲的深度通道

// 着色模式：任务书要求可在 Flat / Gouraud / Phong 之间切换
enum class ShadingMode { FLAT, GOURAUD, PHONG };

// 相当于 GLSL 中的 uniform 块
struct Uniforms {
    Mat4 model;
    Mat4 view;
    Mat4 projection;
    Mat4 normalMatrix;               // transpose(inverse(model))
    Vec3 cameraPos;
    Vec3 ambient{ 0.1f, 0.1f, 0.1f };
    std::vector<Light> lights;
    const Texture2D* texture = nullptr;

    ShadingMode shading = ShadingMode::PHONG;   // Flat / Gouraud / Phong
    float shininess = 64.0f;                     // 高光指数

    // —— 阴影（Shadow Mapping）——
    Mat4 lightVP;                            // 光源 projection*view（不含 model）
    const FrameBuffer* shadowMap = nullptr;  // 光源深度图（只用 depth 通道）
    bool  enableShadow = true;
    float shadowBias   = 0.004f;             // 深度偏移，抑制阴影痤疮
    float normalBias   = 0.02f;              // 法线偏移（世界单位）

    // —— 可选的世界空间裁剪面（镜面反射 pass 用）——
    //   保留满足 dot(clipNormal, worldPos) - clipD >= 0 的半空间，另一半裁掉，
    //   用于避免把镜面背后的几何（右墙等）渲染进反射图像
    bool  useClip = false;
    Vec3  clipNormal{ 1.0f, 0.0f, 0.0f };
    float clipD = 0.0f;

    Mat4 mvp() const { return projection * view * model; }   // 对应 gl_Position = P*V*M*pos
};

// 渲染状态（相当于 glEnable / glDepthFunc 等）
struct RenderState {
    bool depthTest = true;
    bool cullBackFace = false;
    bool blend = false;
    bool depthOnly = false;          // 阴影 pass：只写深度，不做光照/纹理
};

// ===========================================================================
//  3. 帧缓冲：颜色 + 深度
// ===========================================================================
class FrameBuffer {
public:
    int width = 0, height = 0;
    std::vector<Vec3> color;
    std::vector<float> depth;

    FrameBuffer() {}
    FrameBuffer(int w, int h) : width(w), height(h) { resize(w, h); }

    void resize(int w, int h) {
        width = w; height = h;
        color.assign((size_t)w * h, Vec3(0.0f, 0.0f, 0.0f));
        depth.assign((size_t)w * h, 1.0f);
    }

    void clear(const Vec3& c = Vec3(0, 0, 0)) {
        std::fill(color.begin(), color.end(), c);
    }

    void clearDepth(float d = 1.0f) {
        std::fill(depth.begin(), depth.end(), d);
    }

    bool inside(int x, int y) const { return x >= 0 && y >= 0 && x < width && y < height; }
    int index(int x, int y) const { return y * width + x; }

    void write(int x, int y, const Vec3& c) {
        if (inside(x, y)) color[(size_t)index(x, y)] = c;
    }

    // 输出可视化：把帧缓冲保存为 PPM（P6），无需第三方库
    // 注意：视口变换已把 ndc 上方向映射到 screen 第 0 行，这里按行顺序写出即可
    bool savePPM(const char* path) const {
        FILE* fp = fopen(path, "wb");
        if (!fp) return false;
        fprintf(fp, "P6\n%d %d\n255\n", width, height);
        for (int y = 0; y < height; ++y)               // 帧缓冲第 0 行即图像顶部
            for (int x = 0; x < width; ++x) {
                const Vec3& c = color[(size_t)index(x, y)];
                unsigned char rgb[3] = {
                    (unsigned char)(std::min(1.0f, std::max(0.0f, c.x)) * 255.0f + 0.5f),
                    (unsigned char)(std::min(1.0f, std::max(0.0f, c.y)) * 255.0f + 0.5f),
                    (unsigned char)(std::min(1.0f, std::max(0.0f, c.z)) * 255.0f + 0.5f)
                };
                fwrite(rgb, 1, 3, fp);
            }
        fclose(fp);
        return true;
    }
};

// ===========================================================================
//  4. 图元
// ===========================================================================
enum class PrimitiveType { POINTS, LINES, TRIANGLES };

struct Primitive {
    PrimitiveType type = PrimitiveType::TRIANGLES;
    Varying v[3];
    int count = 0;
};

// ===========================================================================
//  5. 管线：按 OpenGL 顺序串联各阶段
// ===========================================================================
class Pipeline {
public:
    explicit Pipeline(FrameBuffer& fb, const RenderState& state = RenderState())
        : m_fb(fb), m_state(state) {}

    // 一次绘制调用（相当于 glDrawArrays）
    void renderDrawCall(const std::vector<Vertex>& vertices,
                        PrimitiveType type,
                        const Uniforms& uniforms)
    {
        renderDrawCallRange(vertices, 0, vertices.size(), type, uniforms);
    }

    // 只处理 [begin, begin+count) 这段连续顶点（相当于 glDrawArrays 的 first/count）。
    // 场景的顶点按材质批次连续存放，用它就不必为每个批次整份拷贝一次顶点数组。
    void renderDrawCallRange(const std::vector<Vertex>& vertices, size_t begin, size_t count,
                             PrimitiveType type, const Uniforms& uniforms)
    {
        if (begin >= vertices.size()) return;
        count = std::min(count, vertices.size() - begin);
        const Vertex* vs = vertices.data() + begin;

        // ---- 阶段 1：顶点着色器 ----
        std::vector<Varying> varyings;
        varyings.reserve(count);
        for (size_t i = 0; i < count; ++i) varyings.push_back(vertexShader(vs[i], uniforms));

        // ---- 阶段 2：图元组装 ----
        std::vector<Primitive> prims;
        primitiveAssembly(varyings, type, prims);

        // ---- Flat 着色准备：每个三角形求一次几何法向（面法向）----
        if (uniforms.shading == ShadingMode::FLAT) {
            for (Primitive& p : prims) {
                if (p.count != 3) continue;
                const Vec3 n = (p.v[1].worldPos - p.v[0].worldPos)
                                   .cross(p.v[2].worldPos - p.v[0].worldPos)
                                   .normalize();
                if (n.length() > 1e-6f)
                    for (int i = 0; i < 3; ++i) p.v[i].flatNormal = n;
            }
        }

        // ---- 阶段 3：裁剪（4D 齐次裁剪空间 + 可选世界空间裁剪面）----
        std::vector<Primitive> clipped;
        clipPrimitives(prims, clipped, uniforms);

        // ---- 阶段 4、5：透视除法 + 视口变换 ----
        for (Primitive& p : clipped)
            for (int i = 0; i < p.count; ++i) {
                perspectiveDivide(p.v[i]);
                viewportTransform(p.v[i]);
            }

        // ---- 阶段 6：光栅化（内部调用片元着色器与片元测试）----
        for (const Primitive& p : clipped) rasterize(p, uniforms);

        m_stats.primitives = (int)clipped.size();
    }

    struct Stats { int primitives = 0; } m_stats;

private:
    // =======================================================================
    // 【负责人 ② 徐思磊】管线核心（阶段 1~6 + 片元测试）
    //   输入：Vertex 数组（模型空间） + Uniforms（矩阵/光源/纹理/阴影）
    //   输出：片元颜色写入 FrameBuffer（颜色 + 深度）
    //   重点可考查：clipPrimitives 的 4D 齐次裁剪（6 平面 Sutherland-Hodgman）、
    //   rasterize 的透视校正重心插值（c_i = (λ_i/w_i)/Σ(λ_j/w_j)，深度用屏幕
    //   线性 λ_i）、perFragmentOperations 的深度测试
    // =======================================================================
    // -----------------------------------------------------------------------
    //  阶段 1：顶点着色器
    //    输入模型空间顶点，输出裁剪空间坐标 + 世界空间位置/法向
    // -----------------------------------------------------------------------
    Varying vertexShader(const Vertex& v, const Uniforms& u) {
        Varying o;

        const Vec4 world = u.model * Vec4(v.position, 1.0f);
        o.worldPos = world.xyz();
        o.clipPos  = u.mvp() * Vec4(v.position, 1.0f);
        o.normal   = u.normalMatrix.transformDir(v.normal).normalize();
        o.uv       = v.uv;
        o.color    = v.color;

        // Gouraud：在顶点阶段完成光照计算，片元阶段只做插值
        if (u.shading == ShadingMode::GOURAUD) o.litColor = shadeVertex(o, u);
        return o;
    }

    // 顶点光照（Gouraud 用）：环境光 + 点光源漫反射 + Blinn-Phong 高光
    // 阴影同样在顶点阶段判定（任务书要求三种着色都要有阴影计算）：
    // 遮蔽因子按该顶点的世界坐标查光源深度图，与光照片元色一起被插值到片元，
    // 这正是 Gouraud 的语义——顶点求值、片元只插值。
    Vec3 shadeVertex(const Varying& v, const Uniforms& u) {
        const Vec3 albedo = u.texture ? u.texture->sample(v.uv) : v.color;
        const Vec3 N = v.normal.normalize();
        const Vec3 V = (u.cameraPos - v.worldPos).normalize();
        Vec3 result = u.ambient * albedo;
        for (const Light& light : u.lights) {
            const Vec3 Lvec = light.position - v.worldPos;
            const float dist = Lvec.length();
            if (dist < 1e-6f) continue;
            const Vec3 L = Lvec * (1.0f / dist);
            const float ndl = std::max(0.0f, N.dot(L));
            const float atten = light.intensity / (1.0f + 0.04f * dist * dist);
            const Vec3 H = (L + V).normalize();
            const float spec = std::pow(std::max(0.0f, N.dot(H)), u.shininess);

            float shadow = 1.0f;
            if (u.enableShadow && u.shadowMap)
                shadow = shadowFactor(v, N, ndl, u);

            result = result + (albedo * ndl + light.color * (0.35f * spec))
                                  * light.color * (atten * shadow);
        }
        return result;
    }

    // -----------------------------------------------------------------------
    //  阶段 2：图元组装
    //    把顶点流按图元类型装配成点/线段/三角形
    // -----------------------------------------------------------------------
    void primitiveAssembly(const std::vector<Varying>& vs, PrimitiveType type,
                           std::vector<Primitive>& out)
    {
        out.clear();
        if (type == PrimitiveType::TRIANGLES) {
            for (size_t i = 0; i + 2 < vs.size(); i += 3) {
                Primitive p;
                p.type = type;
                p.count = 3;
                p.v[0] = vs[i]; p.v[1] = vs[i + 1]; p.v[2] = vs[i + 2];
                out.push_back(p);
            }
        }
        else if (type == PrimitiveType::LINES) {
            for (size_t i = 0; i + 1 < vs.size(); i += 2) {
                Primitive p;
                p.type = type;
                p.count = 2;
                p.v[0] = vs[i]; p.v[1] = vs[i + 1];
                out.push_back(p);
            }
        }
        else {   // POINTS
            for (size_t i = 0; i < vs.size(); ++i) {
                Primitive p;
                p.type = type;
                p.count = 1;
                p.v[0] = vs[i];
                out.push_back(p);
            }
        }
    }

    // -----------------------------------------------------------------------
    //  阶段 3：裁剪（4D 齐次裁剪空间，Sutherland-Hodgman）
    //    对 -w<=x<=w、-w<=y<=w、-w<=z<=w 六个半空间逐面裁剪三角形，
    //    交点按 t 线性插值所有顶点属性（裁剪空间属性是线性的），
    //    得到的多边形再扇形三角化输出。
    // -----------------------------------------------------------------------
    // 顶点到第 plane 个裁剪面的有符号距离（>=0 表示在视锥内）
    static float clipDistance(const Vec4& p, int plane) {
        switch (plane) {
            case 0: return p.x + p.w;   // 左   x >= -w
            case 1: return p.w - p.x;   // 右   x <=  w
            case 2: return p.y + p.w;   // 下   y >= -w
            case 3: return p.w - p.y;   // 上   y <=  w
            case 4: return p.z + p.w;   // 近   z >= -w
            default:return p.w - p.z;   // 远   z <=  w
        }
    }

    // 线性插值顶点属性（在 4D 齐次空间进行，除法前是线性的）
    static Varying lerpVarying(const Varying& a, const Varying& b, float t) {
        Varying r;
        r.clipPos  = a.clipPos  + (b.clipPos  - a.clipPos)  * t;
        r.worldPos = a.worldPos + (b.worldPos - a.worldPos) * t;
        r.normal   = a.normal   + (b.normal   - a.normal)   * t;
        r.uv       = a.uv       + (b.uv       - a.uv)       * t;
        r.color    = a.color    + (b.color    - a.color)    * t;
        // Flat 的面法向在同一三角形内恒定，直接沿用；Gouraud 的顶点色需要插值
        r.flatNormal = a.flatNormal;
        r.litColor   = a.litColor + (b.litColor - a.litColor) * t;
        return r;
    }

    // 【负责人 ② 徐思磊】阶段 3：4D 齐次裁剪
    //   输入：图元（裁剪空间 clipPos）；输出：完全位于视锥内的多边形（三角形扇）
    //   关键：clipDistance() 的 6 平面判定（近面 z+w>=0、远面 w-z>=0、四侧面
    //   w±x、w±y）、逐边求交 t = dA/(dA-dB)、lerpVarying 在齐次空间线性插值属性
    //   补充（镜面反射 pass）：u.useClip 打开时，再用一个世界空间平面
    //   dot(clipNormal, worldPos) - clipD >= 0 裁掉半个空间，剔除镜面背后的几何
    void clipPrimitives(const std::vector<Primitive>& in, std::vector<Primitive>& out,
                        const Uniforms& u) {
        out.clear();
        for (const Primitive& prim : in) {
            if (prim.type != PrimitiveType::TRIANGLES || prim.count != 3) {
                out.push_back(prim);       // 点/线：本次场景未使用，直接透传
                continue;
            }

            // 【性能优化，不要求重写】快速路径：先判定三角形与视锥（及可选世界平面）的关系。
            // 完全在内 -> 原样输出；完全在外 -> 直接丢弃。
            // 绝大多数三角形属于这两种情况，跳过后面按三角形分配的多边形缓冲，
            // 这是把 179k 三角形的 6 平面裁剪开销压下来的关键。
            int outsideMask = 0;                 // 6 个视锥平面的区域码
            for (int k = 0; k < 3; ++k)
                for (int plane = 0; plane < 6; ++plane)
                    if (clipDistance(prim.v[k].clipPos, plane) < 0.0f) outsideMask |= (1 << plane);
            bool worldAllIn = true, worldAllOut = true;
            for (int k = 0; k < 3; ++k) {
                const float d = u.useClip
                    ? u.clipNormal.dot(prim.v[k].worldPos) - u.clipD
                    : 1.0f;
                if (d >= 0.0f) worldAllOut = false; else worldAllIn = false;
            }
            if (outsideMask == 0 && worldAllIn) { out.push_back(prim); continue; }
            if (worldAllOut) continue;

            std::vector<Varying> poly = { prim.v[0], prim.v[1], prim.v[2] };
            for (int plane = 0; plane < 6 && !poly.empty(); ++plane) {
                std::vector<Varying> dst;
                for (size_t i = 0; i < poly.size(); ++i) {
                    const Varying& A = poly[i];
                    const Varying& B = poly[(i + 1) % poly.size()];
                    const float dA = clipDistance(A.clipPos, plane);
                    const float dB = clipDistance(B.clipPos, plane);
                    const bool inA = dA >= 0.0f, inB = dB >= 0.0f;
                    if (inA) dst.push_back(A);
                    if (inA != inB) {                      // 边跨越裁剪面：补交点
                        const float t = dA / (dA - dB);
                        dst.push_back(lerpVarying(A, B, t));
                    }
                }
                poly.swap(dst);
            }

            // 世界空间裁剪面：与上面同一套 Sutherland-Hodgman 流程，
            // 只是距离函数换成平面方程（worldPos 在 4D 齐次空间里同样是线性的）
            if (u.useClip && !poly.empty()) {
                std::vector<Varying> dst;
                for (size_t i = 0; i < poly.size(); ++i) {
                    const Varying& A = poly[i];
                    const Varying& B = poly[(i + 1) % poly.size()];
                    const float dA = u.clipNormal.dot(A.worldPos) - u.clipD;
                    const float dB = u.clipNormal.dot(B.worldPos) - u.clipD;
                    const bool inA = dA >= 0.0f, inB = dB >= 0.0f;
                    if (inA) dst.push_back(A);
                    if (inA != inB) {
                        const float t = dA / (dA - dB);
                        dst.push_back(lerpVarying(A, B, t));
                    }
                }
                poly.swap(dst);
            }

            // 扇形三角化：v0, vi, vi+1
            for (size_t i = 1; i + 1 < poly.size(); ++i) {
                Primitive p;
                p.type = PrimitiveType::TRIANGLES;
                p.count = 3;
                p.v[0] = poly[0]; p.v[1] = poly[i]; p.v[2] = poly[i + 1];
                out.push_back(p);
            }
        }
    }

    // 【负责人 ② 徐思磊】阶段 4：透视除法  ndc = clip.xyz / clip.w
    // -----------------------------------------------------------------------
    void perspectiveDivide(Varying& v) {
        const float w = v.clipPos.w;
        if (std::fabs(w) < 1e-8f) {          // w 接近 0：丢弃（标记到屏幕外）
            v.ndc = Vec3(0.0f, 0.0f, 2.0f);
            v.invW = 0.0f;
            return;
        }
        const float invW = 1.0f / w;
        v.ndc  = Vec3(v.clipPos.x * invW, v.clipPos.y * invW, v.clipPos.z * invW);
        v.invW = invW;
    }

    // 【负责人 ② 徐思磊】阶段 5：视口变换  NDC[-1,1] -> 窗口像素坐标
    //    OpenGL 的像素中心在 (x+0.5, y+0.5)，此处 y 轴翻转成屏幕向下为正
    // -----------------------------------------------------------------------
    void viewportTransform(Varying& v) {
        const float w = (float)m_fb.width;
        const float h = (float)m_fb.height;
        v.screen = Vec2((v.ndc.x * 0.5f + 0.5f) * w,
                        (1.0f - (v.ndc.y * 0.5f + 0.5f)) * h);
    }

    // 【负责人 ② 徐思磊】阶段 6：光栅化（重点可考查）
    //    1) 计算三角形屏幕包围盒，只遍历盒内像素；
    //    2) 用重心坐标判断像素是否在三角形内；
    //    3) 透视校正插值：1/w、color/w 在屏幕空间线性插值，再除以 1/w 还原，
    //       避免透视引起的属性拉伸；深度 z_ndc 必须用屏幕线性 λ_i 插值；
    //    4) 对每个覆盖的像素调用 fragmentShader + perFragmentOperations。
    // -----------------------------------------------------------------------
    void rasterize(const Primitive& p, const Uniforms& u) {
        if (p.count != 3) return;
        const Varying& a = p.v[0];
        const Varying& b = p.v[1];
        const Varying& c = p.v[2];

        // 屏幕包围盒（像素中心 x+0.5, y+0.5）
        float minX = std::min(a.screen.x, std::min(b.screen.x, c.screen.x));
        float maxX = std::max(a.screen.x, std::max(b.screen.x, c.screen.x));
        float minY = std::min(a.screen.y, std::min(b.screen.y, c.screen.y));
        float maxY = std::max(a.screen.y, std::max(b.screen.y, c.screen.y));

        int x0 = (int)std::floor(minX);
        int x1 = (int)std::ceil(maxX);
        int y0 = (int)std::floor(minY);
        int y1 = (int)std::ceil(maxY);
        if (x0 < 0) x0 = 0;
        if (y0 < 0) y0 = 0;
        if (x1 > m_fb.width  - 1) x1 = m_fb.width  - 1;
        if (y1 > m_fb.height - 1) y1 = m_fb.height - 1;
        if (x0 > x1 || y0 > y1) return;

        // 二维叉积：a.x*b.y - a.y*b.x
        auto cross2 = [](const Vec2& p0, const Vec2& p1) {
            return p0.x * p1.y - p0.y * p1.x;
        };

        const float area = cross2(b.screen - a.screen, c.screen - a.screen);
        if (std::fabs(area) < 1e-6f) return;        // 退化三角形
        // 背面剔除：视口变换把 ndc 的 y 轴翻成屏幕向下为正，
        // 因此"逆时针 = 正面"的三角形在屏幕坐标系里的有符号面积为负，
        // area >= 0 即背面（镜像反射 pass 的相机左右手系翻转，必须关闭剔除）
        if (m_state.cullBackFace && area >= 0.0f) return;
        const float invArea = 1.0f / area;

        for (int y = y0; y <= y1; ++y) {
            const float py = (float)y + 0.5f;
            for (int x = x0; x <= x1; ++x) {
                const float px = (float)x + 0.5f;
                const Vec2 P(px, py);

                // 重心坐标（屏幕空间线性）
                const float l0 = cross2(c.screen - b.screen, P - b.screen) * invArea;
                const float l1 = cross2(a.screen - c.screen, P - c.screen) * invArea;
                const float l2 = cross2(b.screen - a.screen, P - a.screen) * invArea;
                if (l0 < 0.0f || l1 < 0.0f || l2 < 0.0f) continue;

                // 透视校正：1/w 在屏幕空间是线性的
                const float wsum = l0 * a.invW + l1 * b.invW + l2 * c.invW;
                if (wsum <= 1e-9f) continue;
                const float inv = 1.0f / wsum;

                // 还原后的重心权重：λ'_i = (λ_i / w_i) / Σ(λ_j / w_j)
                const float c0 = l0 * a.invW * inv;
                const float c1 = l1 * b.invW * inv;
                const float c2 = l2 * c.invW * inv;

                Varying v;
                v.color = a.color * c0 + b.color * c1 + c.color * c2;   // 颜色插值
                v.uv    = a.uv    * c0 + b.uv    * c1 + c.uv    * c2;
                v.worldPos = a.worldPos * c0 + b.worldPos * c1 + c.worldPos * c2;
                v.normal   = (a.normal * c0 + b.normal * c1 + c.normal * c2).normalize();
                // Gouraud 的顶点光照片元颜色必须插值下来；Flat 的面法向在三角形内恒定
                v.litColor   = a.litColor * c0 + b.litColor * c1 + c.litColor * c2;
                v.flatNormal = a.flatNormal;
                // 注意：z_ndc 与 1/w 成线性关系，而 1/w 在屏幕空间仿射，
                // 因此 z_ndc 在屏幕空间也是仿射的，必须用原始重心坐标 l 插值，
                // 不能用透视校正权重 c（否则深度扭曲，出现物体被错误遮挡）。
                v.ndc.z    = a.ndc.z * l0 + b.ndc.z * l1 + c.ndc.z * l2;

                Fragment f = fragmentShader(v, u);
                perFragmentOperations(x, y, f);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 【负责人 ④ 金毅洋】阴影：Shadow Mapping（光源深度图 + PCF 3x3，重点可考查）
    //    输入：片元世界坐标 + 法线 + u.lightVP + 光源深度图
    //    输出：0~1 阴影因子（1=受光，0=全影）
    //    把世界坐标变换到光源裁剪空间，与阴影图中的最近深度比较：
    //    当前片元比阴影图记录的距离更远 -> 处于阴影中。
    //    法线偏移 + 深度偏移抑制自阴影痤疮；3x3 邻域平均柔化边缘。
    // -----------------------------------------------------------------------
    float shadowFactor(const Varying& v, const Vec3& N, float ndl, const Uniforms& u) const {
        const FrameBuffer& sm = *u.shadowMap;

        // 法线偏移：把采样点沿法线推出表面，减轻大面积自阴影条纹
        const Vec3 pos = v.worldPos + N * u.normalBias;
        const Vec4 lc  = u.lightVP * Vec4(pos, 1.0f);
        if (lc.w <= 1e-6f) return 1.0f;

        const float invW = 1.0f / lc.w;
        const Vec3 ndc(lc.x * invW, lc.y * invW, lc.z * invW);
        if (ndc.z > 1.0f || ndc.z < -1.0f) return 1.0f;   // 超出光源视锥：不遮蔽

        // 与 viewportTransform 完全一致的坐标映射（含 y 翻转）
        const float fx = (ndc.x * 0.5f + 0.5f) * (float)sm.width;
        const float fy = (1.0f - (ndc.y * 0.5f + 0.5f)) * (float)sm.height;
        if (fx < 0.0f || fx >= (float)sm.width || fy < 0.0f || fy >= (float)sm.height)
            return 1.0f;

        const float depth = ndc.z * 0.5f + 0.5f;
        // 深度偏移随入射角增大：掠射角需要更大偏移
        const float bias = u.shadowBias * (1.2f - ndl) + 0.0008f;

        float lit = 0.0f;
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const int px = (int)fx + dx;
                const int py = (int)fy + dy;
                // 越出阴影图的样本不参与遮蔽（避免边缘 clamp 产生条带）
                if (px < 0 || px >= sm.width || py < 0 || py >= sm.height) {
                    lit += 1.0f;
                    continue;
                }
                const float closest = sm.depth[(size_t)py * sm.width + px];
                lit += (depth - bias > closest) ? 0.0f : 1.0f;   // 更远 -> 阴影
            }
        return lit / 9.0f;   // PCF 平均得到软阴影因子
    }

    // -----------------------------------------------------------------------
    // 【负责人 ③ 陈煜坤】阶段 7：片元着色器（重点可考查）
    //    输入：插值后的 Varying（uv/normal/worldPos/litColor）+ Uniforms
    //    输出：Fragment{color, depth}
    //    Flat = 整个三角形共用面法向；Gouraud = 顶点光照插值（阴影在顶点阶段算）；
    //    Phong = 逐片元 Blinn-Phong（半程向量 H = normalize(L+V)）+ 阴影。
    //    反照率 = 纹理色（无纹理则顶点色）；环境光不乘阴影（阴影只遮挡直接光）。
    // -----------------------------------------------------------------------
    Fragment fragmentShader(const Varying& v, const Uniforms& u) {
        Fragment f;
        f.depth = v.ndc.z * 0.5f + 0.5f;     // [-1,1] -> [0,1]
        if (m_state.depthOnly) {             // 阴影 pass：只要深度
            f.color = Vec3(0.0f, 0.0f, 0.0f);
            return f;
        }

        const Vec3 albedo = u.texture ? u.texture->sample(v.uv) : v.color;

        // Gouraud：颜色已在顶点阶段算好，这里只输出插值结果
        if (u.shading == ShadingMode::GOURAUD) {
            f.color = v.litColor;
            return f;
        }
        // Flat：整个三角形使用同一个几何法向
        const Vec3 N = (u.shading == ShadingMode::FLAT ? v.flatNormal : v.normal).normalize();
        const Vec3 V = (u.cameraPos - v.worldPos).normalize();

        Vec3 result = u.ambient * albedo;    // 环境光

        for (const Light& light : u.lights) {
            const Vec3 Lvec = light.position - v.worldPos;
            const float dist = Lvec.length();
            if (dist < 1e-6f) continue;
            const Vec3 L = Lvec * (1.0f / dist);
            const float ndl = std::max(0.0f, N.dot(L));

            const float atten = light.intensity / (1.0f + 0.04f * dist * dist);  // 距离衰减

            float shadow = 1.0f;
            if (u.enableShadow && u.shadowMap)
                shadow = shadowFactor(v, N, ndl, u);

            const Vec3 diffuse = albedo * ndl;                              // 漫反射
            const Vec3 H = (L + V).normalize();                             // 半程向量
            const float spec = std::pow(std::max(0.0f, N.dot(H)), u.shininess);
            const Vec3 specular = light.color * (0.35f * spec);             // 高光

            result = result + (diffuse + specular) * light.color * (atten * shadow);
        }

        f.color = result;
        return f;
    }

    // 【负责人 ② 徐思磊】阶段 8：片元测试与混合（深度测试已实现，其余为占位）
    // -----------------------------------------------------------------------
    void perFragmentOperations(int x, int y, const Fragment& f) {
        if (!m_fb.inside(x, y)) return;
        const int idx = m_fb.index(x, y);

        // 深度测试：less，深度值越小越近
        if (m_state.depthTest && f.depth >= m_fb.depth[(size_t)idx]) return;

        // TODO(阶段7)：剪刀测试、模板测试、Alpha 混合
        m_fb.depth[(size_t)idx] = f.depth;
        m_fb.color[(size_t)idx] = f.color;
    }

    FrameBuffer&  m_fb;
    RenderState   m_state;
};
