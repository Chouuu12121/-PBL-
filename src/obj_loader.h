#pragma once
// ===========================================================================
//  obj_loader.h —— OBJ 模型读取与向世界空间"烘焙"
//  负责人：① 顾光辉（几何 / 变换 / OBJ / 自由曲面）
//
//  【模块说明】
//  输入：OBJ 文本文件（v / vt / vn / f 行），模型矩阵、目标高度与朝向
//  输出：MeshData{pos,nrm,uv,idx}（模型空间）与 bakeMesh 产出的
//        世界空间 Vertex 三角数组（每 3 个顶点一个三角形，直接喂给管线）
//  关键函数（删除后应能独立重写）：
//    parseCorner() —— 解析 f 行的三种格式 f v、f v/vt、f v//vn、f v/vt/vn，
//                     含负数索引（相对末尾）与 0 基转换
//    loadOBJ()     —— 逐行解析、角点去重（vmap 的位打包 key）、多边形扇形
//                     三角化、缺失法线时按"面积加权累加面法线"补齐并整体
//                     翻转检查、缺失 UV 时按 XZ 平面投影补齐
//    placeMesh()   —— 由包围盒算"底部中心贴地 + 指定高度 + 绕 Y 旋转"的
//                     模型矩阵（scale→rotate→translate 顺序不能错）
//    bakeMesh()    —— 顶点经 model 矩阵变换，法线经 normalMatrix 变换
//  支持三种常见面格式（任务书要求）：
//      f v1 v2 v3
//      f v1/vt1 v2/vt2 v3/vt3
//      f v1//vn1 v2//vn2 v3//vn3
//      f v1/vt1/vn1 ...（四边形/多边形自动扇形三角化）
//  缺失法线 -> 按面积加权累加面法线求平滑法线
//  缺失 UV   -> 用 XZ 平面投影补一对 UV
// ===========================================================================
#include "CGPipeline.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

// 一个已读入的三角网格（顶点属性按"角点"去重后的独立顶点组织）
struct MeshData {
    std::vector<Vec3> pos;          // 顶点位置（模型空间）
    std::vector<Vec3> nrm;          // 顶点法线（模型空间，已归一化）
    std::vector<Vec2> uv;           // 顶点 UV
    std::vector<unsigned> idx;      // 三角形索引，每 3 个一组
    int triCount() const { return (int)(idx.size() / 3); }
};

// ---------------------------------------------------------------------------
//  解析一个 index token，例如 "12"、"12/3"、"12//5"、"12/3/5"、"−1"
//  返回 0 基索引；不存在的分量为 -1
// ---------------------------------------------------------------------------
inline void parseCorner(const char* tok, int nv, int nt, int nn,
                        int& vi, int& ti, int& ni)
{
    vi = ti = ni = -1;
    int fields[3] = { 0, 0, 0 };
    int count = 0;
    const char* p = tok;
    while (count < 3 && p && *p) {
        if (*p == '/') { ++count; ++p; continue; }
        if (*p >= '0' && *p <= '9') {
            int val = 0;
            while (*p >= '0' && *p <= '9') { val = val * 10 + (*p - '0'); ++p; }
            fields[count] = val;
        }
        else ++p;
    }
    // 负索引：相对当前已读入顶点数（OBJ 规范）
    auto fix = [](int v, int n) { return v < 0 ? n + v : v - 1; };
    if (fields[0] != 0) vi = fix(fields[0], nv);
    if (fields[1] != 0) ti = fix(fields[1], nt);
    if (fields[2] != 0) ni = fix(fields[2], nn);
}

// ---------------------------------------------------------------------------
//  读取 OBJ；失败返回 false
// ---------------------------------------------------------------------------
inline bool loadOBJ(const std::string& path, MeshData& mesh)
{
    FILE* fp = fopen(path.c_str(), "rb");
    if (!fp) { printf("[OBJ] 打开失败: %s\n", path.c_str()); return false; }

    std::vector<Vec3> vp, vn;
    std::vector<Vec2> vt;
    mesh.pos.clear(); mesh.nrm.clear(); mesh.uv.clear(); mesh.idx.clear();

    std::unordered_map<unsigned long long, unsigned> vmap;
    vmap.reserve(1 << 16);

    char line[1024];
    while (fgets(line, sizeof(line), fp)) {
        char* s = line;
        while (*s == ' ' || *s == '\t') ++s;
        if (s[0] == '#') continue;

        if (s[0] == 'v' && (s[1] == ' ' || s[1] == '\t')) {
            float x, y, z;
            if (sscanf(s + 1, "%f %f %f", &x, &y, &z) == 3) vp.push_back(Vec3(x, y, z));
        }
        else if (s[0] == 'v' && s[1] == 'n') {
            float x, y, z;
            if (sscanf(s + 2, "%f %f %f", &x, &y, &z) == 3) vn.push_back(Vec3(x, y, z));
        }
        else if (s[0] == 'v' && s[1] == 't') {
            float u, v;
            if (sscanf(s + 2, "%f %f", &u, &v) >= 1) vt.push_back(Vec2(u, v));
        }
        else if (s[0] == 'f' && (s[1] == ' ' || s[1] == '\t')) {
            std::vector<unsigned> ring;
            char* p = s + 1;
            while (*p) {
                while (*p == ' ' || *p == '\t') ++p;
                if (!*p || *p == '\r' || *p == '\n') break;
                char tok[64];
                int n = 0;
                while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n' && n < 63)
                    tok[n++] = *p++;
                tok[n] = 0;

                int vi, ti, ni;
                parseCorner(tok, (int)vp.size(), (int)vt.size(), (int)vn.size(), vi, ti, ni);
                if (vi < 0 || vi >= (int)vp.size()) continue;

                const unsigned long long key =
                    ((unsigned long long)(vi + 1)) |
                    ((unsigned long long)(ti + 2) << 21) |
                    ((unsigned long long)(ni + 2) << 42);
                auto it = vmap.find(key);
                unsigned out;
                if (it == vmap.end()) {
                    out = (unsigned)mesh.pos.size();
                    vmap.emplace(key, out);
                    mesh.pos.push_back(vp[vi]);
                    mesh.uv.push_back(ti >= 0 && ti < (int)vt.size() ? vt[ti] : Vec2(0, 0));
                    mesh.nrm.push_back(ni >= 0 && ni < (int)vn.size() ? vn[ni] : Vec3(0, 0, 0));
                }
                else out = it->second;
                ring.push_back(out);
            }
            // 多边形 -> 扇形三角化
            for (size_t i = 1; i + 1 < ring.size(); ++i) {
                mesh.idx.push_back(ring[0]);
                mesh.idx.push_back(ring[i]);
                mesh.idx.push_back(ring[i + 1]);
            }
        }
    }
    fclose(fp);

    if (mesh.idx.empty()) { printf("[OBJ] 无三角面: %s\n", path.c_str()); return false; }

    // ---- 法线缺失 -> 面积加权平滑法线 ----
    bool needNormal = false;
    for (const Vec3& n : mesh.nrm)
        if (n.length() < 1e-6f) { needNormal = true; break; }
    if (needNormal) {
        std::vector<Vec3> acc(mesh.pos.size(), Vec3(0, 0, 0));
        for (size_t i = 0; i + 2 < mesh.idx.size(); i += 3) {
            const Vec3& a = mesh.pos[mesh.idx[i]];
            const Vec3& b = mesh.pos[mesh.idx[i + 1]];
            const Vec3& c = mesh.pos[mesh.idx[i + 2]];
            const Vec3 f = (b - a).cross(c - a);        // 长度 = 2*面积，天然面积加权
            acc[mesh.idx[i]] = acc[mesh.idx[i]] + f;
            acc[mesh.idx[i + 1]] = acc[mesh.idx[i + 1]] + f;
            acc[mesh.idx[i + 2]] = acc[mesh.idx[i + 2]] + f;
        }
        for (size_t i = 0; i < acc.size(); ++i) mesh.nrm[i] = acc[i].normalize();
    }

    // ---- 检查法线朝向：若整体朝内则整体翻转 ----
    Vec3 center(0, 0, 0);
    for (const Vec3& p : mesh.pos) center = center + p;
    center = center * (1.0f / (float)mesh.pos.size());
    double outward = 0.0;
    for (size_t i = 0; i < mesh.pos.size(); i += 7)          // 抽样即可
        outward += (mesh.pos[i] - center).dot(mesh.nrm[i]);
    if (outward < 0.0) {
        for (Vec3& n : mesh.nrm) n = -n;
        for (size_t i = 0; i + 2 < mesh.idx.size(); i += 3)
            std::swap(mesh.idx[i + 1], mesh.idx[i + 2]);      // 同步翻转绕序
    }

    // ---- UV 缺失 -> XZ 平面投影 ----
    bool needUV = false;
    for (size_t i = 0; i < mesh.uv.size(); ++i)
        if (mesh.uv[i].x == 0.0f && mesh.uv[i].y == 0.0f) { needUV = true; break; }
    if (needUV) {
        Vec3 bmin(1e30f, 1e30f, 1e30f), bmax(-1e30f, -1e30f, -1e30f);
        for (const Vec3& p : mesh.pos) {
            bmin = Vec3(std::min(bmin.x, p.x), std::min(bmin.y, p.y), std::min(bmin.z, p.z));
            bmax = Vec3(std::max(bmax.x, p.x), std::max(bmax.y, p.y), std::max(bmax.z, p.z));
        }
        const float sx = std::max(1e-6f, bmax.x - bmin.x);
        const float sz = std::max(1e-6f, bmax.z - bmin.z);
        for (size_t i = 0; i < mesh.pos.size(); ++i)
            mesh.uv[i] = Vec2((mesh.pos[i].x - bmin.x) / sx,
                              (mesh.pos[i].z - bmin.z) / sz);
    }
    return true;
}

// ---------------------------------------------------------------------------
//  把模型空间网格烘焙成世界空间顶点数组（每 3 个顶点一个三角形）
//  model：模型矩阵（平移/旋转/缩放）；tint：顶点色（反照率）
//  返回包围盒，便于摆放
// ---------------------------------------------------------------------------
inline void bakeMesh(const MeshData& m, const Mat4& model, const Vec3& tint,
                     std::vector<Vertex>& out)
{
    const Mat4 nrmMat = normalMatrix(model);
    out.reserve(out.size() + m.idx.size());
    for (unsigned i : m.idx) {
        Vertex v;
        v.position = (model * Vec4(m.pos[i], 1.0f)).xyz();
        v.normal   = nrmMat.transformDir(m.nrm[i]).normalize();
        v.uv       = m.uv[i];
        v.color    = tint;
        out.push_back(v);
    }
}

// 模型包围盒
inline void meshBounds(const MeshData& m, Vec3& bmin, Vec3& bmax)
{
    bmin = Vec3(1e30f, 1e30f, 1e30f);
    bmax = Vec3(-1e30f, -1e30f, -1e30f);
    for (const Vec3& p : m.pos) {
        bmin = Vec3(std::min(bmin.x, p.x), std::min(bmin.y, p.y), std::min(bmin.z, p.z));
        bmax = Vec3(std::max(bmax.x, p.x), std::max(bmax.y, p.y), std::max(bmax.z, p.z));
    }
}

// 以"底部中心贴地 + 指定高度"的方式生成模型矩阵
//   targetH: 目标高度；yaw: 绕 Y 轴旋转角度
inline Mat4 placeMesh(const MeshData& m, const Vec3& basePos, float targetH, float yaw = 0.0f)
{
    Vec3 bmin, bmax;
    meshBounds(m, bmin, bmax);
    const float h = std::max(1e-6f, bmax.y - bmin.y);
    const float s = targetH / h;
    const Vec3 c((bmin.x + bmax.x) * 0.5f, bmin.y, (bmin.z + bmax.z) * 0.5f);
    // 先把模型缩放并移到"底面中心在原点"，再绕 Y 旋转，最后平移到 basePos
    Mat4 t1 = Mat4::translate(-c.x, -c.y, -c.z);
    Mat4 sc = Mat4::scale(s, s, s);
    Mat4 ry = Mat4::rotateY(yaw);
    Mat4 t2 = Mat4::translate(basePos.x, basePos.y, basePos.z);
    return t2 * ry * sc * t1;
}
