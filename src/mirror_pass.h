#pragma once
// ===========================================================================
//  mirror_pass.h —— 镜面平面反射 pass（半分辨率渲染 + 掩码合成）
//
//  【归属说明】镜面反射是任务书之外的演示加分项：
//    不纳入分工表、不列入删码考核，只要求在演示时讲清三步思路。
//  【包含方式】由 scene.h 在最末尾包含本文件（需要先用上 scene.h 里的
//    Scene / Camera / SceneParams / RenderOptions / RenderResult /
//    makeFrustum / aabbInFrustum / makeBatchUniforms）。不要单独作为入口头文件。
//
//  三步：
//  1) 镜面掩码：只把 MAT_MIRROR 画到临时缓冲，与主缓冲深度比较，
//     深度一致的像素才是这一帧真正看得到的镜面（被展品挡住的部分不算）
//  2) 镜像相机：eye/target 对镜面平面 x = MIRROR_X 做镜像，半分辨率渲染全场景；
//     打开世界空间裁剪面（只保留 x <= MIRROR_X 一侧），关闭背面剔除
//  3) 合成：镜面像素 = 反射色 * reflectivity + 镜面本色 * (1 - reflectivity)
// ===========================================================================
#include "scene.h"

// 镜面墙中心（世界坐标）：反射 pass 用它判断镜面是否落在当前画面里
inline Vec3 mirrorCenterWorld()
{
    return Vec3(hall::MIRROR_X, 2.1f, 0.5f);
}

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
            if (b.mat == MAT_MIRROR)
                mp.renderDrawCallRange(sc.tris, b.begin, b.count, PrimitiveType::TRIANGLES,
                                       makeBatchUniforms(sc, b, p, opt, R, R.view, R.proj, cam.eye));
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
            rp.renderDrawCallRange(sc.tris, b.begin, b.count, PrimitiveType::TRIANGLES, u);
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
