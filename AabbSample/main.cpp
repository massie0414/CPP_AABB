// AABB (軸平行境界ボックス) の当たり判定サンプル (Win32 + GDI+)
//
// 2つのAABBについて、X・Y・Zそれぞれの軸で区間が重なっているかを調べ、
// すべての軸で重なっていれば「衝突」と判定する様子を3Dで表示します。
// 回転する棒に切り替えると、AABBだけでは正しく判定できない場合も確認できます。
//
// 座標はXが右、Yが上、Zが奥に向かって増える左手系です。

#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <objidl.h>
#include <dwmapi.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <numbers>
#include <string>

// NOMINMAXを定義するとGDI+のヘッダーがmin/maxを見つけられないため補う
namespace Gdiplus
{
    using std::max;
    using std::min;
}
#include <gdiplus.h>

#include "Aabb.h"

#pragma comment(lib, "gdiplus.lib")
#pragma comment(lib, "dwmapi.lib")

using namespace Gdiplus;
using Collision::AABB;
using Collision::OBB;
using Collision::Vector3;

namespace
{
    // 画面はこの大きさを基準に設計し、ウィンドウサイズに合わせて拡大縮小する
    constexpr float kCanvasWidth = 1280.0f;
    constexpr float kCanvasHeight = 720.0f;

    // 左側の3D表示
    constexpr float kFieldLeft = 40.0f;
    constexpr float kFieldTop = 104.0f;
    constexpr float kFieldWidth = 640.0f;
    constexpr float kFieldHeight = 548.0f;

    // 右側のパネル
    constexpr float kPanelLeft = 700.0f;
    constexpr float kPanelWidth = 540.0f;

    // 大きさと移動量は、float で誤差なく表せる値 (0.25の倍数) にしている。
    // そのため、キー操作で2つの箱をちょうど接する位置に置ける。
    constexpr AABB kBoxA = { { -0.75f, -0.75f, -0.75f }, { 0.75f, 0.75f, 0.75f } }; // 固定
    constexpr Vector3 kBoxHalfSize = { 0.5f, 0.5f, 0.75f };                         // 動く箱
    constexpr Vector3 kStickHalfSize = { 1.25f, 0.125f, 0.125f };                   // 回転する棒
    constexpr float kMoveStep = 0.25f;
    constexpr float kMaxMove = 2.25f;            // XとZの移動範囲
    constexpr float kMaxHeight = 1.5f;
    constexpr float kMinBoxHeight = -1.0f;
    constexpr float kMinStickHeight = -0.25f;    // 棒が縦になっても床に埋まらない高さ
    constexpr float kFollowSpeed = 3.0f;         // 自動の軌道へ戻る速さ (1秒あたり)
    constexpr float kStickSpeed = 40.0f;         // 棒の回転の速さ (度 / 秒)

    // カメラ
    constexpr float kStartYaw = 38.0f;
    constexpr float kStartPitch = 26.0f;
    constexpr float kCameraDistance = 12.0f;
    constexpr float kFocalLength = 690.0f;
    constexpr Vector3 kCameraTarget = { 0.0f, -0.55f, -0.2f };
    constexpr float kFloorY = -1.5f;
    constexpr float kFloorSize = 3.0f;

    // 自動で動くときの、物体Bの中心の軌道
    Vector3 AutoPosition(float time, bool isStick)
    {
        const float height = isStick ? 0.6f + 0.7f * std::sin(time * 0.9f + 0.5f)
                                     : 0.3f + 1.2f * std::sin(time * 0.9f + 0.5f);
        return { 2.1f * std::sin(time * 0.6f - 1.5f), height, 1.5f * std::sin(time * 0.43f + 0.6f) };
    }

    // 状態
    bool g_isStick = false; // Bを回転する棒にする
    float g_time = 0.0f;
    Vector3 g_position = AutoPosition(0.0f, false); // Bの中心
    float g_angle = 30.0f;  // 棒の角度 (度)
    bool g_paused = false;
    float g_yaw = kStartYaw;     // 度
    float g_pitch = kStartPitch; // 度
    bool g_dragging = false;
    POINT g_dragPosition = {};

    const Color kBackgroundColor(255, 24, 27, 36);
    const Color kTextColor(255, 235, 238, 245);
    const Color kSubTextColor(255, 160, 168, 185);
    const Color kPanelColor(255, 36, 41, 54);
    const Color kLineColor(255, 74, 82, 102);
    const Color kAColor(255, 120, 220, 130);
    const Color kBColor(255, 84, 190, 255);
    const Color kHitColor(255, 255, 122, 105);
    const Color kOverlapColor(255, 255, 214, 92);

    Color WithAlpha(const Color& color, BYTE alpha)
    {
        return Color(alpha, color.GetR(), color.GetG(), color.GetB());
    }

    // ------------------------------------------------------------
    // 判定
    // ------------------------------------------------------------
    // 1つの軸について、2つの区間の関係を調べた結果 (表示用)
    struct AxisResult
    {
        float minA = 0.0f;
        float maxA = 0.0f;
        float minB = 0.0f;
        float maxB = 0.0f;
        float overlap = 0.0f; // 重なりの長さ。0なら接触、負ならすき間の大きさ。
        bool hit = false;
    };

    struct JudgeResult
    {
        OBB shapeB;            // Bの実際の形
        AABB boxB;             // Bを囲むAABB
        AxisResult axes[3];    // X、Y、Z
        bool hitAabb = false;  // AABB同士の判定 (Broad Phase)
        bool hitShape = false; // 実際の形の判定 (Narrow Phase)
    };

    AxisResult JudgeAxis(float minA, float maxA, float minB, float maxB)
    {
        return { minA, maxA, minB, maxB, std::min(maxA, maxB) - std::max(minA, minB), minA <= maxB && maxA >= minB };
    }

    OBB GetShapeB()
    {
        OBB shape;
        shape.center = g_position;
        if (!g_isStick)
        {
            shape.axes[0] = { 1.0f, 0.0f, 0.0f };
            shape.axes[1] = { 0.0f, 1.0f, 0.0f };
            shape.axes[2] = { 0.0f, 0.0f, 1.0f };
            shape.halfSize[0] = kBoxHalfSize.x;
            shape.halfSize[1] = kBoxHalfSize.y;
            shape.halfSize[2] = kBoxHalfSize.z;
            return shape;
        }

        // Z軸の周りに回しながら、Y軸の周りにもゆっくり向きを変える
        const float roll = g_angle * std::numbers::pi_v<float> / 180.0f;
        const float yaw = roll * 0.5f;
        shape.axes[0] = { std::cos(roll) * std::cos(yaw), std::sin(roll), std::cos(roll) * std::sin(yaw) };
        shape.axes[2] = { -std::sin(yaw), 0.0f, std::cos(yaw) };
        shape.axes[1] = Collision::Cross(shape.axes[2], shape.axes[0]);
        shape.halfSize[0] = kStickHalfSize.x;
        shape.halfSize[1] = kStickHalfSize.y;
        shape.halfSize[2] = kStickHalfSize.z;
        return shape;
    }

    JudgeResult Judge()
    {
        JudgeResult result;
        result.shapeB = GetShapeB();
        result.boxB = g_isStick ? Collision::MakeBounds(result.shapeB) : Collision::MakeAABB(g_position, kBoxHalfSize);

        // ★ ここがポイント: まずAABB同士で判定し、重なったときだけ実際の形で詳しく調べる
        result.hitAabb = Collision::Intersects(kBoxA, result.boxB);
        result.hitShape = result.hitAabb && (!g_isStick || Collision::Intersects(kBoxA, result.shapeB));

        // 軸ごとの結果は、画面に表示するために求めておく
        const AABB& a = kBoxA;
        const AABB& b = result.boxB;
        result.axes[0] = JudgeAxis(a.min.x, a.max.x, b.min.x, b.max.x);
        result.axes[1] = JudgeAxis(a.min.y, a.max.y, b.min.y, b.max.y);
        result.axes[2] = JudgeAxis(a.min.z, a.max.z, b.min.z, b.max.z);
        return result;
    }

    // ------------------------------------------------------------
    // 更新
    // ------------------------------------------------------------
    void Update(float deltaTime)
    {
        if (g_paused)
        {
            return;
        }

        g_time += deltaTime;
        g_angle = std::fmod(g_angle + kStickSpeed * deltaTime, 720.0f); // 2周で元の向きに戻る

        // キー操作で動かした後も急に飛ばないように、軌道へ一定の速さで近づける
        const Vector3 toTarget = AutoPosition(g_time, g_isStick) - g_position;
        const float distance = Collision::Length(toTarget);
        const float step = kFollowSpeed * deltaTime;
        g_position = g_position + toTarget * (distance > step ? step / distance : 1.0f);
    }

    void Reset()
    {
        g_time = 0.0f;
        g_position = AutoPosition(0.0f, g_isStick);
        g_angle = 30.0f;
        g_paused = false;
        g_yaw = kStartYaw;
        g_pitch = kStartPitch;
    }

    // 0.25刻みの位置へ動かす。離した位置で結果を確認できるように止めておく。
    void MoveB(float x, float y, float z)
    {
        const auto snap = [](float value) { return std::round(value / kMoveStep) * kMoveStep; };
        g_position.x = std::clamp(snap(g_position.x + x), -kMaxMove, kMaxMove);
        g_position.y = std::clamp(snap(g_position.y + y), g_isStick ? kMinStickHeight : kMinBoxHeight, kMaxHeight);
        g_position.z = std::clamp(snap(g_position.z + z), -kMaxMove, kMaxMove);
        g_paused = true;
    }

    void RotateStick(float degrees)
    {
        if (g_isStick)
        {
            g_angle = std::fmod(g_angle + degrees + 720.0f, 720.0f);
            g_paused = true;
        }
    }

    void ToggleShape()
    {
        g_isStick = !g_isStick;
        g_position.y = std::max(g_position.y, g_isStick ? kMinStickHeight : kMinBoxHeight);
    }

    void RotateView(float yaw, float pitch)
    {
        g_yaw = std::remainder(g_yaw + yaw, 360.0f);
        g_pitch = std::clamp(g_pitch + pitch, 0.0f, 80.0f);
    }

    void OnKeyDown(HWND hwnd, WPARAM key)
    {
        switch (key)
        {
        case VK_LEFT:   MoveB(-kMoveStep, 0.0f, 0.0f); break;
        case VK_RIGHT:  MoveB(kMoveStep, 0.0f, 0.0f); break;
        case VK_UP:     MoveB(0.0f, 0.0f, kMoveStep); break;
        case VK_DOWN:   MoveB(0.0f, 0.0f, -kMoveStep); break;
        case 'W':       MoveB(0.0f, kMoveStep, 0.0f); break;
        case 'S':       MoveB(0.0f, -kMoveStep, 0.0f); break;
        case 'T':       ToggleShape(); break;
        case 'Q':       RotateStick(5.0f); break;
        case 'E':       RotateStick(-5.0f); break;
        case VK_SPACE:  g_paused = !g_paused; break;
        case 'R':       Reset(); break;
        case VK_ESCAPE: DestroyWindow(hwnd); break;
        }
    }

    // ------------------------------------------------------------
    // 画面の拡大縮小 (縦横比を保って中央に表示)
    // ------------------------------------------------------------
    struct ViewTransform
    {
        float scale = 1.0f;
        float offsetX = 0.0f;
        float offsetY = 0.0f;
    };

    ViewTransform GetViewTransform(HWND hwnd)
    {
        RECT rect;
        GetClientRect(hwnd, &rect);
        const float width = static_cast<float>(rect.right);
        const float height = static_cast<float>(rect.bottom);

        ViewTransform view;
        view.scale = std::max(std::min(width / kCanvasWidth, height / kCanvasHeight), 0.001f);
        view.offsetX = (width - kCanvasWidth * view.scale) * 0.5f;
        view.offsetY = (height - kCanvasHeight * view.scale) * 0.5f;
        return view;
    }

    bool IsInField(HWND hwnd, POINT position)
    {
        const ViewTransform view = GetViewTransform(hwnd);
        const float x = (position.x - view.offsetX) / view.scale;
        const float y = (position.y - view.offsetY) / view.scale;
        return x >= kFieldLeft && x <= kFieldLeft + kFieldWidth
            && y >= kFieldTop && y <= kFieldTop + kFieldHeight;
    }

    // ------------------------------------------------------------
    // カメラ (3Dの座標を画面の座標に変換する)
    // ------------------------------------------------------------
    struct Camera
    {
        Vector3 position;
        Vector3 right;
        Vector3 up;
        Vector3 forward;

        PointF Project(const Vector3& p) const
        {
            const Vector3 v = p - position;
            const float scale = kFocalLength / Collision::Dot(v, forward);
            return PointF(
                kFieldLeft + kFieldWidth * 0.5f + Collision::Dot(v, right) * scale,
                kFieldTop + kFieldHeight * 0.5f - Collision::Dot(v, up) * scale);
        }
    };

    Camera GetCamera()
    {
        constexpr float toRadians = std::numbers::pi_v<float> / 180.0f;
        const float yaw = g_yaw * toRadians;
        const float pitch = g_pitch * toRadians;
        const Vector3 back = {
            std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch) };

        Camera camera;
        camera.position = kCameraTarget + back * kCameraDistance;
        camera.forward = back * -1.0f;
        camera.right = { std::cos(yaw), 0.0f, std::sin(yaw) };
        camera.up = Collision::Cross(camera.forward, camera.right);
        return camera;
    }

    // ------------------------------------------------------------
    // 描画
    // ------------------------------------------------------------
    void DrawTextAt(Graphics& g, const std::wstring& text, float x, float y, float size,
        const Color& color, StringAlignment align = StringAlignmentNear, INT style = FontStyleRegular)
    {
        const Font font(L"Yu Gothic UI", size, style, UnitPixel);
        const SolidBrush brush(color);
        StringFormat format(StringFormat::GenericTypographic());
        format.SetAlignment(align);
        g.DrawString(text.c_str(), -1, &font, PointF(x, y), &format, &brush);
    }

    // 小数2桁。「-0.00」にならないように丸めてから文字列にする。
    std::wstring Number(float value)
    {
        const float rounded = std::round(value * 100.0f) / 100.0f;
        return std::format(L"{:.2f}", rounded == 0.0f ? 0.0f : rounded);
    }

    void DrawLine3D(Graphics& g, const Pen& pen, const Camera& camera, const Vector3& from, const Vector3& to)
    {
        g.DrawLine(&pen, camera.Project(from), camera.Project(to));
    }

    void FillQuad3D(Graphics& g, const Color& color, const Camera& camera, const Vector3 (&corners)[4])
    {
        const PointF points[] = {
            camera.Project(corners[0]), camera.Project(corners[1]), camera.Project(corners[2]), camera.Project(corners[3]) };
        const SolidBrush brush(color);
        g.FillPolygon(&brush, points, 4);
    }

    OBB ToOBB(const AABB& box)
    {
        const Vector3 half = (box.max - box.min) * 0.5f;
        return { (box.min + box.max) * 0.5f,
            { { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } }, { half.x, half.y, half.z } };
    }

    // 箱の6面のうち、カメラに向いている面 (front = true) か、裏側の面だけを描く
    void DrawBoxFaces(Graphics& g, const Camera& camera, const OBB& box, bool front, const Color& fill, const Pen& edge)
    {
        for (int i = 0; i < 6; ++i)
        {
            const int axis = i / 2;
            const Vector3 normal = box.axes[axis] * (i % 2 == 0 ? 1.0f : -1.0f);
            const Vector3 center = box.center + normal * box.halfSize[axis];
            if ((Collision::Dot(normal, camera.position - center) > 0.0f) != front)
            {
                continue;
            }

            const Vector3 u = box.axes[(axis + 1) % 3] * box.halfSize[(axis + 1) % 3];
            const Vector3 v = box.axes[(axis + 2) % 3] * box.halfSize[(axis + 2) % 3];
            const Vector3 corners[4] = { center + u + v, center - u + v, center - u - v, center + u - v };

            // 面の向きで明るさを少し変えて、立体に見えるようにする
            const float light = 0.72f + 0.28f * std::abs(normal.y) + 0.12f * std::abs(normal.x);
            const auto shade = [&](BYTE value) { return static_cast<BYTE>(std::min(value * light, 255.0f)); };
            FillQuad3D(g, Color(fill.GetA(), shade(fill.GetR()), shade(fill.GetG()), shade(fill.GetB())), camera, corners);
            for (int k = 0; k < 4; ++k)
            {
                DrawLine3D(g, edge, camera, corners[k], corners[(k + 1) % 4]);
            }
        }
    }

    // BをAより手前に描くか。離れているときは、2つを分ける面のどちら側にカメラがあるかで決まる。
    bool IsBInFront(const Camera& camera, const JudgeResult& result)
    {
        Vector3 axis;
        if (Collision::FindSeparatingAxis(kBoxA, result.shapeB, axis))
        {
            // Aの中で、Bの方向に最も出ている頂点
            const Vector3 corner = {
                axis.x > 0.0f ? kBoxA.max.x : kBoxA.min.x,
                axis.y > 0.0f ? kBoxA.max.y : kBoxA.min.y,
                axis.z > 0.0f ? kBoxA.max.z : kBoxA.min.z };
            return Collision::Dot(camera.position - corner, axis) > 0.0f;
        }
        const Vector3 centerA = (kBoxA.min + kBoxA.max) * 0.5f;
        return Collision::Length(camera.position - result.shapeB.center) < Collision::Length(camera.position - centerA);
    }

    // 床の格子と影
    void DrawFloor(Graphics& g, const Camera& camera, const JudgeResult& result)
    {
        const Pen grid(WithAlpha(kLineColor, 120), 1.0f);
        for (int i = -3; i <= 3; ++i)
        {
            const float p = static_cast<float>(i);
            DrawLine3D(g, grid, camera, { p, kFloorY, -kFloorSize }, { p, kFloorY, kFloorSize });
            DrawLine3D(g, grid, camera, { -kFloorSize, kFloorY, p }, { kFloorSize, kFloorY, p });
        }
        for (const AABB& box : { kBoxA, result.boxB })
        {
            FillQuad3D(g, Color(100, 10, 12, 18), camera, {
                { box.min.x, kFloorY, box.min.z }, { box.max.x, kFloorY, box.min.z },
                { box.max.x, kFloorY, box.max.z }, { box.min.x, kFloorY, box.max.z } });
        }
    }

    // 床の端に置いた座標軸に、2つの箱の区間を映す。3本の線がすべて黄色を含むと衝突。
    void DrawAxisProjections(Graphics& g, const Camera& camera, const JudgeResult& result)
    {
        constexpr float edge = kFloorSize + 0.3f;
        constexpr float shift = 0.16f; // AとBの線をずらす量
        const wchar_t* names[] = { L"X", L"Y", L"Z" };

        const auto pointAt = [&](int axis, float value, float side) -> Vector3
        {
            switch (axis)
            {
            case 0:  return { value, kFloorY, -edge - side };
            case 1:  return { -edge - side, value, -edge };
            default: return { edge + side, kFloorY, value };
            }
        };

        const Pen axisPen(kLineColor, 1.5f);
        const Pen penA(kAColor, 5.0f);
        const Pen penB(kBColor, 5.0f);
        const Pen overlapPen(kOverlapColor, 7.0f);
        for (int i = 0; i < 3; ++i)
        {
            const AxisResult& axis = result.axes[i];
            const float start = i == 1 ? kFloorY : -kFloorSize;
            const float end = i == 1 ? 2.2f : kFloorSize;
            DrawLine3D(g, axisPen, camera, pointAt(i, start, 0.0f), pointAt(i, end, 0.0f));
            DrawLine3D(g, penA, camera, pointAt(i, axis.minA, 0.0f), pointAt(i, axis.maxA, 0.0f));
            DrawLine3D(g, penB, camera, pointAt(i, axis.minB, shift), pointAt(i, axis.maxB, shift));
            if (axis.overlap > 0.0f)
            {
                DrawLine3D(g, overlapPen, camera, pointAt(i, std::max(axis.minA, axis.minB), shift * 2.0f),
                    pointAt(i, std::min(axis.maxA, axis.maxB), shift * 2.0f));
            }
            const PointF label = camera.Project(pointAt(i, end + 0.25f, 0.0f));
            DrawTextAt(g, names[i], label.X, label.Y - 11.0f, 17.0f, kSubTextColor, StringAlignmentCenter, FontStyleBold);
        }
    }

    // 左側: 3D表示
    void DrawField(Graphics& g, const JudgeResult& result)
    {
        const RectF field(kFieldLeft, kFieldTop, kFieldWidth, kFieldHeight);
        const SolidBrush panel(kPanelColor);
        g.FillRectangle(&panel, field);

        const GraphicsState state = g.Save();
        g.SetClip(field);

        const Camera camera = GetCamera();
        DrawFloor(g, camera, result);
        DrawAxisProjections(g, camera, result);

        const auto drawA = [&]
        {
            const OBB box = ToOBB(kBoxA);
            const Color fill = WithAlpha(result.hitShape ? kHitColor : kAColor, 80);
            DrawBoxFaces(g, camera, box, false, WithAlpha(fill, 40), Pen(WithAlpha(kAColor, 90), 1.5f));
            DrawBoxFaces(g, camera, box, true, fill, Pen(kAColor, 2.5f));
        };
        const auto drawB = [&]
        {
            const Color fill = result.hitShape ? kHitColor : kBColor;
            const OBB box = ToOBB(result.boxB);
            if (!g_isStick)
            {
                DrawBoxFaces(g, camera, box, false, WithAlpha(fill, 40), Pen(WithAlpha(kBColor, 90), 1.5f));
                DrawBoxFaces(g, camera, box, true, WithAlpha(fill, 80), Pen(kBColor, 2.5f));
                return;
            }

            // 棒を囲むAABBは、破線と薄い面で描く
            Pen boundsPen(WithAlpha(kBColor, 200), 1.5f);
            boundsPen.SetDashStyle(DashStyleDash);
            DrawBoxFaces(g, camera, box, false, WithAlpha(kBColor, 14), boundsPen);
            DrawBoxFaces(g, camera, result.shapeB, true, WithAlpha(fill, 235), Pen(kBackgroundColor, 1.0f));
            DrawBoxFaces(g, camera, box, true, WithAlpha(kBColor, 14), boundsPen);
        };

        if (IsBInFront(camera, result))
        {
            drawA();
            drawB();
        }
        else
        {
            drawB();
            drawA();
        }

        // 2つのAABBが重なっている部分
        if (result.hitAabb)
        {
            DrawBoxFaces(g, camera, ToOBB(Collision::Overlap(kBoxA, result.boxB)), true,
                WithAlpha(kOverlapColor, 90), Pen(kOverlapColor, 2.0f));
        }

        // 名前は箱の上に置く
        const auto drawName = [&](const wchar_t* name, const AABB& box, const Color& color)
        {
            const PointF top = camera.Project({ (box.min.x + box.max.x) * 0.5f, box.max.y, (box.min.z + box.max.z) * 0.5f });
            DrawTextAt(g, name, top.X, top.Y - 12.0f, 20.0f, color, StringAlignmentCenter, FontStyleBold);
        };
        drawName(L"A", kBoxA, kAColor);
        drawName(L"B", result.boxB, kBColor);

        g.Restore(state);

        // 凡例
        DrawTextAt(g, L"■ A（固定）", kFieldLeft + 16.0f, kFieldTop + 12.0f, 16.0f, kAColor);
        DrawTextAt(g, g_isStick ? L"■ B（回転する棒と、それを囲むAABB）" : L"■ B（動く箱）", kFieldLeft + 116.0f, kFieldTop + 12.0f,
            16.0f, kBColor);
        DrawTextAt(g, L"■ AABBの重なり", kFieldLeft + 420.0f, kFieldTop + 12.0f, 16.0f, kOverlapColor);
        DrawTextAt(g, L"床の端の線：各軸に映したAとBの区間", kFieldLeft + 16.0f, kFieldTop + kFieldHeight - 34.0f,
            16.0f, kSubTextColor);
    }

    // 右上: 最小座標と最大座標
    void DrawMinMax(Graphics& g, const JudgeResult& result)
    {
        constexpr float top = 104.0f;
        const SolidBrush panel(kPanelColor);
        g.FillRectangle(&panel, kPanelLeft, top, kPanelWidth, 104.0f);

        const auto toText = [](const Vector3& v) { return std::format(L"({}, {}, {})", Number(v.x), Number(v.y), Number(v.z)); };
        DrawTextAt(g, L"min (x, y, z)", kPanelLeft + 60.0f, top + 10.0f, 16.0f, kSubTextColor);
        DrawTextAt(g, L"max (x, y, z)", kPanelLeft + 300.0f, top + 10.0f, 16.0f, kSubTextColor);
        const auto drawRow = [&](const wchar_t* name, const AABB& box, float y, const Color& color)
        {
            DrawTextAt(g, name, kPanelLeft + 20.0f, y, 19.0f, color, StringAlignmentNear, FontStyleBold);
            DrawTextAt(g, toText(box.min), kPanelLeft + 60.0f, y, 19.0f, kTextColor);
            DrawTextAt(g, toText(box.max), kPanelLeft + 300.0f, y, 19.0f, kTextColor);
        };
        drawRow(L"A", kBoxA, top + 36.0f, kAColor);
        drawRow(L"B", result.boxB, top + 66.0f, kBColor);
    }

    // 右中: 軸ごとの区間の重なり
    void DrawAxes(Graphics& g, const JudgeResult& result)
    {
        constexpr float top = 220.0f;
        constexpr float left = kPanelLeft + 56.0f;
        constexpr float width = 320.0f;
        constexpr float range = 3.6f; // 表示する座標の範囲 (±)
        const SolidBrush panel(kPanelColor);
        g.FillRectangle(&panel, kPanelLeft, top, kPanelWidth, 290.0f);
        DrawTextAt(g, L"軸ごとに、AとBの区間が重なっているかを調べる", kPanelLeft + 20.0f, top + 10.0f, 16.0f, kTextColor);

        const auto toX = [&](float value) { return left + width * (value + range) / (range * 2.0f); };
        const wchar_t* names[] = { L"X", L"Y", L"Z" };
        const wchar_t* fields[] = { L"x", L"y", L"z" };
        const SolidBrush brushA(kAColor);
        const SolidBrush brushB(kBColor);
        const SolidBrush overlapBrush(WithAlpha(kOverlapColor, 90));
        const Pen linePen(kLineColor, 1.0f);
        const Pen touchPen(kOverlapColor, 2.0f);
        for (int i = 0; i < 3; ++i)
        {
            const AxisResult& axis = result.axes[i];
            const float y = top + 44.0f + 82.0f * i;
            DrawTextAt(g, names[i], kPanelLeft + 20.0f, y + 8.0f, 24.0f, kTextColor, StringAlignmentNear, FontStyleBold);

            g.DrawLine(&linePen, left, y + 24.0f, left + width, y + 24.0f);
            const float overlapLeft = toX(std::max(axis.minA, axis.minB));
            if (axis.overlap > 0.0f)
            {
                g.FillRectangle(&overlapBrush, overlapLeft, y, toX(std::min(axis.maxA, axis.maxB)) - overlapLeft, 48.0f);
            }
            g.FillRectangle(&brushA, toX(axis.minA), y + 9.0f, toX(axis.maxA) - toX(axis.minA), 11.0f);
            g.FillRectangle(&brushB, toX(axis.minB), y + 28.0f, toX(axis.maxB) - toX(axis.minB), 11.0f);
            if (axis.overlap == 0.0f)
            {
                g.DrawLine(&touchPen, overlapLeft, y, overlapLeft, y + 48.0f);
            }

            const std::wstring state = axis.overlap > 0.0f ? std::format(L"重なり {}", Number(axis.overlap))
                : axis.overlap == 0.0f ? std::wstring(L"接触")
                : std::format(L"すき間 {}", Number(-axis.overlap));
            DrawTextAt(g, state, kPanelLeft + kPanelWidth - 20.0f, y + 11.0f, 19.0f,
                axis.hit ? kOverlapColor : kSubTextColor, StringAlignmentFar, FontStyleBold);

            const auto drawCondition = [&](const std::wstring& text, bool ok, float x)
            {
                DrawTextAt(g, std::format(L"{} {}", ok ? L"○" : L"×", text), x, y + 50.0f, 15.0f, ok ? kTextColor : kSubTextColor);
            };
            drawCondition(std::format(L"a.min.{0} <= b.max.{0}", fields[i]), axis.minA <= axis.maxB, left);
            drawCondition(std::format(L"a.max.{0} >= b.min.{0}", fields[i]), axis.maxA >= axis.minB, left + 190.0f);
        }
    }

    // 右下: 判定結果
    void DrawResults(Graphics& g, const JudgeResult& result)
    {
        constexpr float top = 522.0f;
        const SolidBrush panel(kPanelColor);
        g.FillRectangle(&panel, kPanelLeft, top, kPanelWidth, 130.0f);

        const auto drawRow = [&](int row, const wchar_t* name, const std::wstring& condition,
            const std::wstring& value, const Color& color)
        {
            const float y = top + 14.0f + 36.0f * row;
            DrawTextAt(g, name, kPanelLeft + 20.0f, y + 2.0f, 18.0f, kTextColor);
            DrawTextAt(g, condition, kPanelLeft + 160.0f, y + 4.0f, 16.0f, kSubTextColor);
            DrawTextAt(g, value, kPanelLeft + kPanelWidth - 20.0f, y, 21.0f, color, StringAlignmentFar, FontStyleBold);
        };

        const int count = static_cast<int>(std::count_if(std::begin(result.axes), std::end(result.axes),
            [](const AxisResult& axis) { return axis.hit; }));
        drawRow(0, L"重なっている軸", L"3軸すべてなら衝突", std::format(L"{} / 3", count), count == 3 ? kOverlapColor : kSubTextColor);
        drawRow(1, L"AABBの判定", L"Broad Phase（広域判定）", result.hitAabb ? L"重なっている" : L"離れている",
            result.hitAabb ? kOverlapColor : kBColor);

        const std::wstring shape = !g_isStick ? L"箱そのものなのでAABBと同じ" : L"Narrow Phase（詳細判定）";
        const std::wstring value = !result.hitAabb && g_isStick ? L"調べなくてよい" : result.hitShape ? L"衝突" : L"衝突なし";
        drawRow(2, L"実際の形の判定", shape, value, result.hitShape ? kHitColor : kBColor);
    }

    void DrawScene(Graphics& g)
    {
        const JudgeResult result = Judge();

        // AABBは重なっているのに、実際の形は当たっていない状態
        const bool isCandidateOnly = result.hitAabb && !result.hitShape;

        DrawTextAt(g, L"AABBの当たり判定サンプル", 40.0f, 18.0f, 30.0f, kTextColor, StringAlignmentNear, FontStyleBold);
        DrawTextAt(g, g_isStick ? L"AABBが重なっていても、中にある実際の形は当たっていないことがあります。"
            : L"X・Y・Zのすべての軸で区間が重なっていれば、2つの箱は衝突しています。",
            40.0f, 62.0f, 17.0f, kSubTextColor);
        DrawTextAt(g, isCandidateOnly ? L"候補だが衝突なし" : result.hitShape ? L"衝突" : L"衝突なし", 1240.0f, 14.0f, 36.0f,
            isCandidateOnly ? kOverlapColor : result.hitShape ? kHitColor : kBColor, StringAlignmentFar, FontStyleBold);
        DrawTextAt(g, std::format(L"B：{}{}", g_isStick ? L"回転する棒" : L"箱", g_paused ? L"　[一時停止中]" : L""),
            1240.0f, 62.0f, 17.0f, kSubTextColor, StringAlignmentFar);

        DrawField(g, result);
        DrawMinMax(g, result);
        DrawAxes(g, result);
        DrawResults(g, result);

        DrawTextAt(g, L"ドラッグ: 視点　　←→: X　　↑↓: Z　　W/S: Y　　T: 箱 / 棒　　Q/E: 棒を回す　　Space: 一時停止 / 再開　　R: 最初から　　Esc: 終了",
            40.0f, 672.0f, 17.0f, kSubTextColor);
    }

    void OnPaint(HWND hwnd)
    {
        PAINTSTRUCT ps;
        const HDC hdc = BeginPaint(hwnd, &ps);

        RECT rect;
        GetClientRect(hwnd, &rect);
        const int width = rect.right;
        const int height = rect.bottom;

        if (width > 0 && height > 0)
        {
            // ちらつき防止のため、裏画面に描いてからまとめて転送する
            const HDC backDc = CreateCompatibleDC(hdc);
            const HBITMAP backBitmap = CreateCompatibleBitmap(hdc, width, height);
            const HGDIOBJ oldBitmap = SelectObject(backDc, backBitmap);
            {
                Graphics g(backDc);
                g.SetSmoothingMode(SmoothingModeAntiAlias);
                g.SetTextRenderingHint(TextRenderingHintAntiAlias);
                g.Clear(kBackgroundColor);

                const ViewTransform view = GetViewTransform(hwnd);
                g.TranslateTransform(view.offsetX, view.offsetY);
                g.ScaleTransform(view.scale, view.scale);
                DrawScene(g);
            }
            BitBlt(hdc, 0, 0, width, height, backDc, 0, 0, SRCCOPY);

            SelectObject(backDc, oldBitmap);
            DeleteObject(backBitmap);
            DeleteDC(backDc);
        }

        EndPaint(hwnd, &ps);
    }

    // ------------------------------------------------------------
    // ウィンドウ
    // ------------------------------------------------------------
    LRESULT CALLBACK WindowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
    {
        switch (message)
        {
        case WM_KEYDOWN:
            OnKeyDown(hwnd, wParam);
            return 0;
        case WM_LBUTTONDOWN:
        {
            const POINT position = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
            if (IsInField(hwnd, position))
            {
                g_dragging = true;
                g_dragPosition = position;
                SetCapture(hwnd);
            }
            return 0;
        }
        case WM_MOUSEMOVE:
            if (g_dragging)
            {
                const POINT position = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
                const float degreesPerPixel = 0.4f / GetViewTransform(hwnd).scale;
                RotateView((g_dragPosition.x - position.x) * degreesPerPixel,
                    (position.y - g_dragPosition.y) * degreesPerPixel);
                g_dragPosition = position;
            }
            return 0;
        case WM_LBUTTONUP:
            if (g_dragging)
            {
                ReleaseCapture();
            }
            return 0;
        case WM_CAPTURECHANGED:
            g_dragging = false;
            return 0;
        case WM_PAINT:
            OnPaint(hwnd);
            return 0;
        case WM_ERASEBKGND:
            return 1; // 背景も裏画面で描くので消去しない
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        }
        return DefWindowProcW(hwnd, message, wParam, lParam);
    }

    HWND CreateMainWindow(HINSTANCE instance)
    {
        WNDCLASSEXW wc = { sizeof(wc) };
        wc.style = CS_HREDRAW | CS_VREDRAW;
        wc.lpfnWndProc = WindowProc;
        wc.hInstance = instance;
        wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        wc.lpszClassName = L"AabbSampleWindow";
        if (!RegisterClassExW(&wc))
        {
            return nullptr;
        }

        // 描画領域が1280x720 (画面の拡大率を考慮) になるウィンドウサイズを求める
        const UINT dpi = GetDpiForSystem();
        RECT rect = { 0, 0,
            MulDiv(static_cast<int>(kCanvasWidth), dpi, 96),
            MulDiv(static_cast<int>(kCanvasHeight), dpi, 96) };
        AdjustWindowRectExForDpi(&rect, WS_OVERLAPPEDWINDOW, FALSE, 0, dpi);

        return CreateWindowExW(0, wc.lpszClassName, L"AABBの当たり判定サンプル", WS_OVERLAPPEDWINDOW,
            CW_USEDEFAULT, CW_USEDEFAULT, rect.right - rect.left, rect.bottom - rect.top,
            nullptr, nullptr, instance, nullptr);
    }

    int RunMainLoop(HWND hwnd)
    {
        using Clock = std::chrono::steady_clock;
        auto previousTime = Clock::now();

        while (true)
        {
            MSG msg;
            while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
            {
                if (msg.message == WM_QUIT)
                {
                    return static_cast<int>(msg.wParam);
                }
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }

            // 前のフレームからの経過秒数。ウィンドウ移動中などで
            // 長く止まったときに値が飛ばないよう、上限を設ける。
            const auto currentTime = Clock::now();
            const float deltaTime = std::chrono::duration<float>(currentTime - previousTime).count();
            previousTime = currentTime;
            Update(std::min(deltaTime, 0.1f));

            InvalidateRect(hwnd, nullptr, FALSE);
            UpdateWindow(hwnd);

            // 画面の更新タイミングまで待つ
            if (FAILED(DwmFlush()))
            {
                Sleep(16);
            }
        }
    }
}

int WINAPI wWinMain(_In_ HINSTANCE instance, _In_opt_ HINSTANCE, _In_ PWSTR, _In_ int showCommand)
{
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);

    ULONG_PTR gdiplusToken = 0;
    const GdiplusStartupInput startupInput;
    if (GdiplusStartup(&gdiplusToken, &startupInput, nullptr) != Ok)
    {
        return 1;
    }

    int result = 1;
    if (const HWND hwnd = CreateMainWindow(instance))
    {
        ShowWindow(hwnd, showCommand);
        result = RunMainLoop(hwnd);
    }

    GdiplusShutdown(gdiplusToken);
    return result;
}
