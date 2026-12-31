// AABB (軸平行境界ボックス) の当たり判定
#pragma once

#include <algorithm>
#include <cmath>

namespace Collision
{
    struct Vector3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    inline Vector3 operator+(const Vector3& a, const Vector3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
    inline Vector3 operator-(const Vector3& a, const Vector3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    inline Vector3 operator*(const Vector3& v, float s) { return { v.x * s, v.y * s, v.z * s }; }

    // 内積
    inline float Dot(const Vector3& a, const Vector3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    // 外積
    inline Vector3 Cross(const Vector3& a, const Vector3& b)
    {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x };
    }

    inline float Length(const Vector3& v)
    {
        return std::sqrt(Dot(v, v));
    }

    // ------------------------------------------------------------
    // AABB: 各軸の最小値と最大値で表す箱
    // ------------------------------------------------------------
    struct AABB
    {
        Vector3 min;
        Vector3 max;
    };

    // 中心と、各軸の大きさの半分からAABBを作る
    inline AABB MakeAABB(const Vector3& center, const Vector3& halfSize)
    {
        return { center - halfSize, center + halfSize };
    }

    // AABB同士の当たり判定。X・Y・Zのすべての軸で区間が重なっていれば衝突。
    // 境界がちょうど接している場合も衝突とみなす。
    inline bool Intersects(const AABB& a, const AABB& b)
    {
        return a.min.x <= b.max.x && a.max.x >= b.min.x &&
               a.min.y <= b.max.y && a.max.y >= b.min.y &&
               a.min.z <= b.max.z && a.max.z >= b.min.z;
    }

    // 2つのAABBが重なっている部分。衝突しているときだけ意味を持つ。
    inline AABB Overlap(const AABB& a, const AABB& b)
    {
        return {
            { std::max(a.min.x, b.min.x), std::max(a.min.y, b.min.y), std::max(a.min.z, b.min.z) },
            { std::min(a.max.x, b.max.x), std::min(a.max.y, b.max.y), std::min(a.max.z, b.max.z) } };
    }

    // ------------------------------------------------------------
    // OBB: 物体の向きに合わせて回転できる箱
    // ------------------------------------------------------------
    struct OBB
    {
        Vector3 center;
        Vector3 axes[3];     // 箱の向き (互いに直交する単位ベクトル)
        float halfSize[3]{}; // axesの方向の大きさの半分
    };

    // OBBをちょうど囲むAABB。物体が回転すると大きさが変わる。
    inline AABB MakeBounds(const OBB& box)
    {
        Vector3 extent;
        for (int i = 0; i < 3; ++i)
        {
            extent.x += std::abs(box.axes[i].x) * box.halfSize[i];
            extent.y += std::abs(box.axes[i].y) * box.halfSize[i];
            extent.z += std::abs(box.axes[i].z) * box.halfSize[i];
        }
        return MakeAABB(box.center, extent);
    }

    // AABBとOBBが離れている軸を探す (分離軸定理)。
    // 2つの箱を軸に投影し、区間が離れる軸が1本でもあれば衝突していない。
    // AABB同士なら3軸で済むが、回転した箱では最大15本の軸を調べる。
    // 見つかったときは、AABBからOBBへ向かう側を正としてseparatingAxisに入れる。
    inline bool FindSeparatingAxis(const AABB& a, const OBB& b, Vector3& separatingAxis)
    {
        const Vector3 centerA = (a.min + a.max) * 0.5f;
        const Vector3 halfA = (a.max - a.min) * 0.5f;
        const Vector3 toB = b.center - centerA;

        const auto isSeparated = [&](const Vector3& axis)
        {
            if (Dot(axis, axis) < 0.000001f)
            {
                return false; // 辺同士が平行で、軸を作れない
            }
            const float radiusA = halfA.x * std::abs(axis.x) + halfA.y * std::abs(axis.y) + halfA.z * std::abs(axis.z);
            float radiusB = 0.0f;
            for (int i = 0; i < 3; ++i)
            {
                radiusB += b.halfSize[i] * std::abs(Dot(b.axes[i], axis));
            }
            const float distance = Dot(toB, axis);
            if (std::abs(distance) <= radiusA + radiusB)
            {
                return false;
            }
            separatingAxis = axis * (distance > 0.0f ? 1.0f : -1.0f);
            return true;
        };

        const Vector3 worldAxes[3] = { { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } };
        for (int i = 0; i < 3; ++i)
        {
            if (isSeparated(worldAxes[i]) || isSeparated(b.axes[i]))
            {
                return true;
            }
        }
        for (const Vector3& worldAxis : worldAxes)
        {
            for (const Vector3& boxAxis : b.axes)
            {
                if (isSeparated(Cross(worldAxis, boxAxis)))
                {
                    return true;
                }
            }
        }
        return false;
    }

    // AABBとOBBの当たり判定
    inline bool Intersects(const AABB& a, const OBB& b)
    {
        Vector3 axis;
        return !FindSeparatingAxis(a, b, axis);
    }
}
