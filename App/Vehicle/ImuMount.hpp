#pragma once

// 每一行指定车体某个正轴在传感器坐标系中的方向。只适用于正交安装。
struct ImuMount {
  struct Axis {
    int x, y, z;
    constexpr int Dot(Axis b) const noexcept {
      return x * b.x + y * b.y + z * b.z;
    }
    template <class Vector> constexpr float Project(Vector v) const noexcept {
      return x * v.x + y * v.y + z * v.z;
    }
  };
  Axis forward, left, up;

  constexpr bool IsRightHanded() const noexcept {
    const auto a = forward, b = left;
    const Axis cross{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                     a.x * b.y - a.y * b.x};
    return a.Dot(a) == 1 && b.Dot(b) == 1 && up.Dot(up) == 1 &&
           cross.Dot(up) == 1;
  }

  template <class Vector> constexpr Vector ToBody(Vector v) const noexcept {
    return {forward.Project(v), left.Project(v), up.Project(v)};
  }
};
