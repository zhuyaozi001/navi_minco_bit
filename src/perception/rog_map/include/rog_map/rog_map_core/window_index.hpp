#pragma once

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <vector>

namespace rog_map::detail {

// SlidingMap wraps each axis separately and flattens the result with fixed
// strides. Use its own hash to build one table per axis for this window only.
// X contains the complete hash at (x, lo.y, lo.z). Y and Z store differences
// from hash(lo), so each successive sum is itself a valid storage address.
class WindowIndex
{
public:
  template<class Hash>
  WindowIndex(const Eigen::Vector3i & lo, const Eigen::Vector3i & size, const Hash & hash)
  : lo_(lo)
  {
    const int anchor = hash(lo);
    for (int axis = 0; axis < 3; ++axis) {
      auto & table = offsets_[axis];
      table.resize(static_cast<std::size_t>(size[axis]));
      Eigen::Vector3i id = lo;
      for (int i = 0; i < size[axis]; ++i) {
        id[axis] = lo[axis] + i;
        table[i] = hash(id) - (axis == 0 ? 0 : anchor);
      }
    }
  }

  int address(const Eigen::Vector3i & id) const
  {
    // Unsigned distances also reject indices below the window without
    // overflowing a signed subtraction at the extremes of the grid.
    const unsigned x = static_cast<unsigned>(id.x()) - static_cast<unsigned>(lo_.x());
    const unsigned y = static_cast<unsigned>(id.y()) - static_cast<unsigned>(lo_.y());
    const unsigned z = static_cast<unsigned>(id.z()) - static_cast<unsigned>(lo_.z());
    if (x >= offsets_[0].size() || y >= offsets_[1].size() || z >= offsets_[2].size()) {
      return -1;
    }
    return column(x, y) + offsets_[2][z];
  }

  // The projection layer supplies window-local XY and clips world Z before use.
  int column(std::size_t x, std::size_t y) const { return offsets_[0][x] + offsets_[1][y]; }
  int heightOffset(int gz) const { return offsets_[2][gz - lo_.z()]; }

private:
  Eigen::Vector3i lo_;
  std::array<std::vector<int>, 3> offsets_;
};

}  // namespace rog_map::detail
