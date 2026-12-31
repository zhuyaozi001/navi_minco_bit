#include <rog_map/esdf_utils.hpp>
#include <rog_map/rog_map_core/parallel_for.hpp>

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace rog_map {
namespace {
constexpr double kInf = 1.0e20;

inline void computeEDT1DNoAlloc(
  const std::vector<double> & f, std::vector<double> & d, std::vector<int> & v, std::vector<double> & z)
{
  const int n = static_cast<int>(f.size());
  std::fill(d.begin(), d.end(), kInf);
  if (n <= 0) {
    return;
  }

  int k = 0;
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;

  for (int q = 1; q < n; ++q) {
    double s = 0.0;
    while (true) {
      const int p = v[static_cast<size_t>(k)];
      const double fq = f[static_cast<size_t>(q)];
      const double fp = f[static_cast<size_t>(p)];
      if (fq >= kInf && fp >= kInf) {
        s = kInf;
      } else {
        s = ((fq + static_cast<double>(q) * q) - (fp + static_cast<double>(p) * p)) /
            (2.0 * static_cast<double>(q - p));
      }
      if (k <= 0 || s > z[static_cast<size_t>(k)]) {
        break;
      }
      --k;
    }
    ++k;
    v[static_cast<size_t>(k)] = q;
    z[static_cast<size_t>(k)] = s;
    z[static_cast<size_t>(k) + 1] = kInf;
  }

  int kk = 0;
  for (int q = 0; q < n; ++q) {
    while (z[static_cast<size_t>(kk) + 1] < static_cast<double>(q)) {
      ++kk;
    }
    const int p = v[static_cast<size_t>(kk)];
    d[static_cast<size_t>(q)] = static_cast<double>(q - p) * (q - p) + f[static_cast<size_t>(p)];
  }
}
}  // namespace

void ESDFUtils::computeEDT1D(const std::vector<double> & f, std::vector<double> & d)
{
  const int n = static_cast<int>(f.size());
  d.assign(static_cast<size_t>(n), kInf);
  if (n <= 0) {
    return;
  }
  std::vector<int> v(static_cast<size_t>(n));
  std::vector<double> z(static_cast<size_t>(n) + 1);
  computeEDT1DNoAlloc(f, d, v, z);
}

void ESDFUtils::computeEDT2D(
  int width, int height, const std::vector<uint8_t> & mask, std::vector<double> & dist_sq_out)
{
#ifdef _OPENMP
  const int threads = omp_get_max_threads();
#else
  const int threads = 1;
#endif
  computeEDT2DParallel(width, height, mask, dist_sq_out, threads);
}

void ESDFUtils::computeEDT2DParallel(int width,
  int height,
  const std::vector<uint8_t> & mask,
  std::vector<double> & dist_sq_out,
  int update_num_threads)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("ESDFUtils::computeEDT2D: invalid width/height");
  }
  const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height);
  if (mask.size() != expected) {
    throw std::invalid_argument("ESDFUtils::computeEDT2D: mask size mismatch");
  }

  std::vector<double> tmp(expected, kInf);
  // The first pass is binary: the nearest zero is either the last one
  // seen from the left or the last one seen from the right.
  detail::parallelRanges(height, update_num_threads, [&](int begin, int end) {
    for (int y = begin; y < end; ++y) {
      const size_t row = static_cast<size_t>(y) * width;
      int seed = -1;
      for (int x = 0; x < width; ++x) {
        if (mask[row + x] == 0U) {
          seed = x;
        }
        if (seed >= 0) {
          const double dx = x - seed;
          tmp[row + x] = dx * dx;
        }
      }
      if (seed < 0) {
        // The old lower envelope selects column zero in an empty row.
        // Adding x^2 can change the rounded sentinel, even for a 201-cell row.
        for (int x = 0; x < width; ++x) {
          tmp[row + x] = static_cast<double>(x) * x + kInf;
        }
        continue;
      }
      seed = width;
      for (int x = width - 1; x >= 0; --x) {
        if (mask[row + x] == 0U) {
          seed = x;
        }
        if (seed < width) {
          const double dx = seed - x;
          tmp[row + x] = std::min(tmp[row + x], dx * dx);
        }
      }
    }
  });

  // The column inputs are no longer binary: keep the general transform.
  dist_sq_out.resize(expected);
  detail::parallelRanges(width, update_num_threads, [&](int begin, int end) {
    std::vector<double> f_col(static_cast<size_t>(height));
    std::vector<double> d_col(static_cast<size_t>(height));
    std::vector<int> v_col(static_cast<size_t>(height));
    std::vector<double> z_col(static_cast<size_t>(height) + 1);
    for (int x = begin; x < end; ++x) {
      for (int y = 0; y < height; ++y) {
        f_col[y] = tmp[static_cast<size_t>(y) * width + x];
      }
      computeEDT1DNoAlloc(f_col, d_col, v_col, z_col);
      for (int y = 0; y < height; ++y) {
        dist_sq_out[static_cast<size_t>(y) * width + x] = d_col[y];
      }
    }
  });
}

}  // namespace rog_map
