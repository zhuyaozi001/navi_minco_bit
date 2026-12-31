#pragma once

#include <cstdint>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace rog_map::detail {

// The caller supplies eight contiguous probabilities, never crossing a ring
// seam. These are ephemeral comparisons, not a classification cache.
inline unsigned occupiedMask8(const float * p, float threshold)
{
#if defined(__SSE2__)
  const auto t = _mm_set1_ps(threshold);
  const auto lo = _mm_cmpge_ps(_mm_loadu_ps(p), t);
  const auto hi = _mm_cmpge_ps(_mm_loadu_ps(p + 4), t);
  return static_cast<unsigned>(_mm_movemask_ps(lo) | (_mm_movemask_ps(hi) << 4));
#else
  unsigned mask = 0;
  for (unsigned i = 0; i < 8; ++i) {
    mask |= static_cast<unsigned>(p[i] >= threshold) << i;
  }
  return mask;
#endif
}

inline unsigned freeMask8(const float * p, float threshold)
{
#if defined(__SSE2__)
  const auto t = _mm_set1_ps(threshold);
  const auto lo = _mm_cmplt_ps(_mm_loadu_ps(p), t);
  const auto hi = _mm_cmplt_ps(_mm_loadu_ps(p + 4), t);
  return static_cast<unsigned>(_mm_movemask_ps(lo) | (_mm_movemask_ps(hi) << 4));
#else
  unsigned mask = 0;
  for (unsigned i = 0; i < 8; ++i) {
    mask |= static_cast<unsigned>(p[i] < threshold) << i;
  }
  return mask;
#endif
}

// Only used while mask != 0. Iterating low bits preserves the original order.
inline int firstSetBit(std::uint64_t mask)
{
#if defined(__GNUC__) || defined(__clang__)
  return __builtin_ctzll(mask);
#else
  int bit = 0;
  while ((mask & 1U) == 0U) {
    mask >>= 1;
    ++bit;
  }
  return bit;
#endif
}

}  // namespace rog_map::detail
