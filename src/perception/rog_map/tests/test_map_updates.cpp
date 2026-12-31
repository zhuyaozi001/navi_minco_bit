#include <gtest/gtest.h>

#include <rog_map/esdf_utils.hpp>
#include <rog_map/rog_map.h>
#include <rog_map/rog_map_core/parallel_for.hpp>
#include <rog_map/rog_map_core/voxel_masks.hpp>
#include <rog_map/rog_map_core/window_index.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace rog_map {
namespace {

TEST(MapTraversal, TiesAndEndpointFollowTheOriginalRay)
{
  raycaster::RayCaster indices(1.0), positions(1.0);
  const Vec3f start(0.25, 0.25, 0.25);
  const Vec3f end(2.25, 2.25, 2.25);
  ASSERT_TRUE(indices.setInput(start, end));
  ASSERT_TRUE(positions.setInput(start, end));
  const std::array<Vec3i, 7> route{{
    {0, 0, 0}, {0, 0, 1}, {0, 1, 1}, {1, 1, 1}, {1, 1, 2}, {1, 2, 2}, {2, 2, 2}}};
  for (size_t i = 0; i < route.size(); ++i) {
    Vec3i id;
    Vec3f pos;
    EXPECT_EQ(indices.stepIndex(id), i + 1 < route.size());
    EXPECT_EQ(positions.step(pos), i + 1 < route.size());
    EXPECT_EQ(id, route[i]);
    for (int k = 0; k < 3; ++k) {
      double center;
      positions.indexToPos(route[i][k], center);
      EXPECT_EQ(pos[k], center);
    }
  }
  EXPECT_FALSE(indices.setInput(end, end));
}

TEST(MapTraversal, UnalignedMasksMatchScalarThresholds)
{
  constexpr float free = -0.1F, occupied = 0.7F;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  alignas(16) const float p[] = {0.F, free, std::nextafter(free, -1.F),
    std::nextafter(occupied, 0.F), occupied, nan, -2.F, 2.F, 0.F};
  EXPECT_EQ(detail::occupiedMask8(p + 1, occupied), 0b01001000U);
  EXPECT_EQ(detail::freeMask8(p + 1, free), 0b00100010U);
}

class TestMap : public ROGMap
{
public:
  TestMap()
  {
    cfg_.half_map_size_i = Vec3i(9, 7, 10);
    cfg_.fix_map_origin = Vec3f::Zero();
    cfg_.resolution = cfg_.inflation_resolution = 0.05;
    cfg_.virtual_ground_height = -2.0;
    cfg_.virtual_ceil_height = 2.0;
    cfg_.unk_thresh = 0.7;
    cfg_.l_occ = 1.F;
    cfg_.l_free = -1.F;
    cfg_.l_min = -4.F;
    cfg_.l_max = 4.F;
    cfg_.l_hit = 0.25F;
    cfg_.l_miss = -0.125F;
    cfg_.field_en = false;
    cfg_.layer_hysteresis_en = false;
    cfg_.layer_mask_filter_en = false;
    cfg_.vehicle_clearance_enable = true;
    cfg_.vehicle_height = 0.2;
    cfg_.vehicle_vertical_margin = 0.0;
    cfg_.unknown_as_occupied = false;
    cfg_.scan_z_min_abs = -1.0;
    cfg_.scan_z_max_abs = 2.0;
    initProbMap();
  }

  static TestMap & fresh()
  {
    // ProbMap::initProbMap permits only one initialization per process.
    static TestMap map;
    map.center(Vec3i(-17, 12, 9));
    map.resetLocalMap();
    map.setUpdateTime(0.0);
    map.cfg_.update_num_threads = 1;
    map.cfg_.unknown_as_occupied = false;
    map.layer_ = std::make_shared<ProjectionLayer>();
    return map;
  }

  const double getSystemWalltimeNow() override { return 0.0; }

  void center(const Vec3i & id)
  {
    Vec3f pos;
    globalIndexToPos(id, pos);
    updateLocalMapOriginAndBound(pos, id);
  }

  int slot(const Vec3i & id) const { return getHashIndexFromGlobalIndex(id); }
  void set(int z, float p)
  {
    const int hash = slot(Vec3i(-17, 12, z));
    occupancy_buffer_[hash] = p;
    last_update_time_[hash] = 100 + z;
    last_hit_time_[hash] = 50 + z;
  }

  CellData project(int workers, bool unknown_as_occupied)
  {
    cfg_.update_num_threads = workers;
    cfg_.unknown_as_occupied = unknown_as_occupied;
    refreshLayers();
    return layer_->cells().at(layer_->cells().size() / 2);
  }

  using ProbMap::active_ids_;
  using ProbMap::cfg_;
  using ProbMap::dirtyColumnIds;
  using ProbMap::insertUpdateCandidate;
  using ProbMap::last_hit_time_;
  using ProbMap::last_update_time_;
  using ProbMap::occupancy_buffer_;
  using ProbMap::probabilisticMapFromCache;
};

TEST(MapTraversal, WholeWindowIncludingNegativeWrapMatchesSlidingMap)
{
  auto & map = TestMap::fresh();
  for (const Vec3i & center : {Vec3i(-31, 26, -43), Vec3i(0, 0, 0), Vec3i(50, -13, 11)}) {
    map.center(center);
    const auto lo = map.localMapMinIndex();
    const Vec3i size(map.mapWidth(), map.mapHeight(), map.mapDepth());
    const detail::WindowIndex window(lo, size, [&](const Vec3i & id) { return map.slot(id); });
    for (int x = -1; x <= size.x(); ++x) {
      for (int y = -1; y <= size.y(); ++y) {
        for (int z = -1; z <= size.z(); ++z) {
          const Vec3i id = lo + Vec3i(x, y, z);
          ASSERT_EQ(window.address(id), map.insideLocalMap(id) ? map.slot(id) : -1);
        }
      }
    }
  }
}

TEST(MapUpdates, UnknownBlockAfterGroundAcrossRingSeamIsCounted)
{
  auto & map = TestMap::fresh();
  // The Z ring ends at 10. Levels 11..18 are one entirely unknown SIMD block.
  map.set(9, 1.F);
  map.set(10, 1.F);
  map.set(19, 1.F);
  for (int workers : {1, 3}) {
    const auto c = map.project(workers, false);
    EXPECT_TRUE(c.vehicle_clearance_candidate);
    EXPECT_EQ(c.raw_type, CellType::PASSABLE);
    EXPECT_EQ(c.body_unknown_count, 4);
    EXPECT_EQ(c.body_occupied_count, 0);
    EXPECT_EQ(c.last_hit_time, 69.F);
    EXPECT_EQ(c.last_update_time, 119.F);
    EXPECT_EQ(map.project(workers, true).raw_type, CellType::OCCUPIED);
  }
  map.set(12, -2.F);
  map.set(14, -2.F);
  const auto half_free = map.project(2, true);
  EXPECT_EQ(half_free.body_free_count, 2);
  EXPECT_EQ(half_free.body_unknown_count, 2);
  EXPECT_EQ(half_free.raw_type, CellType::PASSABLE);
  map.set(14, 1.F);  // Exactly at the required height, counted inside the body.
  const auto blocked = map.project(2, false);
  EXPECT_EQ(blocked.body_occupied_count, 1);
  EXPECT_EQ(blocked.raw_type, CellType::OCCUPIED);
}

TEST(MapUpdates, CounterWrapRetainsTheRepeatedFifoVisit)
{
  auto & map = TestMap::fresh();
  const Vec3i id(-17, 12, 9);
  const int hash = map.slot(id);
  const double now = 1000.123456789;
  map.setUpdateTime(now);
  for (int i = 0; i < 65537; ++i) {
    map.insertUpdateCandidate(id, true);
  }
  map.probabilisticMapFromCache();
  // The first entry sees one hit. The second entry sees reset counters and
  // takes the zero-miss path, which rounds only the update time to float.
  EXPECT_EQ(map.occupancy_buffer_[hash], 0.25F);
  EXPECT_EQ(map.last_hit_time_[hash], now);
  EXPECT_EQ(map.last_update_time_[hash], static_cast<float>(now));
  EXPECT_EQ(map.active_ids_, std::vector<int>{hash});
  map.insertUpdateCandidate(id, false);
  map.probabilisticMapFromCache();
  EXPECT_EQ(map.occupancy_buffer_[hash], 0.125F);
}

TEST(MapUpdates, IndependentArithmeticPreservesFirstTouchOrder)
{
  auto & map = TestMap::fresh();
  map.cfg_.update_num_threads = 3;
  std::vector<int> active, dirty;
  const auto lo = map.localMapMinIndex();
  for (int y = map.mapHeight() - 1; y >= 0; --y) {
    for (int x = map.mapWidth() - 1; x >= 0; --x) {
      dirty.push_back(y * map.mapWidth() + x);
      for (int z = 0; z < map.mapDepth(); ++z) {
        const Vec3i id = lo + Vec3i(x, y, z);
        map.insertUpdateCandidate(id, false);
        map.insertUpdateCandidate(id, true);
        active.push_back(map.slot(id));
      }
    }
  }
  map.probabilisticMapFromCache();
  EXPECT_EQ(map.active_ids_, active);
  EXPECT_EQ(map.dirtyColumnIds(), dirty);
  for (float p : map.occupancy_buffer_) {
    ASSERT_EQ(p, 0.25F);  // A hit takes precedence over misses on the same slot.
  }
}

TEST(MapUpdates, FillAndDenoiseUseSeparateSnapshotsForFullAndDirtyViews)
{
  constexpr int width = 41, height = 29;
  const Eigen::Vector2d origin(-2.7, 3.4);
  ProjectionLayer layer;
  ProjectionLayerConfig config;
  config.hysteresis_en = false;
  config.update_num_threads = 4;
  config.fill_occ_min = 4;
  config.denoise_occ_max = 2;
  std::vector<int> dirty;
  std::vector<int> base(width * height);
  for (int i = 0; i < width * height; ++i) {
    base[i] = (i * 73 + i / width * 5) % 17 < 7;
    if (i % 3 == 0) {
      dirty.push_back(i);
    }
  }
  const auto scan = [&](int x, int y) {
    ColumnStats stats;
    stats.observed_count = 6;
    if (base[y * width + x]) {
      stats.occupied_count = 6;
      stats.occupied_z_index_min = 0;
      stats.occupied_z_index_max = 5;
      stats.occupied_z_min_abs = 0.0;
      stats.occupied_z_max_abs = 0.5;
    }
    return stats;
  };
  for (int pass = 0; pass < 3; ++pass) {
    if (pass == 0) {
      layer.updateFull(width, height, 0.1, origin, 1.0, config, scan);
    } else {
      for (int id : dirty) {
        base[id] ^= 1;
      }
      // Unsorted, duplicate and out-of-window IDs must not cause repeated visits.
      auto ids = dirty;
      std::reverse(ids.begin(), ids.end());
      ids.insert(ids.end(), {dirty.front(), -1, width * height});
      layer.updateDirty(width, height, 0.1, origin, 1.0 + pass, config, scan, ids, false);
    }
    const auto count = [&](const std::vector<int> & image, int i) {
      const int top = i - width, bottom = i + width;
      return image[top - 1] + image[top] + image[top + 1] + image[i - 1] + image[i + 1] +
             image[bottom - 1] + image[bottom] + image[bottom + 1];
    };
    std::vector<int> filled = base;
    for (int y = 1; y + 1 < height; ++y) {
      for (int x = 1; x + 1 < width; ++x) {
        const int i = y * width + x;
        filled[i] |= count(base, i) >= config.fill_occ_min;
      }
    }
    for (int i = 0; i < width * height; ++i) {
      const bool border = i % width == 0 || i % width == width - 1 ||
        i / width == 0 || i / width == height - 1;
      const bool removed = filled[i] && !border && count(filled, i) <= config.denoise_occ_max;
      const CellType type = removed ? CellType::UNKNOWN :
        (filled[i] ? CellType::OCCUPIED : CellType::FREE);
      ASSERT_EQ(layer.cells()[i].type, type);
      ASSERT_EQ(layer.cells()[i].hole_filled, filled[i] && !base[i]);
      ASSERT_EQ(layer.mask()[i], type == CellType::OCCUPIED ? 0U : 1U);
    }
  }
}

TEST(MapUpdates, ParallelRangesHandleShortTeamsAndExceptions)
{
  std::array<int, 37> visits{};
  detail::parallelRanges(static_cast<int>(visits.size()), 4, [&](int begin, int end) {
    for (int i = begin; i < end; ++i) {
      ++visits[i];
    }
  });
  EXPECT_TRUE(std::all_of(visits.begin(), visits.end(), [](int n) { return n == 1; }));
  EXPECT_THROW(
    detail::parallelRanges(13, 3, [](int begin, int end) {
      if (begin <= 8 && end > 8) {
        throw std::logic_error("scanner failure");
      }
    }), std::logic_error);
}

TEST(MapUpdates, BinaryRowTransformMatchesBruteForce)
{
  constexpr int width = 5, height = 2;
  std::vector<double> actual;
  std::vector<uint8_t> mask(width * height);
  for (unsigned bits = 1; bits < (1U << mask.size()); ++bits) {
    for (size_t i = 0; i < mask.size(); ++i) {
      mask[i] = (bits & (1U << i)) ? 0 : 255;
    }
    ESDFUtils::computeEDT2DParallel(width, height, mask, actual, 1);
    for (int i = 0; i < width * height; ++i) {
      int best = width * width + height * height;
      for (int j = 0; j < width * height; ++j) {
        if (!mask[j]) {
          const int dx = i % width - j % width, dy = i / width - j / width;
          best = std::min(best, dx * dx + dy * dy);
        }
      }
      ASSERT_EQ(actual[i], best);
    }
  }
  mask.assign(201 * 105, 1U);
  ESDFUtils::computeEDT2DParallel(201, 105, mask, actual, 3);
  for (int y = 0; y < 105; ++y) {
    for (int x = 0; x < 201; ++x) {
      ASSERT_EQ(actual[y * 201 + x], y * y + (1.0e20 + x * x));
    }
  }
}

}  // namespace
}  // namespace rog_map
