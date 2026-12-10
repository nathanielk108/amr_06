#include "occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

OccupancyGrid::OccupancyGrid(const GridConfig &config) : config_(config) {
  if (config.width <= 0 || config.height <= 0 ||
      static_cast<int64_t>(config.width) * config.height > 10000000 ||
      !std::isfinite(config.resolution) || config.resolution <= 0.0 ||
      !std::isfinite(config.origin_x) || !std::isfinite(config.origin_y) ||
      !std::isfinite(config.occupied_log_odds) || config.occupied_log_odds <= 0.0 ||
      !std::isfinite(config.free_log_odds) || config.free_log_odds >= 0.0)
    throw std::invalid_argument("Invalid grid configuration");

  cells_.resize(config.width * config.height, 0.0f);
  observed_.resize(cells_.size(), 0);
}

bool OccupancyGrid::in_bounds(int x, int y) const {
  return x >= 0 && x < config_.width && y >= 0 && y < config_.height;
}

int OccupancyGrid::grid_x(double x) const {
  return static_cast<int>(std::floor((x - config_.origin_x) / config_.resolution));
}

int OccupancyGrid::grid_y(double y) const {
  return static_cast<int>(std::floor((y - config_.origin_y) / config_.resolution));
}

int OccupancyGrid::index(int x, int y) const {
  return y * config_.width + x;
}

void OccupancyGrid::trace_ray(int x0, int y0, int x1, int y1, bool hit,
                              std::vector<uint8_t> &updates) const {
  int dx = std::abs(x1 - x0);
  int dy = -std::abs(y1 - y0);
  int sx = x0 < x1 ? 1 : -1;
  int sy = y0 < y1 ? 1 : -1;
  int error = dx + dy;

  while (in_bounds(x0, y0)) {
    bool end = x0 == x1 && y0 == y1;
    auto &cell = updates[index(x0, y0)];
    // Apply at most one update per cell per scan. Hits take priority.
    cell = std::max<uint8_t>(cell, end && hit ? 2 : 1);
    if (end) break;

    int e = 2 * error;
    if (e >= dy) {
      error += dy;
      x0 += sx;
    }
    if (e <= dx) {
      error += dx;
      y0 += sy;
    }
  }
}

void OccupancyGrid::update(const Pose &pose, const Scan &scan) {
  double c = std::cos(pose.theta);
  double s = std::sin(pose.theta);
  int x0 = grid_x(pose.x + c * scan.origin_x - s * scan.origin_y);
  int y0 = grid_y(pose.y + s * scan.origin_x + c * scan.origin_y);
  if (!in_bounds(x0, y0)) return;

  std::vector<uint8_t> updates(cells_.size(), 0);
  for (const auto &beam : scan.beams) {
    int x1 = grid_x(pose.x + c * beam.x - s * beam.y);
    int y1 = grid_y(pose.y + s * beam.x + c * beam.y);
    trace_ray(x0, y0, x1, y1, beam.hit, updates);
  }

  for (size_t i = 0; i < cells_.size(); ++i) {
    if (updates[i] == 0) continue;
    float delta = updates[i] == 2 ? config_.occupied_log_odds : config_.free_log_odds;
    cells_[i] = std::clamp(cells_[i] + delta, -4.0f, 4.0f);
    observed_[i] = 1;
  }
}

double OccupancyGrid::endpoint_likelihood(double x, double y, double sigma,
                                          double likelihood_floor) const {
  int gx = grid_x(x);
  int gy = grid_y(y);
  if (!in_bounds(gx, gy)) return likelihood_floor;

  int radius = static_cast<int>(std::ceil(2.5 * sigma / config_.resolution));
  double best = 6.25 * sigma * sigma;
  bool found = false;
  for (int iy = std::max(0, gy - radius); iy <= std::min(config_.height - 1, gy + radius); ++iy) {
    for (int ix = std::max(0, gx - radius); ix <= std::min(config_.width - 1, gx + radius); ++ix) {
      if (cells_[index(ix, iy)] <= 0.5f) continue;
      double dx = x - (config_.origin_x + (ix + 0.5) * config_.resolution);
      double dy = y - (config_.origin_y + (iy + 0.5) * config_.resolution);
      double d2 = dx * dx + dy * dy;
      if (d2 < best) {
        best = d2;
        found = true;
      }
    }
  }

  double likelihood = likelihood_floor;
  if (found)
    likelihood += (1.0 - likelihood_floor) * std::exp(-best / (2.0 * sigma * sigma));

  // Unmapped space is less informative than a known wall or known free space.
  int i = index(gx, gy);
  if (!observed_[i] || std::abs(cells_[i]) < 0.35f)
    likelihood = std::max(likelihood, 0.30);
  return likelihood;
}

double OccupancyGrid::log_likelihood(const Pose &pose, const Scan &scan,
                                     int beam_count, double sigma,
                                     double likelihood_floor) const {
  double c = std::cos(pose.theta);
  double s = std::sin(pose.theta);
  double score = 0.0;
  size_t count = std::min(scan.beams.size(), static_cast<size_t>(beam_count));

  for (size_t i = 0; i < count; ++i) {
    const auto &beam = scan.beams[i * scan.beams.size() / count];
    if (!beam.hit) continue;
    double x = pose.x + c * beam.x - s * beam.y;
    double y = pose.y + s * beam.x + c * beam.y;
    score += std::log(endpoint_likelihood(x, y, sigma, likelihood_floor));
  }
  return score;
}

std::vector<int8_t> OccupancyGrid::occupancy() const {
  std::vector<int8_t> result(cells_.size(), -1);
  for (size_t i = 0; i < cells_.size(); ++i) {
    if (observed_[i])
      result[i] = static_cast<int8_t>(std::lround(100.0 / (1.0 + std::exp(-cells_[i]))));
  }
  return result;
}

