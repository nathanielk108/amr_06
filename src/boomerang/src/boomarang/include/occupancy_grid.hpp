#ifndef OCCUPANCY_GRID_HPP
#define OCCUPANCY_GRID_HPP

#include <cstdint>
#include <vector>

struct Pose {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

struct Beam {
  double x;
  double y;
  bool hit;
};

// Beam endpoints and sensor origin are expressed in the robot frame.
struct Scan {
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<Beam> beams;
};

struct GridConfig {
  int width = 400;
  int height = 400;
  double resolution = 0.05;
  double origin_x = -10.0;
  double origin_y = -10.0;
  double occupied_log_odds = 0.85;
  double free_log_odds = -0.40;
};

class OccupancyGrid {
public:
  explicit OccupancyGrid(const GridConfig &config = {});

  void update(const Pose &pose, const Scan &scan);
  double log_likelihood(const Pose &pose, const Scan &scan, int beam_count,
                        double sigma, double likelihood_floor) const;
  std::vector<int8_t> occupancy() const;
  const GridConfig &config() const { return config_; }

private:
  bool in_bounds(int x, int y) const;
  int grid_x(double x) const;
  int grid_y(double y) const;
  int index(int x, int y) const;
  void trace_ray(int x0, int y0, int x1, int y1, bool hit,
                 std::vector<uint8_t> &updates) const;
  double endpoint_likelihood(double x, double y, double sigma,
                             double likelihood_floor) const;

  GridConfig config_;
  std::vector<float> cells_;
  std::vector<uint8_t> observed_;
};

#endif

