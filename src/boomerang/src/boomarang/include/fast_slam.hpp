#ifndef FAST_SLAM_HPP
#define FAST_SLAM_HPP

#include "occupancy_grid.hpp"

#include <cstddef>
#include <random>
#include <vector>

struct SlamConfig {
  GridConfig grid;
  int particle_count = 32;
  int weighting_beams = 60;
  double min_translation = 0.05;
  double min_rotation = 0.05;
  double translation_noise = 0.10;
  double rotation_noise = 0.10;
  double translation_from_rotation = 0.01;
  double rotation_from_translation = 0.05;
  double sigma_hit = 0.10;
  double likelihood_floor = 0.05;
  double likelihood_scale = 0.20;
  double resample_threshold = 0.50;
  int random_seed = 42;
};

struct Particle {
  Pose pose;
  double weight;
  OccupancyGrid map;
};

double wrap(double angle);
Pose compose(const Pose &a, const Pose &b);
Pose inverse(const Pose &pose);

class FastSlam {
public:
  explicit FastSlam(const SlamConfig &config = {});

  // Returns true when a scan has been integrated into the maps.
  bool update(const Pose &odom, const Scan &scan);
  bool initialized() const { return initialized_; }
  const Particle &best_particle() const { return particles_[best_index_]; }
  const std::vector<Particle> &particles() const { return particles_; }
  double effective_count() const;
  double last_effective_count() const { return last_effective_count_; }
  Pose map_to_odom() const;

private:
  void predict(const Pose &delta);
  void update_weights(const Scan &scan);
  void resample();

  SlamConfig config_;
  std::vector<Particle> particles_;
  Pose previous_odom_;
  bool initialized_ = false;
  size_t best_index_ = 0;
  double last_effective_count_ = 0.0;
  std::mt19937 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
};

#endif

