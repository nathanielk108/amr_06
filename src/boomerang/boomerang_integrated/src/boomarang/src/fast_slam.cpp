#include "fast_slam.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

double wrap(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

Pose compose(const Pose &a, const Pose &b) {
  double c = std::cos(a.theta);
  double s = std::sin(a.theta);
  return {a.x + c * b.x - s * b.y,
          a.y + s * b.x + c * b.y,
          wrap(a.theta + b.theta)};
}

Pose inverse(const Pose &pose) {
  double c = std::cos(pose.theta);
  double s = std::sin(pose.theta);
  return {-c * pose.x - s * pose.y,
           s * pose.x - c * pose.y,
           wrap(-pose.theta)};
}

FastSlam::FastSlam(const SlamConfig &config) : config_(config), rng_(config.random_seed) {
  if (config.particle_count < 1 || config.weighting_beams < 1 ||
      config.min_translation < 0.0 || config.min_rotation < 0.0 ||
      config.translation_noise < 0.0 || config.rotation_noise < 0.0 ||
      config.translation_from_rotation < 0.0 || config.rotation_from_translation < 0.0 ||
      !(config.sigma_hit > 0.0) || !(config.likelihood_scale > 0.0) ||
      !(config.likelihood_floor > 0.0 && config.likelihood_floor < 1.0) ||
      !(config.resample_threshold > 0.0 && config.resample_threshold <= 1.0))
    throw std::invalid_argument("Invalid SLAM configuration");

  particles_.reserve(config.particle_count);
  for (int i = 0; i < config.particle_count; ++i)
    particles_.push_back({{}, 1.0 / config.particle_count, OccupancyGrid(config.grid)});
}

bool FastSlam::update(const Pose &odom, const Scan &scan) {
  if (scan.beams.empty()) return false;
  if (initialized_) {
    Pose delta = compose(inverse(previous_odom_), odom);
    if (std::hypot(delta.x, delta.y) < config_.min_translation &&
        std::abs(delta.theta) < config_.min_rotation)
      return false;

    predict(delta);
    update_weights(scan);
    last_effective_count_ = effective_count();
    if (last_effective_count_ < config_.resample_threshold * particles_.size())
      resample();
  } else {
    initialized_ = true;
    last_effective_count_ = particles_.size();
  }

  for (auto &particle : particles_)
    particle.map.update(particle.pose, scan);

  previous_odom_ = odom;
  return true;
}

void FastSlam::predict(const Pose &delta) {
  double distance = std::hypot(delta.x, delta.y);
  double rotation = std::abs(delta.theta);
  double sigma_t = config_.translation_noise * distance + config_.translation_from_rotation * rotation;
  double sigma_r = config_.rotation_noise * rotation + config_.rotation_from_translation * distance;

  for (auto &particle : particles_) {
    Pose motion = {delta.x + sigma_t * normal_(rng_),
                   delta.y + sigma_t * normal_(rng_),
                   delta.theta + sigma_r * normal_(rng_)};
    particle.pose = compose(particle.pose, motion);
  }
}

void FastSlam::update_weights(const Scan &scan) {
  std::vector<double> logs;
  logs.reserve(particles_.size());

  for (const auto &particle : particles_) {
    double likelihood = particle.map.log_likelihood(particle.pose, scan,
        config_.weighting_beams, config_.sigma_hit, config_.likelihood_floor);
    logs.push_back(std::log(std::max(particle.weight, std::numeric_limits<double>::min())) +
                   config_.likelihood_scale * likelihood);
  }

  best_index_ = std::max_element(logs.begin(), logs.end()) - logs.begin();
  double max_log = logs[best_index_];
  double sum = 0.0;
  for (size_t i = 0; i < particles_.size(); ++i) {
    particles_[i].weight = std::exp(logs[i] - max_log);
    sum += particles_[i].weight;
  }
  for (auto &particle : particles_)
    particle.weight /= sum;
}

double FastSlam::effective_count() const {
  double sum = 0.0;
  for (const auto &particle : particles_)
    sum += particle.weight * particle.weight;
  return 1.0 / sum;
}

void FastSlam::resample() {
  size_t count = particles_.size();
  double step = 1.0 / count;
  double start = std::uniform_real_distribution<double>(0.0, step)(rng_);
  size_t source = 0;
  double cumulative = particles_[0].weight;
  double best_weight = -1.0;
  std::vector<Particle> next;
  next.reserve(count);

  for (size_t i = 0; i < count; ++i) {
    double u = start + i * step;
    while (u >= cumulative && source + 1 < count)
      cumulative += particles_[++source].weight;

    next.push_back(particles_[source]);
    next.back().weight = step;
    // Retain the highest-weight ancestor for publishing after resampling.
    if (particles_[source].weight > best_weight) {
      best_weight = particles_[source].weight;
      best_index_ = i;
    }
  }
  particles_.swap(next);
}

Pose FastSlam::map_to_odom() const {
  return compose(best_particle().pose, inverse(previous_odom_));
}

