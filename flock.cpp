#include "flock.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <execution>
#include <fstream>
#include <iostream>
#include <random>
#include <vector>

#include "vec2.hpp"

using namespace boids;

// Flock member functions

Flock::Flock(long unsigned int dim, std::ifstream& input_stream)
    : settings_{input_stream},
      grid_{settings_.world_x_, settings_.world_y_, settings_.dist_} {
  flock_.reserve(dim);
  for (long unsigned int i = 0; i < dim; i++) {
    flock_.push_back(Boid{i});
  }
  updated_ = flock_;
}

const Boid& Flock::operator[](long unsigned int i) const { return flock_[i]; }

void Flock::update_flock() {
  build_grid();
  std::for_each(std::execution::par, flock_.begin(), flock_.end(),
                [this](Boid& b) { update_boid(b); });

  std::swap(flock_, updated_);
}

void Flock::update_boid(Boid const& b) {
  Vec2 pos_sum{};
  Vec2 vel_diff_sum{};
  Vec2 pos_sum_separation{};
  int n{};
  double d{settings_.dist_ * settings_.dist_};
  double d_s{settings_.d_s_ * settings_.d_s_};

  // calculates current cell of b
  int cell_y = static_cast<int>(std::floor(b.pos_.y_ / grid_.get_cell_dim_y()));
  int cell_x = static_cast<int>(std::floor(b.pos_.x_ / grid_.get_cell_dim_x()));

  // loops in nearby cells
  for (int grid_y = cell_y - 1; grid_y <= cell_y + 1; grid_y++) {
    for (int grid_x = cell_x - 1; grid_x <= cell_x + 1; grid_x++) {
      const Cell& cell = grid_.get_cell(grid_x, grid_y);
      // loops in boid inside a cell
      for (auto& id : cell.cell_) {
        if (b.id_ == id) {
          continue;
        }

        double wrapped_distance{b.true_distance_square(
            flock_[id], settings_.world_x_, settings_.world_y_)};

        // calulates vector of relative distance
        Vec2 pos_other{flock_[id].pos_};
        b.pos_.wrap_vector(pos_other, settings_.world_x_, settings_.world_y_);
        Vec2 relative_pos{pos_other - b.pos_};

        // checks whether boids are close and inside field of view
        if (wrapped_distance < d &&
            b.vel_.angle(relative_pos) < settings_.fov_ / 2) {
          n++;

          pos_sum += pos_other;
          vel_diff_sum += (flock_[id].vel_ - b.vel_);
          // checks if boid is in separation range
          if (wrapped_distance < d_s) {
            pos_sum_separation += (pos_other - b.pos_);
          }
        }
      }
    }
  }

  double mean_speed{(settings_.max_speed_ + settings_.min_speed_) / 2};
  Vec2 new_vel{b.acceleration(settings_.acceleration_, mean_speed)};

  if (n > 0) {
    new_vel += b.separation(pos_sum_separation, settings_.s_);
    new_vel += b.alignment(vel_diff_sum, n, settings_.a_);
    new_vel += b.cohesion(pos_sum, n, settings_.c_);
  }

  updated_[b.id_].vel_ = b.vel_ + new_vel * settings_.dt_;
  updated_[b.id_].pos_ = b.pos_ + (updated_[b.id_].vel_ * settings_.dt_);
  updated_[b.id_].id_ = b.id_;

  updated_[b.id_].clamp_speed(settings_.max_speed_, settings_.min_speed_);
  updated_[b.id_].wrap_borders(settings_.world_x_, settings_.world_y_);
};

long unsigned int Flock::size() const { return flock_.size(); }

void Flock::push_back(Boid a) {
  a.id_ = flock_.size();
  flock_.push_back(a);
  updated_.push_back(a);
}

void Flock::init(long unsigned int n) {
  flock_.clear();
  flock_.reserve(n);

  std::random_device rd;
  std::default_random_engine eng(rd());
  std::uniform_real_distribution<double> x_distribution(0.0,
                                                        settings_.world_x_);
  std::uniform_real_distribution<double> y_distribution(0.0,
                                                        settings_.world_y_);
  std::uniform_real_distribution<double> velocity_distribution(
      settings_.min_speed_, settings_.max_speed_);
  std::uniform_real_distribution<double> orientation(0.0, 2.0 * M_PI);

  // filling flock_with randomly generated boids
  for (long unsigned int i = 0; i != n; i++) {
    double speed{velocity_distribution(eng)};
    double angle{orientation(eng)};
    flock_.push_back(Boid{{x_distribution(eng), y_distribution(eng)},
                          {speed * std::cos(angle), speed * std::sin(angle)},
                          i});
    assert(flock_[i].vel_.mod() > settings_.min_speed_ &&
           flock_[i].vel_.mod() < settings_.max_speed_);
  }

  updated_.resize(flock_.size());
  updated_ = flock_;
}

void Flock::build_grid() {
  grid_.clear();
  for (auto& b : flock_) {
    grid_.insert(b);
  }
}

std::vector<Boid>::const_iterator Flock::begin() const {
  return flock_.cbegin();
}

std::vector<Boid>::const_iterator Flock::end() const { return flock_.cend(); }

// returns an array with {mean_distance, distance_stdev, mean_velocity,
// velocity_stdev}
std::array<double, 4> Flock::flock_statistics() const {
  std::vector<double> mean_distance_vector{};
  double mean_distance{};
  std::vector<double> velocity_vector{};
  double mean_velocity{};
  std::vector<double> square_deviation{};

  long unsigned int n_int{flock_.size()};
  double n{static_cast<double>(n_int)};

  mean_distance_vector.reserve(n_int);
  velocity_vector.reserve(n_int);

  if (n <= 1) {
    return {0.0, 0.0, 0.0, 0.0};
  }

  // calculates the mean_distance and mean_velocity
  for (const Boid& i : flock_) {
    double sum_dist{};

    // calculates the mean distance between a boid and every other boid
    // (except itself)
    for (const Boid& j : flock_) {
      if (&i != &j) {
        sum_dist += std::sqrt(
            i.true_distance_square(j, settings_.world_x_, settings_.world_y_));
      }
    }
    sum_dist /= n - 1.0;
    mean_distance_vector.push_back(sum_dist);
    mean_distance += sum_dist;

    double velocity{i.vel_.mod()};
    velocity_vector.push_back(velocity);
    mean_velocity += velocity;
  }
  mean_velocity /= n;
  mean_distance /= n;

  double distance_stdev{};
  double velocity_stdev{};

  double distance_variance_sum = 0.0;
  double velocity_variance_sum = 0.0;

  // calculates the standard deviation of distance and speed
  for (long unsigned int i = 0; i < n_int; ++i) {
    double diff_dist = mean_distance_vector[i] - mean_distance;
    distance_variance_sum += diff_dist * diff_dist;

    double diff_vel = velocity_vector[i] - mean_velocity;
    velocity_variance_sum += diff_vel * diff_vel;
  }

  distance_stdev = std::sqrt(distance_variance_sum / (n - 1.0));
  velocity_stdev = std::sqrt(velocity_variance_sum / (n - 1.0));

  return {mean_distance, distance_stdev, mean_velocity, velocity_stdev};
}

double Flock::get_dt() const { return settings_.dt_; }

double Flock::get_max_speed() const { return settings_.max_speed_; };
double Flock::get_min_speed() const { return settings_.min_speed_; };