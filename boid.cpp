// Boid memmber functions
#include "boid.hpp"

#include <cassert>
#include <cmath>
#include <random>

using namespace boids;

double Boid::true_distance_square(Boid const& a, double max_x,
                                  double max_y) const {
  double dx{std::abs(pos_.x_ - a.pos_.x_)};
  double dy{std::abs(pos_.y_ - a.pos_.y_)};
  if (dx > max_x / 2) {
    dx = max_x - dx;
    assert(dx <= max_x / 2);
  }
  if (dy > max_y / 2) {
    dy = max_y - dy;
    assert(dy <= max_y / 2);
  }
  return {(dx * dx) + (dy * dy)};
}

Vec2 Boid::separation(Vec2 const& sum, const double s) const {
  return sum * (-s);
}

Vec2 Boid::alignment(Vec2 const& sum, const double n, const double a) const {
  const double num{1.0 / static_cast<double>(n)};
  return {sum * a * num};
}

Vec2 Boid::cohesion(Vec2 const& sum, double n, double c) const {
  const double num{1.0 / static_cast<double>(n)};
  return {(sum * num - pos_) * c};
}

Vec2 Boid::acceleration(double acc, double target) const {
  if (vel_.internal_product(vel_) < target * target) {
    return vel_ * acc;
  } else {
    return vel_ * -acc;
  }
}

Boid::Boid(Vec2 pos, Vec2 vel, std::size_t id)
    : pos_{pos}, vel_{vel}, id_{id} {};

Boid::Boid(std::size_t id) : Boid(Vec2{0., 0.}, Vec2{0., 0.}, id) {};

Boid::Boid() : Boid(Vec2{0., 0.}, Vec2{0., 0.}, 0) {};

double Boid::orientation() const { return std::atan2(vel_.y_, vel_.x_); };

double Boid::get_pos_x() const { return pos_.x_; };
double Boid::get_pos_y() const { return pos_.y_; };

void Boid::clamp_speed(double max, double min) {
  double velocity{vel_.mod()};

  // Check if velocity is larger than a small value
  if (velocity > 0.0001) {
    if (velocity > max) {
      double scale = max / velocity;
      vel_ = vel_ * scale;
    } else if (velocity < min) {
      double scale = min / velocity;
      vel_ = vel_ * scale;
    }
  } else {
    // generate a new random velocity if the boid is almost still
    std::random_device rd;
    std::default_random_engine eng(rd());
    std::uniform_real_distribution<double> velocity_distribution(min, max);
    std::uniform_real_distribution<double> orientation(0.0, 2.0 * M_PI);
    double speed{velocity_distribution(eng)};
    double angle{orientation(eng)};
    vel_.x_ = speed * std::cos(angle);
    vel_.y_ = speed * std::sin(angle);
  }

  // assertions to check wether the velocity is inside the bound
  assert(vel_.mod() > min - 0.1);
  assert(vel_.mod() < max + 0.1);
}

void Boid::wrap_borders(double max_x, double max_y) {
  if (pos_.x_ < 0) {
    pos_.x_ += max_x;
  }
  if (pos_.y_ < 0) {
    pos_.y_ += max_y;
  }
  if (pos_.x_ > max_x) {
    pos_.x_ -= max_x;
  }
  if (pos_.y_ > max_y) {
    pos_.y_ -= max_y;
  }
  assert(pos_.x_ >= 0. && pos_.x_ <= max_x);
  assert(pos_.y_ >= 0. && pos_.y_ <= max_y);
}
