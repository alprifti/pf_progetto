#ifndef BOID_HPP
#define BOID_HPP
#include <vector>

#include "vec2.hpp"

namespace boids {
struct Boid {
  Vec2 pos_;
  Vec2 vel_;
  std::size_t id_;

  // calculates the velocity change caused by separation
  Vec2 separation(Vec2 const& sum, const double s) const;
  // calculates the velocity change caused by alignment
  Vec2 alignment(Vec2 const& sum, const double n, const double a) const;
  // calculates the velocity change caused by coesion
  Vec2 cohesion(Vec2 const& sum, double n, double c) const;
  //calculates the velocity change caused by acceleration to a target speed
  Vec2 acceleration(double acc, double target) const;

  // keeps the speed of a boid between Flock::min,Flock::max
  void clamp_speed(double max, double min);

  // kees a boid inside the window
  void wrap_borders(double, double);

  // return the distance between two boids, taking into account the torrus wrap
  double true_distance_square(Boid const& a, double, double) const;

  Boid(Vec2, Vec2, std::size_t);

  Boid(std::size_t);

  Boid();

  // returns orientation of the boid
  double orientation() const;
  // returns x positon of the boid
  double get_pos_x() const;
  // returns y position of the boid
  double get_pos_y() const;
};
}  // namespace boids

#endif