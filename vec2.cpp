#include "vec2.hpp"

#include <algorithm>
#include <cmath>

// Vec2 memeber function
using namespace boids;

Vec2::Vec2(double a, double b) {
  x_ = a;
  y_ = b;
}

Vec2::Vec2() {
  x_ = 0;
  y_ = 0;
}

Vec2 Vec2::operator+(Vec2 const& other) const {
  return Vec2{x_ + other.x_, y_ + other.y_};
}

void Vec2::operator+=(Vec2 const& other) {
  x_ += other.x_;
  y_ += other.y_;
}

Vec2 Vec2::operator-(Vec2 const& other) const {
  return Vec2{x_ - other.x_, y_ - other.y_};
}

void Vec2::operator-=(Vec2 const& other) {
  x_ -= other.x_;
  y_ -= other.y_;
}

Vec2 Vec2::operator*(double const scalar) const {
  return Vec2{x_ * scalar, y_ * scalar};
}

Vec2 Vec2::operator/(double const scalar) const {
  return Vec2{x_ / scalar, y_ / scalar};
}

bool Vec2::operator==(Vec2 const& other) const {
  return (x_ == other.x_ && y_ == other.y_);
}

double Vec2::mod() const { return std::sqrt(internal_product(*this)); }

double Vec2::internal_product(Vec2 const& other) const {
  return {x_ * other.x_ + y_ * other.y_};
}

double Vec2::angle(Vec2& other) const {
  return std::acos(
      std::clamp(internal_product(other) / (mod() * other.mod()), -1., 1.));
}

void Vec2::wrap_vector(Vec2& other, double max_x, double max_y) const {
  double dx{x_ - other.x_};
  double dy{y_ - other.y_};
  if (dx > max_x / 2) {
    other.x_ += max_x;
  } else if (dx < -max_x / 2) {
    other.x_ -= max_x;
  }

  if (dy > max_y / 2) {
    other.y_ += max_y;
  } else if (dy < -max_y / 2) {
    other.y_ -= max_y;
  }
}