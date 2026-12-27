#ifndef VEC2_HPP
#define VEC2_HPP

namespace boids {
struct Vec2 {
  double x_;
  double y_;

  Vec2(double, double);

  Vec2();

  Vec2 operator+(Vec2 const& other) const;

  void operator+=(Vec2 const& other);

  Vec2 operator-(Vec2 const& other) const;

  void operator-=(Vec2 const& other);

  Vec2 operator*(double const) const;

  Vec2 operator/(double const) const;

  bool operator==(Vec2 const&) const;

  // returns modulus of a vector
  double mod() const;

  // returns internal euclidian product of two vectors
  double internal_product(Vec2 const&) const;

  // returns angle between two vectors
  double angle(Vec2&) const;

  //modifies the other vector so that it represents the true distance inside thoroidal coordinates
  void wrap_vector(Vec2&, double ,double) const;
};
}  // namespace boids
#endif
