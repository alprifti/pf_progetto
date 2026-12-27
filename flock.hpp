#ifndef FLOCK_HPP
#define FLOCK_HPP
#include <array>
#include <vector>
#include <fstream>

#include "boid.hpp"
#include "boid_grid.hpp"
#include "boid_settings.hpp"

namespace boids {

class Flock {
  std::vector<Boid> flock_;
  std::vector<Boid> updated_;
  BoidSettings settings_;
  BoidGrid grid_;

 public:
  // default constructor
  Flock() = delete;
  Flock(long unsigned int, std::ifstream&);

  // retuns the flock_[i] boid
  const Boid& operator[](long unsigned int i) const;

  // Updates positions and velocities of the boids in the flock
  void update_flock();

  void update_boid(Boid const&);

  // returns the size of the flock_ vector
  long unsigned int size() const;

  // pushes back a given boid inside the flock_ vector
  void push_back(Boid a);

  // initializes the flock by generating n random boids
  void init(long unsigned int n);

  void build_grid();

  // returns a const_iterator
  std::vector<Boid>::const_iterator begin() const;

  // returns a const_iterator
  std::vector<Boid>::const_iterator end() const;

  // returns an array with {mean_distance, distance_stdev, mean_velocity,
  // velocity_stdev}
  std::array<double, 4> flock_statistics() const;

  // returns FLock::dt_
  double get_dt() const;

  // inserts the flight parameters from an input stream

  // void flight_parameters(std::ifstream&);

  // returns Flock::max_speed_
  double get_max_speed() const;

  // returns Flock::min_speed_
  double get_min_speed() const;
  
};
}  // namespace boids
#endif