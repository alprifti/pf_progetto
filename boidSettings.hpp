#ifndef BOIDSETTINGS_HPP
#define BOIDSETTINGS_HPP
#include <fstream>

namespace boids {

struct BoidSettings {
  double max_speed_;
  double min_speed_;
  double acceleration_;
  double dist_;
  double d_s_;
  double s_;
  double a_;
  double c_;
  double dt_;
  double world_x_;
  double world_y_;
  double fov_;

  // inserts the flight parameters from an input stream
  BoidSettings(std::ifstream&);

  BoidSettings operator=(BoidSettings) = delete;
};
}  // namespace boids

#endif