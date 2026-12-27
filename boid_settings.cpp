#include <iostream>
#include <cmath>

#include "boid_settings.hpp"

using namespace boids;

BoidSettings::BoidSettings(std::ifstream& is)
    : world_x_{800.0}, world_y_{600.0} {
  // lambda used to read parameters without reusing the same code
  auto read_param = [&](double& param, const char* name) {
    if (!(is >> param)) {
      throw std::runtime_error{
          std::string("Input stream fail while reading: ") + name};
    }
  };

  read_param(max_speed_, "max_speed_");
  read_param(min_speed_, "min_speed_");
  read_param(dist_, "dist_");
  read_param(d_s_, "d_s_");
  read_param(s_, "s_");
  read_param(a_, "a_");
  read_param(c_, "c_");
  read_param(dt_, "dt_");
  read_param(acceleration_, "acceleration_");
  read_param(fov_, "fov_");

  // checks if input values are in range
  if (max_speed_ > 500 || max_speed_ < 100) {
    std::cout << "max_speed value error, should be [100,500]" << std::endl;
    throw std::runtime_error{"Value out of range"};
  }
  if (min_speed_ > 99 || min_speed_ < 0) {
    std::cout << "min_speed value error, should be [0,99]" << std::endl;
    throw std::runtime_error{"Value out of range"};
  }
  if (dist_ > 250 || dist_ < 10) {
    std::cout << "dist_ value error, should be [10,250]" << std::endl;
    throw std::runtime_error{"Value out of range"};
  }
  if (d_s_ > 100 || d_s_ < 1 || d_s_ >= dist_) {
    std::cout << "d_s_ value error, should be [1,100] and < dist_ "
              << std::endl;
    throw std::runtime_error{"Value out of range"};
  }
  if (s_ > 100 || s_ < 0) {
    std::cout << "s_ value error, should be [0,100] " << std::endl;
    throw std::runtime_error{"Value out of range"};
  }
  if (a_ > 100 || a_ < 0) {
    std::cout << "a_ value error, should be [0,100] " << std::endl;
    throw std::runtime_error{"Value out of range"};
  }
  if (c_ > 100 || c_ < 0) {
    std::cout << "c_ value error, should be [0,100] " << std::endl;
    throw std::runtime_error{"Value out of range"};
  }
  if (dt_ > 0.1 || dt_ <= 0) {
    std::cout << "dt_value error, should be (0,0.1] " << std::endl;
    throw std::runtime_error{"Value out of range"};
  };
   if (acceleration_ > 10 || acceleration_ < 0) {
    std::cout << "acceleration_ value error, should be [0,10] " << std::endl;
    throw std::runtime_error{"Value out of range"};
  };
  if (fov_ > M_PI*2 || fov_ < 0) {
    std::cout << "fov_ value error, should be [0,2*pi] " << std::endl;
    throw std::runtime_error{"Value out of range"};
  };
}