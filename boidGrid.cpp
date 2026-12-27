#include "boidGrid.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
using namespace boids;

void BoidGrid::insert(Boid& b) {
  int dx = static_cast<int>(std::floor(b.pos_.x_ / cell_dim_x_));
  dx = std::clamp(dx, 0, world_x_int_ - 1);

  int dy = static_cast<int>(std::floor(b.pos_.y_ / cell_dim_y_));
  dy = std::clamp(dy, 0, world_y_int_ - 1);

  std::size_t index = static_cast<std::size_t>(dy * world_x_int_ + dx);
  grid_[index].cell_.push_back(b.id_);
};

void BoidGrid::clear() {
  for (auto& cell : grid_) {
    cell.cell_.clear();
  }
}

Cell& BoidGrid::get_cell(int dx, int dy) {
  auto wrap = [](int width, int n) {
    int m = n % width;
    return (m < 0) ? m + width : m;
  };
  dx = wrap(world_x_int_, dx);
  dy = wrap(world_y_int_, dy);

  assert(dx >= 0);
  assert(dy >= 0);

  std::size_t index = static_cast<std::size_t>(dy * world_x_int_ + dx);
  return grid_[index];
}

double BoidGrid::get_cell_dim_x() const { return cell_dim_x_; }
double BoidGrid::get_cell_dim_y() const { return cell_dim_y_; }

BoidGrid::BoidGrid(double world_x, double world_y, double dist)
    : world_x_{world_x},
      world_y_{world_y},
      cell_dim_x_{world_x / (std::floor(world_x / dist))},
      cell_dim_y_{world_y / (std::floor(world_y / dist))},
      world_x_int_{static_cast<int>(std::ceil(world_x / cell_dim_x_))},
      world_y_int_{static_cast<int>(std::ceil(world_y / cell_dim_y_))},
      grid_{} {
  grid_.resize(static_cast<std::size_t>(world_x_int_ * world_y_int_));
}

BoidGrid::BoidGrid() : BoidGrid(1.0, 1.0, 1.0) {}