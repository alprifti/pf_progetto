#ifndef BOIDGRID_HPP
#define BOIDGRID_HPP

#include <vector>

#include "boid.hpp"

namespace boids {

struct Cell {
  std::vector<long unsigned int> cell_;
};

class BoidGrid {
  double world_x_{};
  double world_y_{};
  double cell_dim_x_{};
  double cell_dim_y_{};
  int world_x_int_{};
  int world_y_int_{};
  std::vector<Cell> grid_;

 public:
  // inserts a boid inside the grid
  void insert(Boid&);

  // clears the grid
  void clear();

  // gets a reference to a cell
  Cell& get_cell(int dx, int dy);

  BoidGrid(double world_x, double world_y, double dist);

  double get_cell_dim_x() const;
  double get_cell_dim_y() const;

  BoidGrid();
};
}  // namespace boids
#endif