#include <SFML/Graphics.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <execution>
#include <fstream>
#include <iostream>
#include <numeric>
#include <array>
#include <vector>

#include "flock.hpp"

int main() {
  try {
    // take input stream of parameters and initialize flock
    std::string path{"config/"};
    std::string file_name{};
    std::cout << "Insert configuration file name" << std::endl;
    std::cin >> file_name;
    path += file_name;
    std::ifstream is{path};
    if (!(is.is_open())) {
      throw std::runtime_error{"Failure to open configuration file"};
    }

    long unsigned int n{};
    std::cout << "Insert number of boids [1,20000]" << std::endl;
    std::cin >> n;
    if (n < 1 || n > 20000) {
      std::cout << "Wrong number of boids" << std::endl;
      return EXIT_FAILURE;
    }

    boids::Flock flock{n, is};

    is.close();
    flock.init(n);

    sf::VertexArray vertex{sf::Triangles, 3 * n};
    std::vector<std::size_t> indices(n);
    std::iota(indices.begin(), indices.end(), 0);

    // initialize window
    sf::RenderWindow window = sf::RenderWindow(
        sf::VideoMode(800, 600), "Boid simulation", sf::Style::Close);
    window.setFramerateLimit(60);

    sf::Event event;

    // drawing loop
    std::ofstream os{"statistics"};
    if (!(os.is_open())) {
      throw std::runtime_error{"Failure to open output file"};
    }
    std::array<double, 4> statistics{};

    long unsigned int iterations{};
    while (window.isOpen()) {
      // check events
      while (window.pollEvent(event)) {
        if (event.type == sf::Event::Closed) {
          os.close();
          window.close();
          return 0;
        }
      }

      if (iterations % 300 == 0 && iterations != 0) {
        statistics = flock.flock_statistics();
        os << static_cast<double>(iterations) * flock.get_dt() << " "
           << statistics[0] << " " << statistics[1] << " " << statistics[2]
           << " " << statistics[3] << std::endl;
      }

      window.clear(sf::Color::Black);

      double min = flock.get_min_speed();
      double max = flock.get_max_speed();
      double m{255 / (max - min)};
      double q{-m * min};

      std::for_each(
          std::execution::par, indices.begin(), indices.end(),
          [&](std::size_t i) {
            assert(vertex.getVertexCount() == 3 * flock.size());
            double speed{flock[i].vel_.mod()};

            uint8_t color_value =
                static_cast<uint8_t>(std::clamp(speed * m + q, 0., 255.));

            uint8_t complement_color_value{
                static_cast<uint8_t>(255 - color_value)};

            sf::Color color(color_value, 130, complement_color_value, 200);

            vertex[3 * i].color = color;
            vertex[3 * i + 1].color = color;
            vertex[3 * i + 2].color = color;

            float mod{static_cast<float>(flock[i].vel_.mod())};
            float cos_a{static_cast<float>(flock[i].vel_.x_ / mod)};
            float sin_a{static_cast<float>(flock[i].vel_.y_ / mod)};
            sf::Vector2f back{static_cast<float>(flock[i].pos_.x_) - cos_a,
                              static_cast<float>(flock[i].pos_.y_) - sin_a};
            sf::Vector2f side{-sin_a, cos_a};

            vertex[3 * i].position = {
                static_cast<float>(flock[i].pos_.x_) + 5.f * cos_a,
                static_cast<float>(flock[i].pos_.y_) + 5.f * sin_a};
            vertex[3 * i + 1].position = back + side * 2.f;
            vertex[3 * i + 2].position = back - side * 2.f;
          });
      window.draw(vertex);

      flock.update_flock();

      window.display();
      iterations++;
    }
  } catch (std::runtime_error const& e) {
    std::cout << e.what() << std::endl;
    return EXIT_FAILURE;
  } catch (...) {
    std::cout << "Unknown error";
    return EXIT_FAILURE;
  }
}