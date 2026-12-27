#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "boid_grid.hpp"
#include "boid_settings.hpp"
#include "doctest.h"
#include "flock.hpp"

using namespace boids;

namespace {
Boid make_boid(double x, double y, long unsigned int id) {
  Boid b;
  b.pos_.x_ = x;
  b.pos_.y_ = y;
  b.id_ = id;
  return b;
}
}  // namespace

TEST_CASE("Costruttori e get_cell_dim") {
  SUBCASE("Costruttore di default") {
    BoidGrid grid;
    CHECK(grid.get_cell_dim_x() == doctest::Approx(1.0));
    CHECK(grid.get_cell(0, 0).cell_.empty());
  }

  SUBCASE("Costruttore parametrico con arrotondamento ceil") {
    BoidGrid grid(10.0, 8.0, 2.5);
    CHECK(grid.get_cell_dim_x() == doctest::Approx(2.5));
    CHECK(grid.get_cell(0, 0).cell_.empty());
    CHECK(grid.get_cell(3, 3).cell_.empty());
  }
}

TEST_CASE("Inserimento boid e accesso alle celle") {
  BoidGrid grid(10.0, 10.0, 2.0);

  SUBCASE("Boid in celle diverse e sui bordi") {
    auto b1 = make_boid(0.0, 0.0, 1);
    auto b2 = make_boid(3.9, 4.1, 2);
    auto b3 = make_boid(8.0, 6.0, 3);

    grid.insert(b1);
    grid.insert(b2);
    grid.insert(b3);

    REQUIRE(grid.get_cell(0, 0).cell_.size() == 1);
    CHECK(grid.get_cell(0, 0).cell_[0] == 1);

    REQUIRE(grid.get_cell(1, 2).cell_.size() == 1);
    CHECK(grid.get_cell(1, 2).cell_[0] == 2);

    REQUIRE(grid.get_cell(4, 3).cell_.size() == 1);
    CHECK(grid.get_cell(4, 3).cell_[0] == 3);

    CHECK(grid.get_cell(2, 2).cell_.empty());
  }

  SUBCASE("Piu boid nella stessa cella") {
    auto b1 = make_boid(2.1, 2.2, 10);
    auto b2 = make_boid(3.5, 3.9, 20);

    grid.insert(b1);
    grid.insert(b2);

    const auto& cell = grid.get_cell(1, 1).cell_;
    REQUIRE(cell.size() == 2);
    CHECK(cell[0] == 10);
    CHECK(cell[1] == 20);
  }
}

TEST_CASE("Wrapping toroidale in get_cell") {
  BoidGrid grid(10.0, 6.0, 2.0);  // griglia 5x3
  auto b_origin = make_boid(0.5, 0.5, 1);
  auto b_corner = make_boid(8.5, 4.5, 2);

  grid.insert(b_origin);
  grid.insert(b_corner);

  SUBCASE("Indici positivi oltre il limite") {
    REQUIRE(grid.get_cell(5, 3).cell_.size() == 1);
    CHECK(grid.get_cell(5, 3).cell_[0] == 1);

    REQUIRE(grid.get_cell(9, 5).cell_.size() == 1);
    CHECK(grid.get_cell(9, 5).cell_[0] == 2);
  }

  SUBCASE("Indici negativi") {
    REQUIRE(grid.get_cell(-1, -1).cell_.size() == 1);
    CHECK(grid.get_cell(-1, -1).cell_[0] == 2);

    REQUIRE(grid.get_cell(-5, -3).cell_.size() == 1);
    CHECK(grid.get_cell(-5, -3).cell_[0] == 1);
  }
}

TEST_CASE("Svuotamento griglia con clear") {
  BoidGrid grid(6.0, 6.0, 2.0);
  auto b1 = make_boid(1.0, 1.0, 1);
  auto b2 = make_boid(4.5, 4.5, 2);

  grid.insert(b1);
  grid.insert(b2);
  grid.clear();

  CHECK(grid.get_cell(0, 0).cell_.empty());
  CHECK(grid.get_cell(2, 2).cell_.empty());

  grid.insert(b2);
  REQUIRE(grid.get_cell(2, 2).cell_.size() == 1);
  CHECK(grid.get_cell(2, 2).cell_[0] == 2);
}

// test boid.cpp

TEST_CASE("Costruttori e getter di Boid") {
  SUBCASE("Costruttore di default") {
    Boid b;
    CHECK(b.get_pos_x() == doctest::Approx(0.0));
    CHECK(b.get_pos_y() == doctest::Approx(0.0));
    CHECK(b.vel_.x_ == doctest::Approx(0.0));
    CHECK(b.vel_.y_ == doctest::Approx(0.0));
    CHECK(b.id_ == 0);
  }

  SUBCASE("Costruttore con id") {
    Boid b(42);
    CHECK(b.get_pos_x() == doctest::Approx(0.0));
    CHECK(b.get_pos_y() == doctest::Approx(0.0));
    CHECK(b.vel_.x_ == doctest::Approx(0.0));
    CHECK(b.vel_.y_ == doctest::Approx(0.0));
    CHECK(b.id_ == 42);
  }

  SUBCASE("Costruttore completo e getter posizione") {
    Boid b(Vec2{120.5, 340.25}, Vec2{-3.0, 4.0}, 7);
    CHECK(b.get_pos_x() == doctest::Approx(120.5));
    CHECK(b.get_pos_y() == doctest::Approx(340.25));
    CHECK(b.vel_.x_ == doctest::Approx(-3.0));
    CHECK(b.vel_.y_ == doctest::Approx(4.0));
    CHECK(b.id_ == 7);
  }
}

TEST_CASE("Calcolo orientamento") {
  const double pi = std::acos(-1.0);

  Boid right(Vec2{0.0, 0.0}, Vec2{5.0, 0.0}, 1);
  CHECK(right.orientation() == doctest::Approx(0.0));

  Boid up(Vec2{0.0, 0.0}, Vec2{0.0, 5.0}, 2);
  CHECK(up.orientation() == doctest::Approx(pi / 2.0));

  Boid left(Vec2{0.0, 0.0}, Vec2{-5.0, 0.0}, 3);
  CHECK(left.orientation() == doctest::Approx(pi));

  Boid down(Vec2{0.0, 0.0}, Vec2{0.0, -5.0}, 4);
  CHECK(down.orientation() == doctest::Approx(-pi / 2.0));
}

TEST_CASE("Regole di comportamento e accelerazione") {
  Boid b(Vec2{10.0, 20.0}, Vec2{4.0, -2.0}, 1);

  SUBCASE("Separation") {
    Vec2 res = b.separation(Vec2{2.0, -3.0}, 0.5);
    CHECK(res.x_ == doctest::Approx(-1.0));
    CHECK(res.y_ == doctest::Approx(1.5));
  }

  SUBCASE("Alignment") {
    Vec2 res = b.alignment(Vec2{6.0, 9.0}, 3.0, 0.5);
    CHECK(res.x_ == doctest::Approx(1.0));
    CHECK(res.y_ == doctest::Approx(1.5));
  }

  SUBCASE("Cohesion") {
    Vec2 res = b.cohesion(Vec2{30.0, 60.0}, 2.0, 0.25);
    CHECK(res.x_ == doctest::Approx(1.25));
    CHECK(res.y_ == doctest::Approx(2.5));
  }

  SUBCASE("Acceleration") {
    Vec2 res = b.acceleration(1.5, 10);
    CHECK(res.x_ == doctest::Approx(6.0));
    CHECK(res.y_ == doctest::Approx(-3.0));
  }
}

TEST_CASE("Distanza toroidale al quadrato") {
  SUBCASE("Distanza diretta senza attraversamento bordi") {
    Boid b1(Vec2{100.0, 100.0}, Vec2{0.0, 0.0}, 1);
    Boid b2(Vec2{103.0, 104.0}, Vec2{0.0, 0.0}, 2);
    CHECK(b1.true_distance_square(b2, 800., 600.) == doctest::Approx(25.0));
  }

  SUBCASE("Wrap lungo asse X") {
    Boid b1(Vec2{10.0, 200.0}, Vec2{0.0, 0.0}, 1);
    Boid b2(Vec2{790.0, 200.0}, Vec2{0.0, 0.0}, 2);
    CHECK(b1.true_distance_square(b2, 800., 600.) == doctest::Approx(400.0));
  }

  SUBCASE("Wrap lungo asse Y") {
    Boid b1(Vec2{200.0, 15.0}, Vec2{0.0, 0.0}, 1);
    Boid b2(Vec2{200.0, 585.0}, Vec2{0.0, 0.0}, 2);
    CHECK(b1.true_distance_square(b2, 800., 600.) == doctest::Approx(900.0));
  }

  SUBCASE("Wrap simultaneo su X e Y") {
    Boid b1(Vec2{5.0, 10.0}, Vec2{0.0, 0.0}, 1);
    Boid b2(Vec2{795.0, 590.0}, Vec2{0.0, 0.0}, 2);
    CHECK(b1.true_distance_square(b2, 800., 600.) == doctest::Approx(500.0));
  }
}

TEST_CASE("Limitazione della velocita (clamp_speed)") {
  const double max_speed = 10.0;
  const double min_speed = 2.0;

  SUBCASE("Velocita gia nell'intervallo valido") {
    Boid b(Vec2{0.0, 0.0}, Vec2{3.0, 4.0}, 1);
    b.clamp_speed(max_speed, min_speed);
    CHECK(b.vel_.x_ == doctest::Approx(3.0));
    CHECK(b.vel_.y_ == doctest::Approx(4.0));
    CHECK(b.vel_.mod() == doctest::Approx(5.0));
  }

  SUBCASE("Velocita superiore al massimo ridimensionata") {
    Boid b(Vec2{0.0, 0.0}, Vec2{12.0, 16.0}, 1);
    b.clamp_speed(max_speed, min_speed);
    CHECK(b.vel_.x_ == doctest::Approx(6.0));
    CHECK(b.vel_.y_ == doctest::Approx(8.0));
    CHECK(b.vel_.mod() == doctest::Approx(10.0));
  }

  SUBCASE("Velocita inferiore al minimo aumentata") {
    Boid b(Vec2{0.0, 0.0}, Vec2{0.6, 0.8}, 1);
    b.clamp_speed(max_speed, min_speed);
    CHECK(b.vel_.x_ == doctest::Approx(1.2));
    CHECK(b.vel_.y_ == doctest::Approx(1.6));
    CHECK(b.vel_.mod() == doctest::Approx(2.0));
  }

  SUBCASE("Velocita quasi nulla rigenerata nei limiti") {
    Boid b(Vec2{0.0, 0.0}, Vec2{0.0, 0.0}, 1);
    b.clamp_speed(max_speed, min_speed);
    CHECK(b.vel_.mod() >= min_speed);
    CHECK(b.vel_.mod() <= max_speed);
  }
}

TEST_CASE("Wrapping dei bordi (wrap_borders)") {
  SUBCASE("Posizione interna invariata") {
    Boid b(Vec2{400.0, 300.0}, Vec2{0.0, 0.0}, 1);
    b.wrap_borders(800., 600.);
    CHECK(b.get_pos_x() == doctest::Approx(400.0));
    CHECK(b.get_pos_y() == doctest::Approx(300.0));
  }

  SUBCASE("Coordinate negative riportate dentro") {
    Boid b(Vec2{-10.0, -25.0}, Vec2{0.0, 0.0}, 1);
    b.wrap_borders(800., 600.);
    CHECK(b.get_pos_x() == doctest::Approx(790.0));
    CHECK(b.get_pos_y() == doctest::Approx(575.0));
  }

  SUBCASE("Coordinate oltre i limiti superiori riportate dentro") {
    Boid b(Vec2{815.0, 620.0}, Vec2{0.0, 0.0}, 1);
    b.wrap_borders(800., 600.);
    CHECK(b.get_pos_x() == doctest::Approx(15.0));
    CHECK(b.get_pos_y() == doctest::Approx(20.0));
  }
}

// test boidsettings

namespace {
std::ifstream make_stream(const std::string& content, const char* filename) {
  std::ofstream out(filename);
  out << content;
  out.close();
  return std::ifstream(filename);
}

void check_out_of_range(const std::string& content, const char* filename) {
  CAPTURE(content);
  auto is = make_stream(content, filename);
  CHECK_THROWS_AS(BoidSettings{is}, std::runtime_error);
}
}  // namespace

// Ordine dei parametri:
// max_speed min_speed dist d_s s a c dt acceleration fov

TEST_CASE("Lettura parametri validi in BoidSettings") {
  const char* tmp_file = "test_boid_settings_valid.txt";

  SUBCASE("Valori nominali e dimensioni mondo di default") {
    auto is = make_stream("200.0 50.0 100.0 20.0 1.5 1.0 1.0 0.016 0.05 2.35",
                          tmp_file);
    BoidSettings settings(is);

    CHECK(settings.max_speed_ == doctest::Approx(200.0));
    CHECK(settings.min_speed_ == doctest::Approx(50.0));
    CHECK(settings.dist_ == doctest::Approx(100.0));
    CHECK(settings.d_s_ == doctest::Approx(20.0));
    CHECK(settings.s_ == doctest::Approx(1.5));
    CHECK(settings.a_ == doctest::Approx(1.0));
    CHECK(settings.c_ == doctest::Approx(1.0));
    CHECK(settings.dt_ == doctest::Approx(0.016));
    CHECK(settings.acceleration_ == doctest::Approx(0.05));
    CHECK(settings.fov_ == doctest::Approx(2.35));
    CHECK(settings.world_x_ == doctest::Approx(800.0));
    CHECK(settings.world_y_ == doctest::Approx(600.0));
  }

  SUBCASE("Valori ai limiti inferiori consentiti") {
    auto is = make_stream("100.0 0.0 10.0 1.0 0.0 0.0 0.0 0.001 0.0 0.0",
                          tmp_file);
    BoidSettings settings(is);

    CHECK(settings.max_speed_ == doctest::Approx(100.0));
    CHECK(settings.min_speed_ == doctest::Approx(0.0));
    CHECK(settings.dist_ == doctest::Approx(10.0));
    CHECK(settings.d_s_ == doctest::Approx(1.0));
    CHECK(settings.s_ == doctest::Approx(0.0));
    CHECK(settings.a_ == doctest::Approx(0.0));
    CHECK(settings.c_ == doctest::Approx(0.0));
    CHECK(settings.dt_ == doctest::Approx(0.001));
    CHECK(settings.acceleration_ == doctest::Approx(0.0));
    CHECK(settings.fov_ == doctest::Approx(0.0));
  }

  SUBCASE("Valori ai limiti superiori consentiti") {
    auto is = make_stream(
        "500.0 99.0 250.0 100.0 100.0 100.0 100.0 0.1 10.0 6.283185307179586",
        tmp_file);
    BoidSettings settings(is);

    CHECK(settings.max_speed_ == doctest::Approx(500.0));
    CHECK(settings.min_speed_ == doctest::Approx(99.0));
    CHECK(settings.dist_ == doctest::Approx(250.0));
    CHECK(settings.d_s_ == doctest::Approx(100.0));
    CHECK(settings.s_ == doctest::Approx(100.0));
    CHECK(settings.a_ == doctest::Approx(100.0));
    CHECK(settings.c_ == doctest::Approx(100.0));
    CHECK(settings.dt_ == doctest::Approx(0.1));
    CHECK(settings.acceleration_ == doctest::Approx(10.0));
    CHECK(settings.fov_ == doctest::Approx(2 * M_PI));
  }

  std::remove(tmp_file);
}

TEST_CASE("Errori di lettura dello stream in BoidSettings") {
  const char* tmp_file = "test_boid_settings_stream.txt";

  SUBCASE("File vuoto") {
    auto is = make_stream("", tmp_file);
    CHECK_THROWS_AS(BoidSettings{is}, std::runtime_error);
  }

  SUBCASE("Parametri mancanti") {
    auto is = make_stream("200.0 50.0 100.0 20.0", tmp_file);
    CHECK_THROWS_AS(BoidSettings{is}, std::runtime_error);
  }

  SUBCASE("fov_ mancante") {
    auto is = make_stream("200.0 50.0 100.0 20.0 1.5 1.0 1.0 0.016 0.05",
                          tmp_file);
    CHECK_THROWS_AS(BoidSettings{is}, std::runtime_error);
  }

  SUBCASE("Input non numerico") {
    auto is = make_stream("200.0 abc 100.0 20.0 1.5 1.0 1.0 0.016 0.05 2.35",
                          tmp_file);
    CHECK_THROWS_AS(BoidSettings{is}, std::runtime_error);
  }

  SUBCASE("Stream non aperto") {
    std::ifstream closed_stream("file_inesistente_12345.txt");
    CHECK_THROWS_AS(BoidSettings{closed_stream}, std::runtime_error);
  }

  std::remove(tmp_file);
}

TEST_CASE("Validazione intervalli dei parametri in BoidSettings") {
  const char* tmp_file = "test_boid_settings_range.txt";

  SUBCASE("max_speed_ fuori range") {
    check_out_of_range("99.9 50 100 20 1 1 1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("500.1 50 100 20 1 1 1 0.01 0.05 2.35", tmp_file);
  }

  SUBCASE("min_speed_ fuori range") {
    check_out_of_range("200 -0.1 100 20 1 1 1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("200 99.1 100 20 1 1 1 0.01 0.05 2.35", tmp_file);
  }

  SUBCASE("dist_ fuori range") {
    check_out_of_range("200 50 9.9 5 1 1 1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("200 50 250.1 20 1 1 1 0.01 0.05 2.35", tmp_file);
  }

  SUBCASE("d_s_ fuori range o maggiore/uguale a dist_") {
    check_out_of_range("200 50 100 0.9 1 1 1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("200 50 150 100.1 1 1 1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("200 50 50 50 1 1 1 0.01 0.05 2.35", tmp_file);
  }

  SUBCASE("s_ fuori range") {
    check_out_of_range("200 50 100 20 -0.1 1 1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("200 50 100 20 100.1 1 1 0.01 0.05 2.35", tmp_file);
  }

  SUBCASE("a_ fuori range") {
    check_out_of_range("200 50 100 20 1 -0.1 1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("200 50 100 20 1 100.1 1 0.01 0.05 2.35", tmp_file);
  }

  SUBCASE("c_ fuori range") {
    check_out_of_range("200 50 100 20 1 1 -0.1 0.01 0.05 2.35", tmp_file);
    check_out_of_range("200 50 100 20 1 1 100.1 0.01 0.05 2.35", tmp_file);
  }

  SUBCASE("dt_ fuori range") {
    check_out_of_range("200 50 100 20 1 1 1 0.0 0.05 2.35", tmp_file);
    check_out_of_range("200 50 100 20 1 1 1 0.11 0.05 2.35", tmp_file);
  }

  SUBCASE("acceleration_ fuori range") {
    check_out_of_range("200 50 100 20 1 1 1 0.01 -0.01 2.35", tmp_file);
    check_out_of_range("200 50 100 20 1 1 1 0.01 10.1 2.35", tmp_file);
  }

  SUBCASE("fov_ fuori range") {
    check_out_of_range("200 50 100 20 1 1 1 0.01 0.05 -0.01", tmp_file);
    check_out_of_range("200 50 100 20 1 1 1 0.01 0.05 6.29", tmp_file);
  }

  std::remove(tmp_file);
}

// test flock.cpp

Flock make_flock(long unsigned int dim = 0) {
  const char* tmp_file = "test_flock.txt";
  auto is =
      make_stream("200.0 50.0 100.0 20.0 1.5 1.0 1.0 0.02 0.05 2.35", tmp_file);
  Flock flock(dim, is);
  std::remove(tmp_file);
  return flock;
}

Boid updated_alone(Vec2 pos, Vec2 vel) {
  auto flock = make_flock();
  flock.push_back(Boid{pos, vel, 0});
  flock.update_flock();
  return flock[0];
}

Boid updated_with_neighbour(Vec2 pos, Vec2 vel, Vec2 other_pos,
                            Vec2 other_vel) {
  auto flock = make_flock();
  flock.push_back(Boid{pos, vel, 0});
  flock.push_back(Boid{other_pos, other_vel, 1});
  flock.update_flock();
  return flock[0];
}

TEST_CASE("Costruttore e getter di Flock") {
  auto flock = make_flock(4);

  REQUIRE(flock.size() == 4);
  CHECK(flock.get_max_speed() == doctest::Approx(200.0));
  CHECK(flock.get_min_speed() == doctest::Approx(50.0));
  CHECK(flock.get_dt() == doctest::Approx(0.02));

  for (long unsigned int i = 0; i < flock.size(); ++i) {
    CHECK(flock[i].id_ == i);
    CHECK(flock[i].get_pos_x() == doctest::Approx(0.0));
    CHECK(flock[i].get_pos_y() == doctest::Approx(0.0));
  }
}

TEST_CASE("push_back assegna id progressivi ignorando quello ricevuto") {
  auto flock = make_flock();

  flock.push_back(Boid{Vec2{10.0, 20.0}, Vec2{60.0, 0.0}, 99});
  flock.push_back(Boid{Vec2{30.0, 40.0}, Vec2{0.0, 70.0}, 42});

  REQUIRE(flock.size() == 2);
  CHECK(flock[0].id_ == 0);
  CHECK(flock[1].id_ == 1);
  CHECK(flock[0].get_pos_x() == doctest::Approx(10.0));
  CHECK(flock[1].get_pos_y() == doctest::Approx(40.0));
}

TEST_CASE("Iteratori dello stormo") {
  SUBCASE("Stormo vuoto") {
    auto flock = make_flock();
    CHECK(flock.begin() == flock.end());
  }

  SUBCASE("Attraversamento completo e in ordine") {
    auto flock = make_flock(5);
    long unsigned int count = 0;
    for (const auto& b : flock) {
      CHECK(b.id_ == count);
      ++count;
    }
    CHECK(count == 5);
  }
}

TEST_CASE("Inizializzazione casuale con init") {
  auto flock = make_flock(2);
  flock.init(50);

  REQUIRE(flock.size() == 50);
  for (long unsigned int i = 0; i < flock.size(); ++i) {
    CHECK(flock[i].id_ == i);
    CHECK(flock[i].get_pos_x() >= 0.0);
    CHECK(flock[i].get_pos_x() <= 800.0);
    CHECK(flock[i].get_pos_y() >= 0.0);
    CHECK(flock[i].get_pos_y() <= 600.0);
    CHECK(flock[i].vel_.mod() >= 50.0 - 1e-6);
    CHECK(flock[i].vel_.mod() <= 200.0 + 1e-6);
  }
}

TEST_CASE("init sostituisce lo stormo precedente") {
  auto flock = make_flock(20);

  flock.init(5);
  CHECK(flock.size() == 5);

  flock.init(0);
  CHECK(flock.size() == 0);
}

TEST_CASE("Statistiche con meno di due boid") {
  auto flock = make_flock();

  for (double value : flock.flock_statistics()) {
    CHECK(value == doctest::Approx(0.0));
  }

  flock.push_back(Boid{Vec2{100.0, 100.0}, Vec2{60.0, 0.0}, 0});

  for (double value : flock.flock_statistics()) {
    CHECK(value == doctest::Approx(0.0));
  }
}

TEST_CASE("Statistiche di due boid con velocita diverse") {
  auto flock = make_flock();
  flock.push_back(Boid{Vec2{100.0, 100.0}, Vec2{30.0, 40.0}, 0});
  flock.push_back(Boid{Vec2{103.0, 104.0}, Vec2{60.0, 80.0}, 1});

  auto stats = flock.flock_statistics();
  CHECK(stats[0] == doctest::Approx(5.0));
  CHECK(stats[1] == doctest::Approx(0.0));
  CHECK(stats[2] == doctest::Approx(75.0));
  CHECK(stats[3] == doctest::Approx(std::sqrt(1250.0)));
}

TEST_CASE("Statistiche di tre boid allineati") {
  auto flock = make_flock();
  flock.push_back(Boid{Vec2{100.0, 100.0}, Vec2{60.0, 0.0}, 0});
  flock.push_back(Boid{Vec2{110.0, 100.0}, Vec2{80.0, 0.0}, 1});
  flock.push_back(Boid{Vec2{130.0, 100.0}, Vec2{100.0, 0.0}, 2});

  auto stats = flock.flock_statistics();
  CHECK(stats[0] == doctest::Approx(20.0));
  CHECK(stats[1] == doctest::Approx(5.0));
  CHECK(stats[2] == doctest::Approx(80.0));
  CHECK(stats[3] == doctest::Approx(20.0));
}

TEST_CASE("Statistiche con distanza calcolata attraverso i bordi") {
  auto flock = make_flock();

  SUBCASE("Bordo orizzontale") {
    flock.push_back(Boid{Vec2{10.0, 300.0}, Vec2{60.0, 0.0}, 0});
    flock.push_back(Boid{Vec2{790.0, 300.0}, Vec2{60.0, 0.0}, 1});
  }

  SUBCASE("Bordo verticale") {
    flock.push_back(Boid{Vec2{400.0, 10.0}, Vec2{60.0, 0.0}, 0});
    flock.push_back(Boid{Vec2{400.0, 590.0}, Vec2{60.0, 0.0}, 1});
  }

  CHECK(flock.flock_statistics()[0] == doctest::Approx(20.0));
}

TEST_CASE("update_flock su uno stormo vuoto") {
  auto flock = make_flock();
  flock.update_flock();
  CHECK(flock.size() == 0);
}

TEST_CASE("Un boid isolato avanza con la velocita aggiornata") {
  Boid b = updated_alone(Vec2{400.0, 300.0}, Vec2{100.0, 0.0});

  CHECK(b.get_pos_x() == doctest::Approx(400.0 + b.vel_.x_ * 0.02));
  CHECK(b.get_pos_y() == doctest::Approx(300.0));
  CHECK(b.vel_.y_ == doctest::Approx(0.0));
  CHECK(b.id_ == 0);
}

TEST_CASE("update_flock limita la velocita") {
  SUBCASE("Velocita massima") {
    Boid b = updated_alone(Vec2{400.0, 300.0}, Vec2{500.0, 0.0});
    CHECK(b.vel_.mod() == doctest::Approx(200.0));
  }

  SUBCASE("Velocita minima") {
    Boid b = updated_alone(Vec2{400.0, 300.0}, Vec2{10.0, 0.0});
    CHECK(b.vel_.mod() == doctest::Approx(50.0));
  }
}

TEST_CASE("update_flock riporta i boid dentro il mondo") {
  SUBCASE("Bordo destro") {
    Boid b = updated_alone(Vec2{799.5, 300.0}, Vec2{100.0, 0.0});
    CHECK(b.get_pos_x() >= 0.0);
    CHECK(b.get_pos_x() < 10.0);
  }

  SUBCASE("Bordo sinistro") {
    Boid b = updated_alone(Vec2{0.5, 300.0}, Vec2{-100.0, 0.0});
    CHECK(b.get_pos_x() > 790.0);
    CHECK(b.get_pos_x() <= 800.0);
  }

  SUBCASE("Bordo inferiore") {
    Boid b = updated_alone(Vec2{400.0, 599.5}, Vec2{0.0, 100.0});
    CHECK(b.get_pos_y() >= 0.0);
    CHECK(b.get_pos_y() < 10.0);
  }

  SUBCASE("Bordo superiore") {
    Boid b = updated_alone(Vec2{400.0, 0.5}, Vec2{0.0, -100.0});
    CHECK(b.get_pos_y() > 590.0);
    CHECK(b.get_pos_y() <= 600.0);
  }
}

TEST_CASE("Un boid fuori dal raggio visivo non ha effetto") {
  Vec2 pos{400.0, 300.0};
  Vec2 vel{100.0, 0.0};

  Boid alone = updated_alone(pos, vel);
  Boid other =
      updated_with_neighbour(pos, vel, Vec2{550.0, 300.0}, Vec2{100.0, 80.0});

  CHECK(other.vel_.x_ == doctest::Approx(alone.vel_.x_));
  CHECK(other.vel_.y_ == doctest::Approx(alone.vel_.y_));
}

TEST_CASE("Un boid alle spalle non ha effetto") {
  Vec2 pos{400.0, 300.0};
  Vec2 vel{100.0, 0.0};

  Boid alone = updated_alone(pos, vel);
  Boid other =
      updated_with_neighbour(pos, vel, Vec2{350.0, 300.0}, Vec2{100.0, 80.0});

  CHECK(other.vel_.x_ == doctest::Approx(alone.vel_.x_));
  CHECK(other.vel_.y_ == doctest::Approx(alone.vel_.y_));
}

TEST_CASE("Regole di volo con un vicino davanti") {
  Vec2 pos{400.0, 300.0};
  Vec2 vel{100.0, 0.0};
  Boid alone = updated_alone(pos, vel);

  SUBCASE("Coesione") {
    Boid b = updated_with_neighbour(pos, vel, Vec2{450.0, 300.0}, vel);
    CHECK(b.vel_.x_ > alone.vel_.x_);
    CHECK(b.vel_.y_ == doctest::Approx(0.0));
  }

  SUBCASE("Separazione") {
    Boid b = updated_with_neighbour(pos, vel, Vec2{410.0, 300.0}, vel);
    CHECK(b.vel_.x_ < alone.vel_.x_);
    CHECK(b.vel_.y_ == doctest::Approx(0.0));
  }

  SUBCASE("Allineamento") {
    Boid b = updated_with_neighbour(pos, vel, Vec2{450.0, 300.0},
                                    Vec2{100.0, 50.0});
    CHECK(b.vel_.y_ > 0.0);
  }
}

TEST_CASE("I vicini sono rilevati attraverso i bordi") {
  SUBCASE("Bordo orizzontale") {
    Vec2 pos{790.0, 300.0};
    Vec2 vel{100.0, 0.0};
    Boid alone = updated_alone(pos, vel);
    Boid b = updated_with_neighbour(pos, vel, Vec2{30.0, 300.0}, vel);
    CHECK(b.vel_.x_ > alone.vel_.x_);
  }

  SUBCASE("Bordo verticale") {
    Vec2 pos{400.0, 590.0};
    Vec2 vel{0.0, 100.0};
    Boid alone = updated_alone(pos, vel);
    Boid b = updated_with_neighbour(pos, vel, Vec2{400.0, 30.0}, vel);
    CHECK(b.vel_.y_ > alone.vel_.y_);
  }
}

TEST_CASE("Due boid speculari si aggiornano in modo simmetrico") {
  auto flock = make_flock();
  flock.push_back(Boid{Vec2{380.0, 300.0}, Vec2{100.0, 0.0}, 0});
  flock.push_back(Boid{Vec2{420.0, 300.0}, Vec2{-100.0, 0.0}, 1});

  flock.update_flock();

  CHECK(flock[0].vel_.x_ == doctest::Approx(-flock[1].vel_.x_));
  CHECK(flock[0].get_pos_x() - 380.0 ==
        doctest::Approx(420.0 - flock[1].get_pos_x()));
}

TEST_CASE("L'ordine di inserimento non cambia il risultato") {
  auto first = make_flock();
  first.push_back(Boid{Vec2{400.0, 300.0}, Vec2{100.0, 0.0}, 0});
  first.push_back(Boid{Vec2{450.0, 310.0}, Vec2{90.0, 30.0}, 1});

  auto second = make_flock();
  second.push_back(Boid{Vec2{450.0, 310.0}, Vec2{90.0, 30.0}, 0});
  second.push_back(Boid{Vec2{400.0, 300.0}, Vec2{100.0, 0.0}, 1});

  first.update_flock();
  second.update_flock();

  for (long unsigned int i = 0; i < 2; ++i) {
    CHECK(first[i].get_pos_x() == doctest::Approx(second[1 - i].get_pos_x()));
    CHECK(first[i].get_pos_y() == doctest::Approx(second[1 - i].get_pos_y()));
    CHECK(first[i].vel_.x_ == doctest::Approx(second[1 - i].vel_.x_));
    CHECK(first[i].vel_.y_ == doctest::Approx(second[1 - i].vel_.y_));
  }
}

TEST_CASE("Aggiornamenti ripetuti mantengono lo stormo valido") {
  auto flock = make_flock();
  flock.init(30);

  for (int step = 0; step < 100; ++step) {
    flock.update_flock();
  }

  REQUIRE(flock.size() == 30);
  for (long unsigned int i = 0; i < flock.size(); ++i) {
    CHECK(flock[i].id_ == i);
    CHECK(flock[i].get_pos_x() >= 0.0);
    CHECK(flock[i].get_pos_x() <= 800.0);
    CHECK(flock[i].get_pos_y() >= 0.0);
    CHECK(flock[i].get_pos_y() <= 600.0);
    CHECK(flock[i].vel_.mod() >= 50.0 - 1e-6);
    CHECK(flock[i].vel_.mod() <= 200.0 + 1e-6);
  }
}