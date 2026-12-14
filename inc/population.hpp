#pragma once
#include <cstdint>
#include <random>
#include <vector>
#include "point.h"
#include "map.hpp"
#include "goal_function.hpp"

// Cykl ewolucyjny AG:
//   populacja --selekcja(ruletka)--> pula rodzicielska
//   --operacje genetyczne (krzyzowanie + mutacja)--> potomkowie
//   --funkcja celu--> stopien przystosowania --podstawienie--> nowa populacja
//
// Kodowanie GRAYA: gen = punkt posredni zapisany jako 2*bits bitow
// (bits bitow wspolrzednej x, potem bits bitow y, kazda w kodzie Graya).
// Osobnik = wektor takich genow (PUNKTOW POSREDNICH sciezki). Start i cel (robot_path)
// sa wspolne dla wszystkich i dokleja sie je przy liczeniu funkcji celu.

// Parametry algorytmu (wartosci domyslne = dotychczasowe stale).
struct Parameters {
    int pop_size = 100;               // liczba osobnikow
    double crossover_prob = 0.8;      // prawdopodobienstwo krzyzowania pary rodzicow
    double mutation_prob = 0.02;      // prawdopodobienstwo negacji pojedynczego bitu
    int bits = 10;                    // bity na jedna wspolrzedna (1..30)
    double insert_sigma = 2.0;        // rozrzut wstawianego punktu [komorki mapy]
    double insert_prob = 0.05;        // prawdopodobienstwo dodania punktu do osobnika
    double delete_prob = 0.05;        // prawdopodobienstwo usuniecia punktu z osobnika
    int elite = 2;                    // ilu najlepszych przechodzi bez zmian
    double collision_penalty = COLLISION_PENALTY;   // kara w funkcji celu
};

using Gene = std::uint64_t;                 // 2*bits bitow: [gray(x) | gray(y)]
using Chromosome = std::vector<Gene>;

class Population {
private:
    int max_path;                                   // maks. liczba punktow posrednich
    std::vector<Point> robot_path;                  // {start, cel}
    std::vector<Chromosome> population;             // genotypy
    std::vector<double> goal_values;                // wartosc funkcji celu (mniej = lepiej)
    std::vector<double> fitness;                    // stopien przystosowania (wiecej = lepiej)
    const Map &map;
    Parameters params;
    std::mt19937 gen;

    Point decode(Gene gene) const;                  // genotyp -> fenotyp
    Gene encode(const Point &pt) const;             // fenotyp -> genotyp
    std::vector<Point> decode_all(const Chromosome &individual) const;
    std::vector<Point> full_path(const Chromosome &individual) const;
    void evaluate(const std::vector<Chromosome> &group,
                  std::vector<double> &values, std::vector<double> &fit);
    void crossover(const Chromosome &parent1, const Chromosome &parent2,
                   Chromosome &child1, Chromosome &child2);
    void mutation(Chromosome &individual);
public:
    Population(int, std::vector<Point> &, const Map &, unsigned seed,
               const Parameters &params = Parameters());
    int random_gen(int);                            // losowa liczba calkowita z [0, max]
    double random_real(double, double);             // losowa liczba rzeczywista z [min, max)

    std::vector<Chromosome> selection();            // ruletka -> pula rodzicielska
    std::vector<Chromosome> genetic_operations(const std::vector<Chromosome> &parents);
    void replacement(std::vector<Chromosome> &offspring);           // podstawienie
    void next_generation();                         // jeden pelny cykl

    std::vector<Point> best_path() const;           // pelna sciezka najlepszego osobnika
    double best_value() const;
    double mean_value() const;
    double best_collision() const;

    // dostep tylko do odczytu (np. do wykresow w Pythonie)
    std::vector<std::vector<Point>> get_population() const;   // zdekodowane punkty
    const std::vector<double> &get_goal_values() const;
    const std::vector<double> &get_fitness() const;
    const Parameters &get_parameters() const;
};
