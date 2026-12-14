#include "population.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

// Parametry algorytmu sa w strukturze Parameters (inc/population.hpp).

namespace {

// kod binarny <-> kod Graya
std::uint64_t to_gray(std::uint64_t n) { return n ^ (n >> 1); }

std::uint64_t from_gray(std::uint64_t g) {
    for (std::uint64_t shift = g >> 1; shift != 0; shift >>= 1) g ^= shift;
    return g;
}

} // namespace

Population::Population(int max_point, std::vector<Point> &path, const Map &m, unsigned seed,
                       const Parameters &p)
: max_path(max_point), robot_path(path), map(m), params(p), gen(seed){

    if (params.bits < 1 || params.bits > 30)
        throw std::invalid_argument("bits musi byc z zakresu 1..30");

    // populacja poczatkowa: losowa liczba genow o losowych bitach
    std::uniform_int_distribution<Gene> random_bits(0, (Gene(1) << (2 * params.bits)) - 1);
    for (int i = 0; i < params.pop_size; i++){
        Chromosome individual(random_gen(max_path));
        for (Gene &g : individual) g = random_bits(gen);
        population.push_back(individual);
    }
    evaluate(population, goal_values, fitness);
}

Point Population::decode(Gene gene) const
// x = xmin + (xmax - xmin) / (2^bits - 1) * liczba;  xmin = 0, xmax = szerokosc
{
    const double eps = 1e-6;                              // prawy brzeg mapy to juz przeszkoda
    const Gene max_int = (Gene(1) << params.bits) - 1;
    const Gene ix = from_gray(gene >> params.bits);
    const Gene iy = from_gray(gene & max_int);
    return Point((map.get_width() - eps) * ix / max_int,
                 (map.get_height() - eps) * iy / max_int);
}

Gene Population::encode(const Point &pt) const {
    const double eps = 1e-6;
    const Gene max_int = (Gene(1) << params.bits) - 1;
    auto quantize = [&](double v, double range){
        double t = std::clamp(v / (range - eps), 0.0, 1.0);
        return static_cast<Gene>(std::llround(t * max_int));
    };
    return (to_gray(quantize(pt.xp, map.get_width())) << params.bits)
           | to_gray(quantize(pt.yp, map.get_height()));
}

std::vector<Point> Population::decode_all(const Chromosome &individual) const {
    std::vector<Point> points;
    for (Gene g : individual) points.push_back(decode(g));
    return points;
}

int Population::random_gen(int max){
    std::uniform_int_distribution<> dist(0, max);
    return dist(gen);
}

double Population::random_real(double min, double max){
    std::uniform_real_distribution<> dist(min, max);
    return dist(gen);
}

std::vector<Point> Population::full_path(const Chromosome &individual) const {
    std::vector<Point> path;
    path.push_back(robot_path.front());                       // start
    for (Gene g : individual) path.push_back(decode(g));      // fenotyp
    path.push_back(robot_path.back());                        // cel
    return path;
}

void Population::evaluate(const std::vector<Chromosome> &group,
                          std::vector<double> &values, std::vector<double> &fit)
// funkcja celu -> stopien przystosowania
{
    values.resize(group.size());
    fit.resize(group.size());
    for (size_t i = 0; i < group.size(); i++){
        std::vector<Point> path = full_path(group[i]);
        Goal_function goal(path, map, params.collision_penalty);
        values[i] = goal.value();
        // ruletka wymaga przystosowania >= 0, ktore rosnie dla lepszych osobnikow,
        // a funkcje celu minimalizujemy - stad odwrotnosc
        fit[i] = 1.0 / (1.0 + values[i]);
    }
}

std::vector<Chromosome> Population::selection() {
    // selekcja ruletkowa: osobnik i jest wybierany z prawdopodobienstwem
    // fitness[i] / suma(fitness)
    double total = std::accumulate(fitness.begin(), fitness.end(), 0.0);

    std::vector<Chromosome> parents;
    for (int n = 0; n < params.pop_size; n++){
        double r = random_real(0, total);
        double cumulative = 0;
        size_t chosen = population.size() - 1;        // na wypadek bledow zaokraglen
        for (size_t i = 0; i < population.size(); i++){
            cumulative += fitness[i];
            if (r < cumulative){
                chosen = i;
                break;
            }
        }
        parents.push_back(population[chosen]);
    }
    return parents;
}

void Population::crossover(const Chromosome &parent1, const Chromosome &parent2,
                           Chromosome &child1, Chromosome &child2)
// krzyzowanie dwupunktowe na lancuchu bitow: rodzice wymieniaja srodkowy
// fragment. Punkt ciecia = (numer genu, bit): numery genow losowane osobno w
// kazdym rodzicu (rozne dlugosci), bity wspolne, dzieki czemu potomek ma
// calkowita liczbe genow
{
    const int len = 2 * params.bits;                       // bitow w genie
    const int n1 = parent1.size(), n2 = parent2.size();
    int g1 = random_gen(n1), g2 = random_gen(n1);          // geny ciecia w rodzicu 1
    int h1 = random_gen(n2), h2 = random_gen(n2);          // geny ciecia w rodzicu 2
    if (g1 > g2) std::swap(g1, g2);
    if (h1 > h2) std::swap(h1, h2);

    // bit wewnatrz genu; za ostatnim genem mozna ciac tylko na granicy
    int b1 = (g1 < n1 && h1 < n2) ? random_gen(len - 1) : 0;
    int b2 = (g2 < n1 && h2 < n2) ? random_gen(len - 1) : 0;
    if ((g1 == g2 || h1 == h2) && b1 > b2) b1 = b2;        // poczatek nie za koncem

    auto to_bits = [len](const Chromosome &c){
        std::vector<bool> bits;
        for (Gene g : c)
            for (int k = len - 1; k >= 0; k--) bits.push_back((g >> k) & 1);
        return bits;
    };
    auto to_genes = [len, this](const std::vector<bool> &bits){
        Chromosome c(bits.size() / len, 0);
        for (size_t i = 0; i < c.size() * len; i++)
            c[i / len] = (c[i / len] << 1) | (bits[i] ? 1 : 0);
        if ((int)c.size() > max_path) c.resize(max_path);  // limit dlugosci
        return c;
    };
    // a[0, p) + b[r, t) + a[q, koniec)
    auto splice = [](const std::vector<bool> &a, int p, int q,
                     const std::vector<bool> &b, int r, int t){
        std::vector<bool> out(a.begin(), a.begin() + p);
        out.insert(out.end(), b.begin() + r, b.begin() + t);
        out.insert(out.end(), a.begin() + q, a.end());
        return out;
    };

    const std::vector<bool> x = to_bits(parent1), y = to_bits(parent2);
    const int p1 = g1 * len + b1, q1 = g2 * len + b2;
    const int p2 = h1 * len + b1, q2 = h2 * len + b2;
    child1 = to_genes(splice(x, p1, q1, y, p2, q2));
    child2 = to_genes(splice(y, p2, q2, x, p1, q1));
}

void Population::mutation(Chromosome &individual)
// mutacja genotypowa: kazdy bit z prawdopodobienstwem params.mutation_prob
// jest negowany; dodatkowo rzadko dodajemy lub usuwamy gen (punkt),
// zeby zmieniala sie tez dlugosc chromosomu
{
    for (Gene &g : individual){
        for (int k = 0; k < 2 * params.bits; k++){
            if (random_real(0, 1) < params.mutation_prob) g ^= Gene(1) << k;
        }
    }

    if ((int)individual.size() < max_path && random_real(0, 1) < params.insert_prob){
        // nowy punkt w poblizu srodka losowego odcinka sciezki
        std::normal_distribution<> noise(0.0, params.insert_sigma);
        std::vector<Point> path = full_path(individual);
        int k = random_gen(path.size() - 2);                  // odcinek path[k] -> path[k+1]
        Point pt((path[k].xp + path[k + 1].xp) / 2 + noise(gen),
                 (path[k].yp + path[k + 1].yp) / 2 + noise(gen));
        individual.insert(individual.begin() + k, encode(pt));
    }

    if (!individual.empty() && random_real(0, 1) < params.delete_prob){
        individual.erase(individual.begin() + random_gen(individual.size() - 1));
    }
}

std::vector<Chromosome> Population::genetic_operations(const std::vector<Chromosome> &parents)
// pula rodzicielska -> potomkowie (krzyzowanie kolejnych par, potem mutacja)
{
    std::vector<Chromosome> offspring;
    for (size_t i = 0; i + 1 < parents.size(); i += 2){
        Chromosome child1 = parents[i];
        Chromosome child2 = parents[i + 1];
        if (random_real(0, 1) < params.crossover_prob)
            crossover(parents[i], parents[i + 1], child1, child2);
        offspring.push_back(child1);
        offspring.push_back(child2);
    }
    if (parents.size() % 2 == 1) offspring.push_back(parents.back());

    for (auto &child : offspring) mutation(child);
    return offspring;
}

void Population::replacement(std::vector<Chromosome> &offspring)
// podstawienie: potomkowie zastepuja populacje, ale params.elite najlepszych
// osobnikow starej populacji zastepuje najgorszych potomkow (elitaryzm)
{
    std::vector<double> off_values, off_fitness;
    evaluate(offspring, off_values, off_fitness);

    std::vector<size_t> best_old(population.size());
    std::iota(best_old.begin(), best_old.end(), 0);
    std::sort(best_old.begin(), best_old.end(),
              [&](size_t a, size_t b){ return goal_values[a] < goal_values[b]; });

    std::vector<size_t> worst_new(offspring.size());
    std::iota(worst_new.begin(), worst_new.end(), 0);
    std::sort(worst_new.begin(), worst_new.end(),
              [&](size_t a, size_t b){ return off_values[a] > off_values[b]; });

    for (int e = 0; e < params.elite && e < (int)offspring.size(); e++){
        size_t dst = worst_new[e];
        offspring[dst] = population[best_old[e]];
        off_values[dst] = goal_values[best_old[e]];
        off_fitness[dst] = fitness[best_old[e]];
    }

    population.swap(offspring);
    goal_values.swap(off_values);
    fitness.swap(off_fitness);
}

void Population::next_generation(){
    std::vector<Chromosome> parents = selection();
    std::vector<Chromosome> offspring = genetic_operations(parents);
    replacement(offspring);
}

std::vector<Point> Population::best_path() const {
    size_t b = std::min_element(goal_values.begin(), goal_values.end()) - goal_values.begin();
    return full_path(population[b]);
}

double Population::best_value() const {
    return *std::min_element(goal_values.begin(), goal_values.end());
}

double Population::mean_value() const {
    return std::accumulate(goal_values.begin(), goal_values.end(), 0.0) / goal_values.size();
}

double Population::best_collision() const {
    std::vector<Point> path = best_path();
    Goal_function goal(path, map, params.collision_penalty);
    return goal.collision();
}

std::vector<std::vector<Point>> Population::get_population() const {
    std::vector<std::vector<Point>> decoded;
    for (const Chromosome &c : population) decoded.push_back(decode_all(c));
    return decoded;
}
const std::vector<double> &Population::get_goal_values() const { return goal_values; }
const std::vector<double> &Population::get_fitness() const { return fitness; }
const Parameters &Population::get_parameters() const { return params; }
