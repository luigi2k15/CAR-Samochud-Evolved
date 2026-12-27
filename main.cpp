
#include <iostream>
#include <chrono>
#include "include/rng.h"
#include "include/model.h"

int main() {
    rng.seed(12);
    // Car p = get_pigeon();
    Car p = get_240bx();
    Terrain t(std::vector(200, 5.0f), 2.0);
    SimulationInput inp(p, t, 30.0, 5.0, 15);
    auto start = std::chrono::high_resolution_clock::now();
    Solution res = Solution::generate_starting_solution(inp, 1);
    auto end = std::chrono::high_resolution_clock::now();
    float dt_gen = std::chrono::duration<float, std::milli>(end - start).count();
    std::cout << "Starting solution timer: " << dt_gen << " ms\n";
    volatile float sink = 0.0;
    auto start2 = std::chrono::steady_clock::now();
    for (int i = 0; i < 10000; ++i) {
        EvalResult r = sim_raw(inp, res);
        sink += r.SQE_speed;
    }
    auto end2 = std::chrono::steady_clock::now();
    float total_ms = std::chrono::duration<float, std::milli>(end2 - start2).count();
    std::cout << "10,000 runs total: " << total_ms << " ms (" << (total_ms / 10000.0) * 1000.0 << " us per run)\n";

    sink = 0.0;
    start2 = std::chrono::steady_clock::now();
    for (int i = 0; i < 10000; ++i) {
        auto r = sim_out(inp, res);
        sink += r.SQE_speed;
    }
    end2 = std::chrono::steady_clock::now();
    total_ms = std::chrono::duration<float, std::milli>(end2 - start2).count();
    std::cout << "10,000 runs total: " << total_ms << " ms (" << (total_ms / 10000.0) * 1000.0 << " us per run)\n";

    std::cout << "\n\n" << std::endl;
    
    Terrain t2(std::vector(10, 5.0f), 2.0);
    SimulationInput inp2(p, t2, 30.0, 5.0, 15);

    Solution ds = Solution::generate_starting_solution(inp2, 2);
    for (const int& f : ds.data) {std::cout << f << ", ";}; std::cout << '\n';
    ds.smoothen();
    for (const int& f : ds.data) {std::cout << f << ", ";}; std::cout << '\n';


    return 0;
}