
#ifndef MODEL_H
#define MODEL_H

#include <vector>
#include "rng.h"


constexpr float PI = 3.14159265358979323846f;

inline float deg2rad(float deg) {
    return deg * PI / 180.0f;
}

inline float rpm2w(float r) {
    return r * 0.104719755f;
}

struct Car {
    std::string name;
    // general parameters
    float mass = 0.0;         // kg
    float wheel_radius = 0.0; // m
    // engine parameters
    std::vector<float> engine_torque_polynomial;
    float engine_max_speed;
    float engine_min_speed;
    float engine_friction = 0.0;         // Nm
    float engine_dynamic_friction = 0.0; // Nm/(rad/s)
    float engine_brake_torque = 0.0;     // Nm
    std::vector<float> engine_efficiency_polynomial; // [[0-1](K), [0-1](efficiency)]
    // fuel energy density [J/l]
    float fuel_energy_density = 0.0;
    // transmission parameters
    std::vector<float> transmission_gear_ratios;
    int transmission_number_of_gears = 0;
    float diff_gear_ratio = 0.0;
    // drag estimation
    std::vector<float> drag_acceleration_polynomial; // f(velocity) -> negative acceleration

    explicit Car(std::string car_name) : name(std::move(car_name)) {}
};

extern Car get_pigeon();
extern Car get_240bx();

struct Terrain {
    std::vector<float> angle;
    float s;

    Terrain(std::vector<float> terrain_angles, float distance_interval)
        : angle(std::move(terrain_angles)), s(distance_interval) {}
};

extern float interpolate(const std::vector<float>& polynomial, const float x);

struct SimulationInput {
    int throttle_subdivision;
    Car car;
    float A;
    float B;
    std::vector<float> a_terr;
    float distance_interval;
    float set_speed;
    float V0;
    int starting_gear;
    float gear_change_low;
    float gear_change_high;

    SimulationInput(const Car& _car, const Terrain& terrain, float set_spd, float v0, int throttle_sub)
        : throttle_subdivision(throttle_sub),
          car(_car),
          distance_interval(terrain.s),
          set_speed(set_spd),
          V0(v0),
          starting_gear(-1)
    {
        A = car.diff_gear_ratio / (car.mass * car.wheel_radius);
        B = car.diff_gear_ratio / car.wheel_radius;

        // Terrain acceleration
        a_terr.reserve(terrain.angle.size());
        for (float d : terrain.angle) {
            a_terr.push_back(-9.81 * std::sin(deg2rad(d)));
        }

        // Starting gear selection
        float span = car.engine_max_speed - car.engine_min_speed;
        gear_change_low = car.engine_min_speed + span * 0.1;
        gear_change_high = car.engine_max_speed - span * 0.1;

        float w = gear_change_high + 1.0;
        while (w > gear_change_high) {
            starting_gear += 1;
            w = B * V0 * car.transmission_gear_ratios[starting_gear];
        }
    }
};

struct Solution {
    std::vector<int> data;

    Solution() = default;
    explicit Solution(size_t n, int val = 0) : data(n, val) {}

    size_t size() const { return data.size(); }
    int& operator[](size_t idx) { return data[idx]; }
    const int& operator[](size_t idx) const { return data[idx]; }

    void corrective_measures(const SimulationInput& sim_inp);
    void smoothen(void);
    Solution expand_to_size(size_t n) const;
    static Solution generate_starting_solution(const SimulationInput& sim_inp, unsigned short method);
};

struct EvalResult {
    float SQE_speed;
    float fuel_used;
    bool is_valid;
};

struct FullSimOutput {
    float SQE_speed;
    float fuel_used;
    bool is_valid;
    std::vector<int> throttle;
    std::vector<int> gear;
    std::vector<float> acceleration;
    std::vector<float> velocity;
    std::vector<float> delta_time;
    std::vector<float> engine_speed;
    std::vector<float> fuel_usage;
};

EvalResult sim_raw(const SimulationInput& sim_inp, const Solution& solution);
FullSimOutput sim_out(const SimulationInput& sim_inp, const Solution& solution);

#endif // MODEL_H