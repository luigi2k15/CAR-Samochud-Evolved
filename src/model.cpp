
#include "model.h"


Car get_pigeon() {
    Car pigeon("Pigeon");
    pigeon.mass = 501.0;
    pigeon.wheel_radius = 0.243;

    pigeon.engine_torque_polynomial = {0.457658639136231, 0.681485772388058, -0.003971773481182, 0.000012303728923, -0.000000019505687, 0.000000000014719, -0.000000000000004};
    pigeon.engine_max_speed = rpm2w(6100);
    pigeon.engine_min_speed = rpm2w(780);
    pigeon.engine_friction = 6.0;
    pigeon.engine_dynamic_friction = 0.012;
    pigeon.engine_brake_torque = 13.0;
    pigeon.engine_efficiency_polynomial = {0.177518357635187, 0.243475450377348, 0.718770943004582, -0.766693072614237};

    pigeon.fuel_energy_density = 34.2 * 1e6;
    pigeon.transmission_gear_ratios = {3.876, 1.79, 1.0};
    pigeon.transmission_number_of_gears = 3;
    pigeon.diff_gear_ratio = 4.78;
    pigeon.drag_acceleration_polynomial = {0.124267, -0.025306};

    return pigeon;
}

Car get_240bx() {
    Car bx("240bx");
    bx.mass = 1311.0;
    bx.wheel_radius = 0.305;

    bx.engine_torque_polynomial = {-1.411048342994619, 2.239162891630672, -0.011548685222559, 0.000037308984544, -0.000000065780156, 0.000000000055712, -0.000000000000018};
    bx.engine_max_speed = rpm2w(6500);
    bx.engine_min_speed = rpm2w(650);
    bx.engine_friction = 10.0;
    bx.engine_dynamic_friction = 0.0235;
    bx.engine_brake_torque = 55.0;
    bx.engine_efficiency_polynomial = {0.182119895566494, 1.212749732711108, -1.307526802817421, 0.257743013942924};

    bx.fuel_energy_density = 34.2 * 1e6;
    bx.transmission_gear_ratios = {3.32, 1.90, 1.31, 1.00, 0.84};
    bx.transmission_number_of_gears = 5;
    bx.diff_gear_ratio = 3.92;
    bx.drag_acceleration_polynomial = {-0.134490635515915, -0.004784097891047, -0.000173461218001};

    return bx;
}

float interpolate(const std::vector<float>& polynomial, const float x) {
    float result = 0;
    float xn = 1;
    for (const float& a : polynomial) {
        result += a * xn;
        xn *= x;
    }
    return result;
}

void Solution::corrective_measures(const SimulationInput& sim_inp) {
    int mx = sim_inp.throttle_subdivision;
    for (int& val : data) {
        if (val < 0) val = 0;
        else if (val > mx) val = mx;
    }
}

void Solution::smoothen(void) {
    size_t s = data.size();
    for (size_t i = 1; i < s-1; ++i) {
        data[i] = (data[i-1] + data[i] + data[i+1]) / 3;
    }
}

Solution Solution::expand_to_size(size_t n) const {
    size_t l = data.size();
    Solution expanded(n, 0);
    for (size_t i = 0; i < n; ++i) {
        size_t k = (i * l) / n;
        expanded[i] = data[k];
    }
    return expanded;
}

Solution Solution::generate_starting_solution(const SimulationInput& sim_inp, unsigned short method = 0) {
    size_t n = sim_inp.a_terr.size();
    Solution solution(n, 0);

    if (method == 1) {
        float SQE_speed = 0.0;
        float fuel_used = 0.0;
        float last_V = sim_inp.V0;
        float V = sim_inp.V0;
        int current_gear = sim_inp.starting_gear;
        std::uniform_real_distribution dist(0.5f, 1.5f);
        float random_Kp = dist(rng);
        for (size_t k = 0; k < n; ++k) {
            int throttle_step = static_cast<int>((sim_inp.set_speed - V) * random_Kp * sim_inp.throttle_subdivision);
            if (throttle_step > sim_inp.throttle_subdivision) {
                throttle_step = sim_inp.throttle_subdivision;
            } else if (throttle_step < 0) {
                throttle_step = 0;
            }
            solution[k] = throttle_step;
            float current_gear_ratio = sim_inp.car.transmission_gear_ratios[current_gear];
            float current_throttle = static_cast<float>(solution[k]) / sim_inp.throttle_subdivision;
            float w = sim_inp.B * last_V * current_gear_ratio;
            float generated_torque = interpolate(sim_inp.car.engine_torque_polynomial, w);
            float brake_term = (solution[k] == 0) ? sim_inp.car.engine_brake_torque : 0.0f;
            float a = sim_inp.A * current_gear_ratio * (
            (generated_torque * current_throttle) - sim_inp.car.engine_friction - (sim_inp.car.engine_dynamic_friction * w) - brake_term ) + sim_inp.a_terr[k] + interpolate(sim_inp.car.drag_acceleration_polynomial, last_V); 
            V = (last_V * last_V) + (2.0 * a * sim_inp.distance_interval);
            if (V < 0.0) V = 0.0;
            V = std::sqrt(V);
            float t = (V - last_V) / a;
            SQE_speed += std::pow(V - sim_inp.set_speed, 2) / 1000.0;
            fuel_used += generated_torque * current_throttle * w * t / (interpolate(sim_inp.car.engine_efficiency_polynomial, current_throttle) * sim_inp.car.fuel_energy_density);
            last_V = V;
            if (w > sim_inp.gear_change_high && current_gear != sim_inp.car.transmission_number_of_gears - 1) {
                current_gear += 1;
            } else if (w < sim_inp.gear_change_low && current_gear != 0) {
                current_gear -= 1;
            }
        }
    } else {
        std::uniform_int_distribution dist(0, 15);
        for (size_t k = 0; k < n; ++k) {
            solution[k] = dist(rng);
        }
    }
    return solution;
}


EvalResult sim_raw(const SimulationInput& sim_inp, const Solution& solution) {
    size_t n = sim_inp.a_terr.size();
    size_t sol_len = solution.size();

    bool is_valid = true;
    float SQE_speed = 0.0;
    float fuel_used = 0.0;
    float last_V = sim_inp.V0;
    int current_gear = sim_inp.starting_gear;
    const float inv_sub = 1.0 / sim_inp.throttle_subdivision;

    for (size_t k = 0; k < n; ++k) {
        int throttle_int = (sol_len == n) ? solution[k] : solution[(k * sol_len) / n];

        float current_gear_ratio = sim_inp.car.transmission_gear_ratios[current_gear];
        float current_throttle = throttle_int * inv_sub;
        float w = sim_inp.B * last_V * current_gear_ratio;
        float generated_torque = interpolate(sim_inp.car.engine_torque_polynomial, w);
        float brake_term = (throttle_int == 0) ? sim_inp.car.engine_brake_torque : 0.0;

        float a = sim_inp.A * current_gear_ratio * (
            (generated_torque * current_throttle) - sim_inp.car.engine_friction -
            (sim_inp.car.engine_dynamic_friction * w) - brake_term
        ) + sim_inp.a_terr[k] + interpolate(sim_inp.car.drag_acceleration_polynomial, last_V);

        float V = (last_V * last_V) + (2.0 * a * sim_inp.distance_interval);
        if (V < 0.0) {
            V = 0.000001f;
            is_valid = false;
        }
        V = std::sqrt(V);

        float t = (V - last_V) / a;
        float diff_v = V - sim_inp.set_speed;
        SQE_speed += (diff_v * diff_v) * 0.001;
        fuel_used += generated_torque * current_throttle * w * t /
                     (interpolate(sim_inp.car.engine_efficiency_polynomial, current_throttle) * sim_inp.car.fuel_energy_density);
        last_V = V;

        if (w > sim_inp.gear_change_high && current_gear != sim_inp.car.transmission_number_of_gears - 1) {
            current_gear += 1;
        } else if (w < sim_inp.gear_change_low && current_gear != 0) {
            current_gear -= 1;
        }

        if (w > sim_inp.car.engine_max_speed || w < sim_inp.car.engine_min_speed) {
            is_valid = false;
        }
    }

    return {SQE_speed, fuel_used, is_valid};
}

FullSimOutput sim_out(const SimulationInput& sim_inp, const Solution& solution) {
    size_t n = sim_inp.a_terr.size();
    size_t sol_len = solution.size();

    FullSimOutput sim_output;
    sim_output.throttle.reserve(n);
    sim_output.gear.reserve(n);
    sim_output.acceleration.reserve(n);
    sim_output.velocity.reserve(n);
    sim_output.delta_time.reserve(n);
    sim_output.engine_speed.reserve(n);
    sim_output.fuel_usage.reserve(n);

    bool is_valid = true;
    float SQE_speed = 0.0;
    float fuel_used = 0.0;
    float last_V = sim_inp.V0;
    int current_gear = sim_inp.starting_gear;
    const float inv_sub = 1.0 / sim_inp.throttle_subdivision;

    for (size_t k = 0; k < n; ++k) {
        int throttle_int = (sol_len == n) ? solution[k] : solution[(k * sol_len) / n];

        float current_gear_ratio = sim_inp.car.transmission_gear_ratios[current_gear];
        float current_throttle = throttle_int * inv_sub;
        float w = sim_inp.B * last_V * current_gear_ratio;
        float generated_torque = interpolate(sim_inp.car.engine_torque_polynomial, w);
        float brake_term = (throttle_int == 0) ? sim_inp.car.engine_brake_torque : 0.0;

        float a = sim_inp.A * current_gear_ratio * (
            (generated_torque * current_throttle) - sim_inp.car.engine_friction -
            (sim_inp.car.engine_dynamic_friction * w) - brake_term
        ) + sim_inp.a_terr[k] + interpolate(sim_inp.car.drag_acceleration_polynomial, last_V);

        float V = (last_V * last_V) + (2.0 * a * sim_inp.distance_interval);
        if (V < 0.0) {
            V = 0.000001f;
            is_valid = false;
        }
        V = std::sqrt(V);

        float t = (V - last_V) / a;
        float diff_v = V - sim_inp.set_speed;
        SQE_speed += (diff_v * diff_v) * 0.001;
        float fuel_currently_used = generated_torque * current_throttle * w * t /
                     (interpolate(sim_inp.car.engine_efficiency_polynomial, current_throttle) * sim_inp.car.fuel_energy_density);
        fuel_used += fuel_currently_used;
        last_V = V;

        if (w > sim_inp.gear_change_high && current_gear != sim_inp.car.transmission_number_of_gears - 1) {
            current_gear += 1;
        } else if (w < sim_inp.gear_change_low && current_gear != 0) {
            current_gear -= 1;
        }

        if (w > sim_inp.car.engine_max_speed || w < sim_inp.car.engine_min_speed) {
            is_valid = false;
        }

        sim_output.throttle.push_back(current_throttle);
        sim_output.gear.push_back(current_gear);
        sim_output.acceleration.push_back(a);
        sim_output.velocity.push_back(V);
        sim_output.delta_time.push_back(t);
        sim_output.engine_speed.push_back(w);
        sim_output.fuel_usage.push_back(fuel_currently_used);
    }
    
    sim_output.SQE_speed = SQE_speed;
    sim_output.fuel_used = fuel_used;
    sim_output.is_valid = is_valid;
    return sim_output;
}
