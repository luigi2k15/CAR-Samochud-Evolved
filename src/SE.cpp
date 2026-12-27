
#include "SE.h"

void mutate_solution(Solution* solution_p, unsigned short mode) {
    switch(mode) {
        case 1:
            {
            int m = THROTTLE_SUBDIVISIONS / 3;
            std::uniform_int_distribution modifier_dist(-m, m);
            m = modifier_dist(rng);
            std::transform(solution_p->data.begin(), solution_p->data.end(), solution_p->data.begin(), [m](int elem){return elem + m;});
            solution_p->corrective_measures();
            }
            break;
        case 2:
            {
            std::reverse(solution_p->data.begin(), solution_p->data.end());
            }
            break;
        default:
            {
            int n = static_cast<int>(solution_p->data.size()-1);
            std::uniform_int_distribution throttle_dist(0, 15);
            std::uniform_int_distribution position_dist(1, n-1);
            std::uniform_int_distribution n_to_change_dist(n/8, n/2);
            for (int n_to_change = n_to_change_dist(rng); n_to_change > 0; --n_to_change) {
                int p = position_dist(rng);
                solution_p->data[p] = (throttle_dist(rng) + solution_p->data[p+1] + solution_p->data[p-1]) / 3;
            }
            }
            break;
    }
}

Solution solution_crossing(Solution* solution_1_p, Solution* solution_2_p, unsigned short mode) {
    int n = static_cast<int>(solution_1_p->data.size()-1);
    Solution result(n, 0);
    std::uniform_int_distribution width_dist(1, n/2);
    int section_width = width_dist(rng);
    int section_completed = 0;
    for (int i = 0; i < n; ++i) {
        result.data[i] = (section_completed > section_width)? solution_1_p->data[i] : solution_2_p->data[i];
        if (section_completed > section_width*2) {section_completed = 0;}
        ++section_completed;
    }
    return result;
}

float distance_between(Solution* solution_1_p, Solution* solution_2_p) {
    return std::inner_product(
        solution_1_p->data.begin(), solution_1_p->data.end(),
        solution_2_p->data.begin(),
        0.0f, // Initial sum
        std::plus<>(), // Accumulate operation (sum)
        [](float a, float b) { // Element-wise operation (squared error)
            float diff = a - b;
            return diff * diff;
        }
    );
}