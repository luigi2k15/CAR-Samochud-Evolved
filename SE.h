
#ifndef SE_H
#define SE_H

#include <algorithm>
#include <numeric>
#include "rng.h"
#include "model.h"

/*
mode = 1 : add or subtract a random number [+- 1/3 of max value] from every element
mode = 2 : reverse
else : n/8 to n/2 random elements are changed to a random value and averaged with its neighbours
*/
extern void mutate_solution(Solution* solution_p, unsigned short mode);

/*
mode = Any : divides parent solutions into sections and saves them alternately to the child solution. Section width is random [1; n/2]
*/
extern Solution solution_crossing(Solution* solution_1_p, Solution* solution_2_p, unsigned short mode);

// Returns sum of square differernce between elements
extern float distance_between(Solution* solution_1_p, Solution* solution_2_p);

#endif