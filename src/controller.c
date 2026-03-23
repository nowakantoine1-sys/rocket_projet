#include "rocket_api.h"

/*
Inputs:
- input: current rocket state, active waypoint path, goal, and obstacle data.

Output:
- output: engine commands written to main_throttle, left_booster, and right_booster.
*/
void controller_step(const ControlInput *input, ControlOutput *output)
{
    (void)input;
    (void)output;
}
