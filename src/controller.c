#include "rocket_api.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

static double distance(Vec2 a, Vec2 b) {
    return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

static double angle_to_target(Vec2 from, Vec2 to) {
    return atan2(to.x - from.x, -(to.y - from.y));
}

static double clamp(double value, double min, double max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

static int find_target_waypoint(const ControlInput *input) {
    Vec2 pos = {input->state.x, input->state.y};
    int closest = 0;
    double min_dist = distance(pos, input->waypoints[0]);
    for (int i = 1; i < input->waypoint_count; i++) {
        double dist = distance(pos, input->waypoints[i]);
        if (dist < min_dist) {
            min_dist = dist;
            closest = i;
        }
    }
    if (min_dist < 30.0 && closest < input->waypoint_count - 1) {
        closest++;
    }
    int target = closest;
    if (target < input->waypoint_count - 1) {
        target = closest + 1;
    }
    return target;
}

void controller_step(const ControlInput *input, ControlOutput *output) {
    Vec2 pos = {input->state.x, input->state.y};
    double theta = input->state.theta;
    double omega = input->state.omega;
    double vx = input->state.vx;
    double vy = input->state.vy;
    double speed = sqrt(vx * vx + vy * vy);
    if (input->waypoint_count == 0) {
        output->main_throttle = 0.0;
        output->left_booster = 0.0;
        output->right_booster = 0.0;
        return;
    }
    int target_idx = find_target_waypoint(input);
    Vec2 target = input->waypoints[target_idx];
    double dist_to_goal = distance(pos, input->goal);
    double desired_angle = angle_to_target(pos, target);
    double angle_error = normalize_angle(desired_angle - theta);
    double Kp_angle = 5.5;
    double Kd_angle = 3.5;
    double torque_command = Kp_angle * angle_error - Kd_angle * omega;
    double booster_diff = torque_command / (0.135 * 240.0);
    double left_booster = clamp(0.5 + booster_diff / 2.0, 0.0, 1.0);
    double right_booster = clamp(0.5 - booster_diff / 2.0, 0.0, 1.0);
    double alignment = cos(angle_error);
    if (alignment < 0.0) alignment = 0.0;
    if (fabs(angle_error) > 0.5) {
        alignment = 0.0;
    }
    double desired_speed = 80.0;
    if (dist_to_goal < 300.0) {
        desired_speed = 20.0 + (dist_to_goal / 300.0) * 60.0;
    }
    if (dist_to_goal < 100.0) {
        desired_speed = 10.0 + (dist_to_goal / 100.0) * 10.0;
    }
    if (dist_to_goal < 40.0) {
        desired_speed = 5.0;
    }
    double speed_error = desired_speed - speed;
    double base_throttle = speed_error * 0.012;
    double main_throttle = base_throttle * alignment * alignment;
    if (alignment > 0.95 && dist_to_goal > 250.0 && speed < desired_speed) {
        main_throttle += 0.15;
    }
    if (dist_to_goal < 120.0) {
        main_throttle *= 0.4;
    }
    if (speed > desired_speed * 1.2) {
        main_throttle = 0.0;
    }
    if (fabs(angle_error) > 1.0) {
        main_throttle = 0.0;
    }
    main_throttle = clamp(main_throttle, 0.0, 1.0);
    if (dist_to_goal < 60.0) {
        main_throttle *= 0.15;
        left_booster *= 0.6;
        right_booster *= 0.6;
    }
    if (dist_to_goal < 30.0) {
        main_throttle *= 0.05;
    }
    output->main_throttle = main_throttle;
    output->left_booster = left_booster;
    output->right_booster = right_booster;
}