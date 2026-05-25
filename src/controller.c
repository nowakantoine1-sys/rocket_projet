#include "rocket_api.h"
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define KP_HEADING 1.6
#define KD_HEADING 0.45
#define V_CRUISE 160.0
#define K_APPROACH 1.3
#define KV 1.8
#define A_MAX 216.0
#define ALIGN_POW 2.0
#define GOAL_CAPTURE 40.0
#define AVOID_RANGE 45.0
#define AVOID_GAIN 1.4
static double clamp01(double v) {
    if (v < 0.0) return 0.0;
    if (v > 1.0) return 1.0;
    return v;
}
static double wrap_pi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a <= -M_PI) a += 2.0 * M_PI;
    return a;
}
void controller_step(const ControlInput *input, ControlOutput *output) {
    double x = input->state.x, y = input->state.y;
    double vx = input->state.vx, vy = input->state.vy;
    double th = input->state.theta;
    double om = input->state.omega;
    double tx, ty;
    if (input->waypoint_count > 0) {
        tx = input->target_waypoint.x;
        ty = input->target_waypoint.y;
    } else {
        tx = input->goal.x;
        ty = input->goal.y;
    }
    double dx = tx - x, dy = ty - y;
    double dist_t = sqrt(dx * dx + dy * dy);
    double gdx = input->goal.x - x, gdy = input->goal.y - y;
    double dist_g = sqrt(gdx * gdx + gdy * gdy);
    if (dist_g < GOAL_CAPTURE) {
        double t = -KD_HEADING * om;
        output->main_throttle = 0.0;
        output->left_booster = clamp01(t > 0.0 ? t : 0.0);
        output->right_booster = clamp01(t < 0.0 ? -t : 0.0);
        return;
    }
    double v_mag = V_CRUISE;
    double v_app = K_APPROACH * dist_g;
    if (v_app < v_mag) v_mag = v_app;
    double ux = 0.0, uy = 0.0;
    if (dist_t > 1e-6) { ux = dx / dist_t; uy = dy / dist_t; }
    double vcx = v_mag * ux, vcy = v_mag * uy;
    for (int k = 0; k < input->obstacle_count; ++k) {
        double rx = x - input->obstacles[k].center.x;
        double ry = y - input->obstacles[k].center.y;
        double d = sqrt(rx * rx + ry * ry);
        double surf = d - input->obstacles[k].radius - 18.0;
        if (surf < AVOID_RANGE && d > 1e-3) {
            double w = (AVOID_RANGE - surf) / AVOID_RANGE;
            if (w > 1.0) w = 1.0;
            double push = AVOID_GAIN * w * w * V_CRUISE;
            vcx += push * (rx / d);
            vcy += push * (ry / d);
        }
    }
    double ax = KV * (vcx - vx);
    double ay = KV * (vcy - vy);
    double amag = sqrt(ax * ax + ay * ay);
    double theta_des = (amag > 1e-6) ? atan2(ax, -ay) : th;
    double e = wrap_pi(theta_des - th);
    double turn = KP_HEADING * e - KD_HEADING * om;
    if (turn > 1.0) turn = 1.0;
    if (turn < -1.0) turn = -1.0;
    double left = (turn > 0.0) ? turn : 0.0;
    double right = (turn < 0.0) ? -turn : 0.0;
    double ca = cos(e);
    double align = (ca > 0.0) ? pow(ca, ALIGN_POW) : 0.0;
    double a_fwd = ax * sin(th) - ay * cos(th);
    double main = clamp01(a_fwd / A_MAX) * align;
    if (!isfinite(main)) main = 0.0;
    if (!isfinite(left)) left = 0.0;
    if (!isfinite(right)) right = 0.0;
    output->main_throttle = clamp01(main);
    output->left_booster = clamp01(left);
    output->right_booster = clamp01(right);
}