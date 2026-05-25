#include "rocket_api.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#define CELL 16.0
#define GRID_MAXCOLS 160
#define GRID_MAXROWS 120
#define GRID_MAXCELLS (GRID_MAXCOLS * GRID_MAXROWS)
#define CLEARANCE 10.0
#define MOVING_PAD 16.0
#define LOS_MARGIN 5.0
#define BIG 1.0e18
#define SIM_DT (1.0 / 60.0)
#define PRED_HORIZON 0.65
#define PRED_STEPS 5
#define VEL_EMA 0.4
static unsigned char g_blocked[GRID_MAXCELLS];
static double g_score[GRID_MAXCELLS];
static int g_from[GRID_MAXCELLS];
static unsigned char g_closed[GRID_MAXCELLS];
static unsigned char g_seen[GRID_MAXCELLS];
static int g_node_idx[GRID_MAXCELLS];
static int g_reached[GRID_MAXCELLS];
static int g_reached_n;
static double g_prev_x[MAX_OBSTACLES];
static double g_prev_y[MAX_OBSTACLES];
static double g_est_vx[MAX_OBSTACLES];
static double g_est_vy[MAX_OBSTACLES];
static int g_have_prev = 0;
static int g_prev_count = 0;
static double g_heap_f[GRID_MAXCELLS];
static int g_heap_c[GRID_MAXCELLS];
static int g_heap_n;
static int g_cols, g_rows, g_cells;
static inline int in_grid(int cx, int cy) {
    return cx >= 0 && cy >= 0 && cx < g_cols && cy < g_rows;
}
static inline int cidx(int cx, int cy) { return cy * g_cols + cx; }
static inline double cell_cx(int cx) { return (cx + 0.5) * CELL; }
static inline double cell_cy(int cy) { return (cy + 0.5) * CELL; }
static void heap_push(double f, int c) {
    int i = g_heap_n++;
    g_heap_f[i] = f; g_heap_c[i] = c;
    while (i > 0) {
        int p = (i - 1) / 2;
        if (g_heap_f[p] <= g_heap_f[i]) break;
        double tf = g_heap_f[p]; g_heap_f[p] = g_heap_f[i]; g_heap_f[i] = tf;
        int tc = g_heap_c[p]; g_heap_c[p] = g_heap_c[i]; g_heap_c[i] = tc;
        i = p;
    }
}
static int heap_pop(double *f_out) {
    if (g_heap_n == 0) return -1;
    int best_c = g_heap_c[0];
    *f_out = g_heap_f[0];
    g_heap_n--;
    g_heap_f[0] = g_heap_f[g_heap_n];
    g_heap_c[0] = g_heap_c[g_heap_n];
    int i = 0;
    for (;;) {
        int l = 2 * i + 1, r = 2 * i + 2, m = i;
        if (l < g_heap_n && g_heap_f[l] < g_heap_f[m]) m = l;
        if (r < g_heap_n && g_heap_f[r] < g_heap_f[m]) m = r;
        if (m == i) break;
        double tf = g_heap_f[m]; g_heap_f[m] = g_heap_f[i]; g_heap_f[i] = tf;
        int tc = g_heap_c[m]; g_heap_c[m] = g_heap_c[i]; g_heap_c[i] = tc;
        i = m;
    }
    return best_c;
}
static double heuristic(int cx, int cy, int gx, int gy) {
    double dx = fabs((double)(cx - gx));
    double dy = fabs((double)(cy - gy));
    double mn = dx < dy ? dx : dy;
    return (dx + dy + (1.41421356237 - 2.0) * mn) * CELL;
}
static void update_obstacle_velocities(const PlanningProblem *p) {
    for (int k = 0; k < p->obstacle_count && k < MAX_OBSTACLES; ++k) {
        double cx = p->obstacles[k].center.x;
        double cy = p->obstacles[k].center.y;
        double vx, vy;
        if (g_have_prev && k < g_prev_count && p->obstacles[k].is_moving) {
            vx = (cx - g_prev_x[k]) / SIM_DT;
            vy = (cy - g_prev_y[k]) / SIM_DT;
            g_est_vx[k] = (1.0 - VEL_EMA) * g_est_vx[k] + VEL_EMA * vx;
            g_est_vy[k] = (1.0 - VEL_EMA) * g_est_vy[k] + VEL_EMA * vy;
        } else {
            g_est_vx[k] = p->obstacles[k].is_moving ? p->obstacles[k].velocity.x : 0.0;
            g_est_vy[k] = p->obstacles[k].is_moving ? p->obstacles[k].velocity.y : 0.0;
        }
        if (!isfinite(g_est_vx[k])) g_est_vx[k] = 0.0;
        if (!isfinite(g_est_vy[k])) g_est_vy[k] = 0.0;
        g_prev_x[k] = cx;
        g_prev_y[k] = cy;
    }
    g_prev_count = p->obstacle_count;
    g_have_prev = 1;
}
static void stamp_disc(double ox, double oy, double R) {
    double R2 = R * R;
    int cx0 = (int)floor((ox - R) / CELL);
    int cx1 = (int)floor((ox + R) / CELL);
    int cy0 = (int)floor((oy - R) / CELL);
    int cy1 = (int)floor((oy + R) / CELL);
    for (int cy = cy0; cy <= cy1; ++cy) {
        if (cy < 0 || cy >= g_rows) continue;
        for (int cx = cx0; cx <= cx1; ++cx) {
            if (cx < 0 || cx >= g_cols) continue;
            double dx = cell_cx(cx) - ox;
            double dy = cell_cy(cy) - oy;
            if (dx * dx + dy * dy <= R2) g_blocked[cidx(cx, cy)] = 1;
        }
    }
}
static void build_occupancy(const PlanningProblem *p) {
    memset(g_blocked, 0, (size_t)g_cells);
    double rr = p->rocket_radius;
    for (int k = 0; k < p->obstacle_count; ++k) {
        double ox = p->obstacles[k].center.x;
        double oy = p->obstacles[k].center.y;
        double base = p->obstacles[k].radius + rr + CLEARANCE;
        if (!p->obstacles[k].is_moving) {
            stamp_disc(ox, oy, base);
            continue;
        }
        stamp_disc(ox, oy, base + MOVING_PAD);
        double vx = g_est_vx[k], vy = g_est_vy[k];
        for (int s = 1; s <= PRED_STEPS; ++s) {
            double t = PRED_HORIZON * (double)s / (double)PRED_STEPS;
            double px = ox + vx * t;
            double py = oy + vy * t;
            stamp_disc(px, py, base + MOVING_PAD);
        }
    }
}
static int nearest_free(int cx, int cy) {
    if (cx < 0) cx = 0;
    if (cx >= g_cols) cx = g_cols - 1;
    if (cy < 0) cy = 0;
    if (cy >= g_rows) cy = g_rows - 1;
    if (in_grid(cx, cy) && !g_blocked[cidx(cx, cy)]) return cidx(cx, cy);
    int maxr = g_cols > g_rows ? g_cols : g_rows;
    for (int r = 1; r <= maxr; ++r) {
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                if (abs(dx) != r && abs(dy) != r) continue;
                int nx = cx + dx, ny = cy + dy;
                if (in_grid(nx, ny) && !g_blocked[cidx(nx, ny)]) return cidx(nx, ny);
            }
        }
    }
    return cidx(cx, cy);
}
static int los_clear(const PlanningProblem *p, double x0, double y0, double x1, double y1) {
    double rr = p->rocket_radius;
    if (x0 < rr || x0 > p->width - rr || y0 < rr || y0 > p->height - rr) return 0;
    if (x1 < rr || x1 > p->width - rr || y1 < rr || y1 > p->height - rr) return 0;
    double sx = x1 - x0, sy = y1 - y0;
    double seg2 = sx * sx + sy * sy;
    for (int k = 0; k < p->obstacle_count; ++k) {
        double cx = p->obstacles[k].center.x;
        double cy = p->obstacles[k].center.y;
        if (!p->obstacles[k].is_moving) {
            double R = p->obstacles[k].radius + rr + LOS_MARGIN;
            double t = 0.0;
            if (seg2 > 1e-9) {
                t = ((cx - x0) * sx + (cy - y0) * sy) / seg2;
                if (t < 0.0) t = 0.0;
                if (t > 1.0) t = 1.0;
            }
            double px = x0 + t * sx, py = y0 + t * sy;
            double dx = px - cx, dy = py - cy;
            if (dx * dx + dy * dy < R * R) return 0;
            continue;
        }
        double R = p->obstacles[k].radius + rr + LOS_MARGIN + MOVING_PAD;
        double vx = g_est_vx[k], vy = g_est_vy[k];
        for (int s = 0; s <= PRED_STEPS; ++s) {
            double tt = PRED_HORIZON * (double)s / (double)PRED_STEPS;
            double ocx = cx + vx * tt, ocy = cy + vy * tt;
            double t = 0.0;
            if (seg2 > 1e-9) {
                t = ((ocx - x0) * sx + (ocy - y0) * sy) / seg2;
                if (t < 0.0) t = 0.0;
                if (t > 1.0) t = 1.0;
            }
            double px = x0 + t * sx, py = y0 + t * sy;
            double dx = px - ocx, dy = py - ocy;
            if (dx * dx + dy * dy < R * R) return 0;
        }
    }
    return 1;
}
void generate_trajectory(const PlanningProblem *problem, Trajectory *trajectory) {
    g_cols = (int)(problem->width / CELL); if (g_cols > GRID_MAXCOLS) g_cols = GRID_MAXCOLS;
    g_rows = (int)(problem->height / CELL); if (g_rows > GRID_MAXROWS) g_rows = GRID_MAXROWS;
    if (g_cols < 1) g_cols = 1;
    if (g_rows < 1) g_rows = 1;
    g_cells = g_cols * g_rows;
    update_obstacle_velocities(problem);
    build_occupancy(problem);
    for (int i = 0; i < g_cells; ++i) {
        g_score[i] = BIG;
        g_from[i] = -1;
        g_closed[i] = 0;
        g_seen[i] = 0;
        g_node_idx[i] = -1;
    }
    g_reached_n = 0;
    g_heap_n = 0;
    double sx = problem->state.x, sy = problem->state.y;
    double gx = problem->goal.x, gy = problem->goal.y;
    int s_cell = nearest_free((int)floor(sx / CELL), (int)floor(sy / CELL));
    int g_cell = nearest_free((int)floor(gx / CELL), (int)floor(gy / CELL));
    int gcx = g_cell % g_cols, gcy = g_cell / g_cols;
    g_score[s_cell] = 0.0;
    g_seen[s_cell] = 1;
    g_reached[g_reached_n++] = s_cell;
    heap_push(heuristic(s_cell % g_cols, s_cell / g_cols, gcx, gcy), s_cell);
    static const int DX[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int DY[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    int found = 0;
    double fpop;
    while (g_heap_n > 0) {
        int c = heap_pop(&fpop);
        if (c < 0) break;
        if (g_closed[c]) continue;
        g_closed[c] = 1;
        if (c == g_cell) { found = 1; break; }
        int cx = c % g_cols, cy = c / g_cols;
        for (int d = 0; d < 8; ++d) {
            int nx = cx + DX[d], ny = cy + DY[d];
            if (!in_grid(nx, ny)) continue;
            int nc = cidx(nx, ny);
            if (g_blocked[nc]) continue;
            if (DX[d] && DY[d]) {
                if (g_blocked[cidx(cx + DX[d], cy)] || g_blocked[cidx(cx, cy + DY[d])]) continue;
            }
            double step = (DX[d] && DY[d]) ? CELL * 1.41421356237 : CELL;
            double tentative = g_score[c] + step;
            if (tentative < g_score[nc]) {
                g_score[nc] = tentative;
                g_from[nc] = c;
                if (!g_seen[nc]) {
                    g_seen[nc] = 1;
                    if (g_reached_n < g_cells) g_reached[g_reached_n++] = nc;
                }
                heap_push(tentative + heuristic(nx, ny, gcx, gcy), nc);
            }
        }
    }
    static double px[GRID_MAXCELLS];
    static double py[GRID_MAXCELLS];
    int n = 0;
    if (found) {
        int chain[GRID_MAXCELLS];
        int m = 0, c = g_cell;
        while (c != -1 && m < GRID_MAXCELLS) { chain[m++] = c; c = g_from[c]; }
        for (int i = m - 1; i >= 0; --i) {
            int cc = chain[i];
            px[n] = cell_cx(cc % g_cols);
            py[n] = cell_cy(cc / g_cols);
            n++;
        }
    }
    if (n == 0) {
        px[0] = sx; py[0] = sy;
        px[1] = gx; py[1] = gy;
        n = 2;
    } else {
        px[0] = sx; py[0] = sy;
        px[n - 1] = gx; py[n - 1] = gy;
    }
    int wc = 0;
    trajectory->waypoints[wc].x = px[0];
    trajectory->waypoints[wc].y = py[0];
    wc++;
    int i = 0;
    while (i < n - 1 && wc < MAX_WAYPOINTS - 1) {
        int j = n - 1;
        while (j > i + 1 && !los_clear(problem, px[i], py[i], px[j], py[j])) j--;
        trajectory->waypoints[wc].x = px[j];
        trajectory->waypoints[wc].y = py[j];
        wc++;
        i = j;
    }
    if (wc < MAX_WAYPOINTS) {
        if (trajectory->waypoints[wc - 1].x != gx || trajectory->waypoints[wc - 1].y != gy) {
            trajectory->waypoints[wc].x = gx;
            trajectory->waypoints[wc].y = gy;
            wc++;
        }
    }
    trajectory->waypoint_count = wc;
    int nn = 0;
    for (int r = 0; r < g_reached_n && nn < MAX_GRAPH_NODES; ++r) {
        int cell = g_reached[r];
        g_node_idx[cell] = nn;
        trajectory->graph_nodes[nn].x = cell_cx(cell % g_cols);
        trajectory->graph_nodes[nn].y = cell_cy(cell / g_cols);
        nn++;
    }
    int ec = 0;
    for (int r = 0; r < g_reached_n; ++r) {
        int cell = g_reached[r];
        if (g_node_idx[cell] < 0) continue;
        int parent = g_from[cell];
        if (parent >= 0 && g_node_idx[parent] >= 0 && ec < MAX_GRAPH_EDGES) {
            trajectory->graph_edges[ec][0] = g_node_idx[cell];
            trajectory->graph_edges[ec][1] = g_node_idx[parent];
            ec++;
        }
    }
    trajectory->graph_node_count = nn;
    trajectory->graph_edge_count = ec;
}