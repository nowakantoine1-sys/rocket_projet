#include "rocket_api.h"
#include <math.h>
#include <stdlib.h>
#include <float.h>
#include <time.h>

static double distance(Vec2 a, Vec2 b) {
    return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

static int is_in_bounds(Vec2 point, double width, double height) {
    return point.x >= 0 && point.x <= width && point.y >= 0 && point.y <= height;
}

static Vec2 predict_obstacle_position(const Obstacle *obs, double time) {
    Vec2 pos;
    pos.x = obs->center.x + obs->velocity.x * time;
    pos.y = obs->center.y + obs->velocity.y * time;
    return pos;
}

static int collides_with_obstacle(Vec2 point, const Obstacle *obs, double rocket_radius, double time) {
    Vec2 obs_pos = obs->center;
    if (obs->is_moving) {
        obs_pos = predict_obstacle_position(obs, time);
    }
    return distance(point, obs_pos) < (obs->radius + rocket_radius + 10.0);
}

static int segment_collides(Vec2 start, Vec2 end, const PlanningProblem *problem, double time) {
    int num_checks = 20;
    for (int i = 0; i <= num_checks; i++) {
        double t = (double)i / (double)num_checks;
        Vec2 point = {start.x + t * (end.x - start.x), start.y + t * (end.y - start.y)};
        if (!is_in_bounds(point, problem->width, problem->height)) return 1;
        for (int j = 0; j < problem->obstacle_count; j++) {
            if (collides_with_obstacle(point, &problem->obstacles[j], problem->rocket_radius, time)) return 1;
        }
    }
    return 0;
}

static Vec2 random_point(double width, double height) {
    Vec2 point = {((double)rand() / RAND_MAX) * width, ((double)rand() / RAND_MAX) * height};
    return point;
}

static int find_nearest_node(Vec2 point, Vec2 *nodes, int node_count) {
    int nearest = 0;
    double min_dist = distance(point, nodes[0]);
    for (int i = 1; i < node_count; i++) {
        double dist = distance(point, nodes[i]);
        if (dist < min_dist) {
            min_dist = dist;
            nearest = i;
        }
    }
    return nearest;
}

static Vec2 steer(Vec2 from, Vec2 target, double max_distance) {
    double dist = distance(from, target);
    if (dist <= max_distance) return target;
    Vec2 new_point;
    double ratio = max_distance / dist;
    new_point.x = from.x + (target.x - from.x) * ratio;
    new_point.y = from.y + (target.y - from.y) * ratio;
    return new_point;
}

typedef struct {
    int parent;
    double cost;
} TreeNode;

void generate_trajectory(const PlanningProblem *problem, Trajectory *trajectory) {
    static Trajectory cached_trajectory;
    static int has_cache = 0;
    static int frames_since_replan = 0;
    const int REPLAN_INTERVAL = 30;
    frames_since_replan++;
    int should_replan = 0;
    if (!has_cache || frames_since_replan >= REPLAN_INTERVAL) {
        should_replan = 1;
    } else {
        Vec2 pos = {problem->state.x, problem->state.y};
        if (distance(pos, problem->goal) < 50.0) should_replan = 0;
    }
    if (should_replan) {
        frames_since_replan = 0;
        static int initialized = 0;
        if (!initialized) {
            srand(time(NULL));
            initialized = 1;
        }
        trajectory->waypoint_count = 0;
        trajectory->graph_node_count = 0;
        trajectory->graph_edge_count = 0;
        Vec2 start = {problem->state.x, problem->state.y};
        Vec2 goal = problem->goal;
        const int MAX_ITERATIONS = 1000;
        const double STEP_SIZE = 50.0;
        const double GOAL_RADIUS = 50.0;
        const double REWIRE_RADIUS = 80.0;
        const double GOAL_BIAS = 0.1;
        Vec2 nodes[MAX_GRAPH_NODES];
        TreeNode tree[MAX_GRAPH_NODES];
        int node_count = 0;
        nodes[0] = start;
        tree[0].parent = -1;
        tree[0].cost = 0.0;
        node_count = 1;
        int goal_node = -1;
        for (int iter = 0; iter < MAX_ITERATIONS && node_count < MAX_GRAPH_NODES - 1; iter++) {
            Vec2 random = (((double)rand() / RAND_MAX) < GOAL_BIAS) ? goal : random_point(problem->width, problem->height);
            int nearest_idx = find_nearest_node(random, nodes, node_count);
            Vec2 nearest = nodes[nearest_idx];
            Vec2 new_node = steer(nearest, random, STEP_SIZE);
            if (segment_collides(nearest, new_node, problem, 0.0)) continue;
            int new_idx = node_count;
            nodes[new_idx] = new_node;
            tree[new_idx].parent = nearest_idx;
            tree[new_idx].cost = tree[nearest_idx].cost + distance(nearest, new_node);
            node_count++;
            for (int i = 0; i < node_count - 1; i++) {
                if (distance(nodes[i], new_node) < REWIRE_RADIUS) {
                    double new_cost = tree[i].cost + distance(nodes[i], new_node);
                    if (new_cost < tree[new_idx].cost && !segment_collides(nodes[i], new_node, problem, 0.0)) {
                        tree[new_idx].parent = i;
                        tree[new_idx].cost = new_cost;
                    }
                }
            }
            for (int i = 0; i < node_count - 1; i++) {
                if (distance(nodes[i], new_node) < REWIRE_RADIUS) {
                    double new_cost = tree[new_idx].cost + distance(new_node, nodes[i]);
                    if (new_cost < tree[i].cost && !segment_collides(new_node, nodes[i], problem, 0.0)) {
                        tree[i].parent = new_idx;
                        tree[i].cost = new_cost;
                    }
                }
            }
            if (distance(new_node, goal) < GOAL_RADIUS) {
                if (goal_node == -1 || tree[new_idx].cost < tree[goal_node].cost) goal_node = new_idx;
            }
        }
        if (goal_node != -1) {
            int path[MAX_WAYPOINTS];
            int path_length = 0;
            int current = goal_node;
            while (current != -1 && path_length < MAX_WAYPOINTS) {
                path[path_length++] = current;
                current = tree[current].parent;
            }
            for (int i = 0; i < path_length; i++) {
                trajectory->waypoints[i] = nodes[path[path_length - 1 - i]];
            }
            if (path_length < MAX_WAYPOINTS) {
                trajectory->waypoints[path_length] = goal;
                path_length++;
            }
            trajectory->waypoint_count = path_length;
        } else {
            trajectory->waypoints[0] = start;
            trajectory->waypoints[1] = goal;
            trajectory->waypoint_count = 2;
        }
        for (int i = 0; i < node_count && i < MAX_GRAPH_NODES; i++) {
            trajectory->graph_nodes[i] = nodes[i];
        }
        trajectory->graph_node_count = node_count;
        int edge_count = 0;
        for (int i = 1; i < node_count && edge_count < MAX_GRAPH_EDGES; i++) {
            if (tree[i].parent >= 0) {
                trajectory->graph_edges[edge_count][0] = tree[i].parent;
                trajectory->graph_edges[edge_count][1] = i;
                edge_count++;
            }
        }
        trajectory->graph_edge_count = edge_count;
        cached_trajectory = *trajectory;
        has_cache = 1;
    } else {
        *trajectory = cached_trajectory;
    }
}