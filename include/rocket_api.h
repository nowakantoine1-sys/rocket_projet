#ifndef ROCKET_API_H
#define ROCKET_API_H

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_OBSTACLES 128
#define MAX_WAYPOINTS 256
#define MAX_GRAPH_NODES 320
#define MAX_GRAPH_EDGES 2048

typedef struct {
    double x;
    double y;
} Vec2;

typedef struct {
    Vec2 center;
    Vec2 velocity;
    double radius;
    int is_moving;
} Obstacle;

typedef struct {
    double x;
    double y;
    double vx;
    double vy;
    double theta;
    double omega;
    double mass;
} RocketState;

typedef struct {
    double width;
    double height;
    Vec2 start;
    Vec2 goal;
    RocketState state;
    double start_heading;
    double start_speed;
    double cruise_speed;
    double rocket_radius;
    int obstacle_count;
    Obstacle obstacles[MAX_OBSTACLES];
} PlanningProblem;

typedef struct {
    int waypoint_count;
    Vec2 waypoints[MAX_WAYPOINTS];
    int graph_node_count;
    Vec2 graph_nodes[MAX_GRAPH_NODES];
    int graph_edge_count;
    int graph_edges[MAX_GRAPH_EDGES][2];
} Trajectory;

typedef struct {
    RocketState state;
    double rocket_radius;
    Vec2 goal;
    Vec2 target_waypoint;
    Vec2 target_velocity;
    int waypoint_index;
    int waypoint_count;
    Vec2 waypoints[MAX_WAYPOINTS];
    int obstacle_count;
    Obstacle obstacles[MAX_OBSTACLES];
} ControlInput;

typedef struct {
    double main_throttle;
    double left_booster;
    double right_booster;
} ControlOutput;

void generate_trajectory(const PlanningProblem *problem, Trajectory *trajectory);
void controller_step(const ControlInput *input, ControlOutput *output);

#ifdef __cplusplus
}
#endif

#endif
