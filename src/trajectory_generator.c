#include "rocket_api.h"
#include <math.h>
 
/*
Input:
- problem: map data, current rocket state, start/goal data, rocket radius, cruise speed hint, and obstacle list.
 
Output:
- trajectory: waypoint path plus optional planner graph data. This function is called every simulator step, so you may cache and reuse data internally.
*/
void generate_trajectory(const PlanningProblem *problem, Trajectory *trajectory)
{
    // Réinitialiser la trajectoire
    trajectory->waypoint_count = 0;
    trajectory->graph_node_count = 0;
    trajectory->graph_edge_count = 0;
    
    // Position actuelle de la fusée
    Vec2 current_pos = {problem->state.x, problem->state.y};
    Vec2 goal = problem->goal;
    
    // Calculer la distance totale
    double dx = goal.x - current_pos.x;
    double dy = goal.y - current_pos.y;
    double total_distance = sqrt(dx * dx + dy * dy);
    
    // Nombre de waypoints à générer (un tous les ~50 pixels)
    int num_waypoints = (int)(total_distance / 50.0) + 2;
    if (num_waypoints > MAX_WAYPOINTS) {
        num_waypoints = MAX_WAYPOINTS;
    }
    if (num_waypoints < 2) {
        num_waypoints = 2;
    }
    
    // Générer les waypoints en ligne droite
    for (int i = 0; i < num_waypoints; i++) {
        double t = (double)i / (double)(num_waypoints - 1);
        
        trajectory->waypoints[i].x = current_pos.x + t * dx;
        trajectory->waypoints[i].y = current_pos.y + t * dy;
    }
    
    trajectory->waypoint_count = num_waypoints;
    
    // Optionnel : ajouter les points au graphe pour visualisation
    trajectory->graph_node_count = 2;
    trajectory->graph_nodes[0] = current_pos;
    trajectory->graph_nodes[1] = goal;
    
    trajectory->graph_edge_count = 1;
    trajectory->graph_edges[0][0] = 0;
    trajectory->graph_edges[0][1] = 1;
}
 