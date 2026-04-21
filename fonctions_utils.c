#include "rocket_api.h"
#include "fonctions_utils.h"
#include <math.h>

// addition de deux vecteurs 2D
Vec2 vec2_add(Vec2 a, Vec2 b) {
    return (Vec2){a.x + b.x, a.y + b.y};
}

// distance entre deux point
double dist(Vec2 a, Vec2 b) {
    double dx = b.x - a.x, dy = b.y - a.y;
    return sqrt(dx*dx + dy*dy);
}

// norme vecteur
double norm(Vec2 v) {
    return sqrt(v.x*v.x + v.y*v.y);
}

