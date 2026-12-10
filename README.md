# Rocket Control – navigation d'une fusée 2D dans un champ d'astéroïdes

Projet réalisé par **Antoine Nowak** et **Gaspard Vigneau-Filatre** (ENSTA Paris, 2026).

Une fusée doit aller d'un point de départ à un objectif en évitant des astéroïdes, dont certains sont en mouvement. On a écrit en C les deux briques de navigation :

- un **planificateur de trajectoire** qui calcule un chemin sans collision ;
- un **contrôleur** qui pilote les moteurs pour suivre ce chemin.

Le simulateur Python (`sim/`, pygame) était fourni avec le sujet : il charge notre code C sous forme de bibliothèque partagée et affiche le vol.

![Vol sur le scénario patrol_crossing](docs/demo.png)

*Scénario `patrol_crossing` : en violet, le graphe exploré par A\* ; en bleu, le chemin retenu ; en jaune, la trajectoire réellement suivie par la fusée.*

## Résultats

Les quatre scénarios du sujet sont réussis :

| Scénario | Type d'obstacles | Temps pour atteindre l'objectif | Distance minimale aux obstacles |
| --- | --- | --- | --- |
| `static_intro` | fixes | 8,7 s | 6,2 |
| `narrow_passage` | fixes, passage étroit | 10,7 s | 4,8 |
| `moving_gate` | mobiles | 8,2 s | 6,0 |
| `patrol_crossing` | mobiles, patrouilles croisées | 8,5 s | 10,2 |

## Planificateur (`src/trajectory_generator.c`)

On a testé RRT puis A\*. C'est la version **A\* dynamique** qui est gardée :

1. **Grille d'occupation** : la carte est découpée en cases de 16 px. Chaque obstacle est gonflé du rayon de la fusée plus une marge de sécurité.
2. **Obstacles mobiles** : leur vitesse est estimée d'une frame à l'autre (moyenne glissante exponentielle). On bloque aussi les positions qu'ils vont occuper sur les 0,65 s suivantes.
3. **Recherche A\*** sur la grille, en 8-connexité, avec une heuristique euclidienne et un tas binaire. On interdit les diagonales qui « coupent un coin ».
4. **Lissage** : on ne garde que les points nécessaires, en reliant directement deux points dès que la ligne droite entre eux est libre. On obtient peu de waypoints, et donc un chemin plus facile à suivre.

Le planificateur est rappelé à chaque pas de simulation, ce qui permet de replanifier en continu quand les obstacles bougent.

## Contrôleur (`src/controller.c`)

La fusée a un moteur principal et deux boosters latéraux pour tourner.

- **Vitesse de consigne** vers le waypoint courant, plafonnée en croisière puis réduite à l'approche de l'objectif.
- **Évitement réactif** : un terme répulsif s'ajoute près des obstacles, en plus du chemin planifié.
- **Asservissement en cap** : l'accélération voulue donne un cap désiré, suivi par un correcteur PD qui commande les boosters.
- **Poussée principale** dosée selon l'alignement entre la fusée et la direction voulue, pour ne pas pousser dans le mauvais sens.

## Lancer le projet

Il faut Python 3, `make` et un compilateur C.

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
make src            # compile src/librocket.so
```

Voir le chemin planifié :

```bash
python -m sim.run --map moving_gate --mode plan --show-safety --show-prediction
```

Voir le vol :

```bash
python -m sim.run --map moving_gate --mode flight --show-safety --show-prediction
```

Scénarios disponibles : `empty_debug`, `static_intro`, `narrow_passage`, `moving_gate`, `patrol_crossing`.

## Organisation

```
src/
  trajectory_generator.c   planificateur (A* dynamique)
  controller.c             contrôleur moteurs
include/
  rocket_api.h             interface C partagée avec le simulateur
sim/                       simulateur Python fourni (pygame)
Makefile
requirements.txt
```
