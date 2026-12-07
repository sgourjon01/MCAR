
# ORCA

Mathias Bouchut--Loubet  
06/12/2026

## Introduction

Ce document présente des informations relatives à la partie de calcul utilisant ORCA.
Il détaille les éléments théoriques importants de l'algorithme ainsi que son implémentation dans le projet.

## L'algorithme ORCA

ORCA signifie *Optimal Reciprocal Collision Avoidance*.

C'est un algorithme qui permet de calculer la vitesse à appliquer à un robot holonome afin d'éviter les obstacles statiques et les autres robots.

L'algorithme prend en compte la vitesse que le robot souhaiterait atteindre afin de se déplacer dans la direction souhaitée.
ORCA détermine alors la vitesse optimale la plus proche de la vitesse souhaitée, tout en garantissant l'évitement des obstacles.

ORCA a été conçu pour minimiser les échanges entre les robots et permettre à chacun de calculer ses propres trajectoires d'évitement de collision.
Chaque robot peut ainsi exécuter son propre algorithme ORCA.
Un ordinateur central dédié au calcul de l'évitement des collisions n'est donc pas nécessaire.

## L'implémentation

L'algorithme ORCA est implémenté grâce à un package Python nommé `rvo2_python`, présent dans les dossiers du projet.

Ce package est une version Python du projet disponible sur GitHub :
```https://github.com/sybrenstuvel/Python-RVO2```

Afin de proposer une interface simplifiée pour nos nœuds, la classe `ORCA` permet d'utiliser facilement ce package à l'aide d'un nombre limité de fonctions, correspondant uniquement aux besoins du projet.

La classe `ORCA` est propre à chaque robot. Elle doit être instanciée autant de fois qu'il y a de robots.
Dans notre cas, chaque nœud robot crée sa propre instance de `ORCA`.


**Attention**, ORCA est conçu pour fonctionner avec des robots holonomes.
Dans notre projet, nous utilisons des robots non holonomes.
Un changement de repère est donc nécessaire pour commander nos robots comme s'il s'agissait de robots holonomes.
Il faut ainsi faire attention aux valeurs envoyées à ORCA et à celles qu'il renvoie : des changements de repère sont nécessaires dans les deux sens.

### Classe ORCA

La classe `ORCA` permet une utilisation simplifiée de l'algorithme.
Lors de la création de l'instance, `ORCA` charge la carte, qui reste ensuite fixe.

#### Instancier la classe

Plusieurs paramètres doivent être précisés pour instancier la classe :

```ORCA(robot_id: int, robot_radius: float, robot_max_speed: float)```

- `robot_id` : l'identifiant du robot pour lequel `ORCA` devra calculer les vitesses.
- `robot_radius` : le rayon des robots, qui définit leur disque d'obstacle. Tous les robots sont supposés avoir la même taille.
- `robot_max_speed` : la vitesse maximale des robots. Tous les robots sont supposés pouvoir atteindre la même vitesse maximale.

En cas de légères différences entre les robots, il est conseillé d'utiliser le rayon maximal et la vitesse maximale afin de garantir l'évitement des collisions.

#### Fonctions

Deux fonctions principales sont disponibles pour utiliser l'algorithme, ainsi qu'une fonction de débogage.

##### Mise à jour des positions

`update_agent(id: int, pos: tuple, speed: tuple)`

Cette fonction permet de mettre à jour la position d'un robot.
Il faut préciser son identifiant, sa position et sa vitesse actuelle.

##### Calcul de la vitesse optimale

`compute_optimal_velocity(speed_pref: tuple)`

Cette fonction permet de récupérer la vitesse optimale calculée par l'algorithme ORCA afin de garantir l'évitement des obstacles.

Il suffit de préciser la vitesse à laquelle on souhaite que le robot se déplace.
La vitesse optimale renvoyée sera la plus proche possible de la vitesse souhaitée, tout en respectant les contraintes d'évitement des collisions.

##### Fenêtre de débogage

`show_debug_map()`

Cette fonction affiche une fenêtre dans laquelle est représenté l'état actuel de l'algorithme.

Les obstacles de la carte sont dessinés sous forme de contours.
Les robots sont représentés par des cercles bleus et leur vitesse actuelle est représentée par un vecteur rouge.
