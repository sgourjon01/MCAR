
# Theta*

Mathias Bouchut--Loubet  
06/12/2026

## Introduction

Ce document présente des informations relatives à la partie de calcul utilisant l'algorithme Theta*.

Il détaille les principes théoriques importants de l'algorithme ainsi que son implémentation dans le projet.

## L'algorithme Theta*

Theta* est un algorithme de recherche de chemin permettant de calculer une trajectoire entre un point de départ et un point d'arrivée, en évitant les obstacles statiques.

Il s'agit d'une variante de l'algorithme A* qui permet de calculer des chemins plus directs en autorisant les déplacements en ligne droite entre des points qui ne sont pas nécessairement voisins.

Contrairement à A*, qui impose généralement des déplacements selon les directions de la grille, Theta* utilise la visibilité directe entre les points pour réduire le nombre de changements de direction.

Le résultat est une liste de points de passage permettant de rejoindre la destination en évitant les obstacles.

## L'implémentation

L'algorithme Theta* est implémenté grâce à une bibliothèque Python nommée `python-motion-planning`.

Cette bibliothèque doit être installée à l'aide de pip :

```bash
pip install python-motion-planning
```

Documentation :

https://ai-winter.github.io/python_motion_planning/latest/

Afin de proposer une interface simplifiée pour nos nœuds, la classe `ThetaStar` permet d'utiliser facilement le package avec un nombre limité de fonctions, correspondant aux besoins du projet.

### Classe ThetaStar

La classe `ThetaStar` permet une utilisation simplifiée de l'algorithme.

Lors de la création de l'instance, la carte est chargée à partir des données de la classe `Map`.
Cette carte reste ensuite fixe pendant l'utilisation de l'algorithme.

**Attention**, l'algorithme Theta* utilise une grille pour effectuer ses calculs.
Par conséquent, les positions utilisées et renvoyées par l'algorithme correspondent aux indices des cases de cette grille.
De plus, les positions utilisées sont nécessairement des positions discrétisées du monde réel.

#### Instancier la classe

La classe ne nécessite aucun paramètre lors de son instanciation :

```python
ThetaStar()
```

La carte contenant les obstacles est automatiquement générée à partir des informations contenues dans la classe `Map`.

#### Fonctions

Deux fonctions principales sont disponibles pour utiliser l'algorithme, ainsi qu'une fonction de débogage.

##### Calcul des points de passage

`compute_waypoints(start: tuple, end: tuple) -> list`

Cette fonction permet de calculer les points de passage entre un point de départ et un point d'arrivée.

Il suffit de préciser les coordonnées des deux points sous forme de couples d'entiers positifs :

- `start` : les coordonnées du point de départ. Attention, il s'agit des indices de la case dans la grille.
- `end` : les coordonnées du point d'arrivée. Attention, il s'agit des indices de la case dans la grille.

Avant de lancer le calcul, la fonction vérifie que les deux points ne se trouvent pas dans un obstacle.

Si l'un des deux points est situé dans un obstacle, une liste vide est renvoyée.

Dans le cas contraire, l'algorithme Theta* est exécuté afin de calculer le chemin.

Le résultat correspond à une liste de coordonnées permettant de rejoindre la destination en évitant les obstacles.

Attention, les valeurs renvoyées correspondent aux indices des cases dans la grille et non à des coordonnées réelles sur la carte.

##### Vérification de la visibilité

`has_line_of_sight(a: tuple, b: tuple) -> bool`

Cette fonction permet de vérifier si deux points peuvent être reliés directement par une ligne droite sans rencontrer d'obstacle.

Elle utilise l'algorithme de Bresenham afin de parcourir les cellules traversées par la ligne reliant les deux points.

Chaque cellule traversée est vérifiée :

- Si une cellule contient un obstacle, la fonction renvoie `False`.
- Si aucune cellule ne contient d'obstacle, la fonction renvoie `True`.

Cette fonction permet notamment de déterminer si un déplacement direct entre deux points est possible.

##### Fenêtre de débogage

`show_debug_map(path=None)`

Cette fonction affiche une fenêtre représentant la grille utilisée par l'algorithme.

Si un chemin est fourni en paramètre, celui-ci est également dessiné sur la carte afin de visualiser le résultat du calcul.

Cette fonction permet ainsi de vérifier visuellement la disposition des obstacles et le chemin calculé par Theta*.
