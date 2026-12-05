# Interface Graphique (UI) du [noeud Manager](Manager.md)

Félicien Plumet
01/12/2026

L'interface graphique (qualitative) du noeud Manager du propose une vue d'ensemble des différents éléments. Elle est constituée de deux fenêtres.
#### La fenêtre de base :
![Fenetre de base](./images/window_base.png)
Le bandeau en haut sert à :
- Rouvrir la carte si elle a été fermée
- Rafraichir l'affichage (identique à `ui.update_display()`)
- Fermer le noeud et les fenêtres (identique à la croix classique)

En-dessous, se situe un tableau qui se remplit au fur-et-à-mesure avec les tâches, leur état, etc.

Encore en-dessous, un affichage textuel des robots : leur état, leur tâche en cours, etc.

Enfin, une console Python qui fonctionne à peu près comme une console normale, utile pour afficher des informations supplémentaires, modifier certaines valeurs ou debugger.
Les commandes executées avec un `.` s'éxecutent dans la classe ManagerNode, on peut donc accéder à toutes ses fonctions et attributs. Par exemple, on peut afficher une tâche précise en écrivant `.tasks[0]`. Toutefois, il faut prendre garde aux commandes executées, qui peuvent potentiellement casser le bon fonctionnement du programme. Les fonctions interessantes sont décrites dans [la doc.](Manager.md) du noeud manager.

#### La fenêtre de la carte :
![Fenetre de la carte](./images/window_map.png)
A gauche, la carte virtuelle de l'entrepot dans lequel évoluent les robots.
Sur cette carte, les robots sont représentés par des cercles de couleur propre à chacun (1 : mauve, 2 : vert clair, 3 : orange, 4 : cyan). Le pourtour du robot montre son état, suivant les couleurs indiquées dans la légende à droite. Le trait au milieu indique pointe vers l'avant du robot.

La carte affiche aussi les tâches. A droite, notre très cher utilisateur peut choisir quelles tâches il désirera afficher.
Pour créer une tâche, l'utilisateur peut cliquer sur la carte au point de départ désiré du transport et bouger sa souris au point d'arrivé. Une flèche rouge apparait alors indiquant une tâche à confirmer. L'utilisateur peut (avant ou après cela) ajuster les deux points de la tâches en appuyant sur _shift_ ou _alt_ et en bougeant la souris. Pour confirmer la tâche, il suffit d'appuyer sur le bouton "Submit Task".
La case "Auto create tasks" indique si le programme créé automatiquement les tâches quand les robots finissent les leur.

__Remarque :__ lors de la soumission d'une tâche, le programme va vérifier la validité de la tâche et tenter de l'assigner.

Le bouton "Move robot" est juste un test tkt.