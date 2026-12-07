
# Noeud Manager

Félicien Plumet
01/12/2026

## Présentation

Le noeud manager sert à créer des tâches, les assigner aux robots et propose une interface utilisateur des plus agréables à utiliser.

Le noeud manager est défini dans le code au sein de la classe `ManagerNode`. La classe `ManagerUI` gère la partie affichage du noeud (cf. [doc appropriée](UI.md)).
Le fichier _my_node_manger.py_ implémente aussi deux classes : `RobotInfo` et `Task`, qui ont vocations à être utilisées comme des struct (en C). Elles servent à faciliter la création, l'accès et la mise à jour des informations des robots et des tâches, vias les dictionnaires `robots` et `tasks`.

## Topics
Le noeud Manager est abonné aux topics `robot_state`, `robot_pose` et publie sur le topic `robot_task`.

### Souscription à `robot_state`

Lorsque le noeud reçoit un message de ce topic, il effectue :
- une vérification que le message est bien conforme aux conventions et qu'il ne lèvera pas d'erreurs
- met à jour l'état du robot dans `robots`
- en fonction de l'état reçu :
    - `TASK_DONE` : met à jour l'état de la tâche actuelle du robot en `DONE` dans `tasks` puis publie un `ACK` au robot concerné
    - `WAITING` : si une tâche est en attente (`PENDING`), assigne cette tâche avec `assign_task(task_id:int)`
    - `TRANSPORTING` : met à jour l'état de la tâche actuelle du robot en `IN_TRANSPORT` dans  `tasks`
- met à jour l'affichage

### Souscription à `robot_pose`

Lorsque le noeud reçoit un message de ce topic, il effectue :
- une vérification que le message est bien conforme aux conventions et qu'il ne lèvera pas d'erreurs
- met à jour les informations du robot dans `robots`
- met à jour l'affichage

### Publication sur `robot_task`

Le noeud publie un message sur ce topic lorsqu'il souhaite qu'un robot prenne en charge une tâche.
La publication est appelée lors de l'assignation d'une tâche à un robot (fait dans `assign_task(t:Task)`), elle est donc destinée à un robot précis, bien que tous y ont accès.

L'autre cas où le noeud publie est lorsqu'il souhaite accuser réception d'une fin de tâche (réception d'un `Task.DONE`)

## Quelques fonctions utiles
L'interface graphique inclue un champ d'entrée de commandes Python (cf. deoc de l'interface graphique).
Voici un résumé des fonctions qu'il peut être interessantes d'appeler depuis ce terminal pour debugger ou effectuer des actions non offertes par l'interface graphique à proprement parler.
__Remarque :__ un `.` avant la fonction signifie simplement qu'elle s'éxecute dans la classe manager et `ui.` dans la classe qui gère l'interface graphique.

### Créer une tâche
```Python
.create_task(pickup_x:float, pickup_y:float, delivery_x:float, delivery_y:float)
```
Créé une tâche, vérifie si elle ne rentre pas en conflit avec les obstacles (aux points de départ et d'arriver uniquement) et tente de l'assigner à un robot.

### Assigner une tâche à un robot
```Python
.assign_task(task_id:int, robot=id)
```
Tente d'assigner une tâche à un robot.
Le paramètre _robot_ est optionnel, s'il n'est pas précisé, la tâche est assignée au prochain robot en `RobotState.WAITING`. A noter que la fonction peut échouer si tous les robots sont occupés.
Si le paramètre _robot_ est précisé, la tâche est assignée au robot à condition que celui-ci soit en attente (`RobotState.WAITING`).

### Supprimer une tâche
```Python
.delete_task(task_id:int)
```
Supprime la tâche à condition qu'elle n'ai pas encore été assignée (`TaskType.PENDING`, affiché "Pending" dans le tableau des tâches).

### Publier une tâche sur le topic
```Python
.publish_task(task:int)
```
(Re)publie la tâche sur le topic `robot_task`. La tâche contient déjà le robot destinataire de la tâche, pour changer, modifier directement dans `.tasks`.

### Publier un ACK sur le topic
```Python
.publish_ack(id:int)
```
(Re)publie un ack destiné au robot _id_. L'ACK sert à valider la fin de la tâche en cours du robot.

### Rafraichier l'interface graphique
```Python
ui.update_display()
```
Peut être utile pour vérifier si l'interface graphique est à jour.

### Bouger l'affichage d'un robot
```Python
ui.move_robot_manualy(id:int, x:float, y:float, theta:float)
```
Pour vérifier si l'affichage des robots n'est pas buggé. Plot twist, la fonction est buggée.

### Redessiner la carte
```Python
ui.draw_map()
```
Pour redessiner la carte si elle change en cours de route.