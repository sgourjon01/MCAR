
# Noeud Manager

Félicien Plumet
01/12/2026

## Présentation

Le noeud manager sert à créer des tâches, les assigner aux robots et propose une interface utilisateur des plus agréables à utiliser.

Le noeud manager est défini dans le code au sein de la classe `ManagerNode`. La classe `ManagerUI` gère la partie affichage du noeud.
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

### create_task()

### assign_task()

