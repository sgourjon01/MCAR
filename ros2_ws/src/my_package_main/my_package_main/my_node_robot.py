import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8MultiArray, Float32MultiArray
import sys
import numpy as np
import threading

from .enum import TaskType
from .enum import RobotState
from .enum import Map
from .theta_star import ThetaStar
from .orca import ORCA
from .pose import Pose
from .node_robot_debugger import debugger_thread
from .robot_driver import RobotDriver

# Couleur des leds selon l'état du robot
LED_COLORS = {
    RobotState.WAITING: (0, 0, 255),
    RobotState.SEARCHING_PACKET: (255, 165, 0),
    RobotState.TRANSPORTING: (0, 255, 0),
    RobotState.TASK_DONE: (255, 255, 255),
}
# Led éteinte (couleur RVB)
LED_OFF = (0, 0, 0)

ROBOT_RADIUS = 91/2 # mm (noté r)
ROBOT_MAX_SPEED = 10 # mm/s (vitesse max robot holonome)
TASK_DONE_TIMEOUT = 5 # s Temps max avant le passage en waiting après un tache terminé
LOOP_PERIOD = 0.1 # s Période de la boule principal loop


def pos_to_cell(pos: tuple)->tuple:
    """
    Renvoi l'indice de la cellule de la carte corespondant
    à la position donnée.
    Pre:
        Couple des coordonnées de la position sur la carte.
    Post:
        Couple des indices de la cellule.
    """
    return int(pos[0]/Map.SIZE), int(pos[1]/Map.SIZE)

def cell_to_pos(cell: tuple)->tuple:
    """
    Renvoi la position sur la carte de la cellule donnée.
    Pre:
        Couple des indices de la cellule.
    Post:
        Couple des coordonnées de la position sur la carte.
    """
    return (cell[0]+0.5)*Map.SIZE, (cell[1]+0.5)*Map.SIZE


class RobotNode(Node):
    """
    Classe qui gère un robot.
    """

    def __init__(self, robot_id: int):
        super().__init__("Robot_"+str(robot_id))
        self.robot_id = robot_id
        self.name = "Robot_"+str(robot_id)

        # -- Variables du robot --

        self.theta_star = ThetaStar()
        self.orca = ORCA(self.robot_id, ROBOT_RADIUS, ROBOT_MAX_SPEED)

        self.state = RobotState.WAITING
        self.pose = Pose(ROBOT_RADIUS)
        
        self.driver = RobotDriver(self.robot_id, self.get_logger())
        self.driver.set_leds(LED_COLORS[self.state])

        self.packet_pickup_pos = (0, 0)
        self.packet_dropoff_pos = (0, 0)

        self.waypoints = []

        self.task_done_timeout = 0

        # -- Init sub et pub --

        # Subscriber task
        self.task_sub = self.create_subscription(Float32MultiArray,"/robot_task", self.listener_task, 10)
        
        # Subscriber pose
        self.pose_sub = self.create_subscription(Float32MultiArray,"/robot_pose", self.listener_pose, 10)

        # Publisher state
        self.state_pub = self.create_publisher(Int8MultiArray, "/robot_state", 10)
        
        # -- Main loop --
        self.timer = self.create_timer(LOOP_PERIOD, self.loop)
        
        self.get_logger().info("Lancement du noeud pour le robot "+self.name+".")

    def listener_task(self, msg):
        """
        Subscriber task
        Traitement des ordes du Manager.
        """

        if len(msg.data) < 2:
            # Message incomplet
            return

        robot_id = msg.data[0]
        task = msg.data[1]

        # Vérification ordre pour nous
        if robot_id != self.robot_id:
            return

        # MOVE_PACKET
        if task == TaskType.MOVE_PACKET:
            # Si on est en attente, on accepte l'ordre
            if self.state == RobotState.WAITING:
                self.packet_pickup_pos = (msg.data[2], msg.data[3])
                self.packet_dropoff_pos = (msg.data[4], msg.data[5])

                self.set_state(RobotState.SEARCHING_PACKET)

                self.get_logger().info("Ordre de déplacement de colis accepté : "+str(self.packet_pickup_pos)+" -> "+str(self.packet_dropoff_pos))

            # Ordre déjà en cours
            else:
                self.get_logger().info("Un ordre a été reçu alors qu'une tâche est déjà en cours. Ordre ignoré.")

        # ACKNOWLEDGE
        if task == TaskType.ACK:
            # Si on à finit une tache, passer en waiting
            if self.state == RobotState.TASK_DONE:
                self.set_state(RobotState.WAITING)

    def listener_pose(self, msg):
        """
        Subscriber pose
        Actualisation des variables du robot.
        """

        if len(msg.data) != 7:
            # Message non conforme
            return

        robot_id = int(msg.data[0])

        pose = Pose(ROBOT_RADIUS)
        pose.set_real(
            msg.data[1],  # x
            msg.data[2],  # y
            msg.data[3],  # theta
            np.sqrt(msg.data[4] ** 2 + msg.data[5] ** 2),  # V
            msg.data[6]  # theta_dot
        )

        if robot_id == self.robot_id:
            # Mise à jour pose si c'est la pose du robot
            self.pose.set(pose)

        # Mise à jour robots sur ORCA
        self.orca.update_agent(robot_id, (pose.X, pose.Y), (pose.X_dot, pose.Y_dot))

    def loop(self):
        """
        Main loop
        Logique principale
        """

        if self.state == RobotState.SEARCHING_PACKET:
            self.driver.set_leds(0)
            if not self.__is_at_pos(self.packet_pickup_pos):
                # Robot pas encore à la position de récupération, déplacement

                if len(self.waypoints) == 0:
                    # Pas de trajéctoire généré, génération
                    self.__generate_waypoints_to(self.packet_pickup_pos)
                # Déplacement
                self.__follow_waypoints()

            else:
                # Robot à la position de récupération, déplacement du packet
                self.waypoints.clear()
                self.driver.stop()  # sinon le robot continue d'avancer
                self.set_state(RobotState.TRANSPORTING)


        elif self.state == RobotState.TRANSPORTING:
            self.driver.set_leds(1)
            if not self.__is_at_pos(self.packet_dropoff_pos):
                # Robot pas encore à la position de livraison, déplacement

                if len(self.waypoints) == 0:
                    # Pas de trajéctoire généré, génération
                    self.__generate_waypoints_to(self.packet_dropoff_pos)
                # Déplacement
                self.__follow_waypoints()

            else:
                # Robot à la position de livraison, validation de la tache
                self.waypoints.clear()
                self.driver.stop()  # sinon le robot continue d'avancer
                self.set_state(RobotState.TASK_DONE)
                self.task_done_timeout = TASK_DONE_TIMEOUT

        elif self.state == RobotState.TASK_DONE:
            self.driver.set_leds(0)
            self.task_done_timeout -= LOOP_PERIOD
            self.driver.stop() # sinon le robot continue d'avancer 

            # Si timeout, passage en waiting
            if self.task_done_timeout <= 0:
                self.set_state(RobotState.WAITING)
                self.driver.set_leds(0)

        else:
            self.driver.stop()  # sinon le robot continue d'avancer
            self.driver.set_leds(0)

    def set_state(self, state):
        """
        Change l'état du robot.
        """
        # Changement de l'état
        self.state = state
        
        # ajuste la couleur des leds selon l'état 
        self.driver.set_leds(LED_COLORS[state])

        # Notification du changement sur le topic robot_state
        self.__notify_state_change()

    def __notify_state_change(self):
        """
        Publie sur le topic robot_state le changement d'etat.
        """
        msg = Int8MultiArray()
        msg.data = [self.robot_id, self.state]
        self.state_pub.publish(msg)

    def __is_at_pos(self, pos)->bool:
        """
        Test si le robot est arrivé à une position donnée.
        Pre :
            Couple des coordonnées de la position sur la carte.
        Post :
            Un booléen vrai si le robot est à la position donnée.
        """
        # Utilisation des coordonnées du robot holonome
        dist = np.sqrt((self.pose.X - pos[0])**2 + (self.pose.Y - pos[1])**2)
        return dist < ROBOT_RADIUS

    def __generate_waypoints_to(self, pos):
        """
        Calcul les points de passages pour aller à une position donnée.
        Pre:
            Couple des coordonnées de la position sur la carte.
        """
        robot_pos = (self.pose.X, self.pose.Y)
        if self.theta_star.has_line_of_sight(pos_to_cell(robot_pos), pos_to_cell(pos)):
            self.waypoints = [pos]
        else:
            waypoints = self.theta_star.compute_waypoints(pos_to_cell(robot_pos), pos_to_cell(pos))
            for i in range(len(waypoints)):
                waypoints[i] = cell_to_pos(waypoints[i])
            self.waypoints = waypoints

    def __follow_waypoints(self):
        """
        Déplace le robot avec ORCA pour suivre les points de passages.
        """
        # Retour si aucun trajet planifié
        if len(self.waypoints) == 0:
            return

        if self.__is_at_pos(self.waypoints[0]):
            # Suppression point de passage courant si on y est
            self.waypoints.pop(0)

            # Retour si point final atteint
            if len(self.waypoints) == 0:
                return

        robot_pos = (self.pose.X, self.pose.Y)

        # Regénération points de passages si point de passage suivant invisible
        if not self.theta_star.has_line_of_sight(pos_to_cell(robot_pos), pos_to_cell(self.waypoints[0])):
            self.__generate_waypoints_to(pos_to_cell(self.waypoints[-1]))

        # nouveau test avant l'application
        if len(self.waypoints) == 0:
            return

        # Récupération de la vitesse qui nous mène au point
        speed_pref = self.__get_pref_speed(self.waypoints[0])

        # ORCA
        speed = self.orca.compute_optimal_velocity(speed_pref)

        # Actionnement des moteurs
        self.__apply_speed(speed)
        
    def __get_pref_speed(self, pos)->tuple:
        """
        Calcul la vitesse préféré pour aller vers un point donnée.
        Pre:
            Couple des coordonnées de la position sur la carte.
        Post:
            Couple des coordonnées de la vitesse calculé.
        """
        robot_pos = (self.pose.X, self.pose.Y)
        speed_pref = (pos[0]-robot_pos[0], pos[1]-robot_pos[1])

        # TODO, gestion de l'amplitude
        # Ici vitesse max tout le temps
        norm = np.sqrt(speed_pref[0]**2 + speed_pref[1]**2)
        speed_pref = (speed_pref[0]*ROBOT_MAX_SPEED/norm, speed_pref[1]*ROBOT_MAX_SPEED/norm)

        return speed_pref
    
    def __apply_speed(self, speed: tuple):
        """
        Convertit une vitesse holonome en consigne des roues et l'envoie au driver.
        Pre:
            Couple (X_dot, Y_dot) de la vitesse holonome en mm/s.
        """
        v_right, v_left = self.pose.convert_virtual_speed_to_wheel_speeds(speed[0], speed[1])
        self.driver.send_wheel_speeds(v_right, v_left)


def main(args=None):
    robot_id = int(sys.argv[1]) if len(sys.argv) > 1 else "None"
    debugger = bool(sys.argv[2]) if len(sys.argv) > 2 else False

    rclpy.init(args=args)
    node = RobotNode(robot_id)

    if debugger:
        # Thread debugger
        gui_thread = threading.Thread(
            target=debugger_thread,
            args=(node, ROBOT_RADIUS),
            daemon=True
        )

        gui_thread.start()

    rclpy.spin(node)

    # arrête le robot si spin sort une exception
    try:
        rclpy.spin(node)
    finally:
        node.driver.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
