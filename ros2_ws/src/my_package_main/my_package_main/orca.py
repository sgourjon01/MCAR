"""
Mathias
Bouchut--Loubet
22/11/2026

Classe qui implémente l'algorithme ORCA pour calculer
les mouvements des robots sans collisions.
"""

import matplotlib.pyplot as plt
from matplotlib.patches import Circle

from .rvo2_python import RVOSimulator, Vector2

from .enum import Map


# Distance max pour être considéré comme robot voisin
NEIGHBOR_DIST = 300 # mm

# Nombre maximum de robots voisins considérés
MAX_NEIGHBORS = 5

# Horizon de prédiction pour éviter les autres agents
TIMER_HORIZON = 5 # sec

# Horizon de prédiction pour éviter les obstacles
TIMER_HORIZON_OBST = 5 # sec


class ORCA:
    """
    Classe qui implémente l'algorithme ORCA.
    """

    def __init__(self, robot_id: int, robot_radius: float, robot_max_speed: float):
        self.simulator = None
        self.agents = {} # {robot_id : agent_index}

        self.master_id = robot_id
        self.robot_radius = robot_radius
        self.robot_max_speed = robot_max_speed

        self.init_simulator()

    def init_simulator(self):
        """
        Crée et initialise le simulateur ORCA
        """
        self.simulator = RVOSimulator(
            timeStep=0.1, # TODO pas de simulation
            neighborDist=NEIGHBOR_DIST,
            maxNeighbors=MAX_NEIGHBORS,
            timeHorizon=TIMER_HORIZON,
            timeHorizonObst=TIMER_HORIZON_OBST,
            radius=self.robot_radius,
            maxSpeed=self.robot_max_speed
        )

        self.__create_obstacle()

    def __create_obstacle(self):
        """
        Ajoute les obstacles de la carte depuis la classe Map.
        """
        obstacles = []

        for x in range(Map.X):
            for y in range(Map.Y):
                # On ne traite que les obstacles
                if Map.MAP_TABLE[x, y] != 1:
                    continue

                x0 = x * Map.SIZE
                y0 = y * Map.SIZE
                # Sommets dans le sens anti-horaire, en mm
                square = [
                    Vector2(x0, y0),
                    Vector2(x0 + Map.SIZE, y0),
                    Vector2(x0 + Map.SIZE, y0 + Map.SIZE),
                    Vector2(x0, y0 + Map.SIZE),
                ]
                self.simulator.addObstacle(square)
                obstacles.append((x0, y0, Map.SIZE, Map.SIZE))

        self.simulator.processObstacles()

    def update_agent(self, id: int, pos: tuple, speed: tuple):
        """
        Met à jour la pose d'un robot.

        Pre:
            Un entier strictement positif pour l'identifiant du robot et
            deux couples de flottants pour sa position et sa vitesse dans
            le repère du sol en mm et mm/s.
        """
        assert type(id) == int and id > 0

        if id not in self.agents.keys():
            self.agents[id] = self.simulator.addAgent(
                position=Vector2(*pos),
                velocity=Vector2(*speed)
            )
        else:
            self.simulator.setAgentPosition(self.agents[id], Vector2(*pos))
            self.simulator.setAgentVelocity(self.agents[id], Vector2(*speed))

    def compute_optimal_velocity(self, speed_pref: tuple)->tuple:
        """
        Calcule la vitesse optimale au plus proche de la vitesse
        désirée en évitant les autres robots.

        Pre :
            Un couple de flottants représentant la vitesse désirée.
        Post :
            un couple de flottants représentant la vitesse optimale.
        """
        # Position du robot inconnue
        if self.master_id not in self.agents.keys():
            return 0, 0

        self.simulator.setAgentPrefVelocity(self.agents[self.master_id], Vector2(*speed_pref))

        # Pas de simulation
        self.simulator.doStep()

        # Récupération vitesse optimisée
        speed_opt = self.simulator.getAgentVelocity(self.agents[self.master_id])

        return speed_opt.x_, speed_opt.y_

    def show_debug_map(self, fig=None):
        """
        Affiche les obstacles et les robots présents dans le simulateur.
        Pre:
            La figure précédemment crée (None au premier appel)
        Post:
            La figure utilisée
        """
        simulator = self.simulator

        if simulator is None:
            raise RuntimeError("Le simulateur ORCA n'est pas initialisé.")

        # Premier appel, création de la fenêtre
        if fig is None:
            fig, ax = plt.subplots()
            fig.canvas.manager.set_window_title("Debug ORCA")

            # Obstacles
            for vertex_id in range(len(simulator.obstacles_)):
                vertex = simulator.getObstacleVertex(vertex_id)
                next_id = simulator.getNextObstacleVertexNo(vertex_id)
                next_vertex = simulator.getObstacleVertex(next_id)

                ax.plot(
                    [vertex.x_, next_vertex.x_],
                    [vertex.y_, next_vertex.y_],
                    color="dimgray",
                    linewidth=2
                )

            # Robots
            circles = []
            points = []
            velocities = []

            for agent_id in range(simulator.getNumAgents()):
                circle = plt.Circle(
                    (0, 0),
                    simulator.getAgentRadius(agent_id),
                    color="tab:blue",
                    alpha=0.65
                )
                ax.add_patch(circle)
                circles.append(circle)

                point, = ax.plot([], [], ".", color="black", markersize=3)
                points.append(point)

                velocity = ax.quiver(
                    0, 0, 0, 0,
                    angles="xy",
                    scale_units="xy",
                    scale=1,
                    color="tab:red"
                )
                velocities.append(velocity)

            ax.set_aspect("equal", adjustable="box")
            ax.set_xlabel("x (mm)")
            ax.set_ylabel("y (mm)")
            ax.invert_yaxis()
            ax.grid(True, alpha=0.3)

            # Sauvegarde des objets graphiques
            fig.debug_objects = {
                "ax": ax,
                "circles": circles,
                "points": points,
                "velocities": velocities
            }

        # Mise a jour de l'affichage

        objects = fig.debug_objects
        ax = objects["ax"]

        # Ajout des objets graphiques des nouveaux robots
        num_agents = simulator.getNumAgents()
        while len(objects["circles"]) < num_agents:
            agent_id = len(objects["circles"])

            circle = plt.Circle(
                (0, 0),
                simulator.getAgentRadius(agent_id),
                color="tab:blue",
                alpha=0.65
            )
            ax.add_patch(circle)
            objects["circles"].append(circle)

            point, = ax.plot(
                [], [],
                ".",
                color="black",
                markersize=3
            )
            objects["points"].append(point)

            velocity = ax.quiver(
                0, 0, 0, 0,
                angles="xy",
                scale_units="xy",
                scale=1,
                color="tab:red"
            )
            objects["velocities"].append(velocity)

        for agent_id in range(num_agents):
            position = simulator.getAgentPosition(agent_id)
            velocity = simulator.getAgentVelocity(agent_id) * 2 * self.robot_radius / self.robot_max_speed

            objects["circles"][agent_id].center = (
                position.x_,
                position.y_
            )

            objects["points"][agent_id].set_data(
                [position.x_],
                [position.y_]
            )

            objects["velocities"][agent_id].set_offsets([
                [position.x_, position.y_]
            ])

            objects["velocities"][agent_id].set_UVC(
                [velocity.x_],
                [velocity.y_]
            )

        ax.set_title(
            f"État du simulateur ORCA "
            f"(t={simulator.getGlobalTime():.2f} s)"
        )

        fig.canvas.draw_idle()

        return fig
