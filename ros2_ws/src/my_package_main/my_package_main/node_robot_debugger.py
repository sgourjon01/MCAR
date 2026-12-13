import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

from .enum import Map

def debugger_thread(node, ROBOT_RADIUS, ROBOT_MAX_SPEED):
    plt.ion()

    fig, ax = plt.subplots()
    fig.canvas.manager.set_window_title("Debug Noeud Robot")

    # Affichage de la carte en arrière-plan
    rows, cols = Map.X, Map.Y

    for i in range(rows):
        for j in range(cols):
            if Map.MAP_TABLE[i][j] == 1:

                square = patches.Rectangle(
                    (i * Map.SIZE, j * Map.SIZE),
                    Map.SIZE,
                    Map.SIZE,
                    facecolor='gray',
                    edgecolor='black',
                    zorder=0
                )

                ax.add_patch(square)

    # Premier cercle : rayon ROBOT_RADIUS
    circle_real = plt.Circle(
        (0, 0),
        ROBOT_RADIUS,
        fill=False,
        color='blue',
        linewidth=2,
        zorder=2
    )
    ax.add_patch(circle_real)

    # Deuxième cercle : rayon 2 * ROBOT_RADIUS
    circle_holonom = plt.Circle(
        (0, 0),
        2 * ROBOT_RADIUS,
        fill=False,
        color='orange',
        linewidth=2,
        linestyle='--',
        zorder=2
    )
    ax.add_patch(circle_holonom)

    # Trait représentant l'orientation
    orientation_line, = ax.plot([], [], 'b-', linewidth=2, zorder=3)

    # Vecteur vitesse
    velocity_vector = ax.quiver(
        0, 0, 0, 0,
        angles='xy',
        scale_units='xy',
        scale=1,
        color='red',
        zorder=4
    )

    # Points de passages
    waypoints_point, = ax.plot([], [], 'ro--', zorder=3)

    ax.set_xlabel("X [mm]")
    ax.set_ylabel("Y [mm]")
    ax.set_title("Position et orientation du robot " + str(node.robot_id))
    ax.grid()
    ax.invert_yaxis()
    ax.set_aspect('equal', adjustable='box')

    fig_orca = None

    while plt.fignum_exists(fig.number):

        x = float(node.pose.x)
        y = float(node.pose.y)
        X = float(node.pose.X)
        Y = float(node.pose.Y)
        theta = float(node.pose.theta)

        # Mise à jour des cercles
        circle_real.center = (x, y)
        circle_holonom.center = (X, Y)

        # Vecteur d'orientation
        x_end = x + ROBOT_RADIUS * np.cos(theta)
        y_end = y + ROBOT_RADIUS * np.sin(theta)

        orientation_line.set_data(
            [x, x_end],
            [y, y_end]
        )

        # Mise à jour du vecteur vitesse
        X_dot = float(node.pose.X_dot)
        Y_dot = float(node.pose.Y_dot)
        
        speed = np.array((X_dot, Y_dot))
        speed *= 4*ROBOT_RADIUS / ROBOT_MAX_SPEED

        velocity_vector.set_offsets([[X, Y]])
        velocity_vector.set_UVC([speed[0]], [speed[1]])

        # Points de passages
        x_list = [val[0] for val in node.waypoints]
        y_list = [val[1] for val in node.waypoints]
        waypoints_point.set_data(x_list, y_list)

        fig.canvas.draw_idle()
        fig.canvas.flush_events()

        plt.pause(0.05)

        fig_orca = node.orca.show_debug_map(fig_orca)

    plt.close(fig)
