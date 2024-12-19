#!/usr/bin/env python3

__author__ = 'Raphael LEBER'

import rclpy
from rclpy.node import Node
import tf2_ros
from tf2_ros import Buffer
from tf2_geometry_msgs import do_transform_pose
from geometry_msgs.msg import Twist, Point, PoseStamped, Pose2D
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from math import fabs, sqrt, atan2, pi, fmod

from copy import deepcopy

from tf_transformations import euler_from_quaternion
from tf_transformations import quaternion_from_euler
from local_planner_srvs.srv import LocalGoal
from local_planner_srvs.srv import PathToGoal

class LocalPlanner(Node):
    """
        A very simplistic local planner !!!

        Move from one waypoint to another. Stop if an obstacle is detected
        pathPoses attribute contains a list of waypoints

        Subscribe (inputs):
            - laser scan
            - odom

        Publish (output)
            - robot velocity

        Service:        
            pathPoses attribute can be filled in with: 
                - goalService for a single waypoint
                - pathService for a full path
    """

    pathPoses = []          # List of WayPoints. The current target is at index 0
    curPose2D = Pose2D()    # Current pose (x, y theta) of the robot
    isObstacle = False      # Boolean information of obstable

    def __init__(self):
        super().__init__('local_planner_node')
        # init params
       

        # Retrieve parameters with default values
        self.declare_parameters(
            namespace='',
            parameters=[
                ('K_LINEAR', 1.0),
                ('K_ANGULAR', 4.0),
                ('SAT_LINEAR', 2.0),
                ('SAT_ANGULAR', (3.14159265359 / 2.0)),
                ('OBSTACLE_RANGE', 0.),
                ('ANGLE_TO_ALLOW_LINEAR', 0.2),
                ('WAYPOINT_EPS', 0.16),
                ('DESTINATION_EPS', 0.003),
                ('ANGLE_EPS', 0.2)
            ]
        )

        # Proportionnal coefficient for linear velocity
        self.K_linear = self.get_parameter('K_LINEAR').get_parameter_value().double_value or 1.0
        # Proportionnal coefficient for angular velocity
        self.K_angular = self.get_parameter('K_ANGULAR').get_parameter_value().double_value or 4.0
        # Max linear velocity
        self.Sat_linear = self.get_parameter('SAT_LINEAR').get_parameter_value().double_value or 2.0
        # Max angular velocity
        self.Sat_angular = self.get_parameter('SAT_ANGULAR').get_parameter_value().double_value or (3.14159265359 / 2.0)  # Approximation of pi
        # Distance below which we consider an obstacle
        self.Obstacle_range = self.get_parameter('OBSTACLE_RANGE').get_parameter_value().double_value or 0.5
        # Above this value: angular control only. Below this value: angular and linear control together
        self.Angle_to_allow_linear = self.get_parameter('ANGLE_TO_ALLOW_LINEAR').get_parameter_value().double_value or 0.2
        # Euclidian distance error to a waypoint allowing to move to a new waypoint
        self.Waypoint_eps = self.get_parameter('WAYPOINT_EPS').get_parameter_value().double_value or 0.16
        # Euclidian distance error to the final waypoint below which we consider the position reached
        self.Destination_eps = self.get_parameter('DESTINATION_EPS').get_parameter_value().double_value or 0.003
        # Angular error below which we consider the final orientation reached
        self.Angle_eps = self.get_parameter('ANGLE_EPS').get_parameter_value().double_value or 0.2
       

        # tf2_ros transform listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ------------------#
        #--- Subscribers ---#
        #-------------------#
        # get odometry
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        # get laser scan
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.isObstacle = False

        # ------------------#
        # --- Publisher ---#
        # ------------------#
        # velocity command
        self.velocity_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ------------------#
        # ---- Services ----#
        # ------------------#
        self.goal_service = self.create_service(LocalGoal, 'goalService', self.goal_service_callback)
        self.path_service = self.create_service(PathToGoal, 'pathService', self.path_service_callback)

        # LOCAL PLANNING
        timer_period = 0.05  # 20Hz
        self.create_timer(timer_period, self.local_planning)

    #******************************************************************************************
    #*********************************   SUBSCRIBERS CALLBACK   ********************************
    #******************************************************************************************

    def odom_callback(self, odom):
        """
        Objectif : Mettre à jour la position et l'orientation actuelle du robot en coordonnée (x, y, θ) à partir des données d'odométrie.
        Extraire les informations de position (x, y) depuis odom.pose.pose.position.
        Convertir l'orientation quaternion en angles d'Euler à l'aide de euler_from_quaternion pour obtenir l'angle de lacet (yaw), utilisé comme θ.
        Assigner les valeurs à l'objet self.curPose2D.
        """
        
        #TODO for students : Fill in self.curPose2D (help : use euler_from_quaternion)

        position = odom.pose.pose.position # Get the position
        orientation = odom.pose.pose.orientation # Get the orientation
        # self.curPose2D.x = position.x
        # self.curPose2D.y = position.y
        # self.curPose2D.theta = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])[2]
        _, _, yaw = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w]) # Get the yaw angle
        self.curPose2D.x = position.x # Set the x position
        self.curPose2D.y = position.y # Set the y position
        self.curPose2D.theta = yaw # Set the yaw angle

    def scan_callback(self, scan):
        """
        Objectif : Détecter si un obstacle est présent dans une plage définie (distance < self.Obstacle_range).
        Approche :
            Réinitialiser self.isObstacle à False au début de la méthode.
            Parcourir la liste des distances fournies par le capteur laser (scan.ranges).
            Si une distance est inférieure à self.Obstacle_range, définir self.isObstacle à True et consigner un message dans le journal.
        """        

        # Réinitialise le drapeau indiquant la présence d'un obstacle à "False"
        self.isObstacle = False 

        # Parcours de toutes les distances mesurées par le capteur laser
        for distance in scan.ranges:
            # Vérifie si la distance mesurée est inférieure à la distance seuil définie par `self.Obstacle_range`
            if distance < self.Obstacle_range:
                # Si une distance est en dessous du seuil, un obstacle est détecté
                self.isObstacle = True
                
                # Ajoute un message dans le journal pour signaler la détection de l'obstacle, avec la distance correspondante
                self.get_logger().info("Obstacle détecté à %.2f m" % distance)
                
                # Arrête la boucle dès qu'un obstacle est trouvé pour éviter des calculs inutiles
                break
                
    #******************************************************************************************
    #**************************************   SERVICES   **************************************
    #******************************************************************************************

    def goal_service_callback(self, request, response):
        """
            ROS Service method 
            Add the pose in arg req to the path (self.pathPoses) if no obstacles are seen
            Return std_msgs/Bool at True
        """
        self.add_pose_2d_to_path(request.goal_pose2d, True)
        self.get_logger().info("Goal to x = %.2f    y = %.2f"  % (request.goal_pose2d.x, request.goal_pose2d.y))
        response.possible.data = not self.isObstacle
        return response

    def path_service_callback(self, request, response):
        """
        Objectif : Ajouter un chemin (liste de poses) transformé en coordonnées de la base du robot (odom).
        Approche :
            Effacer le chemin précédent (self.pathPoses.clear()).
            Récupérer la transformation entre odom et le frame donné dans la requête via self.tf_buffer.lookup_transform.
            Parcourir les poses reçues et transformer chacune avec do_transform_pose.
            Ajouter les poses transformées à self.pathPoses.
            Gérer les exceptions potentielles et retourner l'état (True ou False).
        """           
        # Efface le chemin précédent (remise à zéro de la liste des poses)
        self.pathPoses.clear()
        try:
            # Recherche de la transformation entre le repère "odom" et le frame spécifié dans la requête
            # Le délai maximum pour obtenir la transformation est de 10 secondes
            transform = self.tf_buffer.lookup_transform(
                "odom",
                request.path_to_goal.header.frame_id,
                self.get_clock().now(),
                rclpy.time.Duration(seconds=10)
            )
            # Parcours de chaque pose du chemin fourni dans la requête
            for pose_stamp in request.path_to_goal.poses:
                # Applique la transformation obtenue à chaque pose à l'aide de la méthode `do_transform_pose`
                # Cela permet de transformer la pose dans le repère "odom"
                pose_stamp.pose = do_transform_pose(pose_stamp.pose, transform)
                # Ajoute la pose transformée à la liste des poses du chemin
                self.pathPoses.append(pose_stamp)
            # Journalise le nombre de poses ajoutées au nouveau chemin
            self.get_logger().info("### Nouveau chemin avec %d poses" % len(self.pathPoses))
            # Indique que le traitement s'est bien déroulé
            response.success.data = True
        except Exception as err:
            # Capture et journalise toute erreur survenue (par exemple, si la transformation échoue)
            self.get_logger().info(str(err))
            # Indique que le traitement a échoué
            response.success.data = False
            
        return response


    #******************************************************************************************
    #**********************************   GOALS COMPUTATION   *********************************
    #******************************************************************************************

    def shortest_angle_diff(self, th1, th2):
        """
            Returns the shortest angle between 2 angles in the trigonometric circle
        """        
        anglediff = fmod((th1 - th2), 2*pi)

        if anglediff < 0.0:
            if fabs(anglediff) > (2*pi + anglediff):
                anglediff = 2*pi + anglediff
        else:
            if anglediff > fabs(anglediff - 2*pi):
                anglediff = anglediff - 2*pi

        return anglediff

    def add_pose_2d_to_path(self, p, clear):
        """
            Add a pose p (type Pose2D) in the Path (self.pathPoses) to follow
            Argument clear (type bool) clears the existing Path (self.pathPoses) when set to true
        """   
        ps = PoseStamped()
        q = quaternion_from_euler(0.0, 0.0, p.theta)
        ps.header.frame_id = "odom"
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = p.x
        ps.pose.position.y = p.y
        ps.pose.orientation.x = q[0]
        ps.pose.orientation.y = q[1]
        ps.pose.orientation.z = q[2]
        ps.pose.orientation.w = q[3]   

        if clear:
            self.pathPoses.clear()
        self.pathPoses.append(ps)

    def compute_dist_angle(self):
        """
        Objectif : Calculer la distance et l'angle au waypoint cible.
        Approche :
            Si des waypoints existent, calculer la distance euclidienne entre la position actuelle du robot et la cible.
            Utiliser atan2 pour déterminer l'angle à la cible.
            Calculer l'écart d'angle le plus court entre l'orientation actuelle du robot et la direction du waypoint cible en appelant shortest_angle_diff.
            Retourner la distance et l'angle.
        """           
        if len(self.pathPoses) > 0:
            target = self.pathPoses[0].pose.position
            distCurTarget = sqrt((target.x - self.curPose2D.x)**2 + (target.y - self.curPose2D.y)**2)
            angleToTarget = atan2(target.y - self.curPose2D.y, target.x - self.curPose2D.x)
            angle = self.shortest_angle_diff(angleToTarget, self.curPose2D.theta)
            
    
            #TODO for students : calculate distCurTarget and angle. To compute shortest angle use method shortestAngleDiff defined before


            return (distCurTarget, angle) # Return distance and angle
        else:
            return (0, 0) # Return 0 if no target

    def compute_final_orientation(self):
        """
        Objectif : Déterminer l'écart angulaire final entre l'orientation actuelle du robot et celle spécifiée pour le dernier waypoint.
        Approche :
            Extraire l'orientation quaternion du dernier waypoint et la convertir en angles d'Euler pour obtenir θ_final.
            Utiliser shortest_angle_diff pour calculer l'écart avec l'orientation actuelle du robot.
            Retourner cet écart.
        """
        if len(self.pathPoses) > 0:
            #TODO for students : calculate angle . To compute shortest angle use method shortestAngleDiff defined before
            #récupération orientation du dernier waypoint 
            # Récupère l'orientation du dernier waypoint de la liste des poses (`self.pathPoses`)
            final_pose = self.pathPoses[-1].pose.orientation
            
            # Convertit l'orientation quaternion du dernier waypoint en angles d'Euler (roll, pitch, yaw)
            # Seul le yaw (orientation sur le plan horizontal) nous intéresse ici
            _, _, target_yaw = euler_from_quaternion([final_pose.x, final_pose.y, final_pose.z, final_pose.w])
            
            # Calcule la différence angulaire minimale entre l'orientation cible (yaw du waypoint) et l'orientation actuelle du robot
            angle = self.shortest_angle_diff(target_yaw, self.curPose2D.theta)

            # Retourne l'écart angulaire calculé
            return angle       
        else:
            # Si aucune pose n'est disponible (liste vide), retourne un écart nul
            return 0

    def path_sequencer(self, dist, angle, finalOrientation):
        """
        Objectif : Déterminer l'état courant de la séquence de cheminement entre plusieurs états :
            New Goal : Nouveau waypoint atteint, passer au suivant.
            Reach in progress : Le robot se dirige vers un waypoint intermédiaire.
            Last Goal position Reached : Le robot a atteint la position finale.
            Last Goal pose (position + orientation) Reached : Le robot a atteint la position et l'orientation finales.
        Approche :
            Si la distance au waypoint actuel est inférieure à Waypoint_eps, supprimer le waypoint courant et retourner New Goal.
            Si la distance au dernier waypoint est inférieure à Destination_eps, vérifier si l'orientation finale est atteinte (fabs(finalOrientation) < Angle_eps) pour retourner le bon état final.
            Sinon, retourner Reach in progress.
    """
        # Vérifie si la distance au waypoint actuel est inférieure au seuil de proximité (`Waypoint_eps`)
        # et si plusieurs waypoints restent à atteindre (longueur de `self.pathPoses` > 1)
        if (dist < self.Waypoint_eps) and len(self.pathPoses) > 1:
            # Supprime le waypoint actuel, car il est considéré comme atteint
            del self.pathPoses[0]

            # Log l'information du nouveau waypoint à atteindre (coordonnées x et y)
            self.get_logger().info("# Nouveau goal : x=%f ; y=%f" % (self.pathPoses[0].pose.position.x, self.pathPoses[0].pose.position.y))

            # Retourne l'état indiquant qu'un nouveau waypoint est prêt à être poursuivi
            return "New Goal"

        # Vérifie si la distance au dernier waypoint est inférieure au seuil final (`Destination_eps`)
        # et s'il ne reste qu'un seul waypoint (longueur de `self.pathPoses` == 1)
        elif (dist < self.Destination_eps) and len(self.pathPoses) == 1:
            # Si l'écart angulaire avec l'orientation finale est supérieur au seuil (`Angle_eps`),
            # le robot n'a atteint que la position finale sans avoir encore ajusté son orientation
            if fabs(finalOrientation) >= self.Angle_eps:
                state = "Last Goal position Reached"  # État correspondant à une position finale atteinte sans orientation finale ajustée
            else:
                state = "Last Goal pose (position + orientation) Reached"  # État correspondant à une position et une orientation finales atteintes

            # Log l'état atteint avec les coordonnées x et y du waypoint
            self.get_logger().info("# %s : X = %.2f ; Y = %.2f " % (state, self.pathPoses[0].pose.position.x, self.pathPoses[0].pose.position.y))

            # Retourne l'état approprié
            return state

        # Si aucune des conditions ci-dessus n'est remplie, le robot est encore en train d'approcher un waypoint
        return "Reach in progress"


    def compute_velocity(self, dist, angle, goalState):
        """
        Objectif : Générer les consignes de vitesse linéaire et angulaire en fonction de la distance, de l'angle au waypoint, et de l'état courant.
        Approche :
            Calculer la vitesse angulaire proportionnelle à angle avec une saturation (Sat_angular).
            Si l'angle est inférieur à Angle_to_allow_linear, permettre un contrôle linéaire. Sinon, le robot tourne sur place.
            Si un obstacle est détecté, la vitesse linéaire est mise à 0.
            Si l'état final est atteint, mettre la vitesse angulaire à 0.
        """
        # Initialise un objet Twist pour définir les commandes de vitesse linéaire et angulaire
        twist = Twist()

        # Calcule la vitesse angulaire proportionnelle à l'écart angulaire (`angle`) avec saturation
        # Applique les gains (K_angular) et limite la vitesse à la saturation maximale (Sat_angular)
        twist.angular.z = max(-self.Sat_angular, min(angle * self.K_angular, self.Sat_angular))
        
        # Si l'écart angulaire est inférieur au seuil défini (`Angle_to_allow_linear`),
        # le robot peut avancer tout en ajustant son orientation
        if fabs(angle) < self.Angle_to_allow_linear:
            # Vérifie si l'état courant correspond à un waypoint intermédiaire ou un nouveau waypoint
            if goalState == "New Goal" or goalState == "Reach in progress":
                # Si un obstacle est détecté, la vitesse linéaire est mise à zéro pour arrêter le robot
                if self.isObstacle:
                    twist.linear.x = 0.0
                else:
                    # Calcule la vitesse linéaire proportionnelle à la distance avec saturation
                    twist.linear.x = min(dist * self.K_linear, self.Sat_linear)   

        # Si l'état courant correspond à l'atteinte de la position et de l'orientation finales,
        # la vitesse angulaire est mise à zéro (le robot n'a plus besoin de tourner)
        if goalState == "Last Goal pose (position + orientation) Reached":
            twist.angular.z = 0.0

        # Retourne la commande Twist générée
        return twist


    def local_planning(self):
        """
        Objectif : Contrôler l'ensemble du processus de planification locale à 20 Hz.
        Approche :
            Calculer la distance et l'angle au waypoint courant.
            Si le robot est sur le dernier waypoint, calculer l'orientation finale.
            Déterminer l'état de la séquence à l'aide de path_sequencer.
            Ajuster la distance et l'angle si l'état change.
            Calculer la vitesse à l'aide de compute_velocity et publier cette consigne.
        """
        # Calcule la distance et l'angle par rapport au waypoint courant
        (dist, angle) = self.compute_dist_angle()

        # Si le robot est sur le dernier waypoint de la liste, on calcule l'orientation finale cible
        if len(self.pathPoses) == 1:  
            finalOrientation = self.compute_final_orientation()
        else:
            # Sinon, aucune orientation finale n'est à prendre en compte
            finalOrientation = 0.0

        # Détermine l'état courant du robot en fonction de la distance, de l'angle et de l'orientation finale
        goalState = self.path_sequencer(dist, angle, finalOrientation)

        # Si un nouveau waypoint doit être atteint, recalculer la distance et l'angle
        if goalState == "New Goal":
            (dist, angle) = self.compute_dist_angle()

        # Si la position finale est atteinte mais pas encore l'orientation finale,
        # ou si la position et l'orientation finales sont atteintes,
        # ajuster uniquement l'angle à corriger
        elif goalState == "Last Goal position Reached" or goalState == "Last Goal pose (position + orientation) Reached":
            angle = finalOrientation

        # Calcule la commande de vitesse en fonction de la distance, de l'angle et de l'état courant
        twist = self.compute_velocity(dist, angle, goalState)

        # Publie la commande de vitesse calculée sur le topic correspondant
        self.velocity_pub.publish(twist)




def main(args=None):
    rclpy.init(args=args)
    local_planner = LocalPlanner()
    rclpy.spin(local_planner)
    local_planner.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
