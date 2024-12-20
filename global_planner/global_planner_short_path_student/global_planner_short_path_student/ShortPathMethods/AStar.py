__author__ = 'Jacques saraydaryan'

from global_planner_short_path_student.ShortPathMethods.AbstractShortPath import AbstractShortPath
import math
import rclpy
from visualization_msgs.msg import MarkerArray


# sys.path.append('../')


class AStar(AbstractShortPath):
    def __init__(self):
        print('')

    def goto(self, source, target, matrix, pub_marker, marker_container):
        prev = {}
        ### TODO
        ###########################################################
        ################### Function Paramters ###################
        ###########################################################
        ### source: coordinate of the robot position source['x'] return the x position, source['y'] return the y position
        ###
        ### target: coordinate of the target position target['x'] return the x position, target['y'] return the y position
        ###
        ### matrix: rescaled map (including obstacles) matrix[i][j] return the value of the cell i,j of the matrix
        ###
        ### elf.MAP_OBSTACLE_VALUE: value of an obstacle into the matrix (-100)
        ###
        ### pub_marker: marker publisher to visualize information into rviz (usage pub_marker.publish(marker_container) )
        ###
        ### marker_container: marker container where where new marker are added as point
        ###
        ###########################################################
        ################### Function Toolboxes ###################
        ###########################################################
        #   # create a visual information
        #   self.createFontierUnitMarker(v, marker_container)
        #
        #    # publish visual information
        #    pub_marker.publish(marker_containers)
        #
        #    # create a visual information
        #    self.createClosedMarker(u, marker_container)
        # Initialisation des dimensions de la carte
        # Initialisation des dimensions de la carte
        rows, cols = len(matrix), len(matrix[0])

        # Initialisation des listes et des scores
        closed_list = set()  # Liste des nœuds déjà explorés
        open_list = [(0, source)]  # Liste des nœuds à explorer, initialisée avec la source
        g_score = [[float('inf')] * cols for _ in range(rows)]  # Coût pour atteindre chaque nœud
        f_score = [[float('inf')] * cols for _ in range(rows)]  # Estimation du coût total (g + h)

        # Initialisation des scores pour la source
        g_score[source['y']][source['x']] = 0
        f_score[source['y']][source['x']] = self.heuristic(source, target)

        while open_list:
            # Extraire le nœud avec le plus petit f_score
            open_list.sort(key=lambda x: x[0])  # Trier par f_score
            _, current = open_list.pop(0)  # Extraire le nœud avec le plus petit f_score

            # Si le nœud courant est la cible, terminer la recherche
            if current['x'] == target['x'] and current['y'] == target['y']:
                return prev

            # Ajouter le nœud courant à la liste fermée
            closed_list.add((current['x'], current['y']))

            # Marquer comme traité dans RViz
            self.createClosedMarkerPt(current, marker_container)
            pub_marker.publish(marker_container)

            # Exploration des voisins
            directions = [
                {'x': 0, 'y': 1},
                {'x': 0, 'y': -1},
                {'x': 1, 'y': 0},
                {'x': -1, 'y': 0}
            ]

            for direction in directions:
                neighbor = {'x': current['x'] + direction['x'], 'y': current['y'] + direction['y']}

                # Vérifier que le voisin est dans les limites
                if not (0 <= neighbor['x'] < cols and 0 <= neighbor['y'] < rows):
                    continue

                # Ignorer les obstacles
                if matrix[neighbor['y']][neighbor['x']] == self.MAP_OBSTACLE_VALUE:
                    continue

                # Si le voisin est déjà exploré, l'ignorer
                if (neighbor['x'], neighbor['y']) in closed_list:
                    continue

                # Calculer le g_score provisoire
                tentative_g_score = g_score[current['y']][current['x']] + 1

                # Si le voisin n'est pas dans open_list, l'ajouter
                if not any(neighbor == n[1] for n in open_list):
                    open_list.append((tentative_g_score + self.heuristic(neighbor, target), neighbor))

                # Si le nouveau g_score n'est pas meilleur, ignorer
                if tentative_g_score >= g_score[neighbor['y']][neighbor['x']]:
                    continue

                # Mettre à jour les scores et le précédent
                prev[str(neighbor['x']) + '_' + str(neighbor['y'])] = str(current['x']) + '_' + str(current['y'])
                g_score[neighbor['y']][neighbor['x']] = tentative_g_score
                f_score[neighbor['y']][neighbor['x']] = tentative_g_score + self.heuristic(neighbor, target)

                # Ajouter à RViz comme frontière
                self.createFontierUnitMarkerPt(neighbor, marker_container)
                pub_marker.publish(marker_container)

        return prev

    def heuristic(self, node, target):
        return math.sqrt((node['x'] - target['x'])**2 + (node['y'] - target['y'])**2)  # Distance euclidienne

