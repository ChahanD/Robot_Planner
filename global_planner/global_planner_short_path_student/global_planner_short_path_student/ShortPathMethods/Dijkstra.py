__author__ = 'Jacques saraydaryan'

from global_planner_short_path_student.ShortPathMethods.AbstractShortPath import AbstractShortPath
from visualization_msgs.msg import MarkerArray
import math
import rclpy
import heapq
import time


# import sys
# sys.path.append('../')


class Dijsktra(AbstractShortPath):
    SLEEP_TIME_BEFORE_NEXT_ITERATION = 0.01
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
        #    pub_marker.publish(marker_container)
        #
        #    # create a visual information
        #    self.createClosedMarker(u, marker_container)

        prev = {} #Initialisation du dictionnaire des précédences

        # Initialisation de la carte des distances et de la file de priorité
        rows, cols = len(matrix), len(matrix[0]) #Dimensions de la grille (nombre de lignes et de colonnes)
        distance = [[float('inf')] * cols for _ in range(rows)]  #  Matrice 2D pour enregistrer la distance minimale depuis la source jusqu'à chaque nœud. float('inf') pour indiquer qu'aucune distance n'est encore calculée
        distance[source['y']][source['x']] = 0  # La distance à la source est 0

        # Initialisation de la file de priorité
        pq = []  #File de priorité contenant les nœuds à explorer, Chaque élément est une paire (distance, (x, y))
        heapq.heappush(pq, (0, (int(source['x']), int(source['y'])))) #Ajoute le nœud source avec une distance de 0.

        # Liste des déplacements possibles pour explorer les voisins (haut, bas, gauche, droite)
        directions = [
            {'x': 0, 'y': 1},
            {'x': 0, 'y': -1},
            {'x': 1, 'y': 0},
            {'x': -1, 'y': 0}
        ]

        while pq: # Continue tant que la file de priorité pq n'est pas vide.
            # Extraire le noeud avec la plus petite distance dans la file de priorité
            current_dist, (u_x, u_y) = heapq.heappop(pq) #heapq.heappop : Récupère le nœud avec la plus petite distance de la file de priorité.
            print(f"Extracted from priority queue: u_x={u_x}, u_y={u_y}")  # Débogage
            u = {'x': int(u_x), 'y': int(u_y)}  # u : Dictionnaire représentant le nœud courant, converti en entier pour éviter les erreurs.

            # Ignorer les noeuds déjà visités avec un chemin plus court
            if current_dist > distance[u['y']][u['x']]:
                continue

            # Marquer le noeud comme traité dans la visualisation
            self.createClosedMarkerPt(u, marker_container) #createClosedMarkerPt : Ajoute un marqueur pour indiquer que ce nœud est traité.
            pub_marker.publish(marker_container) #pub_marker.publish : Publie les marqueurs dans RViz.

            # Si le noeud courant est la cible, arrêter la recherche
            if u['x'] == target['x'] and u['y'] == target['y']:
                break

            # Exploration des voisins
            for direction in directions:
                #Pour chaque direction, calcule les coordonnées du voisin potentiel v
                v = {'x': int(u['x'] + direction['x']), 'y': int(u['y'] + direction['y'])}  # Conversion explicite en int

                # Vérifier que le voisin est dans les limites de la carte
                if 0 <= v['x'] < cols and 0 <= v['y'] < rows:
                    # Ignorer les obstacles
                    if matrix[v['y']][v['x']] == self.MAP_OBSTACLE_VALUE:
                        continue

                    # Calculer la distance provisoire
                    new_dist = current_dist + 1 #Calcule la distance pour atteindre le voisin (dans ce cas, chaque déplacement coûte 1)

                    # Si une distance plus courte est trouvée, mettre à jour
                    if new_dist < distance[v['y']][v['x']]:
                        distance[v['y']][v['x']] = new_dist #Mise à jour de la distance minimale
                        prev[str(v['x']) + '_' + str(v['y'])] = str(u['x']) + '_' + str(u['y']) #Mise à jour du dictionnaire des précédences

                        # Ajouter le voisin à la file de priorité
                        heapq.heappush(pq, (new_dist, (v['x'], v['y']))) 
                        # Marquer le voisin comme faisant partie de la frontière dans la visualisation
                        self.createFontierUnitMarkerPt(v, marker_container)
                        pub_marker.publish(marker_container)
            # wait before next iteration
            time.sleep(self.SLEEP_TIME_BEFORE_NEXT_ITERATION)

        return prev

    
        ###
        ### prev:  disctionary holding node precedence
        ### CAUTION prev dictionary has to be completed as follow:
        ###
        ### prev[str(v['x']) + '_' + str(v['y'])] = str(u['x']) + '_' + str(u['y'])
        ###
        ### where v['x'] return the x position of the node v in the resized map
        ### where v['y'] return the y position of the node v in the resized map

