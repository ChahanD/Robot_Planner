# Compte Rendu du TP : Développement d'un Planificateur Local

**Information importante :** Notre README principal est le `README1.md`, qui contient les informations générales sur le projet. Ce fichier `local.md` contient seulement le compte rendu spécifique au développement du planificateur local. 

## Introduction

Le but de ce TP était de développer un planificateur local pour un robot à base différentielle. Le code initial fourni contenait des sections incomplètes (`#TODO`) que nous avons dû compléter pour permettre au robot de naviguer efficacement vers ses objectifs tout en évitant les obstacles.

## Étapes du développement

### 1. **Complétion des abonnements (Subscribers)**

Dans cette partie, nous avons complété les abonnements aux topics `/odom` et `/scan` pour extraire les données de position et d'orientation du robot, ainsi que les distances des obstacles détectés par le lidar.

#### Callback `odom_callback`
**Code ajouté/modifié :**
```python
position = odom.pose.pose.position
orientation = odom.pose.pose.orientation
_, _, yaw = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
self.curPose2D.x = position.x
self.curPose2D.y = position.y
self.curPose2D.theta = yaw
```

- **Objectif** : Extraire les coordonnées actuelles du robot (`x`, `y`, `theta`) depuis les messages `/odom` pour les utiliser dans le calcul des distances et angles vers les objectifs.
- On utilise **`euler_from_quaternion`** car es données d'orientation dans ROS sont fournies sous forme de quaternions, mais nous avons besoin de l'angle de rotation autour de l'axe `z` (en radians). La méthode `euler_from_quaternion` permet cette conversion.
- Les valeurs `self.curPose2D.x`, `self.curPose2D.y`, et `self.curPose2D.theta` seront utilisées dans le calcul de trajectoire et la prise de décision pour la navigation.

#### Callback `scan_callback`
**Code ajouté/modifié :**
```python
self.isObstacle = False
for distance in scan.ranges:
    if distance < self.Obstacle_range:
        self.isObstacle = True
        self.get_logger().info("Obstacle detected at %.2f m" % distance)
        break
```

- **Objectif** : Détecter si un obstacle est présent dans le champ de vision du lidar (LaserScan) et mettre à jour le flag `self.isObstacle`.
- On utilise une boucle car les distances des obstacles sont retournées sous forme de liste (`scan.ranges`), où chaque élément correspond à une mesure angulaire. Une boucle vérifie si une distance est inférieure à `self.Obstacle_range`.
- On ajoute des logs pour surveiller les obstacles détectés, facilitant le débogage et la compréhension du comportement du robot.

---

### 2. **Service `/goalService`**

Pour ce service, nous avons pas ajouté de code, mais nous avons utilisé le code fourni tel quel car il répondait déjà aux exigences du service.

**Code utilisé tel quel :**
```python
self.add_pose_2d_to_path(request.goal_pose2d, True)
self.get_logger().info("Goal to x = %.2f    y = %.2f" % (request.goal_pose2d.x, request.goal_pose2d.y))
response.possible.data = not self.isObstacle
return response
```

- **Objectif** : Ajouter un waypoint unique à la liste des objectifs (`self.pathPoses`) si aucun obstacle n'est détecté.
- On vérifie les obstacles avec `not self.isObstacle` pour s'assurer que le robot peut atteindre l'objectif sans risque. Le service retourne `False` (`response.possible.data`) si un obstacle est présent, assurant que le robot ne tente pas d'atteindre un objectif non faisable.

---

### 3. **Service `/pathService`**

Le professeur avait déjà fourni le code pour ce service, qui permet d'ajouter une trajectoire complète (liste de waypoints) au planificateur local. Nous avons utilisé le code tel quel car il répondait déjà aux exigences du service.

**Code utilisé tel quel :**
```python
transform = self.tf_buffer.lookup_transform("odom", request.path_to_goal.header.frame_id, self.get_clock().now(), rclpy.time.Duration(seconds=10))
for pose_stamp in request.path_to_goal.poses:
    pose_stamp.pose = do_transform_pose(pose_stamp.pose, transform)
    self.pathPoses.append(pose_stamp)
```

- **Objectif** : Ajouter une trajectoire entière (liste de waypoints) tout en s'assurant que les coordonnées des waypoints soient dans le même référentiel que le robot (`/odom`).
- On utilise `do_transform_pose` car les waypoints fournis dans la requête sont définis dans un référentiel arbitraire (`frame_id`). La fonction `do_transform_pose` applique la transformation nécessaire pour les convertir dans le référentiel `/odom`, utilisé par le robot.
- Si la transformation échoue (par exemple, référentiel inexistant), le service retourne `False` pour indiquer l'échec.

---

### 4. **Calculs de distances et d'angles**

Il est essentiel de calculer la distance et l'angle entre le robot et le waypoint actuel pour déterminer les commandes de vitesse appropriées. Nous avons ajouté ces calculs dans la méthode `compute_dist_angle`.

#### Méthode `compute_dist_angle`
**Code ajouté/modifié :**
```python
target = self.pathPoses[0].pose.position
distCurTarget = sqrt((target.x - self.curPose2D.x) ** 2 + (target.y - self.curPose2D.y) ** 2)
angleToTarget = atan2(target.y - self.curPose2D.y, target.x - self.curPose2D.x)
angle = self.shortest_angle_diff(angleToTarget, self.curPose2D.theta)
```

- **Objectif** : Calculer la distance euclidienne et l'angle entre le robot et le waypoint actuel.
- On utilise `atan2` car cette fonction retourne l'angle entre deux points dans le plan, garantissant des calculs corrects même si les coordonnées des points sont négatives.
- **Utilité** : Ces valeurs sont essentielles pour déterminer les commandes de vitesse du robot.

---

### 5. **Machine d'états et gestion des séquences**

Dans cette partie, nous avons ajouté une machine d'états pour gérer les transitions entre les waypoints et les états finaux. Cela est important pour garantir que le robot atteint correctement chaque waypoint et ajuste son orientation finale.

#### Méthode `path_sequencer`

**Code ajouté/modifié :**
```python
if (dist < self.Waypoint_eps) and len(self.pathPoses) > 1:
    del self.pathPoses[0]
    self.get_logger().info("# New goal : x=%f ; y=%f"  % (self.pathPoses[0].pose.position.x, self.pathPoses[0].pose.position.y))
    return "New Goal"

elif (dist < self.Destination_eps) and len(self.pathPoses) == 1:
    if fabs(finalOrientation) >= self.Angle_eps:
        state = "Last Goal position Reached"  
    else:
        state = "Last Goal pose (position + orientation) Reached"  
    self.get_logger().info("# %s : X = %.2f ; Y = %.2f "  % (state, self.pathPoses[0].pose.position.x, self.pathPoses[0].pose.position.y))
    return state

return "Reach in progress"
```

- **Objectif** : Gérer les transitions entre les états du robot (atteindre un waypoint, passer au suivant, ou ajuster l'orientation finale).
- On supprime un waypoint (`del self.pathPoses[0]`) car une fois un waypoint atteint, il est retiré de la liste pour passer au suivant.
- Les seuils (`Waypoint_eps`, `Destination_eps`, et `Angle_eps`) définissent les conditions pour changer d'état.

---

### 6. **Calcul des vitesses**

Dans cette partie on a du modifier le `twist.angular.z` avec une saturation pour éviter des mouvements brusques et un gain proportionnel pour ajuster l'angle. On a aussi ajouté une condition pour arrêter le robot si un obstacle est détecté.

#### Méthode `compute_velocity`

**Code ajouté/modifié :**
```python
twist.angular.z = max(-self.Sat_angular, min(angle * self.K_angular, self.Sat_angular))

if fabs(angle) < self.Angle_to_allow_linear:
    if goalState == "New Goal" or goalState == "Reach in progress":  
        if self.isObstacle:
            twist.linear.x = 0.0
        else:
            twist.linear.x = min(dist * self.K_linear, self.Sat_linear)   

if goalState == "Last Goal pose (position + orientation) Reached": 
    twist.angular.z = 0.0
``` 

- **Objectif** : Générer des commandes en vitesse linéaire et angulaire pour guider le robot.
- Il est important de limiter les vitesse car les valeurs calculées sont saturées (`Sat_linear`, `Sat_angular`) pour éviter des mouvements brusques, garantissant une navigation fluide.
- **Arrêt en cas d'obstacle** : La vitesse linéaire est mise à zéro si un obstacle est détecté (`self.isObstacle`).

---

### 7. **Planification locale**

#### Méthode `local_planning`

Dans cette partie, nous avons simplement ajouté la logique pour gérer les transitions d'état et publier les commandes de vitesse. 

**Code ajouté/modifié :**

```python
if goalState == "New Goal":        
    (dist, angle) = self.compute_dist_angle()
elif goalState == "Last Goal position Reached" or goalState == "Last Goal pose (position + orientation) Reached":           
    angle = finalOrientation
```

- **Objectif** : Implémenter la boucle principale du planificateur local.
- **Étapes** :
  1. Calculer la distance et l'angle vers le waypoint.
  2. Gérer les transitions d'état.
  3. Publier les commandes de vitesse.

## Conclusion

Grâce à ces modifications, le planificateur local est capable :
1. De suivre des trajectoires complexes.
2. D'éviter les obstacles détectés par le lidar.
3. D'ajuster son orientation pour atteindre la position et l'orientation finales.

Les commandes de vitesse sont calculées en fonction de la distance et de l'angle vers le waypoint actuel, garantissant une navigation précise et fluide. Le robot peut ainsi atteindre ses objectifs tout en évitant les obstacles, ce qui est essentiel pour une navigation autonome réussie.