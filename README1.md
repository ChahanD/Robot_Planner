# Projet : Local Planner et Global Planner

### Étudiants:
- **Donikian** Chahan
- **Esmilaire** Alice 

## Introduction

Ce projet s'inscrit dans le cadre des travaux pratiques du module sur la Robotique mobile. L'objectif était de développer un **Global Planner** et un **Local Planner** pour un robot à base différentielle dans un environnement simulé. Nous avons utilisé le simulateur **Stage** et travaillé au sein de conteneurs Docker pour garantir un environnement uniforme.

Le projet se découpe en plusieurs étapes principales, incluant la création des deux planificateurs de manière indépendante (validés en séance), puis leur intégration (non validé en séance).

Tout notre code est disponible dans la branche `ros2_student` de notre dépôt GitLab : S1_G6_ESMILAIRE_DONIKIAN.

## Déroulement du Projet

### 1. Global Planner (Validé à la dernière séance de TP)

Le Global Planner a été conçu pour calculer des chemins optimaux entre deux points sur une carte en utilisant divers algorithmes (comme A*, Dijkstra, etc.). Voici les tâches accomplies :
- **Algorithmes implémentés :** A*, Dijkstra, et autres méthodes.
- **Fonctionnalités clés :**
  - Gonflement des obstacles en fonction du rayon du robot.
  - Personnalisation des paramètres tels que la méthode de planification ou la résolution de la grille.
  - Visualisation des chemins sur Rviz via des marqueurs.
- **Évaluation :** Fonctionnalité testée correctement lors de la dernière séance de TP. 

Voici les fichiers que nous avons modifiés :
- `ShortPathMng.py`
- À l'intérieur du dossier `ShortPathMethods`:
  - `AStar.py`
  - `Dijkstra.py`

### 2. Local Planner (Validé à la dernière séance de TP)

Le Local Planner a été développé pour piloter le robot de manière réactive et sécurisée en fonction des obstacles détectés en temps réel. Voici les étapes réalisées :
- **Entrées :** 
  - Données des capteurs `/scan` (lidar) et `/odom` (odométrie).
  - Ordres reçus via les services `/goalService` et `/pathService`.
- **Sortie :** Commandes de vitesse sur le topic `/cmd_vel`.
- **Évaluation :** Fonctionnalité validée indépendamment avec des tests sur les services mentionnés.

Voici le fichier que nous avons modifié :
- `local_planner.py`

#### Informations supplémentaires : 
Nous avions déjà fait un README pour l'explication du code du local (lors de la séance) planner dans le fichier local.md, nous l'avons donc laissé tel quel.

### 3. Intégration Global Planner - Local Planner (Non validé à la dernière séance de TP)

Cette intégration n'a pas été évaluée lors de la dernière séance de TP. Nous avons donc travaillé sur cette partie afin de garantir son bon fonctionnement.

Une fois les deux planificateurs fonctionnels individuellement, nous avons entrepris leur **intégration** pour permettre une navigation complète et autonome. Cette étape repose sur :
- La liaison entre le service générant le chemin global et le service `/pathService` du Local Planner.
- L'envoi séquentiel des waypoints calculés par le Global Planner au Local Planner pour assurer une navigation fluide et précise.

Nous avons modifié le fichier `ShortPathMng.py` dans le dossier `global_planner` pour envoyer les waypoints au Local Planner.

### **Ajouts principaux :**

1. **Importation du service du Local Planner :**

```python
from local_planner_srvs.srv import PathToGoal
```

Cela permet d'utiliser le service `PathToGoal` du Local Planner pour transmettre les waypoints.

2. **Création du client pour le service du Local Planner :**

```python
self.local_planner_service = self.create_client(PathToGoal, 'pathService') # Création d'un client pour le service pathService
while not self.local_planner_service.wait_for_service(timeout_sec=1.0): # Attente de la disponibilité du service
    self.get_logger().info('service {} not available, waiting again...'.format('pathService')) # Message d'attente
self.get_logger().info('service available !'.format('pathService')) # Message de disponibilité
```

Ce code initialise un client ROS 2 pour le service `pathService` afin de transmettre des requêtes. Il attend la disponibilité du service avec une vérification périodique et affiche des messages de log pour indiquer l'état (attente ou disponibilité) avant de continuer.

3. **Envoi des waypoints au Local Planner :**

Dans la condition `if isPathOnService:` de la fonction `pushGoals`, nous avons ajouté le code suivant pour **envoyer une requête au service de planification locale**. Ce code collecte tous les objectifs de navigation présents dans la file `goalQueue`, les ajoute à une requête ROS (`PathToGoal.Request()`), et utilise un appel asynchrone pour transmettre cette requête au service. Enfin, il gère les réponses et les erreurs éventuelles pour confirmer si la requête a été correctement exécutée :

```python
path_request = PathToGoal.Request()  # Création de la requête pour le service

# Définir l'en-tête pour la requête
path_request.path_to_goal.header.frame_id = "map"
path_request.path_to_goal.header.stamp = self.get_clock().now().to_msg()

# Ajouter les objectifs à la requête
for goal in list(goalQueue.queue):  # Transformation de la file en liste
    path_request.path_to_goal.poses.append(goal)

# Appel au service avec gestion des exceptions
try:
    future = self.local_planner_service.call_async(path_request)
    rclpy.spin_until_future_complete(self, future)

    # Vérification du résultat
    if future.result().sucess.data:
        self.get_logger().info("Path to goal successfully sent to local planner.")
    else:
        self.get_logger().error("Path to goal failed to send to local planner.")

except Exception as e:
    self.get_logger().error(f\"An error occurred while calling the local planner service: {e}\")
```

Ce code :
- Crée une requête pour le service `pathService`.
- Ajoute les waypoints calculés par le Global Planner à la requête.
- Appelle le service pour transmettre les waypoints au Local Planner.
- Gère les exceptions pour éviter tout blocage en cas d'erreur.

**Résultats :**

Voici les résultats de notre intégration :

![Intégration](gif/s1.gif)

Et : 

![Intégration](gif/s2.gif)

On observe bien que le robot suit le chemin calculé par le Global Planner (selon l'algorithme choisi, dans notre cas nous avons utilisé A*), et que le Local Planner réagit correctement aux obstacles. La navigation est fluide et le robot atteint sa destination finale.

## Conclusion

Ce projet nous a permis de mettre en œuvre les concepts de navigation robotique en utilisant ROS2. Chaque composant a été développé, testé et amélioré, avec un accent particulier sur l'intégration finale. Nous espérons que cette dernière phase démontrera la robustesse de notre solution lors des prochaines évaluations.
