# Project: Local Planner and Global Planner

## Introduction
The objective was to develop a **Global Planner** and a **Local Planner** for a differential-drive robot in a simulated environment. We used the **Stage** simulator and worked inside Docker containers to ensure a consistent environment.

The project is divided into several main steps, including creating the two planners independently (validated during the lab sessions), then their integration (not validated during the session).

## Project progress

### 1. Global Planner

The Global Planner was designed to compute optimal paths between two points on a map using various algorithms (such as A*, Dijkstra, etc.). Tasks completed:
- **Implemented algorithms:** A*, Dijkstra, and other methods.
- **Key features:**
  - Inflation of obstacles according to the robot radius.
  - Customization of parameters such as the planning method or grid resolution.
  - Visualization of paths in Rviz via markers.

Files we modified:
- `ShortPathMng.py`
- Inside the `ShortPathMethods` folder:
  - `AStar.py`
  - `Dijkstra.py`

### 2. Local Planner

The Local Planner was developed to control the robot reactively and safely according to obstacles detected in real time. Steps carried out:
- **Inputs:**
  - Sensor data `/scan` (lidar) and `/odom` (odometry).
  - Commands received via the services `/goalService` and `/pathService`.
- **Output:** Velocity commands on the `/cmd_vel` topic.

File we modified:
- `local_planner.py`

Additional information:
We already created a README explaining the local planner code during the session in the file `local.md`, so we left it unchanged.

### 3. Integration Global Planner - Local Planner

Once both planners were working individually, we proceeded with their **integration** to enable full autonomous navigation. This step relies on:
- The link between the service that generates the global path and the Local Planner's `/pathService`.
- Sequential sending of the waypoints computed by the Global Planner to the Local Planner to ensure smooth and precise navigation.

We modified the file `ShortPathMng.py` in the `global_planner` folder to send waypoints to the Local Planner.

### Main additions

1. Importing the Local Planner service:

```python
from local_planner_srvs.srv import PathToGoal
```

This allows using the Local Planner's `PathToGoal` service to transmit waypoints.

2. Creating the client for the Local Planner service:

```python
self.local_planner_service = self.create_client(PathToGoal, 'pathService') # Create a client for the pathService
while not self.local_planner_service.wait_for_service(timeout_sec=1.0): # Wait for the service to be available
    self.get_logger().info('service {} not available, waiting again...'.format('pathService')) # Waiting message
self.get_logger().info('service available !'.format('pathService')) # Availability message
```

This code initializes a ROS 2 client for the `pathService` to send requests. It waits for service availability with periodic checks and logs messages to indicate the state (waiting or available) before proceeding.

3. Sending waypoints to the Local Planner:

Inside the `if isPathOnService:` condition of the `pushGoals` function, we added the following code to **send a request to the local planning service**. This code collects all navigation goals present in the `goalQueue`, adds them to a ROS request (`PathToGoal.Request()`), and uses an asynchronous call to send this request to the service. It then handles responses and potential errors to confirm whether the request was executed correctly:

```python
path_request = PathToGoal.Request()  # Create the request for the service

# Set the header for the request
path_request.path_to_goal.header.frame_id = "map"
path_request.path_to_goal.header.stamp = self.get_clock().now().to_msg()

# Add goals to the request
for goal in list(goalQueue.queue):  # Convert the queue to a list
    path_request.path_to_goal.poses.append(goal)

# Service call with exception handling
try:
    future = self.local_planner_service.call_async(path_request)
    rclpy.spin_until_future_complete(self, future)

    # Check the result
    if future.result().sucess.data:
        self.get_logger().info("Path to goal successfully sent to local planner.")
    else:
        self.get_logger().error("Path to goal failed to send to local planner.")

except Exception as e:
    self.get_logger().error(f"An error occurred while calling the local planner service: {e}")
```

This code:
- Creates a request for the `pathService`.
- Adds the waypoints computed by the Global Planner to the request.
- Calls the service to transmit the waypoints to the Local Planner.
- Handles exceptions to avoid blocking in case of errors.

## Results

Here are the results of our integration:

![Integration](gif/s1.gif)

And:

![Integration](gif/s2.gif)

We can clearly see that the robot follows the path calculated by the Global Planner (using the chosen algorithm; in our case we used A*), and that the Local Planner reacts properly to obstacles. Navigation is smooth and the robot reaches its final destination.

## Conclusion

This project allowed us to implement robotic navigation concepts using ROS 2. Each component was developed, tested, and improved, with a particular focus on the final integration.
