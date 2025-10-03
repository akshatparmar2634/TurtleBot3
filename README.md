# RI Navigation Comparison

## FOR CORRIDOR WORLD

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py use_sim_time:=True
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map.yaml
```

## SPA

```bash
ros2 launch ri_nav_compare spa.launch.py use_sim_time:=True map:=$HOME/map.yaml
ros2 run ri_nav_compare spa_nav --ros-args -p goal_x:=4.0 -p goal_y:=1.0
```

## REACTIVE

```bash
ros2 launch ri_nav_compare reactive.launch.py use_sim_time:=True 
ros2 run ri_nav_compare reactive_nav --ros-args -p goal_x:=4.0 -p goal_y:=1.0
```

## HYBRID

```bash
ros2 launch ri_nav_compare hybrid.launch.py use_sim_time:=True map:=$HOME/map.yaml
ros2 run ri_nav_compare hybrid_nav --ros-args -p goal_x:=4.0 -p goal_y:=1.0
```

.
.
.
.
.
.
.
.

## FOR HOUSE

```bash
ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py use_sim_time:=True
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map_house.yaml
```

## SPA HOUSE

```bash
ros2 launch ri_nav_compare spa.launch.py use_sim_time:=True map:=$HOME/map_house.yaml
ros2 run ri_nav_compare spa_nav --ros-args -p goal_x:=-3.0 -p goal_y:=0.0
```

## REACTIVE HOUSE

```bash
ros2 launch ri_nav_compare reactive.launch.py use_sim_time:=True 
ros2 run ri_nav_compare reactive_nav --ros-args -p goal_x:=-3.0 -p goal_y:=0.0
```

## HYBRID HOUSE

```bash
ros2 launch ri_nav_compare hybrid.launch.py use_sim_time:=True map:=$HOME/map_house.yaml
ros2 run ri_nav_compare hybrid_nav --ros-args -p goal_x:=-3.0 -p goal_y:=0.0
```
