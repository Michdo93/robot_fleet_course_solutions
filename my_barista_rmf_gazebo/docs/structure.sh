###### rmf_demos)/common.launch.xml
path: demonstrations/rmf_demos/rmf_demos/launch/common.launch.xml
Nodes (7) launched:
  * rmf_traffic_ros2/rmf_traffic_schedule (name = rmf_traffic_schedule_primary)
  * rmf_traffic_ros2/rmf_traffic_schedule_monitor ( name = rmf_traffic_schedule_backup)
  * rmf_traffic_ros2/rmf_traffic_blockade
  * rmf_building_map_tools/building_map_server
  * rmf_fleet_adapter/door_supervisor
  * rmf_fleet_adapter/lift_supervisor
  * rmf_task_ros2/rmf_task_dispatcher



Includes (2) Launched:
  * rmf_visualization/visualization.launch.xml
    * path: rmf/rmf_visualization/rmf_visualization/launch/visualization.launch.xml
    * Nodes (3) Launched:
      * rmf_visualization_schedule/schedule_visualizer
      * rmf_visualization_fleet_states/rmf_visualization_fleet_states
      * rmf_visualization_building_systems/rmf_visualization_building_systems
    * Executable: 
      * rviz2 -d $(var viz_config_file)



  * rmf_demos/dashboard.launch.xml:
    * path: rmf/rmf_visualization/rmf_visualization/launch/visualization.launch.xml
    * Nodes (1) Launched:
      * rmf_demos_panel/simple_api_server


######## my_barista_rmf_gazebo)/adapter_config/barista_adapter.launch.xml
path: my_barista_rmf_gazebo/adapter_config/barista_adapter.launch.xml
Includes (1) launched:
  * rmf_fleet_adapter/fleet_adapter.launch.xml
    path: rmf/rmf_ros2/rmf_fleet_adapter/launch/fleet_adapter.launch.xml
    Nodes Launched:
      * rmf_fleet_adapter/$(var control_type) --> In our case full_control


######## rmf_fleet_adapter)/robot_state_aggregator.launch.xml
path: rmf/rmf_ros2/rmf_fleet_adapter/launch/robot_state_aggregator.launch.xml
input: fail_over == False
Nodes (1) Launched:
  * rmf_fleet_adapter/robot_state_aggregator
