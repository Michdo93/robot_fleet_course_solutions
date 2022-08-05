1) How exactly is decided which of the robots in a fleet gets assigned the task.
--------------------------------------------------------------------------------

* Which file manages this? Which node (fleet_adapter)? 
* Whats the algorithm used for this?


What I know: Its calculated based on the distance to the path an dthe distance that eahc robot will have to 
do to get to the start position. Is there any other factor?

https://github.com/osrf/rmf_core/blob/8cad142e5a5f14133e4e865beeac98fd46edb0e7/rmf_traffic/src/rmf_traffic/agv/Planner.cpp#L594


2) Which path planning algorithm is used? Where is it defined and can we swap if by some other algorythm like **Dijkstra**, 
A* ( A-Star
------------------------------------------------------------------------------------------------------------------------
* Which files manage this?
* Planning algorithm

Sources: https://github.com/osrf/rmf_core/blob/8cad142e5a5f14133e4e865beeac98fd46edb0e7/rmf_traffic/src/rmf_traffic/agv/Planner.cpp#L594


3) Clear the Bidding system. Is it used only to choose between offeres form differnet fleets?
---------------------------------------------------------------------------------------------
* Its the dispatcher, but need some reinforcement to clear things up
* Is this prepared for fleets with same task abilities or exclusive abilities?

What I know: Types suported ,    
    
    1) LeastFleetDiffCostEvaluator

    2) LeastFleetCostEvaluator

    3) QuickestFinishEvaluator: This one only uses tpe end?, not the cost? am I right?

Any easy way of changing this on launch?

sources: https://github.com/osrf/rmf_core/blob/master/rmf_task_ros2/src/rmf_task_ros2/Dispatcher.cpp


1) How does the Database for the traffic scheduler work exactly? 
don't seem to grasp where/how and why is used. Is it SQL based? Where is it stored? 
-------------------------------------------------------------------------------
* Database architecture and ` rmf_traffic_schedule_primary` node
*  rmf_traffic_schedule_backup, why doe sthis exist? 

source: https://github.com/osrf/rmf_core/blob/master/rmf_traffic/src/rmf_traffic/schedule/Database.cpp

1) Where is the code for conflict resolution? Can we change it somehow?
-----------------------------------------------------------------------
* Where files?
* Which are the rules?
* Any way to customise those rules?



##############################

6) The best way to be sure that the lanes are connected node to node.



7) Why the use of `rmf_shcedule_node.yaml` file generation? We are publishing already topics why not use those only?

7) The simple_api_server is the web interface? Can we change the URL?
---------------------------------------------------------------------
* The server in charge of changing ?
* Where is this all defined?

source demonstrations/rmf_demos/rmf_demos_panel/rmf_demos_panel/simple_api_server.py

##############################


8) How to see robot state via web becuase there is a space, but is not working , at least for me.


9) Why the use of **Implementation** class inside all the classes? Is it some kind of protocol?


10)   Planning for Autonomous Moving Robots will be implemented? 


