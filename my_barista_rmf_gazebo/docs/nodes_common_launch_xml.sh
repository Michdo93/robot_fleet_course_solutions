### EXPLANATION OF EACH OF THE NDOES EXECUTED HERE

# 1: rmf_traffic_schedule ( package: rmf_traffic_ros2), src/rmf_traffic_schedule/*.cpp

@ Paths of important files:
#include <rmf_traffic_ros2/schedule/Node.hpp> : 
    * rmf/rmf_ros2/rmf_traffic_ros2/include/rmf_traffic_ros2/schedule/Node.hpp
    * rmf/rmf_ros2/rmf_traffic_ros2/src/rmf_traffic_ros2/schedule/Node.cpp
    * Main Class Constructor: rmf/rmf_ros2/rmf_traffic_ros2/src/rmf_traffic_ros2/schedule/internal_Node.hpp
        - we use the `std::make_shared<ScheduleNode>(0, options);`
        - We use then this version : ScheduleNode(NodeVersion node_version_, const rclcpp::NodeOptions& options);
        - options = The default of the node: https://docs.ros2.org/dashing/api/rclcpp/classrclcpp_1_1NodeOptions.html.

        //==============================================================================
        // This constructor will automatically call the setup() method to finalise
        // construction of the ScheduleNode object.
        ScheduleNode::ScheduleNode(
        NodeVersion node_version_,
        const rclcpp::NodeOptions& options)
        : ScheduleNode(  // Call the version that will automatically call setup(...)
            node_version_,
            std::make_shared<rmf_traffic::schedule::Database>(),
            QueryMap(),
            options)
        {
        // Do nothing
        }



        - But this method just calls the one that has setup:

        //==============================================================================
        // This constructor will automatically call the setup() method to finalise
        // construction of the ScheduleNode object.
        ScheduleNode::ScheduleNode(
        NodeVersion node_version_,
        std::shared_ptr<rmf_traffic::schedule::Database> database_,
        QueryMap registered_queries_,
        const rclcpp::NodeOptions& options)
        : ScheduleNode(
            node_version_,
            database_,
            options,
            no_automatic_setup)
        {
        setup(registered_queries_);
        }


        - And what's this `setup()` anyway.


        - Thats how its initialised. Lets see how it works this init:
        - It initialised basically the `Database`  class: rmf/rmf_traffic/rmf_traffic/include/rmf_traffic/schedule/Database.hpp
        - std::make_shared<rmf_traffic::schedule::Database>(),
        -   //==============================================================================
            /// A class that maintains a database of scheduled Trajectories. This class is
            /// intended to be used only for the canonical RMF traffic schedule database.
            ///
            /// The Viewer API can be queried to find Trajectories that match certain
            /// criteria.
            ///
            /// You can also retrieve update patches from a database. To apply those patches
            /// to a downstream Viewer, it is strongly advised to use the
            /// rmf_traffic::schedule::Mirror class.
            class Database : public ItineraryViewer, public Writer, public Snappable


        - **It seems ist a class to store the scheduled trajectories in the environment.**
        - It in herits from 3 different classes:
        - BUT THIS DATABASE IS THE ONE USED FOR :
            To facilitate traffic conflict prevention, 
            we have implemented a platform-agnostic Traffic Schedule Database.
            The traffic schedule is a living database whose contents will change
            over time to reflect delays, cancellations, or route changes
        - Some insight in ho w the Databases work: https://github.com/open-rmf/rmf/discussions/162
        - This is the object that contains the `Database` in the rmf_traffic_schedule:
            * rmf/rmf_traffic/rmf_traffic/include/rmf_traffic/schedule/Database.hpp
        - The name of this normally is `_pimpl`.


@Main Function

* Mantain the upstream database updated.
* The MirrorManager just helps a node to keep its traffic schedule information in sync with the upstream database 
    that's maintained by the rmf_traffic_schedule node.
* We should then , find MirrirorsManagers in all the ndoes that
need to access the Database, so that they have the updated information all the time.

@Input Values


@Inner workings


@ Topics / Services


  Subscribers:
    /rmf_traffic/itinerary_clear: rmf_traffic_msgs/msg/ItineraryClear
    /rmf_traffic/itinerary_delay: rmf_traffic_msgs/msg/ItineraryDelay
    /rmf_traffic/itinerary_extend: rmf_traffic_msgs/msg/ItineraryExtend
    /rmf_traffic/itinerary_reached: rmf_traffic_msgs/msg/ItineraryReached
    /rmf_traffic/itinerary_set: rmf_traffic_msgs/msg/ItinerarySet
    /rmf_traffic/negotiation_ack: rmf_traffic_msgs/msg/NegotiationAck
    /rmf_traffic/negotiation_forfeit: rmf_traffic_msgs/msg/NegotiationForfeit
    /rmf_traffic/negotiation_proposal: rmf_traffic_msgs/msg/NegotiationProposal
    /rmf_traffic/negotiation_refusal: rmf_traffic_msgs/msg/NegotiationRefusal
    /rmf_traffic/negotiation_rejection: rmf_traffic_msgs/msg/NegotiationRejection
  Publishers:

    /rmf_traffic/heartbeat: rmf_traffic_msgs/msg/Heartbeat
    /rmf_traffic/negotiation_conclusion: rmf_traffic_msgs/msg/NegotiationConclusion
    /rmf_traffic/negotiation_notice: rmf_traffic_msgs/msg/NegotiationNotice
    /rmf_traffic/participants: rmf_traffic_msgs/msg/Participants
    /rmf_traffic/query_update_1: rmf_traffic_msgs/msg/MirrorUpdate
    /rmf_traffic/registered_queries: rmf_traffic_msgs/msg/ScheduleQueries
    /rmf_traffic/schedule_inconsistency: rmf_traffic_msgs/msg/ScheduleInconsistency
  Service Servers:
    /rmf_traffic/register_participant: rmf_traffic_msgs/srv/RegisterParticipant
    /rmf_traffic/register_query: rmf_traffic_msgs/srv/RegisterQuery
    /rmf_traffic/request_changes: rmf_traffic_msgs/srv/RequestChanges
    /rmf_traffic/unregister_participant: rmf_traffic_msgs/srv/UnregisterParticipant
  Service Clients:

  Action Servers:

  Action Clients: