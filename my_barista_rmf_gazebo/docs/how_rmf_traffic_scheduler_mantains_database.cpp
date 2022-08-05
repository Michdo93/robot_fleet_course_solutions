std::shared_ptr<rclcpp::Node> make_node(const rclcpp::NodeOptions& options)
{
  return std::make_shared<ScheduleNode>(0, options);
}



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


....


//==============================================================================
void ScheduleNode::setup(const QueryMap& queries)
{
  //Attempt to load/create participant registry.
  std::string log_file_name;
  get_parameter_or<std::string>(
    "log_file_location",
    log_file_name,
    ".rmf_schedule_node.yaml");

  // Re-instantiate any query update topics based on received queries
  make_mirror_update_topics(queries);

  try
  {
    auto participant_logger = std::make_unique<YamlLogger>(log_file_name);

    participant_registry =
      std::make_shared<ParticipantRegistry>(
      std::move(participant_logger),
      database);

    RCLCPP_INFO(get_logger(),
      "Successfully loaded logfile %s ",
      log_file_name.c_str());
  }
  catch (std::runtime_error& e)
  {
    RCLCPP_FATAL(get_logger(),
      "Failed to correctly load participant registry: %s\n",
      e.what());
    throw e;
  }

  setup_redundancy();
  setup_query_services();
  setup_participant_services();
  setup_changes_services();
  setup_itinerary_topics();
  setup_incosistency_pub();
  setup_conflict_topics_and_thread();
  setup_cull_timer();
}



// .rmf_schedule_node.yaml 
This file is generated wherever you executed the rmf launch that runs the rmf_traffic_scheduler ScheduleNode
When starting with **ONE ROBOT named barista_1** its this:

- operation: Add
  participant_description:
    name: barista_1
    group: barista
    responsiveness: Responsive
    profile:
      footprint:
        type: Circle
        index: "\x00"
      vicinity:
        type: Circle
        index: "\x01"
      shape_context:
        - 0.3
        - 0.5


Now lets launch a task and see if it changes:

- operation: Add
  participant_description:
    name: barista_1
    group: barista
    responsiveness: Responsive
    profile:
      footprint:
        type: Circle
        index: "\x00"
      vicinity:
        type: Circle
        index: "\x01"
      shape_context:
        - 0.3
        - 0.5

Its the same, and if we have three robots?

- operation: Add
  participant_description:
    name: barista_3
    group: barista
    responsiveness: Responsive
    profile:
      footprint:
        type: Circle
        index: "\x00"
      vicinity:
        type: Circle
        index: "\x01"
      shape_context:
        - 0.3
        - 0.5
- operation: Add
  participant_description:
    name: barista_1
    group: barista
    responsiveness: Responsive
    profile:
      footprint:
        type: Circle
        index: "\x00"
      vicinity:
        type: Circle
        index: "\x01"
      shape_context:
        - 0.3
        - 0.5
- operation: Add
  participant_description:
    name: barista_2
    group: barista
    responsiveness: Responsive
    profile:
      footprint:
        type: Circle
        index: "\x00"
      vicinity:
        type: Circle
        index: "\x01"
      shape_context:
        - 0.3
        - 0.5



// Participant refistry
// rmf/rmf_ros2/rmf_traffic_ros2/include/rmf_traffic_ros2/schedule/ParticipantRegistry.hpp
// rmf/rmf_ros2/rmf_traffic_ros2/src/rmf_traffic_ros2/schedule/ParticipantRegistry.cpp
participant_registry =
    std::make_shared<ParticipantRegistry>(
    std::move(participant_logger),
    database);

...

ParticipantRegistry::ParticipantRegistry(
  std::unique_ptr<AbstractParticipantLogger> logger,
  std::shared_ptr<Database> database)
: _pimpl(rmf_utils::make_unique_impl<Implementation>(
      std::move(logger), database))
{
  // Do nothing
}

...
_pimpl ==> It always makes refference ti the Implementation Pointer of that class.


  Implementation(
    std::unique_ptr<AbstractParticipantLogger> logger,
    std::shared_ptr<Database> db)
  : _database(db),
    _logger(std::move(logger))
  {
    _reading_from_log = true;
    while (auto record = _logger->read_next_record())
    {
      execute(*record);
    }
    _reading_from_log = false;
  }





  // Here we are reading form the logger, which is the file we generated in src or wherever we executed teh node
  // .rmf_schedule_node.yaml
  // And we save the generated DB empty objeffct into `database_` of the ParticipantRegistry class


void execute(AtomicOperation operation)
  {
    if (operation.operation == AtomicOperation::OpType::Add
      || operation.operation == AtomicOperation::OpType::Update)
    {
      add_or_retrieve_participant(operation.description);
    }
  }


  Registration add_or_retrieve_participant(
    ParticipantDescription new_description)
  {
    std::lock_guard<std::mutex> lock(_mutex);
    const UniqueId key = {new_description.name(), new_description.owner()};
    const auto it = _id_from_name.find(key);

    if (it != _id_from_name.end())
    {
      const auto id = it->second;
      auto& description_entry = _description.at(id);

      // Check if footprint has changed
      if (description_entry != new_description)
      {
        _database->update_description(id, new_description);
        description_entry = new_description;
        write_to_file({AtomicOperation::OpType::Update, new_description});
      }

      return Registration(
        id,
        _database->itinerary_version(id),
        _database->latest_plan_id(id),
        _database->next_storage_base(id));
    }

    const auto registration = _database->register_participant(new_description);
    _id_from_name[key] = registration.id();
    _description.insert_or_assign(registration.id(), new_description);

    write_to_file({AtomicOperation::OpType::Add, new_description});
    return registration;
  }


  


//==============================================================================
void ScheduleNode::make_mirror_update_topics(const QueryMap& queries)
{
  // Delete any existing topics, just to be sure
  registered_queries.clear();

  for (const auto& [query_id, query] : queries)
  {
    register_query(query_id, query);
    RCLCPP_INFO(get_logger(), "Registering query ID %ld", query_id);
  }
}


// TOPIC
// rmf/rmf_ros2/rmf_traffic_ros2/include/rmf_traffic_ros2/StandardNames.hpp
const std::string Prefix = "rmf_traffic/";
const std::string ItineraryClearTopicName = Prefix + "itinerary_clear";

// THE ONE NODE THAT READS FORM THIS TOPIC SHOUDL BE THE ONE IN CHARGE OF MANTAINING THE 
// DATABASE UPDATED, in thi scase clear.


void ScheduleNode::register_query(
  const std::shared_ptr<rmw_request_id_t>& /*request_header*/,
  const RegisterQuery::Request::SharedPtr& request,
  const RegisterQuery::Response::SharedPtr& response)
{
  rmf_traffic::schedule::Query new_query =
    rmf_traffic_ros2::convert(request->query);

  response->node_version = node_version;

  // Search for an existing query with the same search parameters
  for (auto& [existing_query_id, existing_query] : registered_queries)
  {
    if (existing_query.query == new_query)
    {
      RCLCPP_INFO(
        get_logger(),
        "A new mirror is tracking query ID [%ld]",
        existing_query_id);

      existing_query.last_registration_time = std::chrono::steady_clock::now();
      response->query_id = existing_query_id;
      broadcast_queries();
      return;
    }
  }

//==============================================================================
void ScheduleNode::broadcast_queries()
{
  ScheduleQueries msg;
  msg.node_version = node_version;

  for (const auto& registered_query: registered_queries)
  {
    msg.ids.push_back(registered_query.first);

    const rmf_traffic::schedule::Query& original =
      registered_queries.at(registered_query.first).query;

    msg.queries.emplace_back(rmf_traffic_ros2::convert(original));
  }

  queries_info_pub->publish(msg);
}


// TOPIC
const std::string Prefix = "rmf_traffic/";
const std::string QueriesInfoTopicName = Prefix + "registered_queries";
queries_info_pub =
    create_publisher<ScheduleQueries>(
    rmf_traffic_ros2::QueriesInfoTopicName,
    rclcpp::SystemDefaultsQoS().reliable().keep_last(1).transient_local());



////////////////////////////
// THIS IS THE HEART of ROS integration, because we have here the susbcribers


void ScheduleNode::setup_itinerary_topics()
{
  const auto itinerary_qos =
    rclcpp::SystemDefaultsQoS()
    .reliable()
    .keep_last(100);

  itinerary_set_sub =
    create_subscription<ItinerarySet>(
    rmf_traffic_ros2::ItinerarySetTopicName,
    itinerary_qos,
    [=](const ItinerarySet::UniquePtr msg)
    {
      this->itinerary_set(*msg);
    });

  itinerary_extend_sub =
    create_subscription<ItineraryExtend>(
    rmf_traffic_ros2::ItineraryExtendTopicName,
    itinerary_qos,
    [=](const ItineraryExtend::UniquePtr msg)
    {
      this->itinerary_extend(*msg);
    });

  itinerary_delay_sub =
    create_subscription<ItineraryDelay>(
    rmf_traffic_ros2::ItineraryDelayTopicName,
    itinerary_qos,
    [=](const ItineraryDelay::UniquePtr msg)
    {
      this->itinerary_delay(*msg);
    });

  itinerary_reached_sub =
    create_subscription<ItineraryReached>(
    rmf_traffic_ros2::ItineraryReachedTopicName,
    itinerary_qos,
    [=](const ItineraryReached::UniquePtr msg)
    {
      this->itinerary_reached(*msg);
    });

  itinerary_clear_sub =
    create_subscription<ItineraryClear>(
    rmf_traffic_ros2::ItineraryClearTopicName,
    itinerary_qos,
    [=](const ItineraryClear::UniquePtr msg)
    {
      this->itinerary_clear(*msg);
    });
}



void ScheduleNode::itinerary_clear(const ItineraryClear& clear)
{
  std::unique_lock<std::mutex> lock(database_mutex);
  try
  {
    database->clear(clear.participant, clear.itinerary_version);

    publish_inconsistencies(clear.participant);

    std::lock_guard<std::mutex> lock2(active_conflicts_mutex);
    active_conflicts.check(
      clear.participant, database->itinerary_version(clear.participant));
  }
  catch (std::runtime_error& e)
  {
    RCLCPP_WARN(get_logger(), "Failed to clear itinerary: %s", e.what());
  }
}


// Database::clear
void Database::clear(
  ParticipantId participant,
  ItineraryVersion version)
{
  const auto p_it = _pimpl->states.find(participant);
  if (p_it == _pimpl->states.end())
  {
    // *INDENT-OFF*
    throw std::runtime_error(
      "[Database::erase] No participant with ID ["
      + std::to_string(participant) + "]");
    // *INDENT-ON*
  }

  Implementation::ParticipantState& state = p_it->second;

  assert(state.tracker);
  if (rmf_utils::modular(version).less_than(state.tracker->expected_version()))
  {
    // This is an old change, possibly a retransmission requested by a different
    // database tracker, so we will ignore it.
    return;
  }

  if (auto ticket = state.tracker->check(version))
  {
    ticket->set([=]() { this->clear(participant, version); });
    return;
  }

  ++_pimpl->schedule_version;
  _pimpl->clear(participant, state);
  _pimpl->dependencies.deprecate_dependencies_before(
    participant, state.latest_plan_id+1);
}






// Database Implementationb
void clear(
    ParticipantId participant,
    ParticipantState& state)
  {
    ParticipantStorage& storage = state.storage;
    for (const StorageId storage_id : state.active_routes)
    {
      assert(storage.find(storage_id) != storage.end());
      auto& entry_storage = storage.at(storage_id);
      const auto& entry = *entry_storage.entry;

      auto transition = std::make_unique<Transition>(
        Transition{
          rmf_utils::nullopt,
          std::move(entry_storage)
        });

      entry_storage.entry = std::make_unique<RouteEntry>(
        RouteEntry{
          nullptr,
          participant,
          entry.plan_id,
          entry.route_id,
          storage_id,
          state.description,
          schedule_version,
          std::move(transition),
          RouteEntryPtr()
        });

      entry_storage.entry->transition->predecessor.entry->successor =
        entry_storage.entry;

      entry_storage.timeline_handle = timeline.insert(entry_storage.entry);
    }

    state.active_routes.clear();
    state.progress.reached_checkpoints.clear();
  }
