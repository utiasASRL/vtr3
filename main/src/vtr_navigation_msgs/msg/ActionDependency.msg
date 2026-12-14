# An event raised by one robot that other robots' actions may depend on.
# Published when a PUBLISH_DEPENDENCY goal is reached. Any other goal with it as its
# dependency (e.g. a WAIT) ends once a message matching both fields
# arrives.
uint8 robot_id     # id of the robot raising the event (0-16)
uint64 event_hash  # hash identifying the event
