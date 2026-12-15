uint8[16] id

uint8 IDLE = 0
uint8 TEACH = 1
uint8 REPEAT = 2
uint8 LOCALIZE = 3
uint8 SELECT_CONTROLLER = 4
uint8 WAIT = 5  # until cancelled, or, with a dependency, until that event
uint8 PUBLISH_DEPENDENCY = 6
uint8 type

# for repeat only
uint64 pause_before  # milliseconds
uint64 pause_after  # milliseconds
uint64[] waypoints  # vertex ids

string controller_name

# PUBLISH_DEPENDENCY: the event it raises (has_dependency is not needed).
# Any other goal, if has_dependency: end it early, as a success, once this event has
# been received; an event received before the goal starts counts too, and the goal is
# then skipped, as a success. A WAIT with a dependency waits for that event.
# The flag is needed because the default, robot 0's hash 0, is a real event.
bool has_dependency
ActionDependency dependency
