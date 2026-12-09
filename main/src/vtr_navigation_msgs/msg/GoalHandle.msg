uint8[16] id

uint8 IDLE = 0
uint8 TEACH = 1
uint8 REPEAT = 2
uint8 LOCALIZE = 3
uint8 SELECT_CONTROLLER = 4
uint8 PAUSE = 5
uint8 WAIT_FOR_DEPENDENCY = 6
uint8 PUBLISH_DEPENDENCY = 7
uint8 type

# for repeat only
uint64 pause_before  # milliseconds
uint64 pause_after  # milliseconds
uint64[] waypoints  # vertex ids

string controller_name

# for wait_for_dependency and publish_dependency only
ActionDependency dependency
