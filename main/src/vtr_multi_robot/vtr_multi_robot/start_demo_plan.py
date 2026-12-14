"""Send a fixed two-robot mission plan to stress test the action dependency graph (ADG).

Each robot gets its own list of mission commands on /robot<i>/vtr/mission_command.
The commands are queued as goals and started together with BEGIN_GOALS.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from vtr_navigation_msgs.msg import ActionDependency, GoalHandle, MissionCommand


def vertex(run: int, minor: int) -> int:
    """Pack a run-vertex pair such as 0-15 into a VertexId (run << 32 | minor)."""
    return (run << 32) | minor


def add_goal(goal_handle: GoalHandle) -> MissionCommand:
    msg = MissionCommand()
    msg.type = MissionCommand.ADD_GOAL
    msg.goal_handle = goal_handle
    return msg


def select_controller(name: str) -> MissionCommand:
    gh = GoalHandle()
    gh.type = GoalHandle.SELECT_CONTROLLER
    gh.controller_name = name
    return add_goal(gh)


def repeat(*waypoints) -> MissionCommand:
    """Repeat to the given (run, minor) waypoints, in order."""
    gh = GoalHandle()
    gh.type = GoalHandle.REPEAT
    gh.waypoints = [vertex(run, minor) for run, minor in waypoints]
    return add_goal(gh)


def dependency(robot_id: int, event_hash: int) -> ActionDependency:
    dep = ActionDependency()
    dep.robot_id = robot_id
    dep.event_hash = event_hash
    return dep


def publish_event(robot_id: int, event_hash: int) -> MissionCommand:
    gh = GoalHandle()
    gh.type = GoalHandle.PUBLISH_DEPENDENCY
    gh.dependency = dependency(robot_id, event_hash)
    return add_goal(gh)


def wait_for_event(robot_id: int, event_hash: int) -> MissionCommand:
    gh = GoalHandle()
    gh.type = GoalHandle.WAIT
    gh.has_dependency = True
    gh.dependency = dependency(robot_id, event_hash)
    return add_goal(gh)


def localize(run: int, minor: int) -> MissionCommand:
    msg = MissionCommand()
    msg.type = MissionCommand.LOCALIZE
    msg.vertex = vertex(run, minor)
    return msg


def begin_goals() -> MissionCommand:
    msg = MissionCommand()
    msg.type = MissionCommand.BEGIN_GOALS
    return msg


# One list of mission commands per robot, indexed by robot number.
PLANS = [
    # Robot 0
    [
        localize(0, 0),
        select_controller("bicycle_mpc"),
        repeat((0, 15)),
        publish_event(0, 0),
        repeat((0, 30)),
        wait_for_event(1, 0),
        select_controller("bicycle_mpc_bumper"),
        repeat((1, 0)),
        begin_goals(),
    ],
    # Robot 1
    [
        localize(1, 0),
        select_controller("bicycle_mpc_bumper"),
        repeat((1, 10)),
        wait_for_event(0, 0),
        repeat((0, 25)),
        select_controller("bicycle_mpc"),
        publish_event(1, 0),
        repeat((0, 0)),
        begin_goals(),
    ],
]


class AdgStressTestNode(Node):
    def __init__(self):
        super().__init__('adg_stress_test_node')

        # namespace of each robot, in plan order: the i-th namespace gets PLANS[i]
        namespaces = self.declare_parameter("robot_namespaces", ["robot0", "robot1"]).value
        if len(namespaces) != len(PLANS):
            raise ValueError(f"robot_namespaces has {len(namespaces)} entries but there are "
                             f"{len(PLANS)} robot plans")

        self.plans = PLANS
        self.command_pubs = []
        for ns in namespaces:
            topic = f"/{ns.strip('/')}/vtr/mission_command"
            self.get_logger().info(f"Sending plan {len(self.command_pubs)} on {topic}")
            self.command_pubs.append(self.create_publisher(MissionCommand, topic, 10))

        # give the navigators time to discover the publishers
        time.sleep(5.0)

        self.i = 0
        self.timer = self.create_timer(0.5, self.timer_callback)

    def timer_callback(self):
        if self.i >= max(len(p) for p in self.plans):
            sys.exit(0)
        for pub, plan in zip(self.command_pubs, self.plans):
            if self.i < len(plan):
                pub.publish(plan[self.i])
        self.get_logger().info(f'Publishing: stage {self.i}')
        self.i += 1


def main(args=None):
    rclpy.init(args=args)
    node = AdgStressTestNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
