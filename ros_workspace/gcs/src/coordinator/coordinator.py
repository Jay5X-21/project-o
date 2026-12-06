"""
Project Opossum: high-level mission coordinator for the parent and child UAVs.

Coordinates parent preparation, child deployment, task execution, recovery,
and docking through a ROS 2 Mission action.

Existing child interfaces are based on child/firmware/main/main.c.
Collision interfaces are based on docking/collision_watcher.py.

TODO comments below
I finished the coordinator logic and marked everyone's integration points with TODOs.
Replace the TODO topics, message types, commands, and state values with the corresponding
interfaces from your code.
Hopefully coordinator logic is fine, if it isnt you can change accordingly.
"""

import time
from threading import Lock # Lock prevents two threads from reserving the mission at the same time.
import rclpy # The Python library for ROS 2.

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup # allows ROS callbacks in the same group to overlap.

# MultiThreadedExecutor runs ROS callbacks using multiple worker threads.
from rclpy.executors import MultiThreadedExecutor

from rclpy.node import Node # provides ROS publishers, subscribers, services, and timers.
from std_msgs.msg import String
from std_srvs.srv import Trigger # ROS service with an empty request and a success/message response.

# Mission is our custom ROS action defined in Mission.action.
from opossum_interfaces.action import Mission


class Coordinator(Node):
    def __init__(self):
        # initializes the ROS node with the given name.
        super().__init__('coordinator')

        # Allow telemetry callbacks to run while the mission is waiting.
        self.group = ReentrantCallbackGroup()

        # Protect mission reservation and release from overlapping goal requests.
        self.lock = Lock()

        # Track the current mission.
        self.phase = 'IDLE'
        self.active_child = None
        self.reserved = False

        # Child assignment based on collision_watcher.yaml.
        # TODO (Team): Match this parameter with the final drone assignments.
        # declare_parameter sets a default and get_parameter reads the configured value.
        self.declare_parameter('child_id', 2)
        self.child_id = self.get_parameter('child_id').value

        # Store parent and collision status.
        self.parent_state = None
        self.parent_seen = 0.0

        self.collision_state = None
        self.collision_seen = 0.0
        self.collision_active = False

        # Store flight, task, and docking states for each child.
        self.child_state = {1: None, 2: None}
        self.child_seen = {1: 0.0, 2: 0.0}
        self.task_state = {1: None, 2: None}
        self.docking_state = {1: None, 2: None}

        # create_publisher sends messages and create_subscription receives them through callbacks.
        self.command_pub = {}
        self.docking_pub = {}

        # TODO (Michael): Confirm parent command and state topics and types.
        self.parent_pub = self.create_publisher(String, '/TODO/parent/command', 10)
        self.create_subscription(String, '/TODO/parent/state', self.on_parent_state, 10, callback_group=self.group)

        # Receive collision status from docking/collision_watcher.py.
        self.create_subscription(String, '/gcs/collision/status', self.on_collision, 10, callback_group=self.group)

        # Create publishers for both drone IDs.
        for child_id in (1, 2):

            # Existing ESP32 firmware command topic.
            self.command_pub[child_id] = self.create_publisher(String, f'/gcs/drone_{child_id}/command', 10)

            # TODO (Gauri): Confirm docking command topic and type.
            self.docking_pub[child_id] = self.create_publisher(String, f'/TODO/docking/drone_{child_id}/command', 10)

        # Existing ESP32 firmware state topics.
        self.create_subscription(String, '/drone_1/state', self.on_child_1_state, 10, callback_group=self.group)
        self.create_subscription(String, '/drone_2/state', self.on_child_2_state, 10, callback_group=self.group)

        # TODO (Child mission team): Confirm mission status topics and types.
        self.create_subscription(String, '/TODO/mission/drone_1/state', self.on_child_1_task, 10, callback_group=self.group)
        self.create_subscription(String, '/TODO/mission/drone_2/state', self.on_child_2_task, 10, callback_group=self.group)

        # TODO (Gauri): Confirm docking status topics and types.
        self.create_subscription(String, '/TODO/docking/drone_1/state', self.on_child_1_docking, 10, callback_group=self.group)
        self.create_subscription(String, '/TODO/docking/drone_2/state', self.on_child_2_docking, 10, callback_group=self.group)






        # Publish the overall coordinator state.
        self.phase_pub = self.create_publisher(String, '/coordinator/state', 10)

        self.action_server = ActionServer(self, Mission, '/coordinator/mission', execute_callback=self.execute_mission, goal_callback=self.accept_goal, cancel_callback=self.cancel_goal, callback_group=self.group)
        self.create_service(Trigger, '/coordinator/status', self.status_callback, callback_group=self.group)
        self.create_timer(0.5, self.publish_phase, callback_group=self.group)

        self.get_logger().info('Project Opossum coordinator initialized')

    # Receive parent status.
    def on_parent_state(self, msg):
        self.parent_state = msg.data.strip().lower() # remove surrounding whitespace and convert to lowercase.
        self.parent_seen = time.monotonic() # monotonic returns a clock value for measuring elapsed time.

    # Receive collision status.
    def on_collision(self, msg):
        self.collision_state = msg.data.strip().lower()
        self.collision_seen = time.monotonic()

    # Receive child flight states.
    def on_child_1_state(self, msg):
        self.child_state[1] = msg.data.strip().lower()
        self.child_seen[1] = time.monotonic()

    def on_child_2_state(self, msg):
        self.child_state[2] = msg.data.strip().lower()
        self.child_seen[2] = time.monotonic()

    # Receive child task states.
    def on_child_1_task(self, msg):
        self.task_state[1] = msg.data.strip().lower()

    def on_child_2_task(self, msg):
        self.task_state[2] = msg.data.strip().lower()

    # Receive child docking states.
    def on_child_1_docking(self, msg):
        self.docking_state[1] = msg.data.strip().lower()

    def on_child_2_docking(self, msg):
        self.docking_state[2] = msg.data.strip().lower()

    # Send a command to the corresponding ROS module.
    def send(self, publisher, command):
        msg = String()
        msg.data = command

        # publish sends the message to the ROS topic.
        publisher.publish(msg)

        # get_logger provides ROS logging functions.
        self.get_logger().info(f'Sent command: {command}')

    # Update the current mission phase.
    def set_phase(self, phase):
        self.phase = phase
        self.publish_phase()

        self.get_logger().info(f'Mission phase: {phase}')

    def publish_phase(self):
        msg = String()
        msg.data = self.phase

        self.phase_pub.publish(msg)

    # Check whether telemetry was recently received.
    def fresh(self, timestamp):
        if timestamp == 0.0:
            return False

        if time.monotonic() - timestamp >= 3.0:
            return False

        return True

    # Respond to coordinator status requests.
    def status_callback(self, request, response):
        response.success = True
        response.message = f'phase={self.phase}, child={self.active_child}, parent={self.parent_state}, collision={self.collision_state}'

        return response

    # Accept one mission at a time when the system is ready.
    def accept_goal(self, goal_request):
        child_id = goal_request.child_id

        # with acquires the lock and automatically releases it when leaving the block.
        with self.lock:
            if self.reserved:
                return GoalResponse.REJECT

            if child_id != 1 and child_id != 2:
                return GoalResponse.REJECT

            if child_id != self.child_id:
                return GoalResponse.REJECT

            if not self.fresh(self.collision_seen):
                return GoalResponse.REJECT

            # Collision monitoring may be idle before takeoff.
            if self.collision_state != 'idle' and self.collision_state != 'clear':
                return GoalResponse.REJECT

            if not self.fresh(self.parent_seen):
                return GoalResponse.REJECT

            # TODO (Michael): Confirm the parent readiness state.
            if self.parent_state != 'todo_ready':
                return GoalResponse.REJECT

            if not self.fresh(self.child_seen[child_id]):
                return GoalResponse.REJECT

            if self.child_state[child_id] != 'disarmed':
                return GoalResponse.REJECT

            self.reserved = True

            return GoalResponse.ACCEPT

    # Accept mission cancellation requests.
    def cancel_goal(self, goal_handle):
        return CancelResponse.ACCEPT

    # Check conditions that prevent mission progression.
    def check_safety(self, goal_handle):

        if not rclpy.ok():
            return 'ROS shutdown'

        if goal_handle.is_cancel_requested:
            return 'mission cancelled'

        # Check whether telemetry is still being received.
        if not self.fresh(self.collision_seen):
            return 'collision monitoring lost'

        if not self.fresh(self.parent_seen):
            return 'parent telemetry lost'

        if not self.fresh(self.child_seen[self.active_child]):
            return 'child telemetry lost'

        # Collision states from Gauri's collision_watcher.py.
        if self.collision_state != 'idle' and self.collision_state != 'clear':
            return f'Collision status: {self.collision_state}'

        state = self.child_state[self.active_child]

        if state == 'killed':
            return 'child flight terminated'

        # Allow the collision watcher to initialize during takeoff.
        if self.collision_state == 'idle':
            if state == 'mission' or state == 'returning_home':
                if self.phase != 'LAUNCHING' or self.collision_active:
                    return 'collision monitoring inactive'

        return None

    # Get the current state from the specified module.
    def get_state(self, source):
        child_id = self.active_child

        if source == 'parent':
            return self.parent_state

        elif source == 'child':
            return self.child_state[child_id]

        elif source == 'task':
            return self.task_state[child_id]

        elif source == 'docking':
            return self.docking_state[child_id]

        elif source == 'collision':
            return self.collision_state

        return None

    # Wait for a module to report the expected state.
    def wait_for(self, goal_handle, source, expected, failed, timeout, stage):
        start = time.monotonic()

        while rclpy.ok():

            error = self.check_safety(goal_handle)

            if error is not None:
                return error

            state = self.get_state(source)

            if failed is not None and state == failed:
                return f'{stage} failed'

            if state == expected:
                return None

            if time.monotonic() - start >= timeout:
                return f'{stage} timed out'

            feedback = Mission.Feedback()
            feedback.phase = self.phase
            feedback.detail = f'Waiting for {stage}'

            # publish_feedback sends progress updates to the action client.
            goal_handle.publish_feedback(feedback)

            # sleep pauses this mission thread while other ROS callbacks can run.
            time.sleep(0.2)

        return 'ROS shutdown'

    # Prepare the parent for child deployment.
    def prepare_launch(self, goal_handle):

        # TODO (Michael): Confirm launch preparation command and states.
        self.parent_state = None
        self.send(self.parent_pub, 'TODO_PREPARE_LAUNCH')

        error = self.wait_for(goal_handle, 'parent', 'todo_launch_ready', 'todo_failed', 30.0, 'parent launch preparation')

        return error

    # Prepare the child firmware for its flight sequence.
    def arm_child(self, goal_handle):
        child_id = self.active_child

        # COMMAND_ARM prepares the firmware, not physical PX4 arming.
        self.send(self.command_pub[child_id], 'COMMAND_ARM')

        error = self.wait_for(goal_handle, 'child', 'armed', 'killed', 20.0, 'child firmware preparation')

        return error

    # Begin the child's arming and takeoff sequence.
    def launch_child(self, goal_handle):
        child_id = self.active_child

        self.task_state[child_id] = None
        self.collision_active = False

        self.send(self.command_pub[child_id], 'COMMAND_MISSION_START')

        error = self.wait_for(goal_handle, 'child', 'mission', 'killed', 20.0, 'mission start')

        if error is not None:
            return error

        # Confirm collision monitoring is active.
        error = self.wait_for(goal_handle, 'collision', 'clear', 'tripped', 3.0, 'collision monitoring')

        if error is not None:
            return error

        self.collision_active = True

        # TODO (Child mission team): Confirm actual takeoff status.
        error = self.wait_for(goal_handle, 'task', 'todo_airborne', 'todo_failed', 30.0, 'takeoff confirmation')

        return error

    # Wait for the child to complete its assigned task.
    def run_task(self, goal_handle):

        # TODO (Child mission team): Confirm task completion and failure states.
        error = self.wait_for(goal_handle, 'task', 'todo_complete', 'todo_failed', 300.0, 'task execution')

        return error

    # Prepare the parent for child recovery.
    def prepare_recovery(self, goal_handle):

        # TODO (Michael): Confirm recovery preparation command and states.
        self.parent_state = None
        self.send(self.parent_pub, 'TODO_PREPARE_RECOVERY')

        error = self.wait_for(goal_handle, 'parent', 'todo_recovery_ready', 'todo_failed', 30.0, 'parent recovery preparation')

        return error

    # Begin the return, alignment, and docking sequence.
    def dock_child(self, goal_handle):
        child_id = self.active_child

        self.docking_state[child_id] = None

        # TODO (Gauri): Confirm docking command and result states.
        # Manhattan arrival alone does not confirm physical docking.
        self.send(self.docking_pub[child_id], 'TODO_START')

        error = self.wait_for(goal_handle, 'docking', 'todo_docked_and_disarmed', 'todo_failed', 120.0, 'docking')

        return error

    # Confirm docking and child disarming.
    def verify_landing(self, goal_handle):
        child_id = self.active_child

        # TODO (Gauri & firmware team): Verify physical docking and PX4 disarm.
        if self.docking_state[child_id] != 'todo_docked_and_disarmed':
            return 'physical docking and disarm not confirmed'

        error = self.wait_for(goal_handle, 'child', 'disarmed', 'killed', 20.0, 'landing confirmation')

        return error

    # Execute the complete parent-child mission.
    def execute_mission(self, goal_handle):
        child_id = goal_handle.request.child_id

        self.active_child = child_id
        self.task_state[child_id] = None
        self.docking_state[child_id] = None
        self.collision_active = False

        # Result stores the final response returned to the action client.
        result = Mission.Result()
        error = None

        try:
            # Prepare the parent for deployment.
            error = self.check_safety(goal_handle)

            if error is None:
                self.set_phase('PARENT_LAUNCH_PREP')
                error = self.prepare_launch(goal_handle)

            # Prepare the selected child.
            if error is None:
                error = self.check_safety(goal_handle)

            if error is None:
                self.set_phase('ARMING')
                error = self.arm_child(goal_handle)

            # Launch the child.
            if error is None:
                error = self.check_safety(goal_handle)

            if error is None:
                self.set_phase('LAUNCHING')
                error = self.launch_child(goal_handle)

            # Wait for task completion.
            if error is None:
                self.set_phase('TASK_ACTIVE')
                error = self.run_task(goal_handle)

            # Prepare the parent for recovery.
            if error is None:
                error = self.check_safety(goal_handle)

            if error is None:
                self.set_phase('PARENT_RECOVERY_PREP')
                error = self.prepare_recovery(goal_handle)

            # Return and dock the child.
            if error is None:
                error = self.check_safety(goal_handle)

            if error is None:
                self.set_phase('DOCKING')
                error = self.dock_child(goal_handle)

            # Confirm landing and disarming.
            if error is None:
                self.set_phase('VERIFY_LANDING')
                error = self.verify_landing(goal_handle)

            if error is None:
                error = self.check_safety(goal_handle)

        except Exception as exception:
            error = str(exception)

        try:
            # Complete the mission if every stage succeeded.
            if error is None:
                self.set_phase('COMPLETE')

                result.success = True
                result.message = f'Child {child_id} mission completed'

                # succeed marks the ROS action as successfully completed.
                goal_handle.succeed()

            else:
                self.stop_mission(child_id)

                result.success = False
                result.message = error + '; operator must verify aircraft safety'

                if goal_handle.is_cancel_requested:
                    # canceled marks the action as cancelled.
                    goal_handle.canceled()

                else:
                    # abort marks the action as failed.
                    goal_handle.abort()

                self.get_logger().error(result.message)

            return result

        finally:
            # Release the coordinator after the mission finishes.
            with self.lock:
                self.active_child = None
                self.reserved = False
                self.collision_active = False

    # Stop mission progression following cancellation or failure.
    def stop_mission(self, child_id):

        if self.phase == 'DOCKING' or self.phase == 'VERIFY_LANDING':

            # TODO (Gauri): Confirm docking cancellation command.
            if rclpy.ok():
                self.send(self.docking_pub[child_id], 'TODO_CANCEL')

        self.set_phase('STOPPED')

        # TODO (Team): Connect the verified aircraft abort procedure.
        self.get_logger().error('TODO: Aircraft abort integration required')


# Initialize ROS 2 and run the coordinator.
def main():
    # init initializes ROS before creating the node.
    rclpy.init()

    node = Coordinator()

    # Use four ROS worker threads so waiting does not block incoming telemetry.
    executor = MultiThreadedExecutor(num_threads=4)

    executor.add_node(node)

    try:
        # spin processes ROS callbacks until shutdown.
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        # shutdown stops the executor and waits for its workers to finish.
        executor.shutdown()

        node.action_server.destroy()

        node.destroy_node()

        rclpy.try_shutdown()


if __name__ == '__main__':
    main()