import rclpy
from typing import Optional
from dataclasses import dataclass

from driverless_msgs.msg import Actuation

from . import configuration
from .node_wrapper import NodeAdapter as Node
from .path_planning.providers import FakePathPlanning

from PythonRobotics.PathTracking.model_predictive_speed_and_steer_control.mpc_config import *
from PythonRobotics.PathTracking.model_predictive_speed_and_steer_control.enums import LogLevel
from PythonRobotics.PathTracking.model_predictive_speed_and_steer_control.mpc_controller import MPCController
from PythonRobotics.PathTracking.model_predictive_speed_and_steer_control.geometry import State

@dataclass
class TopicNames:
    SUBSCRIBER_ACTUATION = 'actuation_node_subscriber'
    PUBLISHER_CONTROL = 'control_node_publisher'

@dataclass
class NodeParameters:
    SPIN_PERIOD = 0.05 # [s]

class ControlNode(Node):

    def __init__(self, mpc_config: MpcConfig, mpc_controller: MPCController):
        super().__init__(TopicNames.PUBLISHER_CONTROL)
        self.log("Initialized.")
        self._publisher = self.create_publisher(Actuation, TopicNames.SUBSCRIBER_ACTUATION, 10)
        self.log("Publisher created.")
        timer_period = NodeParameters.SPIN_PERIOD
        
        self._mpc_config = mpc_config
        self._mpc = mpc_controller
        self._mpc.bind_log_action(self.log)
        self.log("Launching timer.")
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self._car_state: Optional[State] = None

    def timer_callback(self):
        self.log()
        self.log('Timer callback called', LogLevel.Debug)
        next_state, next_action = self._mpc.next_action(self._car_state)
        self._car_state = next_state
        self.log(f'Received actuation action: {next_action}')
        if next_action is None:
            self.log(f'Callback ended')
            return
        
        actuation_msg = Actuation()
        actuation_msg.accel = next_action.acceleration

        actuation_msg.steer = map_to_range(
            next_action.steering_angle,
            self._mpc_config.vehicle.MAX_STEER,
            1.0)
        
        self._publish(actuation_msg)

    def halt_and_show_stats(self):
        for sub in self.subscriptions:
            self.destroy_subscription(sub)
        for pub in self.publishers:
            self.destroy_publisher(pub)
        #self._show_stats()
        
    def _publish(self, msg: Actuation):
        self._publisher.publish(msg)
        self.log(f'Published: "{msg}"')


def map_to_range(angle, leftMax, rightMax):
    """ Maps a value from one range to another.
    <angle> should be a value in the range [-<leftMax>, <leftMax>]
    and it will be mapped into the range [-<rightMax>, <rightMax>].
    The words "left" and "right" are used to indicate the direction of the conversion:
    <angle> ∈ <Range> --> <angle> ∈ <Range>

    Args:
        angle (float): the angle to be mapped.
        leftMax (float): the maximum value of the left range.
        rightMax (float): the maximum value of the right range.

    Returns:
        float: the mapped value in the new range.
    """
    if leftMax is 0.0:
        return rightMax
    
    leftMax, rightMax = abs(leftMax), abs(rightMax)
    leftMin, rightMin = -leftMax, -rightMax
    leftSpan, rightSpan = leftMax - leftMin, rightMax - rightMin

    valueScaled = float(angle - leftMin) / float(leftSpan)

    result = rightMin + (valueScaled * rightSpan)
    return result
	
def main(args=None):
    rclpy.init(args=args)
    
    path_provider = FakePathPlanning(
        configuration.mpc_config.simulation,
        configuration.route_type)
    
    mpc_controller = MPCController(
        configuration.mpc_config, path_provider)
    
    node = ControlNode(configuration.mpc_config, mpc_controller)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.log('Keyboard interrupt, shutting down.', LogLevel.Warn)
    except Exception as e:
        node.log(f'Exception occurred: {e}', LogLevel.Error)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
