from dataclasses import dataclass

@dataclass
class AlgorithmParams:
    DETECTION_DISTANCE = 20.0 # [m]

@dataclass
class NodeParameters:
    SPIN_PERIOD = 0.05

@dataclass
class TopicNames:
    SUBSCRIBER_ACTUATION = 'actuation_node_subscriber'
    PUBLISHER_CONTROL = 'control_node_publisher'