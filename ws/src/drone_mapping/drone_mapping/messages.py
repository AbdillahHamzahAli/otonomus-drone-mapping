"""QoS dan nama topik PX4."""
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
PX4_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)


def px4_topic(direction, name, msg_type):
    """PX4 menambahkan _vN pada topik yang pesannya sudah berversi."""
    version = getattr(msg_type, 'MESSAGE_VERSION', 0)
    return f'/fmu/{direction}/{name}' + (f'_v{version}' if version else '')
