import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String

PROGRESS = {"INIT": 0.0, "TAKEOFF": 15.0, "EXPLORE": 50.0, "RETURN_EXIT": 85.0, "LAND": 95.0, "DONE": 100.0}

class GCSMissionBridge(Node):
    def __init__(self):
        super().__init__("gcs_mission_bridge")
        self.state, self.survivors = "INIT", 0
        self.pub = self.create_publisher(String, "/airmouse/mission/status", 10)
        self.create_subscription(String, "/airmouse/mission_state", self.on_s, 10)
        self.create_subscription(Int32, "/airmouse/survivor_count", self.on_c, 10)
        self.create_timer(2.0, self.tick)
    def on_s(self, m): self.state = m.data
    def on_c(self, m): self.survivors = int(m.data)
    def tick(self):
        self.pub.publish(String(data=json.dumps({"status": self.state, "progress": PROGRESS.get(self.state, 0.0), "survivors": self.survivors})))

def main(args=None):
    rclpy.init(args=args)
    n = GCSMissionBridge()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == "__main__": main()
