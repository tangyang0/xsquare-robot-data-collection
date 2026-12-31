import rclpy
from protocol.srv import RequestIsAtHome

rclpy.init()
n = rclpy.create_node(
    "capture_home_verification", start_parameter_services=False, enable_rosout=False
)
c = n.create_client(RequestIsAtHome, "/realtime_controller_manager/is_robot_at_home")
if not c.wait_for_service(timeout_sec=2):
    raise SystemExit(2)
f = c.call_async(RequestIsAtHome.Request())
rclpy.spin_until_future_complete(n, f, timeout_sec=2)
if not f.done() or not f.result().res:
    raise SystemExit(3)
print("HOME_OK")
