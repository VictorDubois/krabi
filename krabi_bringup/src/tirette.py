#!/usr/bin/env python3
import rclpy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from time import sleep

def main():
    rclpy.init()
    node = rclpy.create_node('tirette_publisher')
    publisher = node.create_publisher(Bool, 'tirette', 10)

    # hold_tirette: the tirette stays inserted until the service pull_tirette is called (time to
    # try the recalage bordure). Otherwise, it is pulled after 5 s, as before.
    node.declare_parameter('hold_tirette', False)
    auto_pulled = not node.get_parameter('hold_tirette').value
    pulled = False

    def pull_tirette(_request, response):
        nonlocal pulled
        pulled = True
        response.success = True
        response.message = 'tirette pulled'
        return response

    node.create_service(Trigger, 'pull_tirette', pull_tirette)
    
    msg = Bool()
    msg.data = False  

    node.get_logger().info('Publish: %r' % msg.data)
    n = 0
    while rclpy.ok() and ((n < (100 + 50) or not auto_pulled) and not pulled):  # Publish the message for 5s + 10s (homing), or until pulled
        n += 1
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
        sleep(0.1)

    msg.data = True  

    node.get_logger().info('Publish: %r' % msg.data)
    while rclpy.ok():
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
        sleep(0.1)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()