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
    pulled = [not node.get_parameter('hold_tirette').value]

    def pull_tirette(_request, response):
        pulled[0] = True
        response.success = True
        response.message = 'tirette pulled'
        return response

    node.create_service(Trigger, 'pull_tirette', pull_tirette)
    
    msg = Bool()
    msg.data = False  

    sleep(9) # Wait 9s, to account for the billig init.

    n = 0
    while rclpy.ok() and (n < 50 or not pulled[0]):  # Publish the message for 5s (or until pulled)
        n += 1
        publisher.publish(msg)
        node.get_logger().info('Published: %r' % msg.data)
        rclpy.spin_once(node, timeout_sec=0.1)
        sleep(0.1)

    msg.data = True  

    while rclpy.ok():
        publisher.publish(msg)
        node.get_logger().info('Published: %r' % msg.data)
        rclpy.spin_once(node, timeout_sec=0.1)
        sleep(0.1)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()