import serial

from nmea_msgs.msg import Sentence
import rclpy

from libnmea_navsat_driver.driver import Ros2NMEADriver

from functools import partial

def rtcm_callback(rtcm, driver, gps_conn):
    gps_conn.write(rtcm)
        
def main(args=None):
    rclpy.init(args=args)

    driver = Ros2NMEADriver()

    nmea_pub = driver.create_publisher(Sentence, "nmea_sentence", 10)

    serial_port = driver.declare_parameter('port', '/dev/ttyUSB0').value
    serial_baud = driver.declare_parameter('baud', 4800).value

    # Get the frame_id
    frame_id = driver.get_frame_id()

    try:
        gps_conn = serial.Serial(port=serial_port, baudrate=serial_baud, timeout=2)
        try:
            while rclpy.ok():
                data = gps_conn.readline().strip()

                sentence = Sentence()
                sentence.header.stamp = driver.get_clock().now().to_msg()
                sentence.header.frame_id = frame_id
                sentence.sentence = data.decode("ascii")
                nmea_pub.publish(sentence)

        except Exception as e:
            driver.get_logger().error("Ros error: {0}".format(e))
            gps_conn.close()  # Close GPS serial port

        driver.create_subscription(
            Sentence, 'nmea_sentence', partial(rtcm_callback, driver, gps_conn), 10)
    except serial.SerialException as ex:
        driver.get_logger().fatal("Could not open serial port: I/O error({0}): {1}".format(ex.errno, ex.strerror))
