# Software License Agreement (BSD License)
#
# Copyright (c) 2013, Eric Perko
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the names of the authors nor the names of their
#    affiliated organizations may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import importlib.util

import serial

import rclpy

from libnmea_navsat_driver.driver import Ros2NMEADriver


_MAVROS_MSGS_NAME = 'mavros_msgs'
_RTCM_MSGS_NAME = 'rtcm_msgs'


def _resolve_rtcm_subscription(driver):
    rtcm_message_package = driver.declare_parameter('rtcm_message_package', _RTCM_MSGS_NAME).value
    rtcm_topic = driver.declare_parameter('rtcm_topic', 'rtcm').value

    if rtcm_message_package == _RTCM_MSGS_NAME:
        if importlib.util.find_spec(_RTCM_MSGS_NAME) is None:
            driver.get_logger().fatal(
                'rtcm_message_package is set to %s, but the package is not installed.' % rtcm_message_package)
            return None, None, None

        from rtcm_msgs.msg import Message as rtcm_msgs_Message
        return rtcm_topic, rtcm_msgs_Message, lambda message: bytes(message.message)

    if rtcm_message_package == _MAVROS_MSGS_NAME:
        if importlib.util.find_spec(_MAVROS_MSGS_NAME) is None:
            driver.get_logger().fatal(
                'rtcm_message_package is set to %s, but the package is not installed.' % rtcm_message_package)
            return None, None, None

        from mavros_msgs.msg import RTCM as mavros_msgs_RTCM
        return rtcm_topic, mavros_msgs_RTCM, lambda message: bytes(message.data)

    driver.get_logger().fatal(
        'Unsupported rtcm_message_package: %s. Expected one of [%s, %s].' % (
            rtcm_message_package, _RTCM_MSGS_NAME, _MAVROS_MSGS_NAME))
    return None, None, None


def _forward_rtcm_to_gps(rtcm_message, driver, gps_serial, payload_getter):
    payload = payload_getter(rtcm_message)
    if not payload:
        return

    try:
        gps_serial.write(payload)
        gps_serial.flush()
    except serial.SerialException as exc:
        driver.get_logger().error('Failed to write RTCM to GPS serial port: %s' % exc)


def main(args=None):
    rclpy.init(args=args)

    driver = Ros2NMEADriver()
    frame_id = driver.get_frame_id()

    serial_port = driver.declare_parameter('port', '/dev/ttyUSB0').value
    serial_baud = driver.declare_parameter('baud', 4800).value

    try:
        gps_serial = serial.Serial(port=serial_port, baudrate=serial_baud, timeout=0.2)

        rtcm_topic, rtcm_message_type, payload_getter = _resolve_rtcm_subscription(driver)
        if rtcm_message_type is None:
            gps_serial.close()
            return

        driver.create_subscription(
            rtcm_message_type,
            rtcm_topic,
            lambda message: _forward_rtcm_to_gps(message, driver, gps_serial, payload_getter),
            10)

        driver.get_logger().info(
            'Successfully connected to %s at %s. Forwarding RTCM from topic %s.' % (
                serial_port, serial_baud, rtcm_topic))
        try:
            while rclpy.ok():
                rclpy.spin_once(driver, timeout_sec=0.1)

                data = gps_serial.readline().strip()
                if not data:
                    continue

                try:
                    if isinstance(data, bytes):
                        data = data.decode('utf-8')
                    driver.add_sentence(data, frame_id)
                except ValueError as e:
                    driver.get_logger().debug(
                        'Value error, likely due to missing fields in the NMEA message. Error was: %s. '
                        'Please report this issue at github.com/ros-drivers/nmea_navsat_driver, including a bag file '
                        'with the NMEA sentences that caused it.' % e)

        except Exception as e:
            driver.get_logger().error('Ros error: {0}'.format(e))
        finally:
            if gps_serial.is_open:
                gps_serial.close()
    except serial.SerialException as ex:
        driver.get_logger().fatal('Could not open serial port: I/O error({0}): {1}'.format(ex.errno, ex.strerror))
