# 直接将sentence发出，无需外接设备

import serial

from nmea_msgs.msg import Sentence
import rclpy

from libnmea_navsat_driver.driver import Ros2NMEADriver

def timer_callback(driver,nmea_pub,frame_id):
    sentence = Sentence()
    sentence.header.stamp = driver.get_clock().now().to_msg()
    sentence.header.frame_id = frame_id
    sentence.sentence = "$GPGGA,000000.00,0000.0000,S,00000.0000,W,0,00,0.0,0.00,M,0.00,M,,*52"
    nmea_pub.publish(sentence)
    
    sentence.header.stamp = driver.get_clock().now().to_msg()
    sentence.header.frame_id = frame_id
    sentence.sentence = "$GTIMU,0,1147.650,-0.0576,-0.1037,-0.0015,-0.0085,-0.0033,0.9972,38.0*75"
    nmea_pub.publish(sentence)

    sentence.header.stamp = driver.get_clock().now().to_msg()
    sentence.header.frame_id = frame_id
    sentence.sentence = "$GPFPD,1356,20.60,0.000,0.000,0.000,0.000000000,0.000000000,0.000,0.000,0.000,0.000,0.000,0,0,0*72"
    nmea_pub.publish(sentence)
    

def main(args=None):
    rclpy.init(args=args)

    driver = Ros2NMEADriver()

    nmea_pub = driver.create_publisher(Sentence, "nmea_sentence", 10)

    serial_port = driver.declare_parameter('port', '/dev/ttyUSB0').value
    serial_baud = driver.declare_parameter('baud', 115200).value

    # Get the frame_id
    frame_id = driver.get_frame_id()
    
    time_period=0.01
    
    try:
        timer=driver.create_timer(time_period,lambda:timer_callback(driver,nmea_pub,frame_id))
        rclpy.spin(driver)
        
    except Exception as e:
        driver.get_logger().error("Ros error: {0}".format(e))
        
    finally:
        # driver.destroy_timer(timer)  
        nmea_pub.destroy()
        rclpy.shutdown()

    # try:
        
    #     GPS = serial.Serial(port=serial_port, baudrate=serial_baud, timeout=2)
    #     try:
    #         while rclpy.ok():
    #             data = GPS.readline().strip()

    #             sentence = Sentence()
    #             sentence.header.stamp = driver.get_clock().now().to_msg()
    #             sentence.header.frame_id = frame_id
    #             sentence.sentence = data.decode("ascii")
    #             nmea_pub.publish(sentence)

    #     except Exception as e:
    #         driver.get_logger().error("Ros error: {0}".format(e))
    #         GPS.close()  # Close GPS serial port
    # except serial.SerialException as ex:
    #     driver.get_logger().fatal("Could not open serial port: I/O error({0}): {1}".format(ex.errno, ex.strerror))
