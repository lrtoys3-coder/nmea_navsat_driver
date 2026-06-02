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

import math

import rclpy

from nmea_msgs.msg import Sentence
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus, TimeReference
from geometry_msgs.msg import PoseWithCovarianceStamped, QuaternionStamped, TwistWithCovariance, TwistWithCovarianceStamped
from tf_transformations import quaternion_from_euler
from libnmea_navsat_driver.checksum_utils import check_nmea_checksum
from libnmea_navsat_driver import parser

class Ros2NMEADriver(Node):
    def __init__(self):
        super().__init__('nmea_navsat_driver')

        self.time_ref_source = self.declare_parameter('time_ref_source', 'gps').value
        self.use_RMC = self.declare_parameter('useRMC', False).value
        self.use_GNSS_time = self.declare_parameter('use_GNSS_time', False).value
        self.publish_nmea_sentence = self.declare_parameter('publish_nmea_sentence', False).value
        self.publish_fix = self.declare_parameter('publish_fix', True).value
        self.publish_vel = self.declare_parameter('publish_vel', True).value
        self.publish_vel_twist = self.declare_parameter('publish_vel_twist', True).value
        self.publish_heading = self.declare_parameter('publish_heading', True).value
        self.publish_orientation = self.declare_parameter('publish_orientation', True).value
        self.publish_imu = self.declare_parameter('publish_imu', True).value
        self.publish_time_reference = self.declare_parameter('publish_time_reference', True).value
        self.valid_fix = False

        self.nmea_pub = self.create_publisher(Sentence, 'nmea_sentence', 10) if self.publish_nmea_sentence else None
        self.fix_pub = self.create_publisher(NavSatFix, 'fix', 10) if self.publish_fix else None
        self.vel_pub = self.create_publisher(TwistWithCovarianceStamped, 'vel', 10) if self.publish_vel else None
        self.vel_cov_pub = self.create_publisher(TwistWithCovariance, 'vel_twist', 10) if self.publish_vel_twist else None
        self.heading_pub = self.create_publisher(QuaternionStamped, 'heading', 10) if self.publish_heading else None
        self.orientation_pub = self.create_publisher(PoseWithCovarianceStamped, 'orientation', 10) if self.publish_orientation else None
        self.imu_pub = self.create_publisher(Imu, 'imu_raw', 10) if self.publish_imu else None

        if not self.use_GNSS_time and self.publish_time_reference:
            self.time_ref_pub = self.create_publisher(TimeReference, 'time_reference', 10)

        # epe = estimated position error
        self.default_epe_quality0 = self.declare_parameter('epe_quality0', 1000000).value
        self.default_epe_quality1 = self.declare_parameter('epe_quality1', 4.0).value
        self.default_epe_quality2 = self.declare_parameter('epe_quality2', 0.1).value
        self.default_epe_quality4 = self.declare_parameter('epe_quality4', 0.02).value
        self.default_epe_quality5 = self.declare_parameter('epe_quality5', 4.0).value
        self.default_epe_quality9 = self.declare_parameter('epe_quality9', 3.0).value
        self.default_velocity_covariance = self.declare_parameter('velocity_covariance', 0.04).value
        self.default_velocity_angular_covariance = self.declare_parameter(
            'velocity_angular_covariance', 99999.0).value
        self.default_orientation_covariance = self.declare_parameter('orientation_covariance', 0.0012).value
        self.default_orientation_position_covariance = self.declare_parameter(
            'orientation_position_covariance', 99999.0).value
        self.default_imu_angular_velocity_covariance = self.declare_parameter(
            'imu_angular_velocity_covariance', 0.0004).value
        self.default_imu_linear_acceleration_covariance = self.declare_parameter(
            'imu_linear_acceleration_covariance', 0.01).value

        self.using_receiver_epe = False

        self.lon_std_dev = float("nan")
        self.lat_std_dev = float("nan")
        self.alt_std_dev = float("nan")

        """Format for this dictionary is the fix type from a GGA message as the key, with
        each entry containing a tuple consisting of a default estimated
        position error, a NavSatStatus value, and a NavSatFix covariance value."""
        self.gps_qualities = {
            # Unknown
            -1: [
                self.default_epe_quality0,
                NavSatStatus.STATUS_NO_FIX,
                NavSatFix.COVARIANCE_TYPE_UNKNOWN
            ],
            # Invalid
            0: [
                self.default_epe_quality0,
                NavSatStatus.STATUS_NO_FIX,
                NavSatFix.COVARIANCE_TYPE_UNKNOWN
            ],
            # SPS
            1: [
                self.default_epe_quality1,
                NavSatStatus.STATUS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # DGPS
            2: [
                self.default_epe_quality2,
                NavSatStatus.STATUS_SBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # RTK Fix
            4: [
                self.default_epe_quality4,
                NavSatStatus.STATUS_GBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # RTK Float
            5: [
                self.default_epe_quality5,
                NavSatStatus.STATUS_GBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # WAAS
            9: [
                self.default_epe_quality9,
                NavSatStatus.STATUS_GBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ]
        }

    # Returns True if we successfully did something with the passed in
    # nmea_string
    def add_sentence(self, nmea_string, frame_id, timestamp=None):
        if self.publish_nmea_sentence and timestamp is None and self.nmea_pub is not None:
            current_raw_time = self.get_clock().now().to_msg()
            nmea_msg = Sentence()
            nmea_msg.header.stamp = current_raw_time
            nmea_msg.header.frame_id = frame_id
            nmea_msg.sentence = nmea_string
            self.nmea_pub.publish(nmea_msg)

        if not check_nmea_checksum(nmea_string):
            self.get_logger().warn("Received a sentence with an invalid checksum. " +
                                   "Sentence was: %s" % nmea_string)
            return False

        parsed_sentence = parser.parse_nmea_sentence(nmea_string)
        if not parsed_sentence:
            self.get_logger().debug("Failed to parse NMEA sentence. Sentence was: %s" % nmea_string)
            return False

        if timestamp:
            current_time = timestamp
        else:
            current_time = self.get_clock().now().to_msg()

        current_fix = NavSatFix()
        current_fix.header.stamp = current_time
        current_fix.header.frame_id = frame_id
        if not self.use_GNSS_time:
            current_time_ref = TimeReference()
            current_time_ref.header.stamp = current_time
            current_time_ref.header.frame_id = frame_id
            if self.time_ref_source:
                current_time_ref.source = self.time_ref_source
            else:
                current_time_ref.source = frame_id

        if not self.use_RMC and 'GGA' in parsed_sentence:
            current_fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

            data = parsed_sentence['GGA']
            if self.use_GNSS_time:
                current_fix.header.stamp = rclpy.time.Time(seconds=data['utc_time'][0], nanoseconds=data['utc_time'][1]).to_msg()

            fix_type = data['fix_type']
            if not (fix_type in self.gps_qualities):
                fix_type = -1
            gps_qual = self.gps_qualities[fix_type]
            default_epe = gps_qual[0]
            current_fix.status.status = gps_qual[1]
            current_fix.position_covariance_type = gps_qual[2]
            if current_fix.status.status > 0:
                self.valid_fix = True
            else:
                self.valid_fix = False

            current_fix.status.service = NavSatStatus.SERVICE_GPS
            latitude = data['latitude']
            if data['latitude_direction'] == 'S':
                latitude = -latitude
            current_fix.latitude = latitude

            longitude = data['longitude']
            if data['longitude_direction'] == 'W':
                longitude = -longitude
            current_fix.longitude = longitude

            # Altitude is above ellipsoid, so adjust for mean-sea-level
            altitude = data['altitude'] + data['mean_sea_level']
            current_fix.altitude = altitude

            # use default epe std_dev unless we've received a GST sentence with epes
            if not self.using_receiver_epe or math.isnan(self.lon_std_dev):
                self.lon_std_dev = default_epe
            if not self.using_receiver_epe or math.isnan(self.lat_std_dev):
                self.lat_std_dev = default_epe
            if not self.using_receiver_epe or math.isnan(self.alt_std_dev):
                self.alt_std_dev = default_epe * 2

            hdop = data['hdop']
            current_fix.position_covariance[0] = (hdop * self.lon_std_dev) ** 2
            current_fix.position_covariance[4] = (hdop * self.lat_std_dev) ** 2
            current_fix.position_covariance[8] = (2 * hdop * self.alt_std_dev) ** 2  # FIXME

            if self.publish_fix and self.fix_pub is not None:
                self.fix_pub.publish(current_fix)

            if not (math.isnan(data['utc_time'][0]) or self.use_GNSS_time):
                current_time_ref.time_ref = rclpy.time.Time(seconds=data['utc_time'][0], nanoseconds=data['utc_time'][1]).to_msg()
                self.last_valid_fix_time = current_time_ref
                if self.publish_time_reference:
                    self.time_ref_pub.publish(current_time_ref)

        elif not self.use_RMC and 'VTG' in parsed_sentence:
            data = parsed_sentence['VTG']

            # Only report VTG data when you've received a valid GGA fix as well.
            if self.valid_fix:
                current_vel = TwistWithCovarianceStamped()
                current_vel.header.stamp = current_time
                current_vel.header.frame_id = frame_id
                current_vel.twist.linear.x = data['speed'] * math.sin(data['true_course'])
                current_vel.twist.linear.y = data['speed'] * math.cos(data['true_course'])
                self._set_twist_covariance(current_vel)
                self._publish_velocity_messages(current_vel)

        elif 'RMC' in parsed_sentence:
            data = parsed_sentence['RMC']

            # Only publish a fix from RMC if the use_RMC flag is set.
            if self.use_RMC:
                if data['fix_valid']:
                    current_fix.status.status = NavSatStatus.STATUS_FIX
                else:
                    current_fix.status.status = NavSatStatus.STATUS_NO_FIX

                current_fix.status.service = NavSatStatus.SERVICE_GPS

                latitude = data['latitude']
                if data['latitude_direction'] == 'S':
                    latitude = -latitude
                current_fix.latitude = latitude

                longitude = data['longitude']
                if data['longitude_direction'] == 'W':
                    longitude = -longitude
                current_fix.longitude = longitude

                current_fix.altitude = float('NaN')
                current_fix.position_covariance_type = \
                    NavSatFix.COVARIANCE_TYPE_UNKNOWN

                if self.publish_fix and self.fix_pub is not None:
                    self.fix_pub.publish(current_fix)

                if not (math.isnan(data['utc_time'][0]) or self.use_GNSS_time):
                    current_time_ref.time_ref = rclpy.time.Time(seconds=data['utc_time'][0], nanoseconds=data['utc_time'][1]).to_msg()
                    if self.publish_time_reference:
                        self.time_ref_pub.publish(current_time_ref)

            # Publish velocity from RMC regardless, since GGA doesn't provide it.
            if data['fix_valid']:
                current_vel = TwistWithCovarianceStamped()
                current_vel.header.stamp = current_time
                current_vel.header.frame_id = frame_id
                current_vel.twist.linear.x = data['speed'] * math.sin(data['true_course'])
                current_vel.twist.linear.y = data['speed'] * math.cos(data['true_course'])
                self._set_twist_covariance(current_vel)
                self._publish_velocity_messages(current_vel)
        elif 'GST' in parsed_sentence:
            data = parsed_sentence['GST']

            # Use receiver-provided error estimate if available
            self.using_receiver_epe = True
            self.lon_std_dev = data['lon_std_dev']
            self.lat_std_dev = data['lat_std_dev']
            self.alt_std_dev = data['alt_std_dev']
        elif 'HDT' in parsed_sentence:
            data = parsed_sentence['HDT']
            if data['heading']:
                current_heading = QuaternionStamped()
                current_heading.header.stamp = current_time
                current_heading.header.frame_id = frame_id
                q = quaternion_from_euler(0, 0, math.radians(data['heading']))
                current_heading.quaternion.x = q[0]
                current_heading.quaternion.y = q[1]
                current_heading.quaternion.z = q[2]
                current_heading.quaternion.w = q[3]
                if self.publish_heading and self.heading_pub is not None:
                    self.heading_pub.publish(current_heading)
        elif 'FPD' in parsed_sentence:
            data = parsed_sentence['FPD']

            # Publish NavSatFix from fused position output.
            current_fix.status.status = NavSatStatus.STATUS_FIX
            current_fix.status.service = NavSatStatus.SERVICE_GPS
            current_fix.latitude = data['latitude']
            current_fix.longitude = data['longitude']
            current_fix.altitude = data['altitude']

            # Use GGA-like covariance behavior for FPD output.
            current_fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            default_epe = self.default_epe_quality1
            if not self.using_receiver_epe or math.isnan(self.lon_std_dev):
                self.lon_std_dev = default_epe
            if not self.using_receiver_epe or math.isnan(self.lat_std_dev):
                self.lat_std_dev = default_epe
            if not self.using_receiver_epe or math.isnan(self.alt_std_dev):
                self.alt_std_dev = default_epe * 2

            fpd_dop = 1.0
            current_fix.position_covariance[0] = (fpd_dop * self.lon_std_dev) ** 2
            current_fix.position_covariance[4] = (fpd_dop * self.lat_std_dev) ** 2
            current_fix.position_covariance[8] = (2 * fpd_dop * self.alt_std_dev) ** 2
            if self.publish_fix and self.fix_pub is not None:
                self.fix_pub.publish(current_fix)

            # Publish body velocity projected in ENU axes.
            current_vel = TwistWithCovarianceStamped()
            current_vel.header.stamp = current_time
            current_vel.header.frame_id = frame_id
            current_vel.twist.linear.x = data['ve']
            current_vel.twist.linear.y = data['vn']
            current_vel.twist.linear.z = data['vu']
            self._set_twist_covariance(current_vel)
            self._publish_velocity_messages(current_vel)

            # Publish yaw-only quaternion for heading topic.
            current_heading = QuaternionStamped()
            current_heading.header.stamp = current_time
            current_heading.header.frame_id = frame_id
            heading_q = quaternion_from_euler(0.0, 0.0, math.radians(-data['heading']) + math.pi / 2.0)
            current_heading.quaternion.x = heading_q[0]
            current_heading.quaternion.y = heading_q[1]
            current_heading.quaternion.z = heading_q[2]
            current_heading.quaternion.w = heading_q[3]
            if self.publish_heading and self.heading_pub is not None:
                self.heading_pub.publish(current_heading)

            current_orientation = PoseWithCovarianceStamped()
            current_orientation.header.stamp = current_time
            current_orientation.header.frame_id = frame_id
            orientation_q = quaternion_from_euler(
                math.radians(data['roll']),
                math.radians(-data['pitch']),
                math.radians(-data['heading']) + math.pi / 2.0,
            )
            current_orientation.pose.pose.orientation.x = orientation_q[0]
            current_orientation.pose.pose.orientation.y = orientation_q[1]
            current_orientation.pose.pose.orientation.z = orientation_q[2]
            current_orientation.pose.pose.orientation.w = orientation_q[3]
            self._set_orientation_covariance(current_orientation)
            if self.publish_orientation and self.orientation_pub is not None:
                self.orientation_pub.publish(current_orientation)
        elif 'IMU' in parsed_sentence:
            data = parsed_sentence['IMU']

            current_imu = Imu()
            current_imu.header.stamp = current_time
            current_imu.header.frame_id = frame_id
            current_imu.angular_velocity.x = data['gx']
            current_imu.angular_velocity.y = data['gy']
            current_imu.angular_velocity.z = data['gz']
            current_imu.linear_acceleration.x = data['ax']
            current_imu.linear_acceleration.y = data['ay']
            current_imu.orientation_covariance[0] = -1.0
            current_imu.linear_acceleration.z = data['az']
            self._set_imu_covariance(current_imu)
            if self.publish_imu and self.imu_pub is not None:
                self.imu_pub.publish(current_imu)
        else:
            return False
        return True

    def _publish_velocity_messages(self, vel_msg):
        if self.publish_vel and self.vel_pub is not None:
            self.vel_pub.publish(vel_msg)
        if self.publish_vel_twist and self.vel_cov_pub is not None:
            current_vel_cov = TwistWithCovariance()
            current_vel_cov.twist.linear.x = vel_msg.twist.linear.x
            current_vel_cov.twist.linear.y = vel_msg.twist.linear.y
            current_vel_cov.twist.linear.z = vel_msg.twist.linear.z
            self._set_twist_covariance(current_vel_cov)
            self.vel_cov_pub.publish(current_vel_cov)

    def _set_twist_covariance(self, twist_msg):
        twist = twist_msg.twist
        twist.covariance[0] = self.default_velocity_covariance
        twist.covariance[7] = self.default_velocity_covariance
        twist.covariance[14] = self.default_velocity_covariance
        twist.covariance[21] = self.default_velocity_angular_covariance
        twist.covariance[28] = self.default_velocity_angular_covariance
        twist.covariance[35] = self.default_velocity_angular_covariance

    def _set_orientation_covariance(self, orientation_msg):
        orientation_msg.pose.covariance[0] = self.default_orientation_position_covariance
        orientation_msg.pose.covariance[7] = self.default_orientation_position_covariance
        orientation_msg.pose.covariance[14] = self.default_orientation_position_covariance
        orientation_msg.pose.covariance[21] = self.default_orientation_covariance
        orientation_msg.pose.covariance[28] = self.default_orientation_covariance
        orientation_msg.pose.covariance[35] = self.default_orientation_covariance

    def _set_imu_covariance(self, imu_msg):
        imu_msg.angular_velocity_covariance[0] = self.default_imu_angular_velocity_covariance
        imu_msg.angular_velocity_covariance[4] = self.default_imu_angular_velocity_covariance
        imu_msg.angular_velocity_covariance[8] = self.default_imu_angular_velocity_covariance
        imu_msg.linear_acceleration_covariance[0] = self.default_imu_linear_acceleration_covariance
        imu_msg.linear_acceleration_covariance[4] = self.default_imu_linear_acceleration_covariance
        imu_msg.linear_acceleration_covariance[8] = self.default_imu_linear_acceleration_covariance

    """Helper method for getting the frame_id with the correct TF prefix"""
    def get_frame_id(self):
        frame_id = self.declare_parameter('frame_id', 'gps').value
        prefix = self.declare_parameter('tf_prefix', '').value
        if len(prefix):
            return '%s/%s' % (prefix, frame_id)
        return frame_id
