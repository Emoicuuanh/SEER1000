#!/usr/bin/env python3
import os
import yaml
import time
import rospy
import socket
import rospkg
import sys
from std_msgs.msg import Bool

class ARDUINOStatusPublisher:
    def __init__(self):
        rospy.init_node("arduino_status_publisher", anonymous=True)

        self.socket = None
        self.last_status = None 
        self.last_pong_time = 0
        self.ping_timeout = 10  # Timeout threshold in seconds for connection loss detection

        # ===== Load robot config (agv_name) =====
        self.robot_config_file = rospy.get_param('~robot_config_file', '')
        if not self._load_config(self.robot_config_file):
            rospy.logerr("Failed to load robot config, shutting down.")
            rospy.signal_shutdown("Configuration load failed")
            return        

        self.agv_name = self.server_config.get("agv_name", "")
        rospy.loginfo(f"agv_name: {self.agv_name}")

        if not self.agv_name:
            rospy.logerr("agv_name missing in robot_config.yaml")
            rospy.signal_shutdown("agv_name not defined")
            return
        
        # ===== Load ARDUINO config =====
        self.arduino_config_file = rospy.get_param('~arduino_config_file', '')
        if not self._load_arduino_config(self.arduino_config_file):
            rospy.logerr("Failed to load arduino.yaml, shutting down.")
            rospy.signal_shutdown("ARDUINO config load failed")
            return
        
        # ===== Publisher =====
        self.pub_arduino = rospy.Publisher(
            f'/{self.agv_name}/arduino_status', Bool, queue_size=10
        )

    def _load_config(self, robot_config_file):
        """Load agv_name from YAML."""
        if not robot_config_file:
            rospy.logerr("No robot config file specified")
            return False
            
        try:
            with open(robot_config_file, 'r') as file:
                self.server_config = yaml.safe_load(file)
            return bool(self.server_config)
        except Exception as e:
            rospy.logerr(f"Failed to load robot_config.yaml: {e}")
            return False

    def _load_arduino_config(self, path):
        if not path:
            rospy.logerr("arduino_config_file path missing")
            return False
        try:
            with open(path, 'r') as f:
                cfg = yaml.safe_load(f)

            # Load ARDUINO fields
            self.arduino_ip = cfg.get("ARDUINO_IP", "")
            self.arduino_port = cfg.get("ARDUINO_PORT", 3080)
            self.reconnect_delay = cfg.get("RECONNECT_DELAY", 2)
            self.ping_interval = cfg.get("PING_INTERVAL", 1)

            if not self.arduino_ip or not self.arduino_port:
                rospy.logerr("Missing ARDUINO_IP or ARDUINO_PORT in arduino.yaml")
                return False

            rospy.loginfo(f"ARDUINO IP: {self.arduino_ip}, ARDUINO PORT: {self.arduino_port}")
            return True

        except Exception as e:
            rospy.logerr(f"Error loading arduino.yaml: {e}")
            return False

    def connect(self):
        try:
            rospy.loginfo(f"Connecting to ARDUINO at {self.arduino_ip}:{self.arduino_port}...")
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)  # Enable TCP keepalive
            self.socket.settimeout(5)         
            self.socket.connect((self.arduino_ip, self.arduino_port))
            self.socket.settimeout(2)  # Set timeout cho recv() thay vì None

            self.last_pong_time = time.time()
            rospy.loginfo("CONNECTED to ARDUINO!")
            self.publish_status(True)
            return True

        except Exception as e:
            rospy.logwarn(f"Connection failed: {e}")
            self.publish_status(False)
            self.socket = None
            return False


    def publish_status(self, status):
        """Publish trạng thái ARDUINO mỗi lần kiểm tra, không bỏ qua."""
        msg = Bool()
        msg.data = status
        self.pub_arduino.publish(msg)

        if status:
            rospy.loginfo("Arduino Status: CONNECTED")
        else:
            rospy.logwarn("Arduino Status: DISCONNECTED")

        """
         ######  #     # #     #
         #     # #     # ##    #
         #     # #     # # #   #
         ######  #     # #  #  #
         #   #   #     # #   # #
         #    #  #     # #    ##
         #     #  #####  #     #

        """
    def run(self):
        while not rospy.is_shutdown():

            if self.socket is None:
                if not self.connect():
                    time.sleep(self.reconnect_delay)
                    continue

            try:
                # Gửi PING
                self.socket.sendall(b"PING\n")

                # recv với timeout 2s
                try:
                    data = self.socket.recv(1024)
                    if data:
                        self.last_pong_time = time.time()
                        self.publish_status(True)
                    else:
                        # Empty data = connection closed by peer
                        rospy.logwarn("Connection closed by ARDUINO")
                        self.publish_status(False)
                        self.socket.close()
                        self.socket = None
                        continue
                except socket.timeout:
                    # Timeout không phải lỗi nghiêm trọng, kiểm tra ping_timeout
                    if time.time() - self.last_pong_time > self.ping_timeout:
                        rospy.logwarn("PING timeout → reconnect")
                        self.publish_status(False)
                        self.socket.close()
                        self.socket = None
                        continue
                    else:
                        # Vẫn trong thời gian cho phép, chỉ log throttle
                        rospy.loginfo_throttle(5, "No PONG received, but still within timeout")

            except (BrokenPipeError, ConnectionResetError) as e:
                rospy.logwarn(f"Connection lost: {e}")
                self.publish_status(False)
                if self.socket:
                    self.socket.close()
                self.socket = None
                continue

            except Exception as e:
                rospy.logwarn(f"Socket error: {e}")
                self.publish_status(False)
                if self.socket:
                    self.socket.close()
                self.socket = None
                continue

            time.sleep(self.ping_interval)

if __name__ == "__main__":
    node = ARDUINOStatusPublisher()
    node.run()



# """
#  ######  ####### #     # #######
#  #     # #     # ##    # #
#  #     # #     # # #   # #
#  #     # #     # #  #  # #####
#  #     # #     # #   # # #
#  #     # #     # #    ## #
#  ######  ####### #     # #######

# """
# import socket
# import time

# ARDUINO_IP = "192.86.10.2"
# ARDUINO_PORT = 3080
# RECONNECT_DELAY = 2  # giây
# PING_INTERVAL = 1    # giây

# def main():
#     while True:
#         try:
#             print(f"Connecting to {ARDUINO_IP}:{ARDUINO_PORT} ...")
#             with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
#                 s.settimeout(5)
#                 s.connect((ARDUINO_IP, ARDUINO_PORT))
#                 print("Connected!")

#                 while True:
#                     # Gửi PING
#                     s.sendall(b"PING\n")
#                     print("Sent: PING")

#                     # Nhận echo
#                     try:
#                         data = s.recv(1024)
#                         if not data:
#                             print("Server disconnected")
#                             break
#                         print("Received:", data.decode().strip())
#                     except socket.timeout:
#                         print("No rarduinoonse, retrying...")

#                     time.sleep(PING_INTERVAL)

#         except (ConnectionRefusedError, OSError) as e:
#             print("Connection failed:", e)
#         print(f"Retrying in {RECONNECT_DELAY} seconds...")
#         time.sleep(RECONNECT_DELAY)

# if __name__ == "__main__":
#     main()
