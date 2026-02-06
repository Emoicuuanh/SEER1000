#!/usr/bin/env python3
import rospy
from std_msgs.msg import Int16MultiArray
import tkinter as tk
import yaml

class FastechInputGUI:
    def __init__(self):
        # ROS
        rospy.init_node('pub_fastech_gui', anonymous=True)
        self.pub = rospy.Publisher('/SEER1000_01/fastech_input_gui', Int16MultiArray, queue_size=10)

        # 8 bit ban đầu
        self.msg = Int16MultiArray()
        self.msg.data = [0] * 8  

        # GUI
        self.root = tk.Tk()
        self.root.title("Fastech Input Toggle")

        self.buttons = []
        for i in range(8):
            btn = tk.Button(self.root, text=f"Bit {i}: {self.msg.data[i]}",
                            width=15, height=2,
                            command=lambda i=i: self.toggle_bit(i))
            btn.grid(row=0, column=i, padx=5, pady=5)
            self.buttons.append(btn)
            self.update_button_color(i)  # set màu ban đầu

        # Timer ROS publish
        self.publish_loop()

    def toggle_bit(self, i):
        """Đổi bit 0 <-> 1 khi ấn nút"""
        self.msg.data[i] = 1 - self.msg.data[i]
        self.update_button_color(i)
        rospy.loginfo(f"Toggled bit {i} -> {self.msg.data[i]}")

    def update_button_color(self, i):
        """Cập nhật giao diện nút theo giá trị bit"""
        if self.msg.data[i] == 1:
            self.buttons[i].config(text=f"Bit {i}: 1", bg="green", fg="white")
        else:
            self.buttons[i].config(text=f"Bit {i}: 0", bg="lightgray", fg="black")


    def publish_loop(self):
        """Publish dữ liệu định kỳ"""
        if not rospy.is_shutdown():
            self.pub.publish(self.msg)
            # publish mỗi 0.1s (10Hz)
            self.root.after(25, self.publish_loop)
            print(f"Published: {self.msg.data}")

    def run(self):
        self.root.mainloop()

if __name__ == "__main__":
    try:
        gui = FastechInputGUI()
        gui.run()
    except rospy.ROSInterruptException:
        pass
