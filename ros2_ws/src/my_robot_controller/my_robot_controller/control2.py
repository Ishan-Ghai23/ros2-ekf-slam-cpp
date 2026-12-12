import rclpy as r
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf_transformations import euler_from_quaternion
import time 
import sys as s
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle
from matplotlib.widgets import Slider, Button
from matplotlib.gridspec import GridSpec
from std_msgs.msg import Float64, Int64
def controller():
    ()


class control(Node):
    def __init__(self,command):
        super().__init__(command)
        self.command = command
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0
        self.latest_range = 0.0
        self.latest_theta = 0.0
        self.latest_x = 0.0
        self.latest_y = 0.0
        self.latest_land = 0
        self.previous_land = 0
                

        self.range_sub = self.create_subscription(
            Float64,
            "/latest_range",
            self.range_callback,
            10
        )

        self.theta_sub = self.create_subscription(
            Float64,
            "/latest_theta",
            self.theta_callback,
            10
        )

        self.x_sub = self.create_subscription(
            Float64,
            "/latest_x",
            self.x_callback,
            10
        )

        self.y_sub = self.create_subscription(
            Float64,
            "/latest_y",
            self.y_callback,
            10
        )

        self.land_sub = self.create_subscription(
            Int64,
            "/latest_land",
            self.land_callback,
            10
        )
        self.flag = self.create_publisher(String,"flag",10)
        self.odom_sub = self.create_subscription(
             Odometry,              # Message type
            "/odom",           # Topic name
            self.odomcallback,  # Function to run when message arrives
            10                   # Queue size
        )
        self.publisher = self.create_publisher(Twist, "cmd_vel", 10)
       
        self.fig = plt.figure(figsize=(10, 7))
        gs = self.fig.add_gridspec(nrows=4,ncols=4)
        self.ax10 = self.fig.add_subplot(gs[0,0])
        self.ax10.set_title("Welcome to Map Maker")
        self.ax10.text(0.1, 0.8, "Push W for Forward")
        self.ax10.text(0.1, 0.6, "Push A to Turn Left")
        self.ax10.text(0.1, 0.4, "Push D to Turn Right")
        self.ax10.text(0.1, 0.2, "Push X to Move backwards")
        self.ax10.axis("off")

        self.ax1 = self.fig.add_subplot(gs[1,0]) #we wnat this to streth to i want
        self.button_start = Button(self.ax1,"Start")
        self.ax5 = self.fig.add_subplot(gs[2,0])
        self.button_pause = Button(self.ax5,"Pause")
        self.ax9 = self.fig.add_subplot(gs[3,0])
        self.button_stop = Button(self.ax9,"Stop")
        self.button_start.on_clicked(self.Start)
        self.button_pause.on_clicked(self.Pause)
        self.button_stop.on_clicked(self.Stop)
        self.ax2 = self.fig.add_subplot(gs[0:4,1:4]) #we wnat this to streth to i want you to go form 0 to 1
        self.ax2.set_title('Map')

        self.ax2.set_xlim(0, 10)
        self.ax2.set_ylim(0, 10)
        self.fig.canvas.mpl_connect("key_press_event",self.on_key)
        plt.ion()
        plt.show(block=False)
        self.gui_timer = self.create_timer(0.05, self.update_gui)
        self.map_plot = self.ax2.scatter([], [], color='green', s=13)
        self.lidar_plot = self.ax2.scatter([], [], color='red',s=5)
        self.coord_plot = self.ax2.scatter([], [], color='blue')
        self.path_x = []
        self.path_y = []
        self.path_plot, = self.ax2.plot([], [], color='blue')
        self.map_points = []
      

    def Start(self,event):
        print("Start")
        self.publish_cmd_vel_message(mode="p")

    def Pause(self,event):
        print("Pause")
        self.publish_cmd_vel_message(mode="l")
    
    def Stop(self,event):
        print("Stop")
        self.publish_cmd_vel_message(mode="o")

    def update_gui(self):

        self.display()
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def on_key(self,event):

        if event.key == "w":
            self.publish_cmd_vel_message(linear_x=1.0)
            

        elif event.key == "x":
            self.publish_cmd_vel_message(linear_x=-1.0)

        elif event.key == "d":
            print("right PRESSED")
            self.publish_cmd_vel_message(ang_z=-3.5)

        elif event.key == "a":
            print("Left PRESSED")
            self.publish_cmd_vel_message(ang_z=3.5)
        elif event.key == "z":
            print("STOP PRESSED")
            self.publish_cmd_vel_message(linear_x=0.0,ang_z=0.0)

        elif event.key == "q":
            self.publish_cmd_vel_message(linear_x=0.0,ang_z=0.0,mode="o")
            time.sleep(1)
            s.exit()
        else:
            print("Warning Invalid Option Entered")
            
    def odomcallback(self,msg):
        robot_pose = []
        x_pose = msg.pose.pose.position.x
        y_pose = msg.pose.pose.position.y
        self.current_x = x_pose
        self.current_y = y_pose
        q = msg.pose.pose.orientation
        quaternion = [
            q.x,
            q.y,
            q.z,
            q.w]

        roll, pitch, yaw = euler_from_quaternion(quaternion)
        self.current_theta = yaw

        print(f"Current X: {x_pose}")
        print(f"Current Y: {y_pose}")
        
        
        view_size = 5
        self.ax2.set_xlim(
            self.current_x - view_size,
            self.current_x + view_size
        )

        self.ax2.set_ylim(
            self.current_y - view_size,
            self.current_y + view_size
        )
        self.path_x.append(x_pose)
        self.path_y.append(y_pose)
        self.path_plot.set_data(self.path_x, self.path_y)
        robot_pose.append([x_pose,y_pose])
        self.coord_plot.set_offsets(robot_pose)


    def range_callback(self,msg):
        self.latest_range = msg.data

    def theta_callback(self, msg):
        self.latest_theta = msg.data

    def x_callback(self,msg):
        self.latest_x = msg.data

    def y_callback(self,msg):
        self.latest_y = msg.data
    def land_callback(self,msg):
        self.latest_land = msg.data


    def display(self):
        if self.latest_land != self.previous_land:
            self.map_points.append(
                [self.latest_x, self.latest_y]
            )

            self.map_plot.set_offsets(self.map_points)

            self.previous_land = self.latest_land
  
    
            

    
    def print_info(self,linear_x = 0.0,ang_z=0.0,flag = ""):
        mode = ""
        print("Current Information")
        print(f"Current Linear Vel = {linear_x} Angular Vel {ang_z}")
        if(flag == "k"):
            mode = "Recording"
        elif(flag == "l"):
            mode = "Pause Recording"
        elif(flag == "o"):
            mode = "Recording Ended"
        print(f"Current Status : {mode}")


    def publish_cmd_vel_message(self,linear_x = 0.0 ,ang_z = 0.0,mode=""):
        flag_message = String()
        flag_message.data = mode
        message = Twist()
        message.linear.x = linear_x
        message.angular.z = ang_z
        self.publisher.publish(message)
        self.flag.publish(flag_message)

   

def main(args=None):
    r.init(args=args)

    node = control("control2")

    r.spin(node)

    node.destroy_node()
    r.shutdown()



if __name__ == "__main__":
    main()
