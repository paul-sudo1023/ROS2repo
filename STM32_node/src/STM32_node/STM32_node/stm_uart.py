import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import TransformListener, Buffer
import struct
import serial
from std_msgs.msg import String
import csv
import openpyxl as opxl
ser = serial.Serial("/dev/ttyAMA0",115200,timeout=1)


def binary(num):
    return ''.join('{:0>8b}'.format(c) for c in struct.pack('!f', num))

class MinimalSubscriber(Node):
    def __init__(self):
        super().__init__('stm_uart')
        self.subscription = self.create_subscription(
            String,
            'command',
            self.listener_callback,
            10)
        self.last_pose = PoseStamped()
        self.last_pose.header.frame_id = 'odom'
        self.last_pose.pose.position.x = 0.0
        self.last_pose.pose.position.y = 0.0
        self.last_pose.pose.position.z = 0.0
        self.last_pose.pose.orientation.z = 0.0
        self.last_pose.pose.orientation.w = 1.0

        self.use_tf = False
        self.subscription  # prevent unused variable warning
        self.last_tf_stamp = None
        self.timer = self.create_timer(0.01, self.publish_pose)
                
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_publisher = self.create_publisher(PoseStamped, 'pose', 10)


    def listener_callback(self, msg):
        data_Command = msg.data.split(',')
        firstcode = eval(data_Command[1])
        Compose_Zero = binary(0)
        match firstcode:
            case "v":
                X_Command = float(data_Command[2])
                Y_Command = float(data_Command[3])
                PHI_Command = float(data_Command[4])
                BinaryX_Command = binary(X_Command)
                BinaryY_Command = binary(Y_Command)
                BinaryPHI_Command = binary(PHI_Command)
                data = firstcode + BinaryX_Command + BinaryY_Command + BinaryPHI_Command + Compose_Zero
            case 'c':
                X_Command = float(data_Command[2])
                Y_Command = float(data_Command[3])
                PHI_Command = float(data_Command[4])
                BinaryX_Command = binary(X_Command)
                BinaryY_Command = binary(Y_Command)
                BinaryPHI_Command = binary(PHI_Command)
                data = firstcode + BinaryX_Command + BinaryY_Command + BinaryPHI_Command + Compose_Zero
            case 'o':
                data = firstcode + Compose_Zero + Compose_Zero + Compose_Zero + Compose_Zero
            case 'x':
                data = firstcode + Compose_Zero + Compose_Zero + Compose_Zero + Compose_Zero
            case 'r':
                data = firstcode + Compose_Zero + Compose_Zero + Compose_Zero + Compose_Zero
            case 'u':
                data = firstcode + Compose_Zero + Compose_Zero + Compose_Zero + Compose_Zero
            case 's':
                data = firstcode + Compose_Zero + Compose_Zero + Compose_Zero + Compose_Zero
            case 'i':
                data = firstcode + Compose_Zero + Compose_Zero + Compose_Zero + Compose_Zero
            case 'g':
                data = firstcode + Compose_Zero + Compose_Zero + Compose_Zero + Compose_Zero            
        print(firstcode)
        print(data)
        ser.write(data.encode())
        

    def publish_pose(self):
        try:
            # 查找從 "laser" 到 "odom" 的變換
            now = rclpy.time.Time()
            transform = self.tf_buffer.lookup_transform('odom', 'laser', now)
            tf_stamp = transform.header.stamp
            
            # tf沒有更新，不送出資料
            if self.last_tf_stamp is not None:
                if (tf_stamp.sec == self.last_tf_stamp.sec and
                    tf_stamp.nanosec == self.last_tf_stamp.nanosec):
                    return 
            # 更新資料->發送     
            self.last_tf_stamp = tf_stamp
            # 創建 PoseStamped 消息
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = 'odom'
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation

            self.last_pose = pose # 更新最後的位姿
            self.use_tf = True

            # with open('log.csv','a',newline='') as file:
            #     writer = csv.write41506(file)
            #     writer.writerow([pose.pose.position.x,pose.pose.position.y,pose.pose.orientation.z,pose.pose.orientation.w])
                
        except Exception as ex:
            # self.get_logger().warn(f'Could not transform: {ex}')
            return
        
        try:
            # 將資料轉為2進位
            BinaryPoseX = binary(pose.pose.position.x)
            BinaryPoseY = binary(pose.pose.position.y)
            BinaryOrientationZ = binary(pose.pose.orientation.z)
            BinaryOrientationW = binary(pose.pose.orientation.w)
            data = 'p' + BinaryPoseX + BinaryPoseY + BinaryOrientationZ + BinaryOrientationW
            self.get_logger().info(f"UART sent @ TF {tf_stamp.sec}.{tf_stamp.nanosec}")
            ser.write(data.encode())
            if not self.use_tf:
                self.get_logger().warn('SLAM not ready, using fallback pose')
        except Exception as ex:
            self.get_logger().error(f'UART send error: {ex}')

def main(args=None):
    rclpy.init(args=args)

    minimal_subscriber = MinimalSubscriber()

    rclpy.spin(minimal_subscriber)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()
    ser.close()

if __name__ == '__main__':
    main()