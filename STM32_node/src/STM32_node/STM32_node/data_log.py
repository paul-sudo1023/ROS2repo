import serial
import threading
import csv
import time
import struct
from std_msgs.msg import String
from sensor_msgs.msg import Imu

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

msg = String()

DELIM = b'd'        # 分隔符
READ_CHUNK = 513   # 每次讀取的 bytes 數

class SerialPosePublisher(Node):
    def __init__(self):
        super().__init__('serial_pose_csv_publisher')
        self.pos = self.create_publisher(String, 'nav_pos', 10)

        # CSV set
        self.csvfile = open('data.csv', 'w', newline='')
        self.writer = csv.writer(self.csvfile)
        self.writer.writerow(['X', 'Y', 'Yaw', 'X_err', 'Y_err', 'PHI_err', 'U1', 'U2', 'U3', 'time'])
        self.csvfile.flush()

    def pos_publish(self,F):
        self.writer.writerow([F[0],F[1],F[2],F[3],F[4],F[5],F[6],F[7],F[8],F[9]/1000])
        self.csvfile.flush()
        pos_list =  [0,F[0],F[1],F[2],F[3],F[4],F[5],F[6],F[7],F[8],F[9],0]
        msg.data = '%s'% pos_list
        self.pos.publish(msg)
        #self.get_logger().info('pos: "%s"' % msg.data)   
        # 
           
    def close(self):
        try:
            self.csvfile.close()
        except:
            pass

class serialIMUPublisher(Node):
    def __init__(self):
        super().__init__('serial_imu_publisher')
        self.imu = self.create_publisher(Imu, 'nav_imu', 10)
        self.frame_id = 'imu_link'
    
    def IMU_publish(self,F):
        ax, ay, az = F[10], F[11], F[12]
        gx, gy, gz = F[13], F[14], F[15]

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az

        # 給個合理 covariance（避免全0）
        msg.angular_velocity_covariance[0] = 1e-3
        msg.angular_velocity_covariance[4] = 1e-3
        msg.angular_velocity_covariance[8] = 1e-3
        msg.linear_acceleration_covariance[0] = 1e-2
        msg.linear_acceleration_covariance[4] = 1e-2
        msg.linear_acceleration_covariance[8] = 1e-2

        self.imu.publish(msg)


class uartreader(Node):
    def __init__(self, port, baud, on_frame_cb, logger):
        super().__init__('uart_reader')
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self._stop = threading.Event()
        self.rx_thread = threading.Thread(target=self._run, daemon=True)
        self.on_frame_cb = on_frame_cb
        self.logger = logger

    def start(self):
        self.rx_thread.start()

    def stop(self):
        self._stop.set()
        try:
            self.ser.close()
        except:
            pass

    def _run(self):
        rx_buf = bytearray()
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(READ_CHUNK)
                if not chunk:
                    continue
                rx_buf.extend(chunk)

                while True:
                    idx = rx_buf.find(DELIM)
                    if idx < 0:
                        if len(rx_buf) > 8192:
                            rx_buf.clear()
                        break

                    frame = bytes(rx_buf[:idx])
                    del rx_buf[:idx + 1]

                    if frame:
                        F = self.decode_frame_to_F(frame)
                        if F is not None:
                            self.on_frame_cb(F)

            except Exception as e:
                self.logger.error(f"UART read error: {e}")

    @staticmethod
    def decode_frame_to_F(data: bytes):
        data_str = ''.join(f'{b:01b}' for b in data)
        if len(data_str) != 512:
            return None
        F = []
        for j in range(16):
            bit = data_str[32*j:32*(j+1)]
            T = int(bit, 2)
            value = struct.unpack('f', struct.pack('I', T))[0]
            F.append(value)
        return F

 
def main():
    rclpy.init()
    pos_node = SerialPosePublisher()
    imu_node = serialIMUPublisher()

    def on_frame(F):
        pos_node.pos_publish(F)
        imu_node.IMU_publish(F)
    reader = uartreader('/dev/ttyAMA0', 115200, on_frame, pos_node.get_logger())
    reader.start()

    executor = MultiThreadedExecutor()
    executor.add_node(pos_node)
    executor.add_node(imu_node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()
        pos_node.close()
        pos_node.destroy_node()
        imu_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()