import sys
import signal
import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import TransformListener, Buffer
import struct
import serial
from std_msgs.msg import String
from PyQt5.QtWidgets import QApplication, QMainWindow, QPushButton, QVBoxLayout, QLabel, QWidget, QGridLayout,QLineEdit
from PyQt5.QtCore import QTimer
from decimal import Decimal, ROUND_HALF_UP
import time


msg = String()
pos_x = 0
pos_y = 0
pos_phi = 0

cmd_X_pos = 0
cmd_Y_pos = 0
cmd_PHI_pos = 0

def rad2deg_decimal(rad, ndigits=2):
    RAD2DEG = Decimal("57.29577951308232")
    q = Decimal('1').scaleb(-ndigits)
    return (Decimal(str(rad)) * RAD2DEG).quantize(q, rounding=ROUND_HALF_UP)

class TfListenerPublisher(Node):
    def __init__(self):
        super().__init__('command_ui')

        # 創建 tf2 Buffer 和 TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 創建 command_publisher
        self.publisher = self.create_publisher(String, 'command', 10)
        # 創建 pos_get_subscriber
        self.subscription = self.create_subscription(
            String,
            'nav_pos',
            self.pos_get,
            10)
        # 創建 subscriber
           
    def Pos_cmd(self):
        X_Command = float(cmd_X_pos)
        Y_Command = float(cmd_Y_pos)
        PHI_Command = float(cmd_PHI_pos)
        self.cmd = [0,'c',X_Command,Y_Command,PHI_Command,0]
        msg.data = '%s'% self.cmd
        self.publisher.publish(msg)
        #self.get_logger().info('Publishing cmd: "%s"' % msg.data)

    def check(self,mode):
        match mode:
            case "start":
                check_flag = 'o'
            case "close":
                check_flag = 'x'
            case "reset":
                check_flag = 'r'
            case "uart_check":
                check_flag = 'u'
            case "PI_control":
                check_flag = 'i'
            case "SM_control":
                check_flag = 's'
            case "button_circle":
                check_flag = 'g'
        self.cmd = [0,check_flag,0]
        msg.data = '%s'% self.cmd
        self.publisher.publish(msg)
    def pos_get(self,pos):
        #self.get_logger().info('I heard the: "%s"' % pos.data)
        pos_nav = pos.data.split(',')

        global pos_x
        global pos_y
        global pos_phi

        pos_x   = Decimal(pos_nav[1]).quantize(Decimal("0.01"), rounding=ROUND_HALF_UP)
        pos_y   = Decimal(pos_nav[2]).quantize(Decimal("0.01"), rounding=ROUND_HALF_UP)
        pos_phi = rad2deg_decimal(pos_nav[3], 2)




class GUIWindow(QMainWindow):
    def __init__(self,ROS_node):
        super().__init__()
        self.ROS_node = ROS_node

        # set Window
        self.setWindowTitle("ROS2 GUI")
        self.setGeometry(0,0,600,600)

        # set label and button
        def __update__():
            self.label_X_pos.setText(str(pos_x))
            self.label_Y_pos.setText(str(pos_y))
            self.label_PHI_pos.setText(str(pos_phi))

        def __Pos_cmd__():
            global cmd_X_pos
            global cmd_Y_pos
            global cmd_PHI_pos
            cmd_X_pos = self.cmd_X_pos_form.text()
            cmd_Y_pos = self.cmd_Y_pos_form.text()
            cmd_PHI_pos = self.cmd_PHI_pos_form.text()

        self.X_pos = QLabel(self)
        self.X_pos.setText('X 位置 (m)')
        self.Y_pos = QLabel(self)
        self.Y_pos.setText('Y 位置 (m)')
        self.PHI_pos = QLabel(self)
        self.PHI_pos.setText('航向角 (deg)')
        self.X_pos_cmd = QLabel(self)
        self.X_pos_cmd.setText('輸入X位置命令 (m)')
        self.Y_pos_cmd = QLabel(self)
        self.Y_pos_cmd.setText('輸入Y位置命令 (m)')
        self.PHI_pos_cmd = QLabel(self)
        self.PHI_pos_cmd.setText('輸入航向角命令 (deg)')


        self.label_X_pos = QLabel(self)
        self.label_X_pos.setText('0')
        self.label_Y_pos = QLabel(self)
        self.label_Y_pos.setText('0')
        self.label_PHI_pos = QLabel(self)
        self.label_PHI_pos.setText('0')


        self.button_EnterPosCmd = QPushButton(self)
        self.button_EnterPosCmd.setText('輸入')
        self.button_EnterPosCmd.clicked.connect(self.ROS_node.Pos_cmd)

        self.button_start = QPushButton(self)
        self.button_start.setText('開啟馬達')
        self.button_start.clicked.connect(lambda: self.ROS_node.check("start"))

        self.button_close = QPushButton(self)
        self.button_close.setText('關閉馬達')
        self.button_close.clicked.connect(lambda: self.ROS_node.check("close"))

        
        self.button_reset = QPushButton(self)
        self.button_reset.setText('系統reset')
        self.button_reset.clicked.connect(lambda: self.ROS_node.check("reset"))

        self.uart_check = QPushButton(self)
        self.uart_check.setText('UART通訊測試')
        self.uart_check.clicked.connect(lambda: self.ROS_node.check("uart_check"))
        
        self.SM_control = QPushButton(self)
        self.SM_control.setText('SM控制')
        self.SM_control.clicked.connect(lambda: self.ROS_node.check("SM_control"))

        self.PI_control = QPushButton(self)
        self.PI_control.setText('PI控制')
        self.PI_control.clicked.connect(lambda: self.ROS_node.check("PI_control"))

        self.button_circle = QPushButton(self)
        self.button_circle.setText('繞園')
        self.button_circle.clicked.connect(lambda: self.ROS_node.check("button_circle"))

        self.cmd_X_pos_form = QLineEdit(self)
        self.cmd_Y_pos_form = QLineEdit(self)
        self.cmd_PHI_pos_form = QLineEdit(self)
        self.cmd_X_pos_form.textChanged.connect(__Pos_cmd__)
        self.cmd_Y_pos_form.textChanged.connect(__Pos_cmd__)
        self.cmd_PHI_pos_form.textChanged.connect(__Pos_cmd__)

        timer = QTimer(self)
        timer.timeout.connect(__update__)
        timer.start(30)

        layout = QGridLayout()
        layout.addWidget(self.label_X_pos,2,0)
        layout.addWidget(self.label_Y_pos,2,1)
        layout.addWidget(self.label_PHI_pos,2,2)
        layout.addWidget(self.X_pos,1,0)
        layout.addWidget(self.Y_pos,1,1)
        layout.addWidget(self.PHI_pos,1,2)

        layout.addWidget(self.cmd_X_pos_form,0,5)
        layout.addWidget(self.cmd_Y_pos_form,1,5)
        layout.addWidget(self.cmd_PHI_pos_form,2,5)
        layout.addWidget(self.X_pos_cmd,0,4)
        layout.addWidget(self.Y_pos_cmd,1,4)
        layout.addWidget(self.PHI_pos_cmd,2,4)      
        layout.addWidget(self.button_EnterPosCmd,7,1) 

        layout.addWidget(self.button_start,5,1)
        layout.addWidget(self.button_close,6,1)
        layout.addWidget(self.button_reset,6,2)
        layout.addWidget(self.uart_check,5,2)
        layout.addWidget(self.SM_control,5,0)
        layout.addWidget(self.PI_control,6,0)
        layout.addWidget(self.button_circle,7,0)

        container = QWidget()
        container.setLayout(layout)
        self.setCentralWidget(container)

        

def main(args=None):
    rclpy.init(args=args)
    node = TfListenerPublisher()

    app = QApplication(sys.argv)
    window = GUIWindow(node)
    window.show()

    # 讓 Ctrl+C 觸發 Qt 關閉
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    # 用 QTimer 取代 rclpy.spin()：定時 spin_once
    timer = QTimer()
    timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0.0))
    timer.start(10)  # 10ms 一次（可改 10~50ms）

    try:
        exit_code = app.exec_()  # PyQt5 通常是 exec_()
    finally:
        # 不管怎麼退出（X 或 Ctrl+C），都會走到這裡做清理
        timer.stop()
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(exit_code)

if __name__ == '__main__':
    main()
