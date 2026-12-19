"""Read-only seven-axis slider panel that follows real leader feedback.

Sliders are driven by /leader/joint_states and published only to
/leader/virtual_joint_states. This node never commands motors, never enables
hardware, and never publishes to the feedback topic.
"""
import math
import sys

N = 7


class Panel:
    def __init__(self, node, sliders, labels):
        self.node, self.sliders, self.labels = node, sliders, labels
        self.updating = False

    def from_leader(self, positions):
        if len(positions) != N or not all(math.isfinite(p) for p in positions):
            return
        self.updating = True
        for slider, position, label in zip(self.sliders, positions, self.labels):
            value = int(round(position * 1000.))
            slider.blockSignals(True)
            slider.setValue(max(slider.minimum(), min(slider.maximum(), value)))
            slider.blockSignals(False)
            label.setText(f'{position:+.4f} rad')
        self.updating = False


def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from PyQt5 import QtCore, QtWidgets

    rclpy.init()
    node = Node('leader_slider_gui')
    names = node.declare_parameter('joint_names', [f'j{i}_joint' for i in range(N)]).value
    span = float(node.declare_parameter('slider_span', 6.38).value)
    if len(names) != N or len(set(names)) != N:
        raise ValueError('joint_names must contain seven unique names')

    app = QtWidgets.QApplication(sys.argv)
    window = QtWidgets.QWidget()
    window.setWindowTitle('LLQ 主臂七轴（只读，随真机反馈）')
    grid = QtWidgets.QGridLayout(window)
    fmt = QtCore.Qt
    sliders, labels = [], []
    for i, name in enumerate(names):
        grid.addWidget(QtWidgets.QLabel(name), i, 0)
        slider = QtWidgets.QSlider(fmt.Orientation.Horizontal)
        slider.setRange(int(-span * 1000), int(span * 1000))
        slider.setSingleStep(1)
        slider.setEnabled(False)  # display only; never an input to the robot
        grid.addWidget(slider, i, 1)
        label = QtWidgets.QLabel('+0.0000 rad')
        label.setMinimumWidth(120)
        grid.addWidget(label, i, 2)
        sliders.append(slider)
        labels.append(label)
    note = QtWidgets.QLabel(
        f'滑块范围：-{span:.2f} ~ +{span:.2f} rad（只读显示）；'
        '跟随 /leader/joint_states，不发电机指令，输出 /leader/virtual_joint_states')
    grid.addWidget(note, N, 0, 1, 3)
    panel = Panel(node, sliders, labels)
    virtual_pub = node.create_publisher(JointState, '/leader/virtual_joint_states', 10)

    def on_leader(message):
        if set(names) <= set(message.name):
            positions = [message.position[list(message.name).index(n)] for n in names]
            panel.from_leader(positions)
            virtual = JointState()
            virtual.header = message.header
            virtual.name = list(names)
            virtual.position = positions
            virtual_pub.publish(virtual)

    node.create_subscription(JointState, '/leader/joint_states', on_leader, 10)

    timer = QtCore.QTimer()
    timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0.0))
    timer.start(20)
    window.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
