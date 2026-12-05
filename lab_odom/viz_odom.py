#!/usr/bin/env python3
import threading
import matplotlib.pyplot as plt
import rclpy
from nav_msgs.msg import Odometry


def main(args=None):
    rclpy.init(args=args)

    # Obiekt pomocniczy wymagany przez rclpy do utworzenia subskrypcji
    helper = rclpy.create_node("odom_viz_helper")

    lock = threading.Lock()
    imp_x, imp_y = [], []
    vel_x, vel_y = [], []

    def on_imp(msg: Odometry):
        with lock:
            imp_x.append(msg.pose.pose.position.x)
            imp_y.append(msg.pose.pose.position.y)

    def on_vel(msg: Odometry):
        with lock:
            vel_x.append(msg.pose.pose.position.x)
            vel_y.append(msg.pose.pose.position.y)

    helper.create_subscription(Odometry, "/robot/odom_imp", on_imp, 10)
    helper.create_subscription(Odometry, "/robot/odom_vel", on_vel, 10)

    stop_event = threading.Event()

    def spin_loop():
        while rclpy.ok() and not stop_event.is_set():
            rclpy.spin_once(helper, timeout_sec=0.05)

    spin_thread = threading.Thread(target=spin_loop, daemon=True)
    spin_thread.start()

    plt.ion()
    fig, ax = plt.subplots()
    (line_imp,) = ax.plot([], [], label="odom_imp", linewidth=2)
    (line_vel,) = ax.plot([], [], label="odom_vel", linewidth=2, linestyle="--")
    (pt_imp,) = ax.plot([], [], "o", markersize=6)
    (pt_vel,) = ax.plot([], [], "s", markersize=6)

    ax.set_title("Porównanie odometrii: odom_imp vs odom_vel")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.axis("equal")
    ax.grid(True)
    ax.legend()

    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            with lock:
                ix, iy = list(imp_x), list(imp_y)
                vx, vy = list(vel_x), list(vel_y)

            line_imp.set_data(ix, iy)
            line_vel.set_data(vx, vy)

            if ix and iy:
                pt_imp.set_data([ix[-1]], [iy[-1]])
            if vx and vy:
                pt_vel.set_data([vx[-1]], [vy[-1]])

            ax.relim()
            ax.autoscale_view()
            fig.canvas.draw_idle()
            plt.pause(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        spin_thread.join(timeout=0.5)
        plt.ioff()
        helper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()