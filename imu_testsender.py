#!/usr/bin/env python3
"""IMU-Testsender: sendet erfundene sensor_msgs/Imu, bis die echte IMU da ist.

    python3 imu_testsender.py                    # /imu/data, 100 Hz, imu_link
    python3 imu_testsender.py --thema /flansch/imu --hz 200 --frame imu_link

Seit 2.6. Damit laesst sich das Fenster Sensoren pruefen, ohne dass eine IMU
am Flansch haengt. Die Werte sind in sich stimmig: der Sensor dreht langsam
um seine z-Achse und pendelt um x; die Winkelgeschwindigkeit passt zu dieser
Bewegung, die Beschleunigung ist die Schwerkraft im Sensorsystem plus etwas
Rauschen (in Ruhe also rund 9,81 m/s2 nach oben). Gesendet wird wie bei den
meisten IMU-Treibern mit BEST_EFFORT.

Nicht fuer den Betrieb: der echte Treiber der IMU ersetzt dieses Skript.
"""

import argparse
import math
import random
import sys

G = 9.80665
GIER_RAD_S = 0.2                         # Drehung um z
PENDEL_RAD = math.radians(10.0)          # Ausschlag um x
PENDEL_HZ = 0.25
RAUSCHEN_A = 0.02                        # m/s2
RAUSCHEN_W = 0.002                       # rad/s


def q_mal(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_achse(achse, winkel):
    s = math.sin(winkel / 2.0)
    return (achse[0] * s, achse[1] * s, achse[2] * s, math.cos(winkel / 2.0))


def drehe_zurueck(q, v):
    """v aus der Welt ins Sensorsystem: q^-1 * v * q."""
    x, y, z, w = q
    konj = (-x, -y, -z, w)
    r = q_mal(q_mal(konj, (v[0], v[1], v[2], 0.0)), q)
    return r[:3]


def zustand(t):
    """Lage, Winkelgeschwindigkeit (Sensorsystem), Beschleunigung."""
    gier = GIER_RAD_S * t
    phase = 2.0 * math.pi * PENDEL_HZ * t
    roll = PENDEL_RAD * math.sin(phase)
    roll_punkt = PENDEL_RAD * 2.0 * math.pi * PENDEL_HZ * math.cos(phase)
    q = q_mal(q_achse((0, 0, 1), gier), q_achse((1, 0, 0), roll))
    # Gierrate liegt in der Welt auf z, die Rollrate im Sensorsystem auf x.
    w_gier = drehe_zurueck(q_achse((1, 0, 0), roll), (0.0, 0.0, GIER_RAD_S))
    w = (w_gier[0] + roll_punkt, w_gier[1], w_gier[2])
    # Ein ruhender Beschleunigungsmesser misst die Gegenkraft zur Schwere.
    a = drehe_zurueck(q, (0.0, 0.0, G))
    return q, w, a


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--thema", default="/imu/data")
    parser.add_argument("--hz", type=float, default=100.0)
    parser.add_argument("--frame", default="imu_link")
    args = parser.parse_args()

    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
    except ImportError as exc:
        sys.exit(f"ROS 2 nicht verfuegbar ({exc.name}). setup.bash sourcen.")

    rclpy.init()
    node = rclpy.create_node("imu_testsender")
    pub = node.create_publisher(Imu, args.thema, qos_profile_sensor_data)
    start = node.get_clock().now()

    def senden():
        jetzt = node.get_clock().now()
        t = (jetzt - start).nanoseconds * 1e-9
        q, w, a = zustand(t)
        msg = Imu()
        msg.header.stamp = jetzt.to_msg()
        msg.header.frame_id = args.frame
        msg.orientation.x, msg.orientation.y, msg.orientation.z, \
            msg.orientation.w = q
        msg.angular_velocity.x, msg.angular_velocity.y, \
            msg.angular_velocity.z = (c + random.gauss(0, RAUSCHEN_W)
                                      for c in w)
        msg.linear_acceleration.x, msg.linear_acceleration.y, \
            msg.linear_acceleration.z = (c + random.gauss(0, RAUSCHEN_A)
                                         for c in a)
        msg.orientation_covariance[0] = 1e-4
        msg.angular_velocity_covariance[0] = RAUSCHEN_W ** 2
        msg.linear_acceleration_covariance[0] = RAUSCHEN_A ** 2
        pub.publish(msg)

    node.create_timer(1.0 / args.hz, senden)
    node.get_logger().info(
        f"sende sensor_msgs/Imu auf {args.thema} mit {args.hz:g} Hz, "
        f"frame {args.frame}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
