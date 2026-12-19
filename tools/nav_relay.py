"""Use the relay class from this release with cooperative ROS shutdown."""
from chassis_drive import ChassisDrive
from nav_sensor_spin import run_sensor


if __name__ == '__main__':
    run_sensor(ChassisDrive)
