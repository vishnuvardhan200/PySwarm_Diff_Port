from pymavlink import mavutil
import time

class DroneController:
    def __init__(self, ports):
        self.connections = [mavutil.mavlink_connection(p) for p in ports]

    def connect_all(self):
        for i, drone in enumerate(self.connections):
            print(f"Waiting for Drone {i+1}...")
            drone.wait_heartbeat()
            print(f"Drone {i+1} connected. System: {drone.target_system}")

    def set_mode_all(self, mode="GUIDED"):
        for drone in self.connections:
            mode_id = drone.mode_mapping()[mode]
            drone.mav.set_mode_send(
                drone.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id
            )

    # Wait until mode is actually GUIDED
        for drone in self.connections:
            while True:
                msg = drone.recv_match(type='HEARTBEAT', blocking=True)
                if mavutil.mode_string_v10(msg) == mode:
                    break

    def arm_all(self):
        for drone in self.connections:
            drone.mav.command_long_send(
                drone.target_system,
                drone.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 0, 0, 0, 0, 0, 0
            )
        time.sleep(1)

    def takeoff_all(self, altitude=10):
        for drone in self.connections:
            drone.mav.command_long_send(
                drone.target_system,
                drone.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0, 0, 0, 0,
                0, 0, altitude
            )

        time.sleep(8)  

    def send_position(self, index, lat, lon, alt=10):
        print(lat,lon)
        drone = self.connections[index]
        # Type mask: ignore velocity, acceleration, yaw, yaw_rate
        # 0b110111111000 = 0x0DF8 — position only
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        drone.mav.set_position_target_global_int_send(
            0,                          # time_boot_ms (0 = ignore)
            drone.target_system,
            drone.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            type_mask,
            int(lat * 1e7),
            int(lon * 1e7),
            alt,
            0, 0, 0,    # velocity (ignored)
            0, 0, 0,    # acceleration (ignored)
            0, 0        # yaw, yaw_rate (ignored)
        )

    def rtl_all(self):
        for i, drone in enumerate(self.connections):
            print(f"Drone {i+1} RTL...")
            mode_id = drone.mode_mapping()["RTL"]
            drone.mav.set_mode_send(
                drone.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id
            )