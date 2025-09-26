from drone_connection import DroneConnection
import time

autopilot_state = {
    'bee_state': 'OFF',  # OFF, READY, KILL, DESTROY
    'battery': 0,
    'speed': 0,
    'altitude': 4,
    'latitude': 0.0,
    'longitude': 0.0,
    'heading': 0.0,
    'gps_fix': False,
    'satellites': 0,
}

# Connect to the drone
drone = DroneConnection()
if not drone.connect():
    exit(1)

print("Monitoring for signal loss and anti-drone systems...")
print("Press Ctrl+C to stop")
print(f"Current mode: {autopilot_state['bee_state']}")
print("-" * 50)

last_battery_warning = 0
last_telemetry_print = 0
last_gps_print = 0
last_altitude_print = 0
last_speed_print = 0
signal_lost_printed = False

try:
    while True:
        try:
            # Get RC channels data
            channels = drone.get_rc_channels()
            rssi = drone.get_rssi()  # Get RSSI (signal strength)
            current_time = time.time()
            
            # Get GPS position
            gps_data = drone.get_gps_position()
            if gps_data:
                autopilot_state['latitude'] = gps_data['latitude']
                autopilot_state['longitude'] = gps_data['longitude']
                autopilot_state['gps_fix'] = gps_data['has_fix']
                autopilot_state['satellites'] = gps_data['satellites']
                
                # Print GPS info when fix changes or every 10 seconds
                if (gps_data['has_fix'] and current_time - last_gps_print > 10) or \
                   (not autopilot_state['gps_fix'] and gps_data['has_fix']):
                    if gps_data['has_fix']:
                        print(f'🛰️  GPS Fix: {gps_data["latitude"]:.6f}, {gps_data["longitude"]:.6f} '
                              f'({gps_data["satellites"]} sats)')
                    else:
                        print(f'📡 Searching for GPS... ({gps_data["satellites"]} sats)')
                    last_gps_print = current_time
            
            # Get compass heading
            compass_data = drone.get_compass_heading()
            if compass_data:
                autopilot_state['heading'] = compass_data['heading']
            
            # Get battery information
            battery_info = drone.get_battery_info()
            if battery_info:
                battery_remaining = battery_info['remaining']
                battery_voltage = battery_info['voltage']
                autopilot_state['battery'] = battery_remaining
                
                # Battery warnings
                if battery_remaining < 20 and current_time - last_battery_warning > 5:
                    print(f'⚠️  Low battery: {battery_remaining}% ({battery_voltage:.1f}V)')
                    last_battery_warning = current_time
                    
                if battery_remaining < 3:
                    print('🔋 Critical battery! Landing now!')
                    if autopilot_state['bee_state'] != 'KILL':
                        autopilot_state['bee_state'] = 'KILL'
                        print('Autopilot mode changed to KILL (low battery)')
            
            # Get altitude and speed
            alt_speed_info = drone.get_altitude_and_speed()
            if alt_speed_info:
                altitude = alt_speed_info['altitude']
                speed = alt_speed_info['speed']
                autopilot_state['altitude'] = altitude
                autopilot_state['speed'] = speed
                
                # Use GPS speed if available and barometric speed is 0
                if gps_data and gps_data['speed'] > 0:
                    autopilot_state['speed'] = gps_data['speed']
                    speed = gps_data['speed']
                
                # Print altitude and speed updates (not too frequently)
                if altitude > 1 and current_time - last_altitude_print > 3:
                    print(f'📏 Current altitude: {altitude:.1f} m')
                    last_altitude_print = current_time
                    
                if speed > 1 and current_time - last_speed_print > 3:
                    print(f'🚀 Current speed: {speed:.1f} m/s')
                    last_speed_print = current_time
            
            # Print telemetry data every 2 seconds
            if current_time - last_telemetry_print > 2:
                gps_status = "GPS OK" if autopilot_state['gps_fix'] else "No GPS"
                print(f"📊 Telemetry: Mode={autopilot_state['bee_state']}, "
                      f"Battery={autopilot_state['battery']}%, "
                      f"Alt={autopilot_state['altitude']:.1f}m, "
                      f"Speed={autopilot_state['speed']:.1f}m/s, "
                      f"Heading={autopilot_state['heading']:.0f}°, "
                      f"{gps_status}, "
                      f"RSSI={rssi}")
                
                # Show coordinates if GPS fix available
                if autopilot_state['gps_fix']:
                    print(f"📍 Position: {autopilot_state['latitude']:.6f}, {autopilot_state['longitude']:.6f}")
                
                last_telemetry_print = current_time
            
            # RC Channel processing
            if channels and len(channels) >= 7:
                aux3 = channels[6]  # Channel 7 (AUX3) - 0-indexed
                
                # Reset signal lost flag when we have good signal
                if rssi > 0:
                    signal_lost_printed = False
                
                autopilot_mode = autopilot_state['bee_state']
                
                # If we have signal (rssi > 0), update mode based on switch
                if rssi > 0:
                    if aux3 < 1200:  # Low position
                        autopilot_mode = 'OFF'
                    elif 1400 <= aux3 <= 1600:  # Middle position
                        autopilot_mode = 'READY'
                    elif aux3 > 1800:  # High position
                        autopilot_mode = 'DESTROY'
                
                # Print mode changes
                if autopilot_mode != autopilot_state['bee_state']:
                     autopilot_state['bee_state'] = autopilot_mode
                     print(f'🔄 Autopilot mode changed to {autopilot_mode}')
            
            # Signal loss detection
            if rssi == 0 or channels is None:
                if not signal_lost_printed:
                    if autopilot_state['bee_state'] == 'READY' and \
                        autopilot_state['altitude'] > 1:
                            print('🚨 Anti-drone system detected! Signal lost while in flight!')
                            autopilot_state['bee_state'] = 'KILL'
                            print('🔄 Autopilot mode changed to KILL')
                    elif autopilot_state['bee_state'] != 'KILL':
                        print('⚠️  RC signal lost, cannot switch to KILL mode :(')
                    signal_lost_printed = True
            
            # Print full autopilot state for debugging
            print(autopilot_state)
            
            # Small delay to prevent excessive requests
            time.sleep(0.1)
            
        except Exception as e:
            print(f"Error processing data: {e}")
            time.sleep(0.5)

except KeyboardInterrupt:
    print("\nStopping signal loss monitoring...")
except Exception as e:
    print(f"\nError: {e}")
finally:
    drone.close()
    print('Connection closed.')