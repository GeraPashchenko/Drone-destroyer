"""
Drone Connection Module
Handles MSP communication with Betaflight flight controller
"""

import serial
import time
import struct

class DroneConnection:
    def __init__(self):
        self.connection = None
        self.port = None
        self.last_data_time = time.time()
        self.battery_cell_count = None
        
    def find_flight_controller_port(self):
        """Find the correct COM port for the flight controller"""
        import serial.tools.list_ports
        
        ports = serial.tools.list_ports.comports()
        
        # Priority order for flight controller ports
        priority_ports = []
        other_ports = []
        
        for port, desc, hwid in sorted(ports):
            if any(keyword in desc.upper() for keyword in ['STM', 'VIRTUAL COM', 'USB SERIAL']):
                priority_ports.append(port)
            else:
                other_ports.append(port)
        
        return priority_ports + other_ports
    
    def connect(self):
        """Connect to the flight controller"""
        ports = self.find_flight_controller_port()
        
        if not ports:
            print("No COM ports found!")
            return False
        
        for port in ports:
            try:
                print(f"Trying to connect to {port}...")
                self.connection = serial.Serial(port, 115200, timeout=1)
                time.sleep(2)  # Wait for connection to stabilize
                
                # Test connection by requesting MSP_STATUS
                if self.test_connection():
                    self.port = port
                    print(f"Connected to flight controller on {port}")
                    return True
                else:
                    self.connection.close()
                    
            except Exception as e:
                print(f"Failed to connect to {port}: {e}")
                continue
        
        print("Could not connect to any flight controller!")
        return False
    
    def test_connection(self):
        """Test if MSP connection is working"""
        try:
            # Request MSP_STATUS (message ID 101)
            self.send_msp_request(101)
            response = self.read_msp_response()
            return response is not None
        except:
            return False
    
    def send_msp_request(self, message_id, payload=b''):
        """Send MSP request"""
        if not self.connection:
            return False
        
        try:
            # MSP v1 format: $M< + data_length + message_id + payload + checksum
            data_length = len(payload)
            checksum = data_length ^ message_id
            
            for byte in payload:
                checksum ^= byte
            
            packet = b'$M<' + bytes([data_length, message_id]) + payload + bytes([checksum])
            self.connection.write(packet)
            return True
        except Exception as e:
            print(f"Error sending MSP request: {e}")
            return False
    
    def read_msp_response(self, timeout=0.5):
        """Read MSP response with timeout"""
        if not self.connection:
            return None
        
        start_time = time.time()
        try:
            # Look for MSP header $M>
            while time.time() - start_time < timeout:
                if self.connection.in_waiting > 0:
                    if self.connection.read(1) == b'$':
                        if self.connection.read(1) == b'M':
                            if self.connection.read(1) == b'>':
                                # Read data length and message ID
                                data_length = ord(self.connection.read(1))
                                message_id = ord(self.connection.read(1))
                                
                                # Read payload
                                payload = self.connection.read(data_length)
                                
                                # Read checksum
                                checksum = ord(self.connection.read(1))
                                
                                # Verify checksum
                                calc_checksum = data_length ^ message_id
                                for byte in payload:
                                    calc_checksum ^= byte
                                
                                if checksum == calc_checksum:
                                    self.last_data_time = time.time()
                                    return {
                                        'message_id': message_id,
                                        'payload': payload
                                    }
                time.sleep(0.01)  # Small delay to prevent busy waiting
            return None
        except Exception as e:
            print(f"Error reading MSP response: {e}")
            return None
    
    def get_rc_channels(self):
        """Get RC channels data"""
        try:
            # Request MSP_RC (message ID 105)
            if self.send_msp_request(105):
                response = self.read_msp_response()
                if response and response['message_id'] == 105:
                    payload = response['payload']
                    if len(payload) >= 16:  # At least 8 channels (2 bytes each)
                        channels = []
                        for i in range(0, min(len(payload), 16), 2):
                            channel_value = struct.unpack('<H', payload[i:i+2])[0]
                            channels.append(channel_value)
                        return channels
            return None
        except Exception as e:
            print(f"Error getting RC channels: {e}")
            return None
    
    def get_battery_info(self):
        """Get battery voltage and remaining percentage"""
        try:
            # Request MSP_BATTERY_STATE (message ID 130)
            if self.send_msp_request(130):
                response = self.read_msp_response()
                if response and response['message_id'] == 130:
                    payload = response['payload']
                    if len(payload) >= 9:
                        # Parse battery data
                        voltage = struct.unpack('<H', payload[4:6])[0] / 100.0  # Voltage in volts
                        remaining = payload[8] if len(payload) > 8 else 100  # Battery percentage
                        
                        return {
                            'voltage': voltage,
                            'remaining': remaining
                        }
            
            # Fallback: try MSP_ANALOG (message ID 110)
            if self.send_msp_request(110):
                response = self.read_msp_response()
                if response and response['message_id'] == 110:
                    payload = response['payload']
                    if len(payload) >= 2:
                        voltage = struct.unpack('<H', payload[0:2])[0] / 100.0
                        # Estimate percentage based on voltage (3S LiPo example)
                        if voltage >= 12.6:  # 4.2V per cell
                            remaining = 100
                        elif voltage >= 11.1:  # 3.7V per cell
                            remaining = int(((voltage - 11.1) / (12.6 - 11.1)) * 100)
                        else:
                            remaining = 0
                        
                        return {
                            'voltage': voltage,
                            'remaining': remaining
                        }
            
            # If no battery data available, return simulated data
            return {
                'voltage': 12.0,
                'remaining': 85
            }
            
        except Exception as e:
            print(f"Error getting battery info: {e}")
            return {
                'voltage': 12.0,
                'remaining': 85
            }
    
    def get_altitude_and_speed(self):
        """Get altitude and speed data"""
        try:
            # Request MSP_ALTITUDE (message ID 109)
            altitude = 0
            if self.send_msp_request(109):
                response = self.read_msp_response()
                if response and response['message_id'] == 109:
                    payload = response['payload']
                    if len(payload) >= 6:
                        altitude = struct.unpack('<i', payload[0:4])[0] / 100.0  # Altitude in meters
            
            # Request MSP_STATUS (message ID 101) for armed state and other info
            speed = 0  # Betaflight doesn't provide direct speed in MSP, would need GPS
            
            return {
                'altitude': max(0, altitude),  # Ensure positive altitude
                'speed': speed  # Speed calculation would need GPS data
            }
        except Exception as e:
            print(f"Error getting altitude/speed: {e}")
            return {
                'altitude': 0,
                'speed': 0
            }
    
    def get_gps_position(self):
        """Get GPS coordinates (latitude, longitude)"""
        try:
            # Request MSP_RAW_GPS (message ID 106)
            if self.send_msp_request(106):
                response = self.read_msp_response()
                if response and response['message_id'] == 106:
                    payload = response['payload']
                    if len(payload) >= 14:
                        # Parse GPS data
                        fix_type = payload[0]
                        num_sats = payload[1]
                        lat = struct.unpack('<i', payload[2:6])[0] / 10000000.0  # Latitude in degrees
                        lon = struct.unpack('<i', payload[6:10])[0] / 10000000.0  # Longitude in degrees
                        altitude_gps = struct.unpack('<H', payload[10:12])[0]  # GPS altitude in meters
                        speed_gps = struct.unpack('<H', payload[12:14])[0] / 100.0  # Speed in m/s
                        
                        return {
                            'fix_type': fix_type,  # 0=no fix, 1=2D fix, 2=3D fix
                            'satellites': num_sats,
                            'latitude': lat,
                            'longitude': lon,
                            'altitude': altitude_gps,
                            'speed': speed_gps,
                            'has_fix': fix_type > 0 and lat != 0 and lon != 0
                        }
            
            # If no GPS data available, return default/simulated position
            return {
                'fix_type': 0,
                'satellites': 0,
                'latitude': 0.0,
                'longitude': 0.0,
                'altitude': 0,
                'speed': 0.0,
                'has_fix': False
            }
            
        except Exception as e:
            print(f"Error getting GPS position: {e}")
            return {
                'fix_type': 0,
                'satellites': 0,
                'latitude': 0.0,
                'longitude': 0.0,
                'altitude': 0,
                'speed': 0.0,
                'has_fix': False
            }
    
    def get_compass_heading(self):
        """Get compass heading in degrees"""
        try:
            # Request MSP_ATTITUDE (message ID 108)
            if self.send_msp_request(108):
                response = self.read_msp_response()
                if response and response['message_id'] == 108:
                    payload = response['payload']
                    if len(payload) >= 6:
                        # Parse attitude data
                        roll = struct.unpack('<h', payload[0:2])[0] / 10.0  # Roll in degrees
                        pitch = struct.unpack('<h', payload[2:4])[0] / 10.0  # Pitch in degrees
                        yaw = struct.unpack('<h', payload[4:6])[0] / 10.0  # Yaw in degrees
                        
                        # Convert yaw to compass heading (0-360 degrees)
                        heading = (yaw + 360) % 360
                        
                        return {
                            'roll': roll,
                            'pitch': pitch,
                            'yaw': yaw,
                            'heading': heading
                        }
            return None
        except Exception as e:
            print(f"Error getting compass heading: {e}")
            return None
    
    def get_rssi(self):
        """Get RSSI (signal strength) - simulated based on data freshness"""
        try:
            # Get RC channels to check if we're receiving data
            channels = self.get_rc_channels()
            if channels is None:
                return 0
            
            # Check how fresh the data is
            time_since_last_data = time.time() - self.last_data_time
            
            # If data is very fresh (< 1 second), simulate good signal
            if time_since_last_data < 1.0:
                return 100  # Good signal
            elif time_since_last_data < 3.0:
                return 50   # Weak signal
            else:
                return 0    # Signal lost
                
        except Exception as e:
            print(f"Error getting RSSI: {e}")
            return 0
    
    def is_signal_lost(self):
        """Check if signal is lost based on data freshness"""
        time_since_last_data = time.time() - self.last_data_time
        return time_since_last_data > 2.0  # Consider signal lost after 2 seconds
    
    def close(self):
        """Close the connection"""
        if self.connection:
            self.connection.close()
            self.connection = None

  

    def get_battery_info(self):
        """Get battery voltage and remaining percentage (robust parsing)."""
        try:
            def estimate_percent_from_voltage(voltage, cells=None):
                # if cells not provided, estimate from voltage
                if cells is None:
                    cells = max(1, min(12, int(round(voltage / 4.2))))
                per_cell = voltage / cells if cells > 0 else voltage
                # map per-cell voltage to % between 3.3V (0%) and 4.2V (100%)
                pct = int(((per_cell - 3.3) / (4.2 - 3.3)) * 100)
                return max(0, min(100, pct)), cells

            # Try MSP_BATTERY_STATE (message ID 130) first
            if self.send_msp_request(130):
                response = self.read_msp_response(timeout=1.0)
                if response and response['message_id'] == 130:
                    payload = response['payload']
                    # Try multiple offsets where voltage may be stored (centivolts)
                    candidates = [(9,11), (4,6), (0,2)]
                    voltage_raw = None
                    for start, end in candidates:
                        if len(payload) >= end:
                            raw = struct.unpack('<H', payload[start:end])[0]
                            # plausible centivolts range for multicopter batteries (1000..3000 -> 10..30V)
                            if 1000 <= raw <= 3000:
                                voltage_raw = raw
                                break
                    if voltage_raw is not None:
                        voltage = voltage_raw / 100.0
                        # Try to get direct remaining% if present and valid (treat 0 as unset)
                        remaining = None
                        if len(payload) >= 9:
                            possible = payload[8]
                            if 1 <= possible <= 100:   # require >0 to be considered valid
                                remaining = int(possible)
                        # If no direct remaining, estimate using cell count override or auto-detect
                        if remaining is None:
                            pct, used_cells = estimate_percent_from_voltage(voltage, self.battery_cell_count)
                            remaining = pct
                        return {'voltage': voltage, 'remaining': remaining}

            # Fallback: try MSP_ANALOG (message ID 110)
            if self.send_msp_request(110):
                response = self.read_msp_response(timeout=1.0)
                if response and response['message_id'] == 110:
                    payload = response['payload']
                    if len(payload) >= 2:
                        voltage_raw = struct.unpack('<H', payload[0:2])[0]
                        voltage = voltage_raw / 100.0
                        pct, used_cells = estimate_percent_from_voltage(voltage, self.battery_cell_count)
                        return {'voltage': voltage, 'remaining': pct}

            # If no battery data available, return zeros
            return {'voltage': 0.0, 'remaining': 0}
        except Exception as e:
            print(f"Error getting battery info: {e}")
            return {'voltage': 0.0, 'remaining': 0}
# ...existing code...

    def debug_battery_info(self):
        """Debug battery information with raw payload and interpreted values."""
        try:
            print("🔋 Battery Debug Information:")
            # MSP_BATTERY_STATE (130)
            print("Requesting MSP_BATTERY_STATE (130)...")
            if self.send_msp_request(130):
                response = self.read_msp_response(timeout=1.0)
                if response and response['message_id'] == 130:
                    payload = response['payload']
                    print(f"Battery State Payload Length: {len(payload)}")
                    print(f"Raw Payload: {[hex(b) for b in payload]}")
                    if len(payload) >= 11:
                        raw_le_9_10 = (payload[9] | (payload[10] << 8))
                        raw_le_4_5 = struct.unpack('<H', payload[4:6])[0] if len(payload) >= 6 else None
                        print(f"Candidate voltage @[9..10] (LE): {raw_le_9_10} -> {raw_le_9_10/100.0:.2f} V")
                        if raw_le_4_5 is not None:
                            print(f"Candidate voltage @[4..5] (LE): {raw_le_4_5} -> {raw_le_4_5/100.0:.2f} V")
                        # show raw possible percentage byte
                        if len(payload) >= 9:
                            print(f"Raw possible %% byte @[8]: {payload[8]}")
                    info = self.get_battery_info()
                    print(f"Interpreted Voltage: {info.get('voltage'):.2f} V, Remaining: {info.get('remaining')}%")
                    return True
                else:
                    print("No MSP_BATTERY_STATE response.")
            # MSP_ANALOG fallback
            print("Requesting MSP_ANALOG (110)...")
            if self.send_msp_request(110):
                response = self.read_msp_response(timeout=1.0)
                if response and response['message_id'] == 110:
                    payload = response['payload']
                    print(f"Analog Payload Length: {len(payload)}")
                    print(f"Raw Payload: {[hex(b) for b in payload]}")
                    if len(payload) >= 2:
                        raw = struct.unpack('<H', payload[0:2])[0]
                        print(f"Analog voltage raw: {raw} -> {raw/100.0:.2f} V")
                        info = self.get_battery_info()
                        print(f"Interpreted Voltage: {info.get('voltage'):.2f} V, Remaining: {info.get('remaining')}%")
                        return True
            print("❌ No battery data received from flight controller")
            return False
        except Exception as e:
            print(f"Error in battery debug: {e}")
            return False
# ...existing code...