import argparse
import glob
import sys
import threading
import time

import serial

from mavsdk import Mavsdk, Configuration, ComponentType
from mavsdk.plugins.telemetry import Telemetry

baud_candidates = [115200, 57600, 921600, 460800, 230400, 38400, 19200, 9600, 1500000]
heartbeat_crc_extra = 50


def find_port():
	ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
	
	if len(ports) == 0:
		return None
	
	return ports[0]


def crc_accumulate(byte, crc):
	tmp = byte ^ (crc & 0xFF)
	tmp = (tmp ^ (tmp << 4)) & 0xFF
	
	return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def mavlink_crc(data, crc_extra):
	crc = 0xFFFF
	
	for byte in data:
		crc = crc_accumulate(byte, crc)
	
	return crc_accumulate(crc_extra, crc)


def has_heartbeat(buffer):
	# looks for a mavlink v1 or v2 heartbeat frame with a valid crc
	i = 0
	
	while i < len(buffer):
		start = buffer[i]
		
		if start == 0xFD and i + 10 <= len(buffer):
			payload_len = buffer[i + 1]
			msg_id = buffer[i + 7] | (buffer[i + 8] << 8) | (buffer[i + 9] << 16)
			crc_end = i + 10 + payload_len
			
			if msg_id == 0 and crc_end + 2 <= len(buffer):
				expected = mavlink_crc(buffer[i + 1:crc_end], heartbeat_crc_extra)
				received = buffer[crc_end] | (buffer[crc_end + 1] << 8)
				
				if expected == received:
					return True
		elif start == 0xFE and i + 6 <= len(buffer):
			payload_len = buffer[i + 1]
			msg_id = buffer[i + 5]
			crc_end = i + 6 + payload_len
			
			if msg_id == 0 and crc_end + 2 <= len(buffer):
				expected = mavlink_crc(buffer[i + 1:crc_end], heartbeat_crc_extra)
				received = buffer[crc_end] | (buffer[crc_end + 1] << 8)
				
				if expected == received:
					return True
		
		i += 1
	
	return False


def probe_baud(port, baud, listen_seconds):
	buffer = bytearray()
	end_time = time.time() + listen_seconds
	
	with serial.Serial(port, baud, timeout=0.1) as ser:
		ser.reset_input_buffer()
		
		while time.time() < end_time:
			buffer += ser.read(512)
			
			if len(buffer) > 8192:
				buffer = buffer[-4096:]
			
			if has_heartbeat(bytes(buffer)):
				return True
	
	return False


def find_baud(port, preferred_baud):
	# heartbeats arrive at 1 hz, so give each rate a couple of seconds
	listen_seconds = 2.5
	candidates = [preferred_baud] + [b for b in baud_candidates if b != preferred_baud]
	
	for baud in candidates:
		print(f"checking {baud} baud...", end=" ", flush=True)
		
		try:
			found = probe_baud(port, baud, listen_seconds)
		except (serial.SerialException, OSError) as e:
			print(f"\ncouldn't open {port}: {e}")
			print("if this is a permission error, run: sudo usermod -aG dialout $USER (then log out and back in)")
			print("if the port is busy, close anything else using it (mavproxy, pymavlink, mavlink-router)")
			sys.exit(1)
		
		if found:
			print("heartbeat found")
			return baud
		
		print("nothing")
	
	return None


def try_set_rate(name, set_rate_function, rate_hz):
	try:
		set_rate_function(rate_hz)
	except Exception as e:
		print(f"couldn't set {name} rate: {e}")


def main():
	parser = argparse.ArgumentParser(description="mavsdk serial test")
	parser.add_argument("--port", default=None, help="e.g. /dev/ttyACM0")
	parser.add_argument("--baud", type=int, default=115200, help="starting baud for uart adapters (ignored on native usb)")
	parser.add_argument("--skip-baud-check", action="store_true", help="trust --baud without probing")
	parser.add_argument("--duration", type=float, default=15)
	args = parser.parse_args()
	
	port = args.port or find_port()
	
	if port is None:
		print("no serial device found (checked /dev/ttyACM* and /dev/ttyUSB*)")
		sys.exit(1)
	
	baud = args.baud
	
	if "ttyACM" in port:
		print(f"{port} is native usb, baud rate is ignored")
	elif args.skip_baud_check:
		print(f"{port} using {baud} baud (check skipped)")
	else:
		print(f"{port} looks like a uart adapter, verifying baud rate")
		found_baud = find_baud(port, baud)
		
		if found_baud is None:
			print("\nno mavlink heartbeat at any common baud rate")
			print("check that the cable goes to the right uart, tx/rx aren't swapped, and the port is set to mavlink")
			print("(ardupilot: SERIALx_PROTOCOL = 2, px4: MAV_x_CONFIG)")
			sys.exit(1)
		
		if found_baud != baud:
			print(f"note: {found_baud} baud works, not {baud} (use --baud {found_baud})")
		
		baud = found_baud
	
	address = f"serial://{port}:{baud}"
	print(f"connecting to {address}")
	
	configuration = Configuration.create_with_component_type(ComponentType.GROUND_STATION)
	mavsdk = Mavsdk(configuration)
	
	try:
		mavsdk.add_any_connection(address)
	except Exception as e:
		print(f"couldn't open {port}: {e}")
		sys.exit(1)
	
	print("waiting for autopilot...")
	drone = mavsdk.first_autopilot(10.0)
	
	if drone is None:
		print("no autopilot found (mavsdk expects a px4-style autopilot, ardupilot may not be detected)")
		sys.exit(1)
	
	print("connected")
	
	telemetry = Telemetry(drone)
	lock = threading.Lock()
	
	data = {
		"roll": 0,
		"pitch": 0,
		"yaw": 0,
		"battery_v": 0,
		"sats": 0,
		"armed": False,
		"mode": "unknown",
	}
	
	counts = {
		"attitude": 0,
		"battery": 0,
		"gps_info": 0,
		"armed": 0,
		"flight_mode": 0,
	}
	
	logged_arg_types = set()
	
	def log_arg_types(name, args):
		if name in logged_arg_types:
			return
		
		logged_arg_types.add(name)
		print(f"{name} callback args: {[type(a).__name__ for a in args]}")
	
	def pick_arg(args, attr):
		for arg in args:
			if hasattr(arg, attr):
				return arg
		
		return None
	
	def on_attitude(*args):
		log_arg_types("attitude", args)
		att = pick_arg(args, "roll_deg")
		
		if att is None:
			return
		
		with lock:
			data["roll"] = att.roll_deg
			data["pitch"] = att.pitch_deg
			data["yaw"] = att.yaw_deg
			counts["attitude"] += 1
	
	def on_battery(*args):
		log_arg_types("battery", args)
		battery = pick_arg(args, "voltage_v")
		
		if battery is None:
			return
		
		with lock:
			data["battery_v"] = battery.voltage_v
			counts["battery"] += 1
	
	def on_gps(*args):
		log_arg_types("gps_info", args)
		gps = pick_arg(args, "num_satellites")
		
		if gps is None:
			return
		
		with lock:
			data["sats"] = gps.num_satellites
			counts["gps_info"] += 1
	
	def on_armed(*args):
		log_arg_types("armed", args)
		armed = next((a for a in args if isinstance(a, bool)), None)
		
		if armed is None:
			return
		
		with lock:
			data["armed"] = armed
			counts["armed"] += 1
	
	def on_flight_mode(*args):
		log_arg_types("flight_mode", args)
		mode = pick_arg(args, "name")
		
		if mode is None:
			return
		
		with lock:
			data["mode"] = mode.name
			counts["flight_mode"] += 1
	
	try_set_rate("attitude", telemetry.set_rate_attitude_euler, 10)
	try_set_rate("battery", telemetry.set_rate_battery, 2)
	try_set_rate("gps", telemetry.set_rate_gps_info, 2)
	
	# keep the handles so the subscriptions stay alive
	subscriptions = [
		telemetry.subscribe_attitude_euler(on_attitude),
		telemetry.subscribe_battery(on_battery),
		telemetry.subscribe_gps_info(on_gps),
		telemetry.subscribe_armed(on_armed),
		telemetry.subscribe_flight_mode(on_flight_mode),
	]
	
	print(f"listening for {args.duration} seconds...\n")
	
	start_time = time.time()
	
	while time.time() - start_time < args.duration:
		time.sleep(1)
		
		with lock:
			print(
				f"mode: {data['mode']} | armed: {data['armed']} | "
				f"roll: {data['roll']:6.1f} pitch: {data['pitch']:6.1f} yaw: {data['yaw']:6.1f} | "
				f"battery: {data['battery_v']:.2f}v | sats: {data['sats']}"
			)
	
	elapsed = time.time() - start_time
	
	print("\n--- summary ---")
	
	with lock:
		for name, count in counts.items():
			print(f"{name:<16}{count:>6}  ({count / elapsed:.1f} Hz)")


if __name__ == "__main__":
	main()