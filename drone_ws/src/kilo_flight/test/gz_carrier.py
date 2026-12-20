import curses
import time

from gz.transport13 import Node
from gz.msgs10.double_pb2 import Double

node = Node()
pub_x = node.advertise("/carrier/cmd_vel_x", Double)
pub_y = node.advertise("/carrier/cmd_vel_y", Double)

def send_velocity(vel_x, vel_y):
	msg_x = Double()
	msg_x.data = vel_x
	pub_x.publish(msg_x)
	
	msg_y = Double()
	msg_y.data = vel_y
	pub_y.publish(msg_y)

def main(stdscr):
	curses.curs_set(0)
	stdscr.nodelay(True)
	
	vel_x = 0.0
	vel_y = 0.0
	step = 0.5
	max_speed = 10.0
	
	while True:
		key = stdscr.getch()
		
		if key in (ord("w"), curses.KEY_UP):
			vel_x += step
		elif key in (ord("s"), curses.KEY_DOWN):
			vel_x -= step
		elif key in (ord("a"), curses.KEY_LEFT):
			vel_y += step
		elif key in (ord("d"), curses.KEY_RIGHT):
			vel_y -= step
		elif key == ord(" "):
			vel_x = 0.0
			vel_y = 0.0
		elif key == ord("q"):
			break
		
		vel_x = max(-max_speed, min(max_speed, vel_x))
		vel_y = max(-max_speed, min(max_speed, vel_y))
		
		send_velocity(vel_x, vel_y)
		
		stdscr.erase()
		stdscr.addstr(0, 0, "w/s: +x/-x   a/d: +y/-y   space: stop   q: quit")
		stdscr.addstr(2, 0, f"vel_x: {vel_x:+.1f} m/s")
		stdscr.addstr(3, 0, f"vel_y: {vel_y:+.1f} m/s")
		stdscr.refresh()
		
		time.sleep(0.05)
	
	send_velocity(0.0, 0.0)

curses.wrapper(main)