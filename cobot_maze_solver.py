import cv2
import matlab.engine
import csv
import socket

def find_color_points(image, lower1, upper1, lower2=None, upper2=None):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    if lower2 is not None:
        mask1 = cv2.inRange(hsv, lower1, upper1)
        mask2 = cv2.inRange(hsv, lower2, upper2)
        mask = mask1 | mask2
    else:
        mask = cv2.inRange(hsv, lower1, upper1)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    M = cv2.moments(contour)
    if M['m00'] == 0:
        return None
    cx = int(M['m10'] / M['m00'])
    cy = int(M['m01'] / M['m00'])
    return (cx, cy)

def solve_maze(maze_path):
    eng = matlab.engine.start_matlab()
    eng.cobotMazeAngles(maze_path, nargout=0)
    eng.quit()

def send_tcp_packet(server_ip, server_port, message):
    try:
        # Create a TCP socket
        client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

        # Connect to the server
        client_socket.connect((server_ip, server_port))
        print(f"Connected to {server_ip}:{server_port}")

        # Send the message
        client_socket.sendall(message.encode('utf-8'))
        print(f"Sent: {message}")

        # Optionally receive a response (if server sends one)
        response = client_socket.recv(1024).decode('utf-8')
        print(f"Received: {response}")

    except socket.error as e:
        print(f"Error: {e}")

    finally:
        # Close the connection
        client_socket.close()
        print("Connection closed.")

def get_angles(csv_path):
    angles = []
    with open(csv_path, mode='r', newline='') as file:
        csv_reader = csv.reader(file)
        for row in csv_reader:
            angles.append(row)
    return angles

if __name__ == "__main__":
    filename = "joint_angles.csv"
    solve_maze("image path")
    angles = get_angles(filename)
    home = [-124.622, -54.273, 106.600, -148.184, -92.988, 47.988]
    angles.insert(0, home)
    SERVER_IP = "192.168.1.159"
    SERVER_PORT = 5001
    for a in angles:
        MESSAGE = f"set_angles({a[0]}, {a[1]}, {a[2]}, {a[3]}, {a[4]}, {a[5]}, 1000)"
        send_tcp_packet(SERVER_IP, SERVER_PORT, MESSAGE)
        send_tcp_packet(SERVER_IP, SERVER_PORT, "wait_command_done()")
