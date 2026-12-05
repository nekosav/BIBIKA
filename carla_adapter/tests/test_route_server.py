
import socket
import struct
import time

HOST = "127.0.0.1"
PORT = 25002

route_id = 12
points = [
    (0.0,  0.0),
    (10.0, 0.0),
    (20.0, 10.0),
    (30.0, 10.0),
    (40.0, 0.0),
    (50.0, 0.0),
]
header = struct.pack("<4sII", b"RTE1", route_id, len(points))
payload = b"".join(struct.pack("<dd", x, y) for x, y in points)
message = header + payload

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((HOST, PORT))
    server.listen(1)

    print(f"Listening on {HOST}:{PORT}", flush=True)
    conn, addr = server.accept()

    with conn:
        print(f"Connected: {addr}", flush=True)

        # Специально отправляем сообщение частями
        # для проверки накопления TCP-буфера.
        for part in (message[:5], message[5:12], message[12:]):
            conn.sendall(part)
            time.sleep(0.1)

        print(f"Sent {len(message)} bytes", flush=True)

        conn.settimeout(5.0)
        ack = b""

        while len(ack) < 9:
            chunk = conn.recv(9 - len(ack))
            if not chunk:
                raise ConnectionError("Connection closed before ACK")
            ack += chunk

        magic, received_id, accepted = struct.unpack("<4sIB", ack)

        print(f"ACK magic: {magic}")
        print(f"Route ID: {received_id}")
        print(f"Accepted: {accepted}")

        assert magic == b"ACK1"
        assert received_id == route_id
        assert accepted == 1

        print("TEST PASSED")
