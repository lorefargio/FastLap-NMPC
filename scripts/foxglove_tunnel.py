#!/usr/bin/env python3
"""
foxglove_tunnel.py - makes the Foxglove bridge of the container reachable from the host: dev.sh foxglove

The container publishes no port, so each connection goes through its own docker exec. It can stay open
between simulations: Foxglove reconnects by itself when the next one starts. Ctrl-C stops it.
"""
import signal
import socket
import subprocess
import sys
import threading

BRIDGE_PORT = 8765  # In the container, see launch/benchmark.launch.py
RELAY = f"""
import os, socket, threading
try: s = socket.create_connection(("127.0.0.1", {BRIDGE_PORT}))
except OSError: os._exit(0)
def up():
    while True:
        d = os.read(0, 65536)
        if not d: break
        s.sendall(d)
    os._exit(0)
threading.Thread(target=up, daemon=True).start()
while True:
    d = s.recv(65536)
    if not d: break
    while d: d = d[os.write(1, d):]
os._exit(0)
"""


def carry(client, container):
    relay = subprocess.Popen(["docker", "exec", "-i", container, "python3", "-S", "-E", "-c", RELAY],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0, start_new_session=True)

    def up():
        try:
            while data := client.recv(65536):
                while data:
                    data = data[relay.stdin.write(data):]
        except OSError:
            pass
        try:
            relay.stdin.close()  # The relay then ends by itself
        except OSError:
            pass

    threading.Thread(target=up, daemon=True).start()
    try:
        while data := relay.stdout.read(65536):
            client.sendall(data)
    except OSError:
        pass
    try:
        client.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass
    relay.wait()
    client.close()


def main():
    container, port = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8766
    try:
        socket.create_connection(("localhost", port), 0.5).close()
        sys.exit(f"port {port} is already in use: is the tunnel open in another terminal?")
    except OSError:
        pass
    listener = socket.create_server(("127.0.0.1", port))  # Only this computer can connect
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    print(f"Foxglove: Open connection > Foxglove WebSocket > ws://localhost:{port}", flush=True)
    while True:  # The relays end when this process does: their input closes
        client, _ = listener.accept()
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=carry, args=(client, container), daemon=True).start()


if __name__ == "__main__":
    main()
