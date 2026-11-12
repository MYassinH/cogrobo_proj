#!/usr/bin/env python3
"""Inspect Touch X network data before mapping it to robot commands."""

import argparse
import datetime as dt
import json
import socket


def show(data: bytes, sender: tuple[str, int], number: int, protocol: str) -> None:
    when = dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds")
    print(f"{when} {protocol} #{number} from {sender[0]}:{sender[1]} ({len(data)} bytes)", flush=True)
    try:
        decoded = data.decode("utf-8")
    except UnicodeDecodeError:
        print(f"  hex: {data[:256].hex()}{'...' if len(data) > 256 else ''}", flush=True)
        return
    try:
        value = json.loads(decoded)
    except json.JSONDecodeError:
        print(f"  text: {decoded[:1024]!r}{'...' if len(decoded) > 1024 else ''}", flush=True)
    else:
        print(f"  json: {json.dumps(value, ensure_ascii=False)[:2048]}", flush=True)


def receive_udp(address: str, port: int, count: int, idle_timeout: float) -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        server.bind((address, port))
        server.settimeout(idle_timeout)
        print(f"Listening for UDP datagrams on {address}:{port}", flush=True)
        for number in range(1, count + 1):
            try:
                data, sender = server.recvfrom(65535)
            except socket.timeout:
                print(f"No UDP data for {idle_timeout:g} seconds", flush=True)
                return
            show(data, sender, number, "UDP")


def receive_tcp(address: str, port: int, count: int, idle_timeout: float) -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((address, port))
        server.listen(1)
        server.settimeout(idle_timeout)
        print(f"Listening for one TCP connection on {address}:{port}", flush=True)
        try:
            client, sender = server.accept()
        except socket.timeout:
            print(f"No TCP connection for {idle_timeout:g} seconds", flush=True)
            return
        with client:
            client.settimeout(idle_timeout)
            print(f"Connected to {sender[0]}:{sender[1]}; TCP reads are chunks, not message boundaries", flush=True)
            for number in range(1, count + 1):
                try:
                    data = client.recv(65535)
                except socket.timeout:
                    print(f"No TCP data for {idle_timeout:g} seconds", flush=True)
                    return
                if not data:
                    print("TCP sender closed the connection", flush=True)
                    return
                show(data, sender, number, "TCP")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", choices=("udp", "tcp"), required=True)
    parser.add_argument("--port", type=int, required=True, help="Destination port configured on the sender")
    parser.add_argument("--bind", default="0.0.0.0", help="Local IPv4 address (default: all interfaces)")
    parser.add_argument("--count", type=int, default=20, help="Number of datagrams or reads (default: 20)")
    parser.add_argument("--idle-timeout", type=float, default=30.0, help="Seconds to wait without data")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or args.count < 1 or args.idle_timeout <= 0:
        parser.error("port must be 1..65535, count positive, and idle timeout positive")
    try:
        if args.protocol == "udp":
            receive_udp(args.bind, args.port, args.count, args.idle_timeout)
        else:
            receive_tcp(args.bind, args.port, args.count, args.idle_timeout)
    except OSError as error:
        parser.exit(1, f"Network error: {error}\n")


if __name__ == "__main__":
    main()
