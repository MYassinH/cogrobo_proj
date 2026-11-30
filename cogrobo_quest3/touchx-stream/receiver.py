#!/usr/bin/env python3
"""Receive Touch X JSON telemetry and acknowledge receipt. Python 3, no packages."""
import argparse
import json
import math
import socket
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=5005)
    parser.add_argument('--sender', help='Only accept this sender IPv4 address')
    parser.add_argument('--duration', type=float, default=0, help='Optional test duration in seconds')
    args = parser.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(1)
    print(f'Listening on UDP {args.port}; move the Touch X stylus. Ctrl+C stops.', flush=True)
    started = reported = time.monotonic()
    count = 0
    last_session = None
    last_seq = -1
    gaps = 0
    try:
        while not args.duration or time.monotonic() - started < args.duration:
            try:
                data, address = sock.recvfrom(8192)
            except socket.timeout:
                print('Waiting for Touch X packets...', flush=True)
                continue
            if args.sender and address[0] != args.sender:
                continue
            try:
                packet = json.loads(data)
                if packet.get('type') != 'touchx_sample' or packet.get('version') != 1:
                    continue
                session, seq = packet['session'], packet['seq']
                position, orientation = packet['position_m'], packet['orientation_xyzw']
                buttons, calibrated = packet['buttons'], packet['calibrated']
                if (not isinstance(session, str) or len(session) > 64 or
                        not isinstance(seq, int) or seq < 0 or len(position) != 3 or
                        len(orientation) != 4 or not isinstance(buttons, int) or
                        not isinstance(calibrated, bool) or
                        not all(math.isfinite(v) for v in position + orientation)):
                    continue
            except (ValueError, KeyError, TypeError, AttributeError):
                continue
            if session != last_session:
                last_session, last_seq, gaps = session, -1, 0
                print(f'Connected: {packet.get("device", "Touch X")} from {address[0]}', flush=True)
            if seq <= last_seq:
                continue
            if last_seq >= 0:
                gaps += max(0, seq - last_seq - 1)
            last_seq = seq
            count += 1
            # Echo session and sequence; this is receipt confirmation only.
            if count == 1 or count % 10 == 0:
                ack = {'type': 'touchx_ack', 'session': session, 'seq': seq}
                sock.sendto(json.dumps(ack).encode('utf-8'), address)
            now = time.monotonic()
            if now - reported >= .5:
                x, y, z = (v * 1000 for v in position)
                print(f'#{seq} xyz_mm=({x:.2f}, {y:.2f}, {z:.2f}) '
                      f'buttons={buttons} calibrated={calibrated} '
                      f'sequence_gaps={gaps}', flush=True)
                reported = now
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        print(f'Received {count} valid samples.', flush=True)


if __name__ == '__main__':
    main()
