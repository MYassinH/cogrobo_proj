TOUCH X WI-FI TELEMETRY SENDER

Destination: 10.10.178.229, UDP port 5005, requested rate 100 Hz.
Windows program: %LOCALAPPDATA%\TouchXSender\TouchXSender.exe
Desktop shortcut: Touch X Sender
Stop: Q, Ctrl+C, or close the sender console.
Log: %LOCALAPPDATA%\TouchXSender\logs\latest.log

Close Touch Smart Setup and Touch Diagnostic before starting the sender.
The sender uses the existing manufacturer's OpenHaptics runtime installed
with Touch Device Drivers. No vendor runtime binaries are redistributed.
Force output is disabled; packets carry telemetry only.

LINUX RECEIVER
Copy receiver.py (also Windows Downloads\touchx_receiver.py) to the Linux PC:
    python3 receiver.py
If UFW is active, allow only the Windows sender through UDP 5005:
    sudo ufw allow from 10.10.181.21 to any port 5005 proto udp
The sender address was 10.10.181.21 at installation and may change with DHCP.
The receiver prints position and button readings and replies to acknowledge
receipt. The Windows sender then shows RECEIVER CONFIRMED. Sending alone
does not confirm delivery. Guest/managed Wi-Fi may isolate clients.

WINDOWS OPTIONS
    TouchXSender.exe --host 10.10.178.229 --port 5005 --rate 100
    TouchXSender.exe --host 127.0.0.1 --duration 3
    TouchXSender.exe --self-test

UDP JSON SCHEMA (one sample per datagram)
type: touchx_sample; version: 1; session: random ID for each sender run
seq: increasing integer; timestamp_unix_s: UTC seconds since Unix epoch
sender_monotonic_s: seconds since sender run started
device: Touch X; frame: openhaptics_device
position_m: [x,y,z], metres in the device's native coordinate frame
velocity_m_s: [vx,vy,vz], metres per second in the same frame
orientation_xyzw: normalized quaternion for the OpenHaptics tool transform
buttons: bit mask, bit 0 = button 1 and bit 1 = button 2
calibrated: true when OpenHaptics reports HD_CALIBRATION_OK
force_output_enabled: false

OpenHaptics axes are unchanged; no robot frame mapping is applied.
Packets may be lost/reordered. seq identifies gaps; source timestamps aid
logging. One-way latency needs synchronized clocks. No authentication or
encryption is supplied; use a trusted local network.

Receiver acknowledgement JSON from the destination IP and UDP port:
    {"type":"touchx_ack","session":"<sample session>","seq":<sample seq>}

REBUILD / INSTALL
Run Install-Windows.ps1 from Windows PowerShell. It uses the built-in
.NET Framework C# compiler, with no additional build tools or packages.
