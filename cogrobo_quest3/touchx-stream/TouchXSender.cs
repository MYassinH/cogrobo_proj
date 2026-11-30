// Windows x64 / .NET Framework 4. Uses the user's installed 3D Systems runtime.
// Telemetry only: force output is explicitly disabled.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Web.Script.Serialization;

static class TouchXSender
{
    const uint HD_CURRENT_BUTTONS = 0x2000;
    const uint HD_CURRENT_POSITION = 0x2050;
    const uint HD_CURRENT_VELOCITY = 0x2051;
    const uint HD_CURRENT_TRANSFORM = 0x2052;
    const uint HD_FORCE_OUTPUT = 0x4000;
    const uint HD_CURRENT_FORCE = 0x2700;
    const uint HD_CALIBRATION_OK = 0x5000;
    const uint HD_CALIBRATION_NEEDS_UPDATE = 0x5001;
    const uint HD_CALIBRATION_AUTO = 2;
    const uint HD_CALIBRATION_STYLE = 0x2555;
    const uint INVALID_DEVICE = 0xffffffff;
    static volatile bool stopping;
    static bool zeroForceIO;
    static bool zeroForceStarted;
    static readonly double[] zeroForce = new double[3];
    static uint device = INVALID_DEVICE;
    static StreamWriter log;
    static readonly double[] position = new double[3];
    static readonly double[] velocity = new double[3];
    static readonly double[] transform = new double[16];
    static readonly double[] livePosition = new double[3];
    static readonly double[] liveVelocity = new double[3];
    static readonly double[] liveTransform = new double[16];
    static int buttons;
    static uint calibration;
    static int liveButtons;
    static uint liveCalibration;
    static int calibrationStyles;
    static int driverCalibrationBits;
    static int driverCalibrationResult;
    static ErrorInfo sampleError;
    static ErrorInfo liveError;
    static Exception callbackError;
    static readonly SchedulerCallback deviceCallback = ReadDevice;
    static readonly SchedulerCallback sampleCallback = CopySample;
    static readonly SchedulerCallback disableCallback = DisableOutput;
    static readonly JavaScriptSerializer json = new JavaScriptSerializer();

    [StructLayout(LayoutKind.Sequential)]
    struct ErrorInfo { public uint errorCode; public int internalErrorCode; public uint device; }
    [UnmanagedFunctionPointer(CallingConvention.StdCall)]
    delegate uint SchedulerCallback(IntPtr data);
    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    static extern bool SetDllDirectory(string directory);
    [DllImport("winmm.dll")] static extern uint timeBeginPeriod(uint period);
    [DllImport("winmm.dll")] static extern uint timeEndPeriod(uint period);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern uint hdInitDevice(IntPtr name);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdDisableDevice(uint handle);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdDisable(uint capability);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdEnable(uint capability);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdSetDoublev(uint parameter, [In] double[] values);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdMakeCurrentDevice(uint handle);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdStartScheduler();
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdStopScheduler();
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdBeginFrame(uint handle);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdEndFrame(uint handle);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern uint hdCheckCalibration();
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdUpdateCalibration(uint style);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdGetDoublev(uint parameter, [Out] double[] values);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdGetIntegerv(uint parameter, out int value);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern ErrorInfo hdGetError();
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern IntPtr hdGetErrorString(uint error);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdScheduleSynchronous(SchedulerCallback callback, IntPtr data, ushort priority);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern UIntPtr hdScheduleAsynchronous(SchedulerCallback callback, IntPtr data, ushort priority);
    [DllImport("hd.dll", CallingConvention = CallingConvention.StdCall)] static extern void hdUnschedule(UIntPtr handle);
    [DllImport("PhantomIoLib42.dll", CallingConvention = CallingConvention.Cdecl)] static extern int get_calibration_status(int handle, out int status);

    static uint ReadDevice(IntPtr unused)
    {
        try
        {
            hdMakeCurrentDevice(device);
            // Accept an available automatic calibration update before sampling.
            // Force output remains disabled throughout.
            if ((calibrationStyles & HD_CALIBRATION_AUTO) != 0 &&
                hdCheckCalibration() == HD_CALIBRATION_NEEDS_UPDATE)
                hdUpdateCalibration(HD_CALIBRATION_AUTO);
            hdBeginFrame(device);
            if (zeroForceIO) {
                hdSetDoublev(HD_CURRENT_FORCE, zeroForce);
                if (!zeroForceStarted) { hdEnable(HD_FORCE_OUTPUT); zeroForceStarted = true; }
            }
            hdGetDoublev(HD_CURRENT_POSITION, livePosition);
            hdGetDoublev(HD_CURRENT_VELOCITY, liveVelocity);
            hdGetDoublev(HD_CURRENT_TRANSFORM, liveTransform);
            hdGetIntegerv(HD_CURRENT_BUTTONS, out liveButtons);
            liveCalibration = hdCheckCalibration();
            hdEndFrame(device);
            liveError = hdGetError();
        }
        catch (Exception error) { callbackError = error; }
        return callbackError == null && liveError.errorCode == 0 ? 1u : 0u;
    }

    static uint DisableOutput(IntPtr unused)
    {
        hdMakeCurrentDevice(device);
        hdDisable(HD_FORCE_OUTPUT);
        return 0;
    }

    // Both callbacks run on the scheduler thread, so the copy cannot overlap
    // a hardware read. JSON encoding and UDP stay on the application thread.
    static uint CopySample(IntPtr unused)
    {
        Array.Copy(livePosition, position, 3);
        Array.Copy(liveVelocity, velocity, 3);
        Array.Copy(liveTransform, transform, 16);
        buttons = liveButtons;
        calibration = liveCalibration;
        sampleError = liveError;
        driverCalibrationResult = get_calibration_status((int)device, out driverCalibrationBits);
        return 0;
    }

    static void Check(ErrorInfo error, string operation)
    {
        if (error.errorCode == 0) return;
        string detail = Marshal.PtrToStringAnsi(hdGetErrorString(error.errorCode));
        throw new InvalidOperationException(operation + ": " + detail + " (" + error.errorCode + ")");
    }

    // OpenHaptics transforms are column-major. Return a unit quaternion XYZW.
    static double[] Quaternion(double[] m)
    {
        double x, y, z, w, s;
        double trace = m[0] + m[5] + m[10];
        if (trace > 0) {
            s = Math.Sqrt(trace + 1) * 2; w = .25 * s;
            x = (m[6] - m[9]) / s; y = (m[8] - m[2]) / s; z = (m[1] - m[4]) / s;
        } else if (m[0] > m[5] && m[0] > m[10]) {
            s = Math.Sqrt(1 + m[0] - m[5] - m[10]) * 2; x = .25 * s;
            y = (m[4] + m[1]) / s; z = (m[8] + m[2]) / s; w = (m[6] - m[9]) / s;
        } else if (m[5] > m[10]) {
            s = Math.Sqrt(1 + m[5] - m[0] - m[10]) * 2; y = .25 * s;
            x = (m[4] + m[1]) / s; z = (m[9] + m[6]) / s; w = (m[8] - m[2]) / s;
        } else {
            s = Math.Sqrt(1 + m[10] - m[0] - m[5]) * 2; z = .25 * s;
            x = (m[8] + m[2]) / s; y = (m[9] + m[6]) / s; w = (m[1] - m[4]) / s;
        }
        double norm = Math.Sqrt(x*x + y*y + z*z + w*w);
        if (Double.IsNaN(norm) || Double.IsInfinity(norm) || norm < .1)
            throw new InvalidOperationException("Device returned an invalid orientation.");
        return new double[] { x/norm, y/norm, z/norm, w/norm };
    }

    static void Write(string message)
    {
        string line = DateTime.Now.ToString("HH:mm:ss") + "  " + message;
        Console.WriteLine(line);
        if (log != null) log.WriteLine(line);
    }

    static void SelfTest()
    {
        double[][] matrices = {
            new double[] {1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1},
            new double[] {1,0,0,0,0,-1,0,0,0,0,-1,0,0,0,0,1},
            new double[] {-1,0,0,0,0,1,0,0,0,0,-1,0,0,0,0,1},
            new double[] {-1,0,0,0,0,-1,0,0,0,0,1,0,0,0,0,1},
            new double[] {0,1,0,0,-1,0,0,0,0,0,1,0,0,0,0,1}
        };
        double[][] expected = {
            new double[] {0,0,0,1}, new double[] {1,0,0,0},
            new double[] {0,1,0,0}, new double[] {0,0,1,0},
            new double[] {0,0,Math.Sqrt(.5),Math.Sqrt(.5)}
        };
        for (int i = 0; i < matrices.Length; i++) {
            double[] result = Quaternion(matrices[i]);
            double dot = 0;
            for (int j = 0; j < 4; j++) dot += result[j] * expected[i][j];
            if (Math.Abs(Math.Abs(dot) - 1) > 1e-10) throw new Exception("Quaternion test failed: " + i);
        }
        Console.WriteLine("PASS: identity, all three 180-degree branches, and 90-degree Z rotation.");
    }

    static int Main(string[] args)
    {
        string host = "10.10.178.229";
        int port = 5005, rate = 100;
        double duration = 0;
        bool scheduler = false, timer = false;
        bool scheduled = false;
        UIntPtr callbackHandle = UIntPtr.Zero;
        UdpClient udp = null;
        try
        {
            Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;
            for (int i = 0; i < args.Length; i++) {
                switch (args[i]) {
                    case "--host": host = args[++i]; break;
                    case "--port": port = Int32.Parse(args[++i]); break;
                    case "--rate": rate = Int32.Parse(args[++i]); break;
                    case "--duration": duration = Double.Parse(args[++i]); break;
                    case "--zero-force-io": zeroForceIO = true; break;
                    case "--self-test": SelfTest(); return 0;
                    default: throw new ArgumentException("Use --host IP --port 5005 --rate 100 [--duration seconds]");
                }
            }
            IPAddress ip;
            if (!IPAddress.TryParse(host, out ip) || ip.AddressFamily != AddressFamily.InterNetwork ||
                ip.Equals(IPAddress.Any) || ip.Equals(IPAddress.Broadcast) || ip.GetAddressBytes()[0] >= 224 ||
                port < 1 || port > 65535 || rate < 1 || rate > 250 || duration < 0)
                throw new ArgumentException("Enter a unicast IPv4 address, port 1-65535, and rate 1-250 Hz.");
            Directory.CreateDirectory(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "logs"));
            log = new StreamWriter(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "logs", "latest.log"), false);
            log.AutoFlush = true;
            Write("Touch X Sender -> " + host + ":" + port + " UDP, " + rate + " Hz");
            Write(zeroForceIO ? "Zero-force I/O test: motor output enabled, commanded force fixed at 0 N. Q or Ctrl+C stops." :
                "Telemetry only. Force output disabled. Q or Ctrl+C stops.");
            string runtime = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles),
                @"3D Systems\Touch Device Drivers\OpenHaptics_Demos\HapticDemo\HapticDemo_Data\Plugins\x86_64");
            if (!File.Exists(Path.Combine(runtime, "hd.dll")))
                throw new FileNotFoundException("Install the 3D Systems Touch Device Driver; hd.dll was not found.", runtime);
            if (!SetDllDirectory(runtime)) throw new InvalidOperationException("Could not select the installed haptics runtime.");
            device = hdInitDevice(IntPtr.Zero);
            Check(hdGetError(), "Touch X initialization");
            if (device == INVALID_DEVICE) throw new InvalidOperationException("Touch X did not initialize. Close Smart Setup or other device applications.");
            hdDisable(HD_FORCE_OUTPUT);
            Check(hdGetError(), "Disable force output");
            hdGetIntegerv(HD_CALIBRATION_STYLE, out calibrationStyles);
            Check(hdGetError(), "Query calibration style");
            Write("Device calibration styles: 0x" + calibrationStyles.ToString("X"));
            callbackHandle = hdScheduleAsynchronous(deviceCallback, IntPtr.Zero, 65535);
            Check(hdGetError(), "Schedule continuous device sampling");
            scheduled = true;
            hdStartScheduler();
            scheduler = true;
            Check(hdGetError(), "Start device sampling");
            Console.CancelKeyPress += delegate(object sender, ConsoleCancelEventArgs e) { e.Cancel = true; stopping = true; };
            var destination = new IPEndPoint(ip, port);
            udp = new UdpClient(AddressFamily.InterNetwork);
            udp.Client.Bind(new IPEndPoint(IPAddress.Any, 0));
            udp.Client.SendTimeout = 100;
            // Avoid treating an ICMP port-unreachable message as a device failure.
            udp.Client.IOControl(unchecked((int)0x9800000C), new byte[] {0,0,0,0}, null);
            string session = Guid.NewGuid().ToString("N");
            long sequence = 0, sent = 0, errors = 0, acknowledged = -1;
            var clock = Stopwatch.StartNew();
            double next = 0, lastReport = -1, lastAck = -100;
            timeBeginPeriod(1); timer = true;
            while (!stopping && (duration == 0 || clock.Elapsed.TotalSeconds < duration)) {
                if (!Console.IsInputRedirected && Console.KeyAvailable && Console.ReadKey(true).Key == ConsoleKey.Q) break;
                double now = clock.Elapsed.TotalSeconds;
                if (now < next) { Thread.Sleep(1); continue; }
                next = Math.Max(next + 1.0/rate, now);
                hdScheduleSynchronous(sampleCallback, IntPtr.Zero, 0);
                if (callbackError != null) throw callbackError;
                Check(sampleError, "Read device");
                for (int k = 0; k < 3; k++) {
                    if (Double.IsNaN(position[k]) || Double.IsInfinity(position[k]) || Math.Abs(position[k]) > 2000 ||
                        Double.IsNaN(velocity[k]) || Double.IsInfinity(velocity[k]))
                        throw new InvalidOperationException("Device returned invalid position or velocity.");
                }
                sequence++;
                var packet = new Dictionary<string, object> {
                    {"type", "touchx_sample"}, {"version", 1}, {"session", session}, {"seq", sequence},
                    {"timestamp_unix_s", (DateTime.UtcNow - new DateTime(1970,1,1)).TotalSeconds},
                    {"sender_monotonic_s", clock.Elapsed.TotalSeconds}, {"device", "Touch X"},
                    {"frame", "openhaptics_device"},
                    {"position_m", new double[] {position[0]/1000, position[1]/1000, position[2]/1000}},
                    {"velocity_m_s", new double[] {velocity[0]/1000, velocity[1]/1000, velocity[2]/1000}},
                    {"orientation_xyzw", Quaternion(transform)}, {"buttons", buttons},
                    {"calibrated", calibration == HD_CALIBRATION_OK}, {"force_output_enabled", zeroForceIO},
                    {"commanded_force_N", zeroForce}
                };
                byte[] payload = Encoding.UTF8.GetBytes(json.Serialize(packet));
                try { udp.Send(payload, payload.Length, destination); sent++; }
                catch (SocketException e) { errors++; if (errors == 1) Write("Network send error: " + e.Message); }
                // Drain a bounded number of acknowledgements on the application thread.
                for (int i = 0; i < 16 && udp.Client.Poll(0, SelectMode.SelectRead); i++) {
                    try {
                        IPEndPoint source = new IPEndPoint(IPAddress.Any, 0);
                        byte[] reply = udp.Receive(ref source);
                        if (!source.Address.Equals(ip) || source.Port != port || reply.Length > 512) continue;
                        var ack = json.Deserialize<Dictionary<string, object>>(Encoding.UTF8.GetString(reply));
                        if (ack == null || !ack.ContainsKey("type") || !ack.ContainsKey("session") || !ack.ContainsKey("seq")) continue;
                        long seq = Convert.ToInt64(ack["seq"]);
                        if ((string)ack["type"] == "touchx_ack" && (string)ack["session"] == session && seq > acknowledged && seq <= sequence) {
                            acknowledged = seq; lastAck = clock.Elapsed.TotalSeconds;
                        }
                    } catch (SocketException) { break; }
                      catch (ArgumentException) { }
                      catch (InvalidCastException) { }
                      catch (FormatException) { }
                      catch (OverflowException) { }
                }
                if (now - lastReport >= 1) {
                    string receipt = now - lastAck < 3 ? "RECEIVER CONFIRMED (ack #" + acknowledged + ")" : "waiting for receiver acknowledgement";
                    Write(String.Format("sent={0} errors={1} xyz_mm=({2:F2}, {3:F2}, {4:F2}) buttons={5} calibrated={6} (0x{7:X}) | {8}",
                        sent, errors, position[0], position[1], position[2], buttons, calibration == HD_CALIBRATION_OK, calibration, receipt));
                    if (calibration != HD_CALIBRATION_OK && lastReport < 0)
                        Write("Calibration diagnostic: driver status=0x" + driverCalibrationBits.ToString("X") + " result=" + driverCalibrationResult);
                    lastReport = now;
                }
            }
            Write("Sender stopped.");
            return 0;
        }
        catch (Exception error) { Write("ERROR: " + error.Message); return 1; }
        finally {
            if (udp != null) udp.Close();
            if (scheduler) {
                hdScheduleSynchronous(disableCallback, IntPtr.Zero, 65535);
                hdStopScheduler();
            }
            if (scheduled) hdUnschedule(callbackHandle);
            if (device != INVALID_DEVICE) hdDisableDevice(device);
            if (timer) timeEndPeriod(1);
            if (log != null) log.Dispose();
            GC.KeepAlive(sampleCallback);
            GC.KeepAlive(deviceCallback);
        }
    }
}
