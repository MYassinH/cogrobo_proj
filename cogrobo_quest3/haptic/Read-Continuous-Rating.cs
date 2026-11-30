// Read device capability only. Output is disabled; no force-writing or
// scheduler/output-enabling APIs are declared by this diagnostic.
using System;
using System.Globalization;
using System.Runtime.InteropServices;
class ReadContinuousRating
{
    [StructLayout(LayoutKind.Sequential)]struct Error {public uint Code;public int Internal;public uint Device;}
    [DllImport("kernel32.dll",CharSet=CharSet.Unicode)]static extern bool SetDllDirectory(string path);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern uint hdInitDevice(IntPtr name);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdDisable(uint capability);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdDisableDevice(uint device);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdGetDoublev(uint parameter,[Out]double[] value);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern Error hdGetError();
    static void Check(string operation){var e=hdGetError();if(e.Code!=0)throw new Exception(operation+": SDK error "+e.Code);}
    static int Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        string runtime=System.IO.Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles),@"3D Systems\Touch Device Drivers\OpenHaptics_Demos\HapticDemo\HapticDemo_Data\Plugins\x86_64");
        if(!SetDllDirectory(runtime))throw new Exception("SDK runtime unavailable");
        uint device=hdInitDevice(IntPtr.Zero);Check("Initialize for capability reading");
        if(device==0xffffffff)throw new Exception("Device unavailable");
        try
        {
            hdDisable(0x4000);Check("Disable force output");
            var continuous=new double[1];var peak=new double[1];
            hdGetDoublev(0x2604,continuous);Check("Read nominal continuous force");
            hdGetDoublev(0x2603,peak);Check("Read nominal peak force");
            Console.WriteLine("{\"force_output_enabled\":false,\"continuous_force_N\":"+continuous[0].ToString("R")+",\"peak_force_N\":"+peak[0].ToString("R")+"}");
        }
        finally{hdDisable(0x4000);hdDisableDevice(device);}
        return 0;
    }
}
