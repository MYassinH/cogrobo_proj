// Separate optional controller. The existing telemetry sender is unchanged.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Web.Script.Serialization;

sealed class Feedback
{
    public bool Ready, Enabled, Collision, Guide, HardCylinder, Hemisphere, Preparing, Centering, WallSliding;
    public long Sequence, SampleSequence, Received;
    public double[] Center, Normal, Proxy, CenteringTarget;
    public double Tolerance, ResistanceScale, ResistanceDistance, Margin, HemisphereRadius;
    public string Reason;
}

// Runs only on the native servo thread. A lost activation lease cancels the latch;
// recovery requires a released button followed by a new physical press.
sealed class ToggleClutch
{
    public bool Active, Armed;
    bool previousDown;
    public void Update(bool down,bool ready)
    {
        if(!ready) {Active=false;Armed=false;previousDown=down;return;}
        if(!down)Armed=true;
        if(down&&!previousDown&&Armed)Active=!Active;
        previousDown=down;
    }
    public static void Test()
    {
        var t=new ToggleClutch();
        t.Update(true,true);if(t.Active)throw new Exception("Startup press must not arm");
        t.Update(false,true);t.Update(true,true);if(!t.Active)throw new Exception("First press must activate");
        t.Update(true,true);t.Update(false,true);if(!t.Active)throw new Exception("Hold and release must preserve activation");
        t.Update(true,true);if(t.Active)throw new Exception("Second press must deactivate");
        t.Update(false,true);t.Update(true,true);t.Update(false,false);
        if(t.Active)throw new Exception("Fault must cancel activation");
        t.Update(true,true);if(t.Active)throw new Exception("Recovery must require release before press");
        t.Update(false,true);t.Update(true,true);if(!t.Active)throw new Exception("Fresh press must recover");
    }
}

static class ActivationReadiness
{
    // Button intent tolerates a brief scheduling delay in every stage. Physical
    // force has its own, shorter cutoff and always stops after 100 ms.
    public const double MaximumAgeSeconds=.30;
    public static bool Ready(Feedback f,double now,bool valid,bool calibrated)
    {
        // Ready describes valid activation intent. Enabled grants physical
        // force for this descriptor only; normal gateway/collision approval
        // pauses may withdraw it while the activation remains valid.
        if(f==null||!valid||!calibrated||!f.Ready)return false;
        double age=now-f.Received/(double)Stopwatch.Frequency;
        return age>=0&&age<=MaximumAgeSeconds;
    }
    static void Check(bool condition,string text) {if(!condition)throw new Exception(text);}
    public static void Test()
    {
        var f=new Feedback {Ready=true,Received=Stopwatch.GetTimestamp()};
        double now=f.Received/(double)Stopwatch.Frequency;
        Check(Ready(f,now+.09,true,true),"Fresh ordinary activation");
        Check(Ready(f,now+.101,true,true),"Brief feedback delay preserves button intent");
        f.Preparing=true;
        Check(Ready(f,now+.20,true,true),"Force-free preparation uses planner heartbeat");
        Check(!Ready(f,now+.301,true,true),"Preparation heartbeat must expire");
        Check(!Ready(f,now+.05,true,false),"Calibration loss cancels preparation");
        Check(!Ready(f,now+.05,false,true),"Invalid device input cancels preparation");
        f.Preparing=false;
        Check(Ready(f,now+.05,true,true),"Fresh free-control force pause preserves valid activation");
        bool pausedRelease=false;
        Check(!HapticForce.Gate(f,now+.05,true,true,ref pausedRelease),
            "A force pause must always release physical output");
        f.Preparing=true;
        f.Ready=false;Check(!Ready(f,now+.05,true,true),"Host not ready cancels immediately");f.Ready=true;
        bool release=false;
        Check(!HapticForce.Gate(f,now+.101,true,true,ref release),
            "Physical force timeout remains 100 ms during preparation");
        var toggle=new ToggleClutch();
        toggle.Update(false,true);toggle.Update(true,true);toggle.Update(false,Ready(f,now+.20,true,true));
        Check(toggle.Active,"Preparation jitter must not undo a single press");
        toggle.Update(false,Ready(f,now+.301,true,true));Check(!toggle.Active,"Expired preparation cancels toggle");
        toggle.Update(true,true);Check(!toggle.Active,"Expired preparation requires release before a new press");
        f.Preparing=false;f.Enabled=true;
        Check(Ready(f,now+.20,true,true),"Free control preserves intent through bounded jitter");
        Check(!Ready(f,now+.301,true,true),"Free-control intent expires after 300 ms");
        Check(!Ready(null,now,true,true),"Closed connection cancels immediately");

        // Reproduce the physical 100.67 ms gap without allowing stale force.
        f.Center=new double[3];release=false;
        toggle=new ToggleClutch();toggle.Update(false,true);toggle.Update(true,true);
        toggle.Update(false,Ready(f,now+.101,true,true));
        Check(toggle.Active,"Brief free-control jitter must preserve the toggle");
        Check(!HapticForce.Gate(f,now+.101,true,toggle.Active,ref release)&&!release,
            "100 ms cutoff releases force without latching a short delay as a fault");
        f.Received+=(long)(.12*Stopwatch.Frequency);
        Check(HapticForce.Gate(f,now+.121,true,toggle.Active,ref release),
            "Fresh permission resumes the existing activation after a brief pause");
        toggle.Update(false,Ready(f,now+.421,true,true));
        Check(!toggle.Active,"A longer interruption must cancel activation");
        Check(!HapticForce.Gate(f,now+.421,true,true,ref release)&&release,
            "Long feedback loss requires a fresh press");
        f.Received+=(long)(.31*Stopwatch.Frequency);
        toggle.Update(true,true);
        Check(!toggle.Active&&!HapticForce.Gate(f,now+.431,true,true,ref release),
            "Fresh feedback cannot rearm after a genuine interruption");
        toggle.Update(false,true);
        HapticForce.Gate(f,now+.431,true,toggle.Active,ref release);
        toggle.Update(true,true);
        Check(toggle.Active&&HapticForce.Gate(f,now+.431,true,toggle.Active,ref release),
            "Release and a fresh physical press recover after a genuine interruption");
    }
}

static class HapticForce
{
    // Touch X continuous exertable force is rated above 1.75 N. Keep the
    // stronger fixture below it; saved-point centring retains the old cap.
    public const double RatedMaximum=1.75, SoftMaximum=.8;
    static double maximum=RatedMaximum;
    public static double Maximum {get{return maximum;}}
    public static void ConfigureContinuousLimit(double reported)
    {
        maximum=Double.IsNaN(reported)||Double.IsInfinity(reported)||reported<=0?
            SoftMaximum:Math.Min(RatedMaximum,reported);
    }
    public const double WallStiffness=1200.0,WallDamping=2.0,WallGuard=.002,WallSlewRate=50.0;
    public const double MaximumFeedbackAgeSeconds=.10;
    static double Dot(double[] a,double[] b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
    public static double[] Clamp(double[] force,double maximum)
    {
        double norm=Math.Sqrt(Dot(force,force));
        if(Double.IsNaN(norm)||Double.IsInfinity(norm)) return new double[3];
        double scale=norm>maximum?maximum/norm:1;
        return new[]{force[0]*scale,force[1]*scale,force[2]*scale};
    }
    public static bool Gate(Feedback f,double now,bool calibrated,bool held,ref bool mustRelease)
    {
        if(!ActivationReadiness.Ready(f,now,true,calibrated)) {mustRelease=true;return false;}
        // Never render a stale descriptor. A short feedback pause leaves the
        // button latch intact; fresh permission restarts output from zero using
        // the existing servo slew limit and SDK ramping. Faults remain latched.
        if(now-f.Received/(double)Stopwatch.Frequency>MaximumFeedbackAgeSeconds)return false;
        if(!held) {mustRelease=false;return false;}
        return !mustRelease&&f.Enabled&&(f.Centering?f.CenteringTarget!=null:f.Center!=null);
    }
    public static void BoundInPlace(double[] force,double maximum)
    {
        double norm=Math.Sqrt(force[0]*force[0]+force[1]*force[1]+force[2]*force[2]);
        if(Double.IsNaN(norm)||Double.IsInfinity(norm)) {Array.Clear(force,0,3);return;}
        if(norm>maximum)for(int i=0;i<3;i++)force[i]*=maximum/norm;
    }
    public static void AdvanceInto(Feedback f,double[] live,double[] desired,double elapsed)
    {
        bool wall=f.Hemisphere&&!f.Centering;
        double step=wall?WallSlewRate*Math.Max(0,Math.Min(.005,elapsed)):.002;
        for(int i=0;i<3;i++)live[i]+=Math.Max(-step,Math.Min(step,desired[i]-live[i]));
        BoundInPlace(live,wall?Maximum:Math.Min(SoftMaximum,Maximum));
    }
    public static double[] Calculate(Feedback f,double[] position,double[] velocity)
    {
        var force=new double[3];CalculateInto(f,position,velocity,force);return force;
    }
    // No allocation or network/ROS calls in the physical servo loop.
    public static void CalculateInto(Feedback f,double[] p,double[] v,double[] force)
    {
        const double stiffness=100.0,damping=.7;
        if(f.Centering)
        {
            for(int i=0;i<3;i++)force[i]=stiffness*(f.CenteringTarget[i]-p[i])-damping*v[i];
            BoundInPlace(force,Math.Min(SoftMaximum,Maximum));
            return;
        }
        double nx=f.Normal[0],ny=f.Normal[1],nz=f.Normal[2];
        double dx=p[0]-f.Center[0],dy=p[1]-f.Center[1],dz=p[2]-f.Center[2];
        double ax=f.Proxy[0]-f.Center[0],ay=f.Proxy[1]-f.Center[1],az=f.Proxy[2]-f.Center[2];
        double axial=dx*nx+dy*ny+dz*nz,actualAxial=ax*nx+ay*ny+az*nz;
        double rx=dx-axial*nx,ry=dy-axial*ny,rz=dz-axial*nz;
        double arx=ax-actualAxial*nx,ary=ay-actualAxial*ny,arz=az-actualAxial*nz;
        double radius=Math.Sqrt(rx*rx+ry*ry+rz*rz),actualRadius=Math.Sqrt(arx*arx+ary*ary+arz*arz);
        double outside=Math.Max(0,radius-f.Tolerance),gain=1/(1+Math.Pow(outside/f.ResistanceScale,2));
        // Resist only further outward demand, preserving the original soft
        // resistance and avoiding an initial pull toward the line on clutch.
        double penetration=Math.Max(0,radius-(f.HardCylinder?f.Tolerance:Math.Max(f.Tolerance,actualRadius)));
        Array.Clear(force,0,3);
        if(!f.Hemisphere&&radius>1e-8&&penetration>0)
        {
            double outward=Math.Max(0,(v[0]*rx+v[1]*ry+v[2]*rz)/radius);
            double magnitude=(stiffness*penetration+damping*outward)*(f.HardCylinder?1:1-gain)/radius;
            force[0]-=magnitude*rx;force[1]-=magnitude*ry;force[2]-=magnitude*rz;
        }
        if(f.Hemisphere)
        {
            double length=Math.Sqrt(dx*dx+dy*dy+dz*dz);
            // Build resistance before the geometric wall. A finite-force
            // device is a firm virtual fixture, never a mechanical lock.
            double guard=Math.Min(WallGuard,.05*f.HemisphereRadius);
            double beyond=Math.Max(0,length-(f.HemisphereRadius-guard));
            if(length>1e-8&&beyond>0)
            {
                double outward=Math.Max(0,(v[0]*dx+v[1]*dy+v[2]*dz)/length);
                double magnitude=(WallStiffness*beyond+WallDamping*outward)/length;
                force[0]-=magnitude*dx;force[1]-=magnitude*dy;force[2]-=magnitude*dz;
            }
        }
        // Only the initial acquisition stage attracts toward the normal.
        // After measured arrival, keep the existing boundary reactions but
        // remove centering so the hand can move freely within the constraints.
        if(f.Guide&&radius>1e-8&&!f.Collision)
        {
            double guide=Math.Min(.35,25*radius)/radius;
            force[0]-=guide*rx;force[1]-=guide*ry;force[2]-=guide*rz;
        }
        double t=Math.Max(0,Math.Min(1,(axial-f.Margin)/f.ResistanceDistance)),approach=t*t*(3-2*t);
        double guardPlane=f.Hemisphere?Math.Min(WallGuard,.05*f.HemisphereRadius):0;
        double inward=Math.Max(0,actualAxial-axial),contact=Math.Max(0,f.Margin+guardPlane-axial);
        double inwardSpeed=Math.Max(0,-(v[0]*nx+v[1]*ny+v[2]*nz));
        double normalForce=(stiffness*inward+damping*inwardSpeed)*(1-approach)+
            (f.Hemisphere?WallStiffness:stiffness)*contact;
        if(f.Hemisphere&&contact>0)normalForce+=WallDamping*inwardSpeed;
        if(inward<=0&&contact<=0)normalForce=0;
        force[0]+=normalForce*nx;force[1]+=normalForce*ny;force[2]+=normalForce*nz;
        if(f.Collision)for(int i=0;i<3;i++)force[i]+=stiffness*(f.Proxy[i]-p[i])-.15*v[i];
        if(f.WallSliding&&!f.Collision)
        {
            // Tangential guidance along the cylinder toward the blossom.
            // Fade before the existing flower plane; never pull through it.
            double slideT=Math.Max(0,Math.Min(1,(actualAxial-f.Margin)/f.ResistanceDistance));
            double slide=.12*slideT*slideT*(3-2*slideT);
            force[0]-=slide*nx;force[1]-=slide*ny;force[2]-=slide*nz;
        }
        BoundInPlace(force,f.Hemisphere?Maximum:Math.Min(SoftMaximum,Maximum));
    }
    static void Check(bool condition,string text) {if(!condition)throw new Exception(text);}
    public static void Test()
    {
        ToggleClutch.Test();ActivationReadiness.Test();
        var hemi=new Feedback {Hemisphere=true,HemisphereRadius=.04,Center=new double[3],
            Normal=new[]{0.0,0.0,1.0},Proxy=new[]{.03,0.0,.03},Tolerance=.025,
            ResistanceScale=.01,ResistanceDistance=.05,Margin=.002};
        var hemiForce=Calculate(hemi,new[]{.03,0.0,.03},new double[3]);
        Check(hemiForce[0]<0&&hemiForce[2]<0,"Curved hemisphere wall must resist the full outward radial demand");
        hemi.Proxy=new[]{.03,0.0,.01};hemiForce=Calculate(hemi,hemi.Proxy,new double[3]);
        Check(Math.Sqrt(Dot(hemiForce,hemiForce))<1e-10,"Inside hemisphere the former cylinder wall must be absent");
        hemi.Proxy=new[]{0.0,0.0,.045};hemiForce=Calculate(hemi,hemi.Proxy,new double[3]);
        Check(hemiForce[2]<0,"Hemisphere apex must limit outward axial travel");
        hemi.Proxy=new[]{0.0,0.0,.01};hemiForce=Calculate(hemi,new double[3],new double[3]);
        Check(hemiForce[2]>0,"Hemisphere must retain the flower-plane contact barrier");
        hemiForce=Calculate(hemi,new[]{1.0,0.0,1.0},new[]{1.0,0.0,1.0});
        Check(Math.Sqrt(Dot(hemiForce,hemiForce))<=Maximum+1e-12,"Hemisphere forces must retain the total force cap");
        hemi.Proxy=new[]{0.0,0.0,.02};
        hemiForce=Calculate(hemi,new[]{0.0,0.0,.04},new double[3]);
        Check(Math.Abs(hemiForce[2]+Maximum)<1e-8,"At the curved wall the inward fixture must already provide its full bounded force");
        hemiForce=Calculate(hemi,new[]{0.0,0.0,.041},new double[3]);
        Check(Math.Abs(hemiForce[2]+Maximum)<1e-8,"Stronger wall must saturate at the continuous force cap");
        hemiForce=Calculate(hemi,new[]{0.0,0.0,.037},new double[3]);
        Check(Math.Sqrt(Dot(hemiForce,hemiForce))<1e-10,"Guard shell must leave the interior force-free");
        var wallRest=Calculate(hemi,new[]{0.0,0.0,.0385},new double[3]);
        Check(Math.Abs(wallRest[2]+.6)<1e-8,"The early guard must use the stiffer 1200 N/m wall spring");
        var wallMoving=Calculate(hemi,new[]{0.0,0.0,.0385},new[]{0.0,0.0,.1});
        Check(wallMoving[2]<wallRest[2],"Outward wall velocity must add damping");
        hemiForce=Calculate(hemi,new[]{0.0,0.0,.003},new double[3]);
        Check(hemiForce[2]>0,"Flower-plane guard must resist before the physical boundary");
        var rampOne=new double[3];var rampFour=new double[3];var wallDemand=new[]{-Maximum,0.0,0.0};
        for(int i=0;i<10;i++)AdvanceInto(hemi,rampOne,wallDemand,.001);
        for(int i=0;i<40;i++)AdvanceInto(hemi,rampFour,wallDemand,.00025);
        Check(Math.Abs(rampOne[0]+.5)<1e-9&&Math.Abs(rampOne[0]-rampFour[0])<1e-9,
            "Wall force rise must be 50 N/s at both 1 kHz and 4 kHz");
        for(int i=0;i<30;i++)AdvanceInto(hemi,rampOne,wallDemand,.001);
        Check(Math.Abs(rampOne[0]+Maximum)<1e-9,"Firm wall must reach its cap within 40 ms");
        var centered=new Feedback {Ready=true,Enabled=true,Centering=true,
            CenteringTarget=new[]{-.02768,.01928,.02614},Received=Stopwatch.GetTimestamp()};
        var centeredZero=new double[3];
        var centeredForce=Calculate(centered,new[]{.03,.01928,.02614},centeredZero);
        Check(centeredForce[0]<0&&Math.Abs(centeredForce[1])+Math.Abs(centeredForce[2])<1e-10,
            "Centering force must point toward the saved device position");
        Check(Math.Sqrt(Dot(centeredForce,centeredForce))<=SoftMaximum+1e-12,"Centering must retain its 0.8 N force cap");
        centeredForce=Calculate(centered,centered.CenteringTarget,centeredZero);
        Check(Math.Sqrt(Dot(centeredForce,centeredForce))<1e-10,"Saved position must be a force equilibrium");
        bool centeredRelease=false;double centeredNow=centered.Received/(double)Stopwatch.Frequency;
        Check(Gate(centered,centeredNow,true,true,ref centeredRelease),"Valid centering permission");
        Check(!Gate(centered,centeredNow+.101,true,true,ref centeredRelease),"Centering force must expire after 100 ms");
        var sliding=new Feedback {Ready=true,Enabled=true,HardCylinder=true,WallSliding=true,
            Center=new double[3],Normal=new[]{0.0,0.0,1.0},Proxy=new[]{.024,0.0,.10},
            Tolerance=.0235,ResistanceScale=.01,ResistanceDistance=.05,Margin=.002};
        var slideForce=Calculate(sliding,new[]{.03,0.0,.10},new double[3]);
        Check(slideForce[0]<0&&slideForce[2]<0,"Wall slide must resist the wall and guide inward");
        Check(Math.Sqrt(Dot(slideForce,slideForce))<=Maximum+1e-12,"Wall slide force cap");
        sliding.Proxy[2]=.002;slideForce=Calculate(sliding,new[]{.03,0.0,.002},new double[3]);
        Check(Math.Abs(slideForce[2])<1e-12,"Sliding guidance must vanish at the flower guard");
        sliding.Proxy[2]=.1;sliding.Collision=true;
        slideForce=Calculate(sliding,new[]{.03,0.0,.1},new double[3]);
        Check(Math.Abs(slideForce[2])<1e-12,"Collision state must suppress inward sliding force");
        var f=new Feedback {Ready=true,Enabled=true,Received=Stopwatch.GetTimestamp(),Center=new double[3],Normal=new[]{0.0,0.0,1.0},Proxy=new[]{0.0,0.0,.15},Tolerance=.025,ResistanceScale=.01,ResistanceDistance=.05,Margin=.002};
        var zero=new double[3];
        var force=Calculate(f,new[]{0.0,0.0,.15},zero);
        Check(Math.Abs(force[0])+Math.Abs(force[1])+Math.Abs(force[2])<1e-10,"Neutral contact must have zero force");
        force=Calculate(f,new[]{.05,0.0,.15},zero);Check(force[0]<0&&force[2]==0,"Outward line resistance direction");
        force=Calculate(f,new[]{0.0,0.0,-.01},zero);Check(force[2]>0,"Contact plane must push outward");
        force=Calculate(f,new[]{0.0,0.0,.20},new[]{0.0,0.0,.1});Check(force[2]==0,"Retreat must remain free");
        force=Calculate(f,new[]{1.0,1.0,-1.0},new[]{1.0,1.0,-1.0});Check(Math.Sqrt(force[0]*force[0]+force[1]*force[1]+force[2]*force[2])<=Maximum+1e-12,"Magnitude cap");
        f.Guide=true;f.Proxy=new[]{.06,0.0,.15};force=Calculate(f,(double[])f.Proxy.Clone(),zero);Check(force[0]<0&&Math.Abs(force[0])<=.35000001,"Normal-line guidance must be bounded and point toward the line");
        f.Proxy=new[]{.01,0.0,.015};force=Calculate(f,(double[])f.Proxy.Clone(),zero);Check(force[0]<0,"Near flower the hand should be guided even inside the free line tolerance");
        f.Guide=false;f.Proxy=new[]{.01,0.0,.015};force=Calculate(f,(double[])f.Proxy.Clone(),zero);Check(Math.Abs(force[0])<1e-12,"After handover, movement inside the tolerance must have no centering force");
        force=Calculate(f,new[]{.06,0.0,.015},zero);Check(force[0]<0,"After handover, outward boundary resistance must remain");
        f.HardCylinder=true;f.Proxy=new[]{0.0,0.0,.15};
        force=Calculate(f,new[]{.026,0.0,.15},zero);
        Check(Math.Abs(force[0]+.1)<1e-8,"Cylinder wall must resist directly at its radius");
        force=Calculate(f,new[]{.020,0.0,.15},zero);
        Check(Math.Abs(force[0])<1e-12,"No centering force inside cylinder");
        force=Calculate(f,new[]{0.0,.026,.15},zero);
        Check(Math.Abs(force[1]+.1)<1e-8,"Cylinder wall must be circular in both lateral directions");
        f.HardCylinder=false;
        force=Calculate(f,new[]{0.0,0.0,-.01},zero);Check(force[2]>0,"After handover, the contact boundary must remain");
        bool release=true;double now=Stopwatch.GetTimestamp()/(double)Stopwatch.Frequency;
        Check(!Gate(f,now,true,true,ref release),"Held button must not arm at startup");
        Check(!Gate(f,now,true,false,ref release)&&!release,"Release must arm the clutch");
        Check(Gate(f,now,true,true,ref release),"Fresh enabled descriptor should engage");
        Check(!Gate(f,now+.101,true,true,ref release),"Feedback timeout must release forces");
        Check(!Gate(f,now+.301,true,true,ref release)&&release,"Activation timeout must require a fresh press");
        release=false;Check(!Gate(f,now,false,true,ref release)&&release,"Calibration loss must release forces");
        release=false;f.Ready=false;Check(!Gate(f,now,true,true,ref release)&&release,"Mode/readiness loss must release forces");
        ConfigureContinuousLimit(1.0);var ratingForce=Calculate(hemi,new[]{0.0,0.0,.05},zero);
        Check(Math.Sqrt(Dot(ratingForce,ratingForce))<=1.0000001,"A lower SDK continuous rating must lower the output cap");
        ConfigureContinuousLimit(0);Check(Maximum==SoftMaximum,"Missing SDK rating must use the conservative fallback");
        ConfigureContinuousLimit(9.0);Check(Maximum==RatedMaximum,"SDK values cannot exceed the supported Touch X continuous ceiling");
        ConfigureContinuousLimit(RatedMaximum);
        Console.WriteLine("HAPTIC_FORCE_TESTS_PASSED: continuous-rating clamp, firm wall, neutral/contact resistance, free retreat, centring cap, release latch, 100 ms cutoff, bounded jitter recovery and calibration/mode loss.");
    }
}

static class TouchXAssisted
{
    const uint Position=0x2050,Velocity=0x2051,Transform=0x2052,Buttons=0x2000,Force=0x2700,ContinuousForceRating=0x2604;
    const uint Output=0x4000,Ramping=0x4002,CalibrationOk=0x5000,CalibrationUpdate=0x5001,CalibrationAuto=2,CalibrationStyle=0x2555;
    const uint Invalid=0xffffffff;
    [StructLayout(LayoutKind.Sequential)] struct Error {public uint Code;public int Internal;public uint Device;}
    [UnmanagedFunctionPointer(CallingConvention.StdCall)] delegate uint Callback(IntPtr data);
    [DllImport("kernel32.dll",CharSet=CharSet.Unicode,SetLastError=true)]static extern bool SetDllDirectory(string path);
    [DllImport("winmm.dll")]static extern uint timeBeginPeriod(uint period);
    [DllImport("winmm.dll")]static extern uint timeEndPeriod(uint period);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern uint hdInitDevice(IntPtr name);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdMakeCurrentDevice(uint handle);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdDisableDevice(uint handle);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdBeginFrame(uint handle);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdEndFrame(uint handle);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdEnable(uint capability);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdDisable(uint capability);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdGetDoublev(uint parameter,[Out]double[] values);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdGetIntegerv(uint parameter,out int value);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdSetDoublev(uint parameter,[In]double[] values);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern uint hdCheckCalibration();
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdUpdateCalibration(uint style);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern Error hdGetError();
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern IntPtr hdGetErrorString(uint error);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern UIntPtr hdScheduleAsynchronous(Callback callback,IntPtr data,ushort priority);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdScheduleSynchronous(Callback callback,IntPtr data,ushort priority);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdUnschedule(UIntPtr handle);
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdStartScheduler();
    [DllImport("hd.dll",CallingConvention=CallingConvention.StdCall)]static extern void hdStopScheduler();
    [DllImport("PhantomIoLib42.dll",CallingConvention=CallingConvention.Cdecl)]static extern int get_calibration_status(int handle,out int status);
    static readonly Callback readCallback=Read,copyCallback=Copy,disableCallback=Disable;
    static readonly JavaScriptSerializer json=new JavaScriptSerializer();
    static readonly double[] devicePositionM=new double[3],deviceVelocityM=new double[3],desiredForce=new double[3];
    static readonly double[] livePosition=new double[3],liveVelocity=new double[3],liveForce=new double[3];
    static readonly double[] liveTransform=new double[16];
    static readonly double[] position=new double[3],velocity=new double[3],force=new double[3],zero=new double[3];
    static uint device=Invalid,calibration;static int styles,buttons,liveButtons;
    static double lastServoAt,reportedContinuousForce;
    static uint liveCalibration;static bool output,mustRelease=true;
    static bool sampleArmed;
    static bool sampleEngaged;
    static int calibrationDriverResult,calibrationDriverBits;
    static uint previousDriverCalibration;
    static int diagnosticTicks;
    // Capture cancellation evidence in the servo callback without allocation.
    // Bit mask: 1 invalid sample, 2 expired feedback, 4 host not ready,
    // 8 calibration lost, 16 force permission revoked while output was on.
    static long liveTripCount,tripCount,liveTripFeedbackSequence,tripFeedbackSequence;
    static int liveTripMask,tripMask;
    static double liveTripFeedbackAgeMs,tripFeedbackAgeMs;
    static string liveTripReason,tripReason;
    static long liveSampleTicks,sampleTicks;
    static string pendingReport;
    static readonly ToggleClutch toggle=new ToggleClutch();
    static volatile Feedback feedback;
    static volatile bool stopping;
    static Error liveError,sampleError;static Exception callbackError;
    static long sentSequence;
    static string session;
    static StreamWriter log;
    static string stopFile;
    static void Check(Error error,string operation)
    {
        if(error.Code!=0)throw new InvalidOperationException(operation+": "+Marshal.PtrToStringAnsi(hdGetErrorString(error.Code))+" ("+error.Code+")");
    }
    static uint Read(IntPtr unused)
    {
        try
        {
            hdMakeCurrentDevice(device);
            // Match the verified telemetry reader and SDK calibration order:
            // accept pending automatic updates outside the device frame.
            if(!output&&(styles&CalibrationAuto)!=0&&hdCheckCalibration()==CalibrationUpdate)
                hdUpdateCalibration(CalibrationAuto);
            hdBeginFrame(device);
            hdGetDoublev(Position,livePosition);hdGetDoublev(Velocity,liveVelocity);hdGetIntegerv(Buttons,out liveButtons);
            hdGetDoublev(Transform,liveTransform);
            liveCalibration=hdCheckCalibration();
            bool valid=true;
            for(int i=0;i<3;i++) if(Double.IsNaN(livePosition[i])||Double.IsInfinity(livePosition[i])||Math.Abs(livePosition[i])>2000||Double.IsNaN(liveVelocity[i])||Double.IsInfinity(liveVelocity[i]))valid=false;
            Feedback current=feedback;
            double now=Stopwatch.GetTimestamp()/(double)Stopwatch.Frequency;
            double servoElapsed=lastServoAt>0?now-lastServoAt:.001;lastServoAt=now;
            bool ready=ActivationReadiness.Ready(current,now,valid,liveCalibration==CalibrationOk);
            if(toggle.Active&&!ready)
            {
                liveTripCount++;
                bool expired=current==null||now-current.Received/(double)Stopwatch.Frequency<0||
                    now-current.Received/(double)Stopwatch.Frequency>ActivationReadiness.MaximumAgeSeconds;
                liveTripMask=(!valid?1:0)|(expired?2:0)|(current==null||!current.Ready?4:0)|
                    (liveCalibration!=CalibrationOk?8:0)|(output&&current!=null&&!current.Enabled?16:0);
                liveTripFeedbackSequence=current!=null?current.Sequence:-1;
                liveTripFeedbackAgeMs=current!=null?(now-current.Received/(double)Stopwatch.Frequency)*1000:-1;
                liveTripReason=current!=null?current.Reason:"No feedback";
            }
            toggle.Update((liveButtons&1)!=0,ready);
            if(!ready)mustRelease=true;
            bool enabled=ready&&!current.Preparing&&HapticForce.Gate(current,Stopwatch.GetTimestamp()/(double)Stopwatch.Frequency,
                liveCalibration==CalibrationOk,toggle.Active,ref mustRelease);
            if(enabled)
            {
                for(int i=0;i<3;i++){devicePositionM[i]=livePosition[i]/1000;deviceVelocityM[i]=liveVelocity[i]/1000;}
                HapticForce.CalculateInto(current,devicePositionM,deviceVelocityM,desiredForce);
                // Slew the commanded vector in the servo loop, independent of
                // network/ROS timing. Safety loss always goes straight to zero.
                HapticForce.AdvanceInto(current,liveForce,desiredForce,servoElapsed);
                hdSetDoublev(Force,liveForce);
                if(!output){hdEnable(Output);output=true;}
            }
            else
            {
                Array.Clear(liveForce,0,3);
                if(output){hdSetDoublev(Force,zero);hdDisable(Output);output=false;}
            }
            hdEndFrame(device);liveError=hdGetError();
            if(liveError.Code!=0){hdDisable(Output);output=false;return 0;}
            liveSampleTicks=Stopwatch.GetTimestamp();
        }
        catch(Exception error){callbackError=error;hdDisable(Output);output=false;return 0;}
        return 1;
    }
    static uint Copy(IntPtr unused)
    {
        Array.Copy(livePosition,position,3);Array.Copy(liveVelocity,velocity,3);Array.Copy(liveForce,force,3);
        calibration=liveCalibration;buttons=liveButtons;sampleError=liveError;sampleArmed=toggle.Armed;sampleEngaged=toggle.Active;
        sampleTicks=liveSampleTicks;
        tripCount=liveTripCount;tripMask=liveTripMask;tripFeedbackSequence=liveTripFeedbackSequence;
        tripFeedbackAgeMs=liveTripFeedbackAgeMs;tripReason=liveTripReason;
        // Diagnostic driver queries must not delay an already calibrated stream.
        if((calibration!=CalibrationOk&&diagnosticTicks++%10==0)||previousDriverCalibration!=calibration)
            calibrationDriverResult=get_calibration_status((int)device,out calibrationDriverBits);
        previousDriverCalibration=calibration;return 0;
    }
    static uint Disable(IntPtr unused){hdMakeCurrentDevice(device);hdSetDoublev(Force,zero);hdDisable(Output);return 0;}
    static double[] Vec(object value,double bound)
    {
        var array=value as IList;if(array==null||array.Count!=3)throw new ArgumentException("Invalid geometry vector");
        var result=new double[3];for(int i=0;i<3;i++)
        {result[i]=Convert.ToDouble(array[i]);if(Double.IsNaN(result[i])||Double.IsInfinity(result[i])||Math.Abs(result[i])>bound)throw new ArgumentException("Invalid geometry values");}
        return result;
    }
    static double Positive(Dictionary<string,object> geometry,string name)
    {
        double result=Convert.ToDouble(geometry[name]);if(Double.IsNaN(result)||Double.IsInfinity(result)||result<=0||result>1)throw new ArgumentException("Invalid constraint size");return result;
    }
    static void Receive(NetworkStream stream,string expectedSession)
    {
        long previous=-1;
        var decoder=new JavaScriptSerializer();
        try
        {
            var buffer=new byte[4096];string pending="";
            while(!stopping)
            {
                int count=stream.Read(buffer,0,buffer.Length);if(count==0)break;
                pending+=Encoding.UTF8.GetString(buffer,0,count);if(pending.Length>16384)break;
                int index;
                while((index=pending.IndexOf('\n'))>=0)
                {
                    string line=pending.Substring(0,index);pending=pending.Substring(index+1);
                    var packet=decoder.Deserialize<Dictionary<string,object>>(line);
                    if((string)packet["type"]!="touchx_feedback"||(string)packet["session"]!=expectedSession||Convert.ToInt32(packet["version"])!=1)throw new ArgumentException("Invalid feedback session");
                    long sequence=Convert.ToInt64(packet["seq"]),sample=Convert.ToInt64(packet["sample_seq"]),sent=Interlocked.Read(ref sentSequence);
                    if(sequence<=previous||sample>sent||sample<sent-30)continue;
                    var f=new Feedback {Ready=(bool)packet["ready"],Enabled=(bool)packet["enabled"],Collision=(bool)packet["collision_stop"],Guide=(bool)packet["guide_to_normal"],Sequence=sequence,SampleSequence=sample,Reason=(string)packet["reason"]};
                    object preparation;
                    if(packet.TryGetValue("preparing",out preparation))
                    {
                        if(!(preparation is bool))throw new ArgumentException("Invalid preparation flag");
                        f.Preparing=(bool)preparation;
                    }
                    if(f.Preparing&&f.Enabled)throw new ArgumentException("Preparation cannot enable physical force");
                    object wallSliding;
                    if(packet.TryGetValue("wall_sliding",out wallSliding))
                    {
                        if(!(wallSliding is bool))throw new ArgumentException("Invalid wall sliding flag");
                        f.WallSliding=(bool)wallSliding;
                    }
                    if(f.Enabled)
                    {
                        object centering;
                        if(packet.TryGetValue("centering_target_m",out centering)&&centering!=null)
                        {
                            f.Centering=true;f.CenteringTarget=Vec(centering,.25);
                        }
                        else
                        {
                        var geometry=packet["geometry"] as Dictionary<string,object>;if(geometry==null)throw new ArgumentException("Missing geometry");
                        object cylinder;
                        if(geometry.TryGetValue("hard_cylinder",out cylinder))
                        {
                            if(!(cylinder is bool))throw new ArgumentException("Invalid cylinder flag");
                            f.HardCylinder=(bool)cylinder;
                        }
                        if(geometry.ContainsKey("hemisphere_radius"))
                        {
                            f.Hemisphere=true;f.HemisphereRadius=Positive(geometry,"hemisphere_radius");
                            if(f.HardCylinder)throw new ArgumentException("Conflicting workspace shapes");
                        }
                        f.Center=Vec(geometry["center"],5);f.Proxy=Vec(geometry["proxy"],5);f.Normal=Vec(geometry["normal"],1.001);
                        double norm=Math.Sqrt(f.Normal[0]*f.Normal[0]+f.Normal[1]*f.Normal[1]+f.Normal[2]*f.Normal[2]);if(Math.Abs(norm-1)>.001)throw new ArgumentException("Invalid surface normal");
                        f.Tolerance=Positive(geometry,"line_tolerance");f.ResistanceScale=Positive(geometry,"resistance_scale");
                        f.ResistanceDistance=Positive(geometry,"resistance_distance");f.Margin=Positive(geometry,"contact_margin");
                        if(f.Hemisphere&&f.HemisphereRadius<=f.Margin)throw new ArgumentException("Hemisphere is smaller than contact margin");
                        }
                    }
                    f.Received=Stopwatch.GetTimestamp();feedback=f;previous=sequence;
                }
            }
        }
        catch(Exception error){Write("Feedback stopped: "+error.Message);}
        finally{feedback=null;}
    }
    static void Write(string text){string line=DateTime.Now.ToString("HH:mm:ss")+" "+text;Console.WriteLine(line);if(log!=null)lock(log){log.WriteLine(line);}}
    static void ReportLoop()
    {
        while(!stopping)
        {
            try
            {
                if(!Console.IsInputRedirected&&Console.KeyAvailable&&Console.ReadKey(true).Key==ConsoleKey.Q)stopping=true;
                string message=Interlocked.Exchange(ref pendingReport,null);
                if(message!=null)Write(message);
            }
            catch(IOException) { }
            catch(InvalidOperationException) { }
            Thread.Sleep(20);
        }
    }
    static void Send(NetworkStream stream,object value)
    {byte[] bytes=Encoding.UTF8.GetBytes(json.Serialize(value)+"\n");stream.Write(bytes,0,bytes.Length);}
    static int Main(string[] args)
    {
        Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        if(args.Length==1&&args[0]=="--self-test"){HapticForce.Test();return 0;}
        string configPath=null;double duration=0;
        for(int i=0;i<args.Length;i++)
        {if(args[i]=="--config")configPath=args[++i];else if(args[i]=="--duration")duration=Double.Parse(args[++i]);else throw new ArgumentException("Use --config PATH [--duration SECONDS]");}
        bool scheduler=false,scheduled=false,timer=false;UIntPtr callback=UIntPtr.Zero;
        try
        {
            var config=json.Deserialize<Dictionary<string,object>>(File.ReadAllText(configPath));
            string host=(string)config["host"],token=(string)config["token"];int port=Convert.ToInt32(config["port"]);
            if(host!="127.0.0.1"||token.Length!=64||port<1024||port>65535)throw new ArgumentException("Invalid local pairing file");
            string directory=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),"CogroboTouchX");Directory.CreateDirectory(directory);
            stopFile=Path.Combine(directory,"stop-request");
            log=new StreamWriter(Path.Combine(directory,"assisted.log"),false){AutoFlush=true};
            string runtime=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles),@"3D Systems\Touch Device Drivers\OpenHaptics_Demos\HapticDemo\HapticDemo_Data\Plugins\x86_64");
            if(!SetDllDirectory(runtime))throw new IOException("Cannot load installed OpenHaptics runtime");
            device=hdInitDevice(IntPtr.Zero);Check(hdGetError(),"Initialize Touch X");if(device==Invalid)throw new Exception("Touch X unavailable");
            hdDisable(Output);hdEnable(Ramping);hdGetIntegerv(CalibrationStyle,out styles);Check(hdGetError(),"Configure force safety");
            var continuousRating=new double[1];hdGetDoublev(ContinuousForceRating,continuousRating);
            var ratingError=hdGetError();
            reportedContinuousForce=ratingError.Code==0&&!Double.IsNaN(continuousRating[0])&&!Double.IsInfinity(continuousRating[0])&&continuousRating[0]>0?continuousRating[0]:0;
            HapticForce.ConfigureContinuousLimit(reportedContinuousForce);
            Write(String.Format("SDK continuous force rating: {0:F3} N; applied wall cap: {1:F3} N",reportedContinuousForce,HapticForce.Maximum));
            Write("Supported calibration styles: 0x"+styles.ToString("X"));
            callback=hdScheduleAsynchronous(readCallback,IntPtr.Zero,65535);scheduled=true;hdStartScheduler();scheduler=true;Check(hdGetError(),"Start servo scheduler");
            Console.CancelKeyPress+=delegate(object sender,ConsoleCancelEventArgs e){e.Cancel=true;stopping=true;};timeBeginPeriod(1);timer=true;
            Write(String.Format("Touch X Assisted: press once to activate; press again to stop. Continuous wall cap {0:F2} N; centring cap 0.8 N. Q stops.",HapticForce.Maximum));
            // A selected/paused console must never stall device sampling. Keep
            // only the latest report, so a blocked console cannot grow a queue.
            new Thread(ReportLoop){IsBackground=true}.Start();
            var total=Stopwatch.StartNew();double nextReport=0;
            while(!stopping&&!File.Exists(stopFile)&&(duration<=0||total.Elapsed.TotalSeconds<duration))
            {
                feedback=null;
                using(var client=new TcpClient())
                {
                    try
                    {
                        if(!client.ConnectAsync(host,port).Wait(2000))throw new IOException("Bridge connection timeout");
                        client.NoDelay=true;var stream=client.GetStream();stream.WriteTimeout=250;stream.ReadTimeout=500;
                        session=Guid.NewGuid().ToString("N");Send(stream,new {type="hello",token=token,session=session});
                        var reader=new Thread(()=>Receive(stream,session)){IsBackground=true,Priority=ThreadPriority.AboveNormal};reader.Start();
                        double next=total.Elapsed.TotalSeconds;
                        try
                        {
                            while(!stopping&&!File.Exists(stopFile)&&(duration<=0||total.Elapsed.TotalSeconds<duration)&&reader.IsAlive)
                            {
                                if(total.Elapsed.TotalSeconds<next){Thread.Sleep(1);continue;}next=Math.Max(next+.01,total.Elapsed.TotalSeconds);
                                hdScheduleSynchronous(copyCallback,IntPtr.Zero,65535);if(callbackError!=null)throw callbackError;Check(sampleError,"Read device");
                                if(sampleTicks<=0)continue;
                                long seq=Interlocked.Increment(ref sentSequence);
                                Send(stream,new {type="touchx_sample",version=1,session=session,seq=seq,
                                    position_m=new[]{position[0]/1000,position[1]/1000,position[2]/1000},
                                    velocity_m_s=new[]{velocity[0]/1000,velocity[1]/1000,velocity[2]/1000},
                                    buttons=buttons,engaged=sampleEngaged,calibrated=calibration==CalibrationOk,
                                    calibration_code=calibration,calibration_styles=styles,
                                    calibration_driver_result=calibrationDriverResult,calibration_driver_bits=calibrationDriverBits,
                                    readiness_trip_count=tripCount,readiness_trip_mask=tripMask,
                                    readiness_trip_feedback_age_ms=tripFeedbackAgeMs,
                                    readiness_trip_feedback_seq=tripFeedbackSequence,readiness_trip_reason=tripReason,
                                    sample_age_ms=Math.Max(0,(Stopwatch.GetTimestamp()-sampleTicks)*1000.0/Stopwatch.Frequency),
                                    clutch_armed=sampleArmed,maximum_force_N=HapticForce.Maximum,continuous_force_rating_N=reportedContinuousForce,commanded_force_N=(double[])force.Clone()});
                                if(total.Elapsed.TotalSeconds>=nextReport)
                                {
                                    nextReport=total.Elapsed.TotalSeconds+1;var f=feedback;
                                    Interlocked.Exchange(ref pendingReport,String.Format("samples={0} calibrated={1} button={2} engaged={7} force_N=({3:F3},{4:F3},{5:F3}) calibration=0x{8:X} | {6}",seq,calibration==CalibrationOk,(buttons&1)!=0,force[0],force[1],force[2],f!=null?f.Reason:"Waiting for feedback",sampleEngaged,calibration));
                                }
                            }
                        }
                        finally{feedback=null;client.Close();reader.Join(1000);}
                    }
                    catch(IOException error){Write(error.Message);}
                    catch(SocketException error){Write(error.Message);}
                }
                if(!stopping)Thread.Sleep(500);
            }
            return 0;
        }
        catch(Exception error){Write("ERROR: "+error.Message);return 1;}
        finally
        {
            stopping=true;feedback=null;
            if(scheduler){hdScheduleSynchronous(disableCallback,IntPtr.Zero,65535);hdStopScheduler();}
            if(scheduled)hdUnschedule(callback);if(device!=Invalid)hdDisableDevice(device);if(timer)timeEndPeriod(1);
            GC.KeepAlive(readCallback);GC.KeepAlive(copyCallback);GC.KeepAlive(disableCallback);if(log!=null)lock(log){log.Dispose();}
        }
    }
}
