using System;
using System.Net;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

// Explicitly enabled keyboard input; Gazebo's controllers and Servo own motion.
public sealed class RobotDesktopControl : MonoBehaviour
{
    [Serializable] private sealed class Command
    {
        public int version = 1, sequence;
        public string session;
        public bool enabled;
        public bool selectFlower;
        public bool stopFlowerApproach;
        public bool startFlowerApproach, assisted, alignNormal, mouseActive;
        public string requestMode;
        public int targetId = -1;
        public double targetLastSeen;
        public float[] planeTarget = new float[3];
        public float advance, speed = .03f;
        public int flowerId = -1;
        public float baseLinear, baseAngular;
        public float[] toolLinear = new float[3], toolAngular = new float[3];
    }
    public bool ControlEnabled { get; private set; }
    public bool Connected => Time.realtimeSinceStartup - receivedAt < .5f;
    public bool ServoReady { get; private set; }
    public bool AutomaticActive { get; private set; }
    public bool FlowerModeEnabled { get; private set; }
    public string CurrentMode { get; private set; } = "manual";
    public string PendingMode { get; private set; } = "";
    public bool AssistedTargetReady { get; private set; }
    public Vector3 CursorTarget { get; private set; }
    public bool CursorActive { get; private set; }
    public bool AlignmentEnabled { get; private set; }
    public float ToolSpeed = .06f;
    public float RotationSpeed => Mathf.Lerp(.05f, .60f, Mathf.InverseLerp(.01f, .15f, ToolSpeed));
    public string ActionDescription { get; private set; } = "Robot controls disabled";
    private float receivedAt = -100, nextSend;
    private int port = 15044;
    private UdpClient sender;
    private readonly Command command = new Command { session = Guid.NewGuid().ToString("N") };
    private int targetId = -1;
    private double targetLastSeen;
    private Vector3 tip, normal, dragTip, dragMouse, dragRight, dragUp;
    private bool dragging;
    private float dragScale;
    public static bool PointerOverHud => new Rect(12, 12, 390, 640).Contains(new Vector2(Input.mousePosition.x, Screen.height - Input.mousePosition.y));

    public void ReceiveConnection(bool available, int controlPort, bool servoReady, bool automaticActive = false, bool flowerModeEnabled = false,
                                  string mode = "manual", string pending = "")
    {
        if (available && controlPort > 0 && controlPort <= 65535)
        {
            port = controlPort;
            receivedAt = Time.realtimeSinceStartup;
            ServoReady = servoReady;
            AutomaticActive = automaticActive;
            FlowerModeEnabled = flowerModeEnabled;
            mode = string.IsNullOrEmpty(mode) ? "manual" : mode;
            if (mode != CurrentMode || !string.IsNullOrEmpty(pending)) Stop();
            CurrentMode = mode;
            PendingMode = pending ?? "";
        }
    }
    public void Toggle()
    {
        if (ControlEnabled) Stop();
        else if (Connected && Application.isFocused && !AutomaticActive && PendingMode == "" && CurrentMode != "autonomous") ControlEnabled = true;
    }
    public static string NextMode(string mode) => mode == "manual" ? "assisted" : mode == "assisted" ? "autonomous" : "manual";
    public void StopControls() { Stop(); }
    public void ToggleAlignment()
    {
        // Update/OnApplicationFocus clear ControlEnabled before input on focus loss.
        if (!ControlEnabled || !Connected || CurrentMode != "assisted" ||
            PendingMode != "" || !AssistedTargetReady || !ServoReady) return;
        AlignmentEnabled = !AlignmentEnabled;
    }
    public void CycleMode()
    {
        if (!Connected || PendingMode != "") return;
        Stop(); Clear();
        command.enabled = false;
        command.requestMode = NextMode(CurrentMode);
        Send(); command.requestMode = "";
        ActionDescription = "Switching control mode; wait for confirmation";
    }
    public void StartAutonomous()
    {
        if (!Connected || CurrentMode != "autonomous" || PendingMode != "" || AutomaticActive || FlowerModeEnabled) return;
        Stop(); Clear(); command.enabled = false; command.startFlowerApproach = true;
        Send(); command.startFlowerApproach = false;
        ActionDescription = "Starting autonomous approach";
    }
    public void SetAssistedTarget(int id, double seen, Vector3 position, Vector3 facing, bool valid)
    {
        if (id != targetId || seen != targetLastSeen || !valid)
        { dragging = false; AlignmentEnabled = false; }
        targetId = id; targetLastSeen = seen; tip = position; normal = facing.normalized;
        AssistedTargetReady = valid && normal.sqrMagnitude > .9f;
    }
    public static Vector3 CursorPlanePoint(Vector3 anchor, Vector3 currentTip, Vector3 facing,
                                          Vector3 right, Vector3 up, Vector2 delta, float scale)
    {
        Vector3 offset = Vector3.ClampMagnitude((right*delta.x + up*delta.y)*scale, .15f);
        Vector3 point = anchor + offset;
        return point - facing*Vector3.Dot(point-currentTip, facing);
    }
    public void StopApproach()
    {
        if (!Connected) return;
        AlignmentEnabled = false;
        Clear();
        command.enabled = false;
        command.stopFlowerApproach = true;
        Send();
        command.stopFlowerApproach = false;
        ControlEnabled = false;
        ActionDescription = "Stopping automatic approach";
    }
    public void SelectFlower(int id)
    {
        if (!Connected || !Application.isFocused) return;
        Stop();
        Clear();
        command.enabled = false;
        command.selectFlower = true;
        command.flowerId = id;
        Send();
        command.selectFlower = false;
        ActionDescription = id < 0 ? "Automatic flower selection requested" : "Flower " + id + " requested";
    }
    private static float Axis(KeyCode plus, KeyCode minus)
    {
        return (Input.GetKey(plus) ? 1f : 0f) - (Input.GetKey(minus) ? 1f : 0f);
    }
    private void Update()
    {
        if (Input.GetKeyDown(KeyCode.M)) CycleMode();
        if (Input.GetKeyDown(KeyCode.Space) && (FlowerModeEnabled || AutomaticActive)) StopApproach();
        if (AutomaticActive) { Stop(); return; }
        if (Input.GetKeyDown(KeyCode.C)) Toggle();
        if (Input.GetKeyDown(KeyCode.Space) || !Connected || !Application.isFocused) Stop();
        if (Input.GetKeyDown(KeyCode.B)) ToggleAlignment();
        if (!ControlEnabled || Time.realtimeSinceStartup < nextSend) return;
        nextSend = Time.realtimeSinceStartup + .05f;
        Clear();
        command.enabled = true;
        if (PendingMode != "" || CurrentMode == "autonomous") { Stop(); return; }
        if (CurrentMode == "assisted") { AssistedInput(); Send(); return; }
        bool armKey = Input.GetKey(KeyCode.I) || Input.GetKey(KeyCode.K) ||
            Input.GetKey(KeyCode.J) || Input.GetKey(KeyCode.L) || Input.GetKey(KeyCode.U) || Input.GetKey(KeyCode.O);
        ActionDescription = "Ready: arrows drive, I/K J/L U/O move tool";
        if (!armKey)
        {
            command.baseLinear = .08f * Axis(KeyCode.UpArrow, KeyCode.DownArrow);
            command.baseAngular = .30f * Axis(KeyCode.LeftArrow, KeyCode.RightArrow);
        }
        else if (ServoReady)
        {
            bool shift = Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift);
            float[] target = shift ? command.toolAngular : command.toolLinear;
            float speed = shift ? RotationSpeed : ToolSpeed;
            ActionDescription = shift ? "Tool rotation" : "Tool translation";
            target[0] = speed * Axis(KeyCode.I, KeyCode.K);
            target[1] = speed * Axis(KeyCode.J, KeyCode.L);
            target[2] = speed * Axis(KeyCode.U, KeyCode.O);
        }
        else ActionDescription = "Arm Servo is not ready";
        Send();
    }
    private void AssistedInput()
    {
        command.assisted = true;
        command.targetId = targetId; command.targetLastSeen = targetLastSeen;
        command.speed = Mathf.Min(ToolSpeed, .06f);
        bool mouse = Input.GetMouseButton(0) && !PointerOverHud;
        bool keys = Input.GetKey(KeyCode.Z) || Input.GetKey(KeyCode.X);
        CursorActive = AssistedTargetReady && ServoReady && mouse;
        command.enabled = AssistedTargetReady && ServoReady && (mouse || keys || AlignmentEnabled);
        command.alignNormal = AlignmentEnabled;
        command.mouseActive = mouse;
        if (!mouse) dragging = false;
        if (mouse && !dragging && Camera.main != null)
        {
            dragging = true; dragMouse = Input.mousePosition; dragTip = tip;
            dragRight = Vector3.ProjectOnPlane(Camera.main.transform.right, normal).normalized;
            if (dragRight.sqrMagnitude < .1f) dragRight = Vector3.Cross(Camera.main.transform.up, normal).normalized;
            dragUp = Vector3.Cross(normal, dragRight).normalized;
            if (Vector3.Dot(dragUp, Camera.main.transform.up) < 0) dragUp = -dragUp;
            float depth = Mathf.Max(.1f, Vector3.Dot(tip-Camera.main.transform.position, Camera.main.transform.forward));
            dragScale = 2*depth*Mathf.Tan(Camera.main.fieldOfView*Mathf.Deg2Rad/2)/Mathf.Max(1,Camera.main.pixelHeight);
        }
        CursorTarget = mouse && dragging ? CursorPlanePoint(dragTip,tip,normal,dragRight,dragUp,
            (Vector2)(Input.mousePosition-dragMouse),dragScale) : tip;
        command.planeTarget[0] = CursorTarget.z; command.planeTarget[1] = -CursorTarget.x; command.planeTarget[2] = CursorTarget.y;
        command.advance = Axis(KeyCode.Z,KeyCode.X);
        ActionDescription = !AssistedTargetReady ? "Select a reliable flower" :
            !ServoReady ? "Waiting for arm Servo" : "Drag sideways; Z inward / X outward; B alignment " + (AlignmentEnabled ? "ON" : "OFF");
    }
    private void Clear()
    {
        command.baseLinear = command.baseAngular = 0;
        Array.Clear(command.toolLinear, 0, 3);
        Array.Clear(command.toolAngular, 0, 3);
        command.assisted = false; command.advance = 0;
        command.alignNormal = command.mouseActive = false;
        CursorActive = false;
    }
    private void Send()
    {
        try
        {
            if (sender == null) sender = new UdpClient();
            command.sequence++;
            byte[] data = Encoding.UTF8.GetBytes(JsonUtility.ToJson(command));
            sender.Send(data, data.Length, new IPEndPoint(IPAddress.Loopback, port));
        }
        catch (SocketException) { ControlEnabled = false; }
    }
    private void Stop()
    {
        dragging = false; CursorActive = false; AlignmentEnabled = false;
        if (!ControlEnabled) return;
        ControlEnabled = false;
        ActionDescription = "Robot controls disabled";
        Clear();
        command.enabled = false;
        Send();
    }
    private void OnApplicationFocus(bool focused) { if (!focused) Stop(); }
    private void OnApplicationPause(bool paused) { if (paused) Stop(); }
    private void OnDisable() { Stop(); }
    private void OnDestroy() { Stop(); sender?.Close(); }
}
