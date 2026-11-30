using System;
using System.IO;
using UnityEngine;
using UnityEngine.XR;

// Independent companion scene. No desktop/base/arm control component is instantiated.
public sealed class QuestRobotEye : MonoBehaviour
{
    [Serializable] class State
    {
        public int version, sequence;
        public bool fresh, headControlAvailable, headControlActive;
        public string mode, reason;
    }
    [Serializable] class HeadCommand
    {
        public string type = "head";
        public int sequence, stateSequence;
        public bool enabled, tracked;
        public float yaw, pitch;
    }
    GreenhousePreview environment;
    QuestConnection network;
    Camera eye;
    Transform rig;
    TextMesh status;
    State state;
    readonly HeadCommand command = new HeadCommand();
    Vector3 neutralPosition;
    Quaternion neutralRotation = Quaternion.identity, referenceView = Quaternion.identity, baseAtCalibration;
    bool calibrated, focus = true, paused, requireRelease = true, previousRecenter;
    float receivedAt = -100, nextSend, simulatedYaw, simulatedPitch;
    string previousMode = "";
    int generation;

    void Awake()
    {
        Application.runInBackground = true;
        Application.targetFrameRate = 72;
        GameObject world = new GameObject("Read-only greenhouse renderer");
        environment = world.AddComponent<GreenhousePreview>();
        environment.questMode = true;
        rig = new GameObject("Robot camera anchor").transform;
        GameObject camera = new GameObject("Quest tracked eyes");
        camera.tag = "MainCamera";
        camera.transform.SetParent(rig, false);
        eye = camera.AddComponent<Camera>();
        XRDevice.DisableAutoXRCameraTracking(eye, true);
        eye.nearClipPlane = .025f; eye.farClipPlane = 40;
        camera.AddComponent<AudioListener>();
        GameObject label = new GameObject("Quest connection and head-control status");
        label.transform.SetParent(camera.transform, false);
        label.transform.localPosition = new Vector3(-.25f, .17f, .65f);
        label.transform.localScale = Vector3.one * .0014f;
        status = label.AddComponent<TextMesh>();
        status.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        status.GetComponent<Renderer>().material = status.font.material;
        status.fontSize = 32; status.characterSize = 1; status.anchor = TextAnchor.UpperLeft;
        string path = Path.Combine(Application.persistentDataPath, "quest-connection.json");
        if (!File.Exists(path)) { status.text = "Pairing file required\nSee the Quest setup guide."; enabled = false; return; }
        QuestPairing pairing = JsonUtility.FromJson<QuestPairing>(File.ReadAllText(path));
        network = new QuestConnection(pairing);
        network.Start();
        Application.onBeforeRender += BeforeRender;
    }

    void Update()
    {
        if (generation != network.Generation) { generation = network.Generation; state = null; calibrated = false; requireRelease = true; }
        string json = network.TakeState();
        if (json != null)
        {
            State incoming = JsonUtility.FromJson<State>(json);
            if (incoming.version == 1 && (state == null || incoming.sequence > state.sequence || network.Status != "Connected"))
            {
                // Sequence resets are handled by the connection-state transition below.
                state = incoming; receivedAt = Time.realtimeSinceStartup;
                if (previousMode == "") Debug.Log("QUEST_STATE_CONNECTED: mode=" + incoming.mode + "; fresh=" + incoming.fresh + "; head output available=" + incoming.headControlAvailable);
                if (incoming.fresh) environment.ApplyQuestState(json);
            }
        }
        if (network.Status != "Connected") { state = null; calibrated = false; requireRelease = true; }
        InputDevice head = InputDevices.GetDeviceAtXRNode(XRNode.Head);
        bool xr = XRSettings.isDeviceActive;
        Vector3 position = Vector3.zero;
        Quaternion rotation = Quaternion.identity;
        bool tracked = false, grip = false, recenter = false;
        if (xr)
        {
            bool present = head.TryGetFeatureValue(CommonUsages.userPresence, out bool wearing) && wearing;
            tracked = head.TryGetFeatureValue(CommonUsages.isTracked, out bool t) && t && present;
            tracked &= head.TryGetFeatureValue(CommonUsages.devicePosition, out position);
            tracked &= head.TryGetFeatureValue(CommonUsages.deviceRotation, out rotation);
            InputDevice right = InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
            right.TryGetFeatureValue(CommonUsages.gripButton, out grip);
            right.TryGetFeatureValue(CommonUsages.primaryButton, out recenter);
        }
        else
        {
            // Headset-free rehearsal only; the host defaults to read-only.
            if (Input.GetMouseButton(1)) { simulatedYaw += Input.GetAxis("Mouse X")*2; simulatedPitch -= Input.GetAxis("Mouse Y")*2; }
            simulatedPitch = Mathf.Clamp(simulatedPitch, -60, 60);
            rotation = Quaternion.Euler(simulatedPitch, simulatedYaw, 0);
            tracked = true; grip = Input.GetKey(KeyCode.H); recenter = Input.GetKey(KeyCode.R);
        }
        bool fresh = state != null && state.fresh && Time.realtimeSinceStartup-receivedAt < .5f;
        bool manual = fresh && state.mode == "manual";
        if (!manual || state.mode != previousMode || !focus || paused || !tracked) requireRelease = true;
        previousMode = state == null ? "" : state.mode;
        if (!grip && manual && tracked && focus && !paused) requireRelease = false;
        if (fresh && tracked && (!calibrated || (recenter && !previousRecenter)))
        {
            if (environment.TryGetQuestCamera(out Vector3 p, out Quaternion q) && environment.TryGetQuestBase(out Quaternion b))
            {
                referenceView = q; baseAtCalibration = b; neutralPosition = position; neutralRotation = rotation;
                calibrated = true; requireRelease = true;
            }
        }
        previousRecenter = recenter;
        eye.transform.localPosition = Vector3.ClampMagnitude(position-neutralPosition, .25f);
        eye.transform.localRotation = Quaternion.Inverse(neutralRotation)*rotation;
        if (calibrated && fresh && environment.TryGetQuestCamera(out Vector3 anchor, out Quaternion unused)
            && environment.TryGetQuestBase(out Quaternion baseNow))
        {
            // Follow base motion and camera position, never robot head orientation feedback.
            // The tracked eyes therefore do not receive the user's rotation twice.
            rig.SetPositionAndRotation(anchor, ViewRotation(baseNow,baseAtCalibration,referenceView));
        }
        Vector2 angles = RelativeHeadAngles(neutralRotation,rotation);
        command.yaw = angles.x; command.pitch = angles.y;
        command.enabled = calibrated && manual && state.headControlAvailable && grip && !requireRelease && tracked && focus && !paused;
        command.tracked = tracked && focus && !paused;
        if (state != null && Time.realtimeSinceStartup >= nextSend)
        {
            nextSend = Time.realtimeSinceStartup + .05f;
            command.sequence++; command.stateSequence = state.sequence;
            network.SetCommand(JsonUtility.ToJson(command));
        }
        status.color = fresh ? Color.white : Color.yellow;
        status.text = (fresh ? "LIVE robot-eye view" : "WAITING / STALE — view frozen")
            + "\nMode: " + (state == null ? "unknown" : state.mode)
            + "\nHead: " + (command.enabled ? "enabled (Manual)" : "disabled")
            + "\nHold right grip: head control\nRight A: recenter (disables control)"
            + (xr ? "" : "\nREHEARSAL: right drag, H hold, R recenter");
    }
    void OnApplicationFocus(bool value) { focus = value; requireRelease = true; network?.ClearCommand(); }
    public static Quaternion ViewRotation(Quaternion baseNow, Quaternion baseReference, Quaternion viewReference)
        => baseNow*Quaternion.Inverse(baseReference)*viewReference;
    public static Vector2 RelativeHeadAngles(Quaternion neutral, Quaternion current)
    {
        Vector3 forward = Quaternion.Inverse(neutral)*current*Vector3.forward;
        return new Vector2(Mathf.Clamp(Mathf.Atan2(forward.x,forward.z),-1.1f,1.1f),
                           Mathf.Clamp(-Mathf.Asin(Mathf.Clamp(forward.y,-1,1)),-.7f,.7f));
    }
    void OnApplicationPause(bool value) { paused = value; requireRelease = true; network?.ClearCommand(); }
    void BeforeRender()
    {
        if (!XRSettings.isDeviceActive || !calibrated) return;
        InputDevice head = InputDevices.GetDeviceAtXRNode(XRNode.Head);
        if (head.TryGetFeatureValue(CommonUsages.devicePosition, out Vector3 p)) eye.transform.localPosition = Vector3.ClampMagnitude(p-neutralPosition, .25f);
        if (head.TryGetFeatureValue(CommonUsages.deviceRotation, out Quaternion q)) eye.transform.localRotation = Quaternion.Inverse(neutralRotation)*q;
    }
    void OnDestroy() { Application.onBeforeRender -= BeforeRender; network?.Dispose(); }
}
