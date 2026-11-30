using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

// Desktop first: Gazebo owns robot physics and coordinates; this scene only renders them.
public sealed class GreenhousePreview : MonoBehaviour
{
    [Serializable] private sealed class SceneData
    {
        public PrimitiveData[] primitives;
        public PlantData[] plants;
        public FlowerData[] flowers;
        public string selectedFlower;
    }
    [Serializable] private sealed class PrimitiveData
    {
        public string name, shape, material;
        public float[] position, rotation, size, color;
    }
    [Serializable] private sealed class PlantData
    {
        public string name;
        public float[] position, rotation;
    }
    [Serializable] private sealed class FlowerData
    {
        public string name, stage;
        public float[] position;
        public int id;
        public bool fresh;
        public bool locked;
        public double lastSeen;
        public float[] normal, standoff;
        public float diameter;
    }
    [Serializable] private sealed class FrameData
    {
        public string name;
        public float[] position, rotation;
    }
    [Serializable] private sealed class StatePacket
    {
        public int version, sequence;
        public bool demo, controls, servoReady;
        public int controlPort;
        public FrameData[] frames;
        public bool vision, flowersFresh;
        public FlowerData[] flowers;
        public int selectedFlowerId = -1;
        public string selectionMode, fixedFrame;
        public MotionData motion;
        public string controlMode, modePending;
        public AssistanceData assistance;
        public WorkspaceData workspace;
    }
    [Serializable] private sealed class WorkspaceData
    {
        public string shape;
        public bool visible;
        public int targetId;
        public float radius, flowerDiameter;
        public double targetLastSeen;
        public float[] center, normal, entry;
    }
    [Serializable] private sealed class AssistanceData
    {
        public bool active;
        public string reason;
        public float[] tipPosition;
        public float alignmentDegrees, distance, lateralError, awayGain, approachGain;
        public float lineTolerance = .025f;
    }
    [Serializable] private sealed class MotionData
    {
        public string phase, reason, tipFrame;
        public bool trajectoryActive, enabled;
        public FlowerData target;
        public float[] tipPosition;
        public float distanceToFlower;
    }
    [Serializable] private sealed class RobotVisualSceneData
    {
        public int version;
        public RobotVisualData[] visuals;
        public CameraMountData camera;
    }
    [Serializable] private sealed class CameraMountData
    {
        public string link, opticalFrame;
        public float[] position, forward, up;
    }
    [Serializable] private sealed class RobotVisualData
    {
        public string link, shape, mesh;
        public float[] position, rotation, size, color;
    }

    // The Quest capture cameras render this same live PC scene in every mode.
    public bool QuestRobotStateFresh => haveBase && Time.realtimeSinceStartup-lastLivePacketAt<.5f;
    public bool TryGetQuestCamera(out Vector3 position,out Quaternion rotation)
    {
        position=Vector3.zero;rotation=Quaternion.identity;
        if(cameraMount==null || !robotVisualLinks.TryGetValue(cameraMount.link,out GameObject head) || !head.activeSelf) return false;
        position=head.transform.TransformPoint(ToUnity(cameraMount.position));
        rotation=Quaternion.LookRotation(head.transform.TransformDirection(ToUnity(cameraMount.forward)),head.transform.TransformDirection(ToUnity(cameraMount.up)));
        return true;
    }
    public int listenPort = 15045;
    public bool showAllPlants = true;
    public bool showFlowerTargets = false;
    public bool showToolMarker = false;
    private const string DefaultFlower = "flower_left_01_1";
    private const string FrameBase = "base_footprint";
    private const string FrameTool = "arm_tool_link";
    private readonly Dictionary<string, Transform> flowerMarkers = new Dictionary<string, Transform>();
    private readonly Dictionary<string, Vector3> flowerPositions = new Dictionary<string, Vector3>();
    private readonly Dictionary<int, FlowerData> liveFlowers = new Dictionary<int, FlowerData>();
    private bool visionMode, flowersFresh, showGroundTruth;
    private string selectionMode = "auto";
    private LineRenderer approachLine;
    private LineRenderer connectorLine;
    private GameObject standoffMarker;
    private MotionData motionState;
    private AssistanceData assistanceState;
    private WorkspaceData workspaceState;
    private FlowerHemisphereView hemisphereView;
    private GUIStyle wrappedStatusStyle;
    private GameObject cursorMarker;
    private LineRenderer cursorLine;
    private bool AssistedMode => robotControl != null && robotControl.CurrentMode == "assisted";
    private bool GuidesVisible => showFlowerTargets || (robotControl != null && robotControl.CurrentMode != "manual");
    private readonly Dictionary<string, Material> materials = new Dictionary<string, Material>();
    private readonly Dictionary<string, GameObject> robotVisualLinks = new Dictionary<string, GameObject>();
    private SceneData scene;
    private GameObject toolMarker;
    private CameraMountData cameraMount;
    private DesktopPreviewCamera desktopCamera;
    private RobotDesktopControl robotControl;
    private string selectedFlower = DefaultFlower;
    private Vector3 toolPosition;
    private bool haveTool, haveBase, demoMode, nearSelectedFlower;
    private float lastPacketAt = -100f;
    private float lastLivePacketAt = -100f;
    private UdpClient receiver;
    private Thread receiverThread;
    private volatile bool receiving;
    private readonly object packetLock = new object();
    private string pendingLivePacket, pendingDemoPacket;

    private void Start()
    {
        TextAsset resource = Resources.Load<TextAsset>("greenhouse_scene");
        if (resource == null)
        {
            Debug.LogError("Missing Resources/greenhouse_scene.json. Run python3 vr_preview/export_scene.py.");
            enabled = false;
            return;
        }
        scene = JsonUtility.FromJson<SceneData>(resource.text);
        selectedFlower = string.IsNullOrEmpty(scene.selectedFlower) ? DefaultFlower : scene.selectedFlower;
        BuildLighting();
        BuildWorld();
        BuildPlants();
        BuildFlowers();
        BuildRobotVisuals();
        BuildCamera();
        StartReceiver();
    }

    private static Vector3 ToUnity(float[] xyz)
    {
        // ROS: X forward, Y left, Z up. Unity: Z forward, X right, Y up.
        return new Vector3(-xyz[1], xyz[2], xyz[0]);
    }

    private static Vector3 RotateRos(float[] q, Vector3 vector)
    {
        // Quaternion rotation in ROS coordinates, evaluated without Unity's handedness convention.
        float x = q[0], y = q[1], z = q[2], w = q[3];
        return new Vector3(
            (1 - 2 * (y * y + z * z)) * vector.x + 2 * (x * y - z * w) * vector.y + 2 * (x * z + y * w) * vector.z,
            2 * (x * y + z * w) * vector.x + (1 - 2 * (x * x + z * z)) * vector.y + 2 * (y * z - x * w) * vector.z,
            2 * (x * z - y * w) * vector.x + 2 * (y * z + x * w) * vector.y + (1 - 2 * (x * x + y * y)) * vector.z
        );
    }

    private static Quaternion ToUnityRotation(float[] q)
    {
        Vector3 rosForward = RotateRos(q, Vector3.right);
        Vector3 rosUp = RotateRos(q, Vector3.forward);
        Vector3 forward = new Vector3(-rosForward.y, rosForward.z, rosForward.x);
        Vector3 up = new Vector3(-rosUp.y, rosUp.z, rosUp.x);
        return Quaternion.LookRotation(forward, up);
    }

    private static Color ColorFrom(float[] rgba)
    {
        return rgba != null && rgba.Length == 4 ? new Color(rgba[0], rgba[1], rgba[2], rgba[3]) : Color.gray;
    }

    private Material MaterialFor(string name, Color color, string textureName = null, bool cutout = false)
    {
        string key = name + "/" + textureName + "/" + cutout + "/" + ColorUtility.ToHtmlStringRGBA(color);
        if (materials.TryGetValue(key, out Material cached)) return cached;
        Shader shader = Shader.Find("Standard");
        if (shader == null) shader = Shader.Find("Universal Render Pipeline/Lit");
        Material result = new Material(shader) { color = color, name = key };
        if (!string.IsNullOrEmpty(textureName))
        {
            Texture2D texture = Resources.Load<Texture2D>(textureName);
            if (texture != null)
            {
                result.mainTexture = texture;
                if (result.HasProperty("_BaseMap")) result.SetTexture("_BaseMap", texture);
            }
        }
        if (cutout && result.HasProperty("_Mode"))
        {
            result.SetFloat("_Mode", 1);
            result.SetFloat("_Cutoff", 0.5f);
            result.SetOverrideTag("RenderType", "TransparentCutout");
            result.renderQueue = 2450;
        }
        materials[key] = result;
        return result;
    }

    private Material GuideMaterial(string name, Color color)
    {
        string key = "guidance/" + name + ColorUtility.ToHtmlStringRGBA(color);
        if (materials.TryGetValue(key, out Material cached)) return cached;
        Shader shader = Resources.Load<Shader>("GuidanceOverlay");
        Material material = new Material(shader) { color = color, name = key };
        materials[key] = material;
        return material;
    }

    private void BuildLighting()
    {
        RenderSettings.ambientLight = new Color(0.68f, 0.72f, 0.71f);
        GameObject sunlight = new GameObject("Greenhouse daylight");
        Light light = sunlight.AddComponent<Light>();
        light.type = LightType.Directional;
        light.intensity = 1.0f;
        sunlight.transform.rotation = Quaternion.Euler(48, -25, 0);
    }

    private void BuildWorld()
    {
        foreach (PrimitiveData item in scene.primitives)
        {
            PrimitiveType kind = item.shape == "sphere" ? PrimitiveType.Sphere :
                                 item.shape == "cylinder" ? PrimitiveType.Cylinder : PrimitiveType.Cube;
            GameObject body = GameObject.CreatePrimitive(kind);
            body.name = item.name;
            body.transform.position = ToUnity(item.position);
            body.transform.rotation = ToUnityRotation(item.rotation);
            if (kind == PrimitiveType.Cube)
                body.transform.localScale = new Vector3(item.size[1], item.size[2], item.size[0]);
            else if (kind == PrimitiveType.Cylinder)
                body.transform.localScale = new Vector3(2 * item.size[0], item.size[1] / 2, 2 * item.size[0]);
            else
                body.transform.localScale = Vector3.one * (2 * item.size[0]);
            string texture = item.material == "Greenhouse/Wood" ? "Textures/wood_planks_diff_1k" :
                             item.material == "Greenhouse/Soil" ? "Textures/farm_soil_diff_1k" :
                             item.material == "Greenhouse/Gravel" ? "Textures/gravel_floor_04_diff_1k" : null;
            body.GetComponent<Renderer>().sharedMaterial = MaterialFor(item.material, ColorFrom(item.color), texture);
            // The geometry is a visual mirror. Gazebo remains authoritative for collisions.
            Destroy(body.GetComponent<Collider>());
        }
    }

    private void BuildPlants()
    {
        GameObject prefab = Resources.Load<GameObject>("Plant/AG06_7");
        if (prefab == null)
        {
            Debug.LogWarning("Strawberry mesh did not import. Flower targets will still be shown.");
            return;
        }
        foreach (PlantData item in scene.plants)
        {
            if (!showAllPlants && item.name != "strawberry_left_01") continue;
            GameObject plant = new GameObject(item.name);
            plant.transform.SetPositionAndRotation(ToUnity(item.position), ToUnityRotation(item.rotation));
            GameObject geometry = Instantiate(prefab, plant.transform, false);
            // COLLADA imports ROS xyz as (-x,z,-y); our world uses (-y,z,x).
            // Correct the imported geometry locally, preserving each world plant pose.
            geometry.transform.localPosition = Vector3.zero;
            geometry.transform.localRotation = Quaternion.Euler(0f, 90f, 0f);
            foreach (Renderer renderer in plant.GetComponentsInChildren<Renderer>())
            {
                // Gazebo's strawberry SDF uses branches, leaves and flowers only.
                if (renderer.gameObject.name.ToLowerInvariant().Contains("fruit"))
                {
                    renderer.enabled = false;
                    continue;
                }
                Material[] replacements = renderer.sharedMaterials;
                for (int index = 0; index < replacements.Length; index++)
                {
                    string label = replacements[index] != null ? replacements[index].name.ToLowerInvariant() : "";
                    string image = null;
                    bool cutout = false;
                    for (int number = 1; number <= 3; number++)
                        if (label.Contains("leaf" + number)) { image = "Plant/AG06lef" + number; cutout = true; }
                    if (label.Contains("flower1")) { image = "Plant/AG06flw1"; cutout = true; }
                    if (label.Contains("branch1")) image = "Plant/AG06brn1";
                    for (int number = 1; number <= 7; number++)
                        if (label.Contains("fruit" + number)) image = "Plant/AG06frt" + number;
                    if (image != null) replacements[index] = MaterialFor(label, Color.white, image, cutout);
                }
                renderer.sharedMaterials = replacements;
            }
        }
    }

    private void BuildFlowers()
    {
        foreach (FlowerData flower in scene.flowers)
        {
            GameObject marker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            marker.name = flower.name;
            marker.transform.position = ToUnity(flower.position);
            marker.transform.localScale = Vector3.one * 0.008f;
            marker.GetComponent<Renderer>().sharedMaterial = MaterialFor("flower target", new Color(1, 0.25f, 0.75f));
            flowerMarkers[flower.name] = marker.transform;
            flowerPositions[flower.name] = marker.transform.position;
        }
        RefreshFlowerColors();
    }

    private void ApplyFlowers(StatePacket packet)
    {
        visionMode = packet.vision;
        flowersFresh = packet.flowersFresh;
        selectionMode = packet.selectionMode ?? "auto";
        motionState = packet.motion;
        assistanceState = packet.assistance;
        workspaceState = packet.workspace;
        if (packet.controlMode == "assisted" && assistanceState != null &&
            assistanceState.tipPosition != null && assistanceState.tipPosition.Length == 3)
        {
            // Use control-rate TF feedback instead of slower autonomous status.
            toolPosition = ToUnity(assistanceState.tipPosition);
            haveTool = true;
        }
        else if (motionState != null && motionState.tipPosition != null && motionState.tipPosition.Length == 3)
        {
            toolPosition = ToUnity(motionState.tipPosition);
            haveTool = true;
        }
        else if (visionMode)
            haveTool = false; // Never substitute the wrist for a missing contact tip.
        HashSet<string> retained = new HashSet<string>();
        liveFlowers.Clear();
        List<FlowerData> displayed = new List<FlowerData>(packet.flowers ?? Array.Empty<FlowerData>());
        if (motionState != null && motionState.target != null)
        {
            displayed.RemoveAll(flower => flower.id == motionState.target.id);
            displayed.Add(motionState.target);
        }
        foreach (FlowerData flower in displayed)
        {
            if (flower == null || flower.id < 0 || flower.position == null || flower.position.Length != 3) continue;
            string key = "track_" + flower.id;
            retained.Add(key);
            liveFlowers[flower.id] = flower;
            if (!flowerMarkers.TryGetValue(key, out Transform marker))
            {
                GameObject item = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                item.name = key;
                marker = item.transform;
                flowerMarkers[key] = marker;
            }
            marker.position = ToUnity(flower.position);
            flowerPositions[key] = marker.position;
        }
        List<string> removed = new List<string>();
        foreach (string key in flowerMarkers.Keys)
            if (key.StartsWith("track_", StringComparison.Ordinal) && !retained.Contains(key)) removed.Add(key);
        foreach (string key in removed)
        {
            Destroy(flowerMarkers[key].gameObject);
            flowerMarkers.Remove(key);
            flowerPositions.Remove(key);
        }
        if (visionMode) selectedFlower = packet.selectedFlowerId >= 0 ? "track_" + packet.selectedFlowerId : "none";
        else if (selectedFlower == "none" || selectedFlower.StartsWith("track_", StringComparison.Ordinal)) selectedFlower = DefaultFlower;
        if (visionMode && motionState != null && motionState.target != null) selectedFlower = "track_" + motionState.target.id;
        UpdateFlowerContact();
        RefreshFlowerColors();
        UpdateApproachMarker();
    }

    private void UpdateApproachMarker()
    {
        if (standoffMarker == null)
        {
            standoffMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            standoffMarker.name = "Selected flower stand-off";
            standoffMarker.GetComponent<Collider>().enabled = false;
            standoffMarker.transform.localScale = Vector3.one * .012f;
            standoffMarker.GetComponent<Renderer>().sharedMaterial = GuideMaterial("stand-off", Color.cyan);
            approachLine = standoffMarker.AddComponent<LineRenderer>();
            approachLine.sharedMaterial = MaterialFor("approach line", Color.cyan);
            approachLine.startWidth = approachLine.endWidth = .002f;
            approachLine.positionCount = 2;
            approachLine.useWorldSpace = true;
            GameObject connector = new GameObject("Contact tip to stand-off");
            connectorLine = connector.AddComponent<LineRenderer>();
            connectorLine.sharedMaterial = MaterialFor("connector line", new Color(.2f, .65f, 1f));
            connectorLine.positionCount = 2;
            connectorLine.useWorldSpace = true;
            connectorLine.startWidth = connectorLine.endWidth = .002f;
            cursorMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            cursorMarker.name = "Assisted cursor target";
            cursorMarker.GetComponent<Collider>().enabled = false;
            cursorMarker.transform.localScale = Vector3.one*.008f;
            cursorMarker.GetComponent<Renderer>().sharedMaterial = GuideMaterial("cursor",Color.magenta);
            cursorLine = cursorMarker.AddComponent<LineRenderer>();
            cursorLine.sharedMaterial = GuideMaterial("cursor guide",Color.magenta);
            cursorLine.positionCount = 2; cursorLine.useWorldSpace = true;
            cursorLine.startWidth = cursorLine.endWidth = .002f;
        }
        FlowerData selected = null;
        foreach (FlowerData item in liveFlowers.Values)
            if (selectedFlower == "track_" + item.id) selected = item;
        bool visible = GuidesVisible && selected != null && (selected.locked || (selected.fresh && flowersFresh)) &&
                       selected.standoff != null && selected.standoff.Length == 3;
        standoffMarker.SetActive(visible);
        connectorLine.gameObject.SetActive(visible && haveTool);
        bool cursorVisible = visible && haveTool && AssistedMode && robotControl.CursorActive;
        cursorMarker.SetActive(cursorVisible);
        if (cursorVisible)
        {
            cursorMarker.transform.position = robotControl.CursorTarget;
            cursorLine.SetPosition(0,toolPosition); cursorLine.SetPosition(1,robotControl.CursorTarget);
        }
        if (!visible) return;
        Vector3 guidePoint = ToUnity(selected.standoff);
        if (AssistedMode && haveTool && selected.normal != null && selected.normal.Length == 3)
        {
            Vector3 n = ToUnity(selected.normal).normalized;
            Vector3 center = ToUnity(selected.position);
            // Use the same displayed tip for both endpoints. Filtering only
            // the projection introduces axial lag and tilts the connector.
            guidePoint = ClosestNormalPoint(toolPosition,center,n);
        }
        standoffMarker.transform.position = guidePoint;
        standoffMarker.name = AssistedMode ? "Closest point on flower normal" : "Selected flower stand-off";
        bool inwardStage = motionState != null && (motionState.phase == "approaching" || motionState.phase == "reached");
        connectorLine.SetPosition(0, toolPosition);
        connectorLine.SetPosition(1, AssistedMode ? guidePoint : ToUnity(inwardStage ? selected.position : selected.standoff));
        approachLine.SetPosition(0, guidePoint);
        approachLine.SetPosition(1, ToUnity(selected.position));
        bool connectorActive = !AssistedMode && motionState != null && motionState.phase != null && (motionState.phase == "positioning" || motionState.phase == "approaching");
        bool approachActive = !AssistedMode && motionState != null && motionState.phase == "approaching";
        connectorLine.startWidth = connectorLine.endWidth = connectorActive ? .004f : .002f;
        approachLine.startWidth = approachLine.endWidth = approachActive ? .004f : .002f;
        float tolerance = assistanceState != null && assistanceState.lineTolerance > 0f &&
            !float.IsNaN(assistanceState.lineTolerance) && !float.IsInfinity(assistanceState.lineTolerance)
            ? assistanceState.lineTolerance : .025f;
        Color connectorColor = AssistedMode ? AssistedConnectorColor(Vector3.Distance(toolPosition,guidePoint),tolerance) :
            connectorActive ? Color.yellow : new Color(.2f, .65f, 1f);
        connectorLine.sharedMaterial = GuideMaterial("connector",connectorColor);
        approachLine.sharedMaterial = GuideMaterial("inward approach", approachActive ? Color.yellow : new Color(0f, 1f, .5f));
    }

    public static Vector3 ClosestNormalPoint(Vector3 tip, Vector3 center, Vector3 normal)
    {
        Vector3 n = normal.normalized;
        return center+n*Vector3.Dot(tip-center,n);
    }

    public static Color AssistedConnectorColor(float lateralDistance, float tolerance)
        => lateralDistance <= tolerance ? Color.blue : Color.red;

    private void LateUpdate()
    {
        UpdateApproachMarker();
        WorkspaceData w=workspaceState;
        FlowerData target=motionState!=null?motionState.target:null;
        bool visible=AssistedMode && QuestRobotStateFresh && w!=null && w.visible &&
            w.shape=="hemisphere" && target!=null && target.id==w.targetId &&
            Math.Abs(target.lastSeen-w.targetLastSeen)<.00001 &&
            w.center!=null && w.center.Length==3 && w.normal!=null && w.normal.Length==3 &&
            w.radius>.002f && w.radius<=.20f && Mathf.Abs(w.radius-w.flowerDiameter)<.00001f;
        if(visible && hemisphereView==null)
            hemisphereView=new GameObject("Flower hemisphere constraint").AddComponent<FlowerHemisphereView>();
        if(hemisphereView!=null)
            hemisphereView.Display(visible?ToUnity(w.center):Vector3.zero,
                visible?ToUnity(w.normal):Vector3.up,visible?w.radius:1f,visible);
    }

    private void RefreshFlowerColors()
    {
        foreach (KeyValuePair<string, Transform> entry in flowerMarkers)
        {
            bool selected = entry.Key == selectedFlower;
            bool tracked = entry.Key.StartsWith("track_", StringComparison.Ordinal);
            bool fresh = !tracked || (int.TryParse(entry.Key.Substring(6), out int id) &&
                                      liveFlowers.TryGetValue(id, out FlowerData flower) && (flower.locked || (flower.fresh && flowersFresh)));
            entry.Value.gameObject.SetActive(tracked ? GuidesVisible : (visionMode ? showGroundTruth : showFlowerTargets));
            entry.Value.localScale = Vector3.one * (selected ? 0.015f : 0.008f);
            entry.Value.GetComponent<Renderer>().sharedMaterial = MaterialFor(
                !fresh ? "stale flower" : selected ? (nearSelectedFlower ? "tool at flower" : "selected flower") : "flower target",
                !fresh ? Color.gray : selected ? (nearSelectedFlower ? new Color(0.05f, 1f, 0.27f) : new Color(1, 0.85f, 0.08f))
                         : new Color(1, 0.25f, 0.75f));
        }
    }

    private void UpdateFlowerContact()
    {
        UpdateToolMarker();
        bool selectedFresh = !visionMode;
        foreach (FlowerData flower in liveFlowers.Values)
            if (selectedFlower == "track_" + flower.id) selectedFresh = flower.locked || (flower.fresh && flowersFresh);
        bool nowNear = haveTool && selectedFresh && flowerPositions.TryGetValue(selectedFlower, out Vector3 target) &&
                       Vector3.Distance(toolPosition, target) < 0.03f;
        if (nowNear == nearSelectedFlower) return;
        nearSelectedFlower = nowNear;
        RefreshFlowerColors();
    }

    private void BuildRobotVisuals()
    {
        TextAsset resource = Resources.Load<TextAsset>("tiago_visuals");
        if (resource == null)
        {
            Debug.LogError("Missing Resources/tiago_visuals.json. Run python3 vr_preview/export_robot.py.");
            return;
        }
        RobotVisualSceneData robot = JsonUtility.FromJson<RobotVisualSceneData>(resource.text);
        if (robot == null || robot.version != 1 || robot.visuals == null)
        {
            Debug.LogError("Invalid TIAGo visual manifest.");
            return;
        }
        cameraMount = robot.camera;
        GameObject parent = new GameObject("TIAGo visual links");
        foreach (RobotVisualData item in robot.visuals)
        {
            if (!robotVisualLinks.TryGetValue(item.link, out GameObject link))
            {
                link = new GameObject(item.link);
                link.transform.SetParent(parent.transform, false);
                robotVisualLinks[item.link] = link;
            }
            GameObject visual;
            if (item.shape == "mesh")
            {
                GameObject model = Resources.Load<GameObject>(item.mesh);
                if (model == null)
                {
                    Debug.LogError("Missing TIAGo mesh: " + item.mesh);
                    continue;
                }
                visual = Instantiate(model, link.transform, false);
            }
            else
            {
                PrimitiveType kind = item.shape == "cylinder" ? PrimitiveType.Cylinder :
                                     item.shape == "sphere" ? PrimitiveType.Sphere : PrimitiveType.Cube;
                visual = GameObject.CreatePrimitive(kind);
                visual.transform.SetParent(link.transform, false);
                if (kind == PrimitiveType.Cube)
                    visual.transform.localScale = new Vector3(item.size[1], item.size[2], item.size[0]);
                else if (kind == PrimitiveType.Cylinder)
                    visual.transform.localScale = new Vector3(2 * item.size[0], item.size[1] / 2, 2 * item.size[0]);
                else
                    visual.transform.localScale = Vector3.one * (2 * item.size[0]);
            }
            visual.name = item.link + " visual";
            visual.transform.localPosition = ToUnity(item.position);
            visual.transform.localRotation = ToUnityRotation(item.rotation);
            Material material = MaterialFor("TIAGo " + item.link, ColorFrom(item.color));
            foreach (Renderer renderer in visual.GetComponentsInChildren<Renderer>())
                renderer.sharedMaterial = material;
            foreach (Collider collider in visual.GetComponentsInChildren<Collider>())
                Destroy(collider);
        }
        foreach (GameObject link in robotVisualLinks.Values) link.SetActive(false);
        toolMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        toolMarker.name = "flower_contact_tip";
        toolMarker.transform.localScale = Vector3.one * 0.012f;
        toolMarker.GetComponent<Renderer>().sharedMaterial = MaterialFor("tool", new Color(0.05f, 0.74f, 1f));
        Destroy(toolMarker.GetComponent<Collider>());
        toolMarker.SetActive(false);
    }

    private void BuildCamera()
    {
        Camera camera = Camera.main;
        if (camera == null)
        {
            GameObject cameraObject = new GameObject("Desktop preview camera");
            cameraObject.tag = "MainCamera";
            camera = cameraObject.AddComponent<Camera>();
        }
        camera.nearClipPlane = 0.02f;
        camera.farClipPlane = 40f;
        camera.transform.position = ToUnity(new[] { -0.25f, 0.15f, 1.55f });
        if (flowerPositions.TryGetValue(selectedFlower, out Vector3 target))
            camera.transform.rotation = Quaternion.LookRotation(target - camera.transform.position);
        desktopCamera = camera.gameObject.AddComponent<DesktopPreviewCamera>();
        robotControl = gameObject.AddComponent<RobotDesktopControl>();
    }

    private void StartReceiver()
    {
        try
        {
            receiver = new UdpClient(new IPEndPoint(IPAddress.Loopback, listenPort));
            receiver.Client.ReceiveTimeout = 250;
            receiving = true;
            receiverThread = new Thread(ReceiveLoop) { IsBackground = true, Name = "VR preview UDP" };
            receiverThread.Start();
        }
        catch (Exception error) { Debug.LogError("Could not start VR pose receiver: " + error.Message); }
    }

    private void ReceiveLoop()
    {
        IPEndPoint sender = new IPEndPoint(IPAddress.Any, 0);
        while (receiving)
        {
            try
            {
                byte[] bytes = receiver.Receive(ref sender);
                string json = Encoding.UTF8.GetString(bytes);
                lock (packetLock)
                {
                    if (json.Contains("\"demo\":true")) pendingDemoPacket = json;
                    else pendingLivePacket = json;
                }
            }
            catch (SocketException error)
            {
                if (error.SocketErrorCode != SocketError.TimedOut && receiving) break;
            }
            catch (ObjectDisposedException) { break; }
        }
    }

    private void Update()
    {
        // Recover the reference after an Editor script reload during Play mode.
        if (robotControl == null) robotControl = GetComponent<RobotDesktopControl>() ?? gameObject.AddComponent<RobotDesktopControl>();
        string live, demo;
        lock (packetLock)
        {
            live = pendingLivePacket;
            demo = pendingDemoPacket;
            pendingLivePacket = null;
            pendingDemoPacket = null;
        }
        if (live != null) lastLivePacketAt = Time.realtimeSinceStartup;
        string json = live ?? (Time.realtimeSinceStartup - lastLivePacketAt >= 1f ? demo : null);
        if (json != null)
        {
            StatePacket packet = JsonUtility.FromJson<StatePacket>(json);
            if (packet != null && packet.version == 1)
            {
                lastPacketAt = Time.realtimeSinceStartup;
                demoMode = packet.demo;
                ApplyRobot(packet.frames);
                ApplyFlowers(packet);
                robotControl.ReceiveConnection(packet.controls && !packet.demo, packet.controlPort, packet.servoReady,
                    motionState != null && motionState.trajectoryActive, motionState != null && motionState.enabled,
                    packet.controlMode,packet.modePending);
                FlowerData target = motionState != null ? motionState.target : null;
                bool valid = target != null && target.locked && target.normal != null && target.normal.Length == 3 && haveTool;
                robotControl.SetAssistedTarget(target != null ? target.id : -1,target != null ? target.lastSeen : 0,
                    toolPosition,valid ? ToUnity(target.normal) : Vector3.up,valid);
            }
        }
        if (Time.realtimeSinceStartup - lastPacketAt >= 0.5f && haveTool)
        {
            haveTool = false;
            flowersFresh = false;
            motionState = null;
            liveFlowers.Clear();
            RefreshFlowerColors();
            UpdateApproachMarker();
            UpdateFlowerContact();
        }
        if (Input.GetKeyDown(KeyCode.Tab)) CycleFlower();
        if (Input.GetKeyDown(KeyCode.T))
        {
            showFlowerTargets = !showFlowerTargets;
            RefreshFlowerColors();
            UpdateApproachMarker();
        }
        if (Input.GetMouseButtonDown(0) && Camera.main != null &&
            !RobotDesktopControl.PointerOverHud && !(AssistedMode && robotControl.ControlEnabled))
        {
            Ray ray = Camera.main.ScreenPointToRay(Input.mousePosition);
            if (Physics.Raycast(ray, out RaycastHit hit, 100f) && flowerMarkers.ContainsKey(hit.collider.name))
            {
                if (visionMode)
                {
                    if (hit.collider.name.StartsWith("track_", StringComparison.Ordinal) &&
                        int.TryParse(hit.collider.name.Substring(6), out int id)) robotControl.SelectFlower(id);
                }
                else
                {
                    selectedFlower = hit.collider.name;
                    RefreshFlowerColors();
                    UpdateFlowerContact();
                }
            }
        }
    }

    private void CycleFlower()
    {
        if (visionMode)
        {
            List<int> ids = new List<int>(liveFlowers.Keys);
            ids.Sort();
            if (!flowersFresh || ids.Count == 0) return;
            int index = ids.FindIndex(id => selectedFlower == "track_" + id);
            robotControl.SelectFlower(ids[(index + 1) % ids.Count]);
            return;
        }
        if (scene.flowers == null || scene.flowers.Length == 0) return;
        for (int index = 0; index < scene.flowers.Length; index++)
            if (scene.flowers[index].name == selectedFlower)
            {
                selectedFlower = scene.flowers[(index + 1) % scene.flowers.Length].name;
                RefreshFlowerColors();
                UpdateFlowerContact();
                return;
            }
        selectedFlower = scene.flowers[0].name;
        RefreshFlowerColors();
        UpdateFlowerContact();
    }

    private void ApplyRobot(FrameData[] frames)
    {
        if (frames == null) return;
        Dictionary<string, FrameData> byName = new Dictionary<string, FrameData>();
        foreach (FrameData frame in frames)
            if (frame != null && frame.position != null && frame.position.Length == 3) byName[frame.name] = frame;
        haveBase = byName.ContainsKey(FrameBase);
        foreach (KeyValuePair<string, GameObject> item in robotVisualLinks)
        {
            if (!byName.TryGetValue(item.Key, out FrameData frame))
            {
                item.Value.SetActive(false);
                continue;
            }
            item.Value.SetActive(true);
            item.Value.transform.position = ToUnity(frame.position);
            item.Value.transform.rotation = ToUnityRotation(frame.rotation);
        }
        if (cameraMount != null && desktopCamera != null &&
            byName.ContainsKey(cameraMount.link) &&
            robotVisualLinks.TryGetValue(cameraMount.link, out GameObject head))
        {
            Transform mount = head.transform;
            desktopCamera.SetRobotPose(mount.TransformPoint(ToUnity(cameraMount.position)),
                Quaternion.LookRotation(mount.TransformDirection(ToUnity(cameraMount.forward)),
                                        mount.TransformDirection(ToUnity(cameraMount.up))));
        }
        haveTool = byName.TryGetValue(FrameTool, out FrameData tool);
        if (haveTool)
        {
            toolPosition = ToUnity(tool.position);
        }
        UpdateFlowerContact();
    }

    private void UpdateToolMarker()
    {
        if (toolMarker == null) return;
        toolMarker.SetActive(showToolMarker && haveTool);
        if (haveTool) toolMarker.transform.position = toolPosition;
    }

    private void OnGUI()
    {
        if (wrappedStatusStyle == null) wrappedStatusStyle = new GUIStyle(GUI.skin.label) { wordWrap = true };
        GUIUtility.keyboardControl = 0;
        GUI.Box(new Rect(12,12,390,640), "Strawberry VR desktop preview");
        float age = Time.realtimeSinceStartup-lastPacketAt;
        GUI.Label(new Rect(25,38,365,22), (age < .5f ? demoMode ? "DEMO pose stream" : "LIVE Gazebo pose stream" : "Waiting for pose stream") + " | " + selectedFlower);
        string distance = haveTool && flowerPositions.TryGetValue(selectedFlower,out Vector3 target)
            ? Vector3.Distance(toolPosition,target).ToString("F3") + " m" : "no tool pose";
        GUI.Label(new Rect(25,60,365,22), "Tool to flower: " + distance);
        GUI.Label(new Rect(25,84,365,22), "M: mode | Tab: flower | T: targets | Space: stop");
        if (desktopCamera != null)
        {
            bool active = desktopCamera.RobotView;
            GUI.Label(new Rect(25,111,365,22), "View: " + (active ? "robot eyes" : "free camera"));
            GUI.enabled = active || desktopCamera.RobotPoseFresh;
            if (GUI.Button(new Rect(25,138,365,26), active ? "Free camera [R]" : "Robot eye view [R]")) desktopCamera.ToggleRobotView();
            GUI.enabled = true;
        }
        if (robotControl != null)
        {
            GUI.enabled = robotControl.Connected && robotControl.PendingMode == "";
            if (GUI.Button(new Rect(25,173,365,26), "Mode: " + robotControl.CurrentMode.ToUpperInvariant() + " [M]" +
                (robotControl.PendingMode != "" ? " → " + robotControl.PendingMode : ""))) robotControl.CycleMode();
            GUI.enabled = robotControl.Connected && robotControl.PendingMode == "" && robotControl.CurrentMode != "autonomous";
            if (GUI.Button(new Rect(25,205,365,26), robotControl.CurrentMode == "autonomous" ? "Use Start autonomous approach below" :
                robotControl.ControlEnabled ? "Robot controls ON [C] | Space: stop" : "Enable robot controls [C]")) robotControl.Toggle();
            GUI.enabled = true;
            GUI.Label(new Rect(25,237,365,22), AssistedMode ? "Hold left mouse + drag: flower plane" :
                robotControl.CurrentMode == "autonomous" ? "Select a flower, then press Start" : "Arrows: base | I/K J/L U/O: tool");
            GUI.Label(new Rect(25,259,365,22), (AssistedMode ? "Z inward | X outward | B " + (robotControl.AlignmentEnabled ? "ON" : "OFF") : "Add Shift: rotate") + " | Servo " + (robotControl.ServoReady ? "ready" : "waiting"));
            GUI.Label(new Rect(25,281,365,22), "Tool speed: " + robotControl.ToolSpeed.ToString("F2") + " m/s");
            robotControl.ToolSpeed = GUI.HorizontalSlider(new Rect(25,308,365,20), robotControl.ToolSpeed,.01f,.15f);
            GUI.Label(new Rect(25,331,365,22), robotControl.ActionDescription);
        }
        if (visionMode)
        {
            GUI.Label(new Rect(25,360,365,22), "Vision: " + liveFlowers.Count + " tracks | " + selectionMode + (flowersFresh ? "" : " | stale"));
            GUI.enabled = robotControl != null && robotControl.Connected && flowersFresh;
            if (GUI.Button(new Rect(25,386,175,26), "Auto select flower")) robotControl.SelectFlower(-1);
            GUI.enabled = true;
            bool overlay = GUI.Toggle(new Rect(210,386,180,26),showGroundTruth,"Ground truth overlay");
            if (overlay != showGroundTruth) { showGroundTruth = overlay; RefreshFlowerColors(); }
            GUI.Label(new Rect(25,421,365,22), AssistedMode ? "Connector: red outside / blue inside tolerance" : "Blue: tip to stand-off | Green: flower normal");
            string phase = motionState != null ? MotionLabel(motionState.phase) : "Waiting for motion controller";
            GUI.Label(new Rect(25,446,365,22), AssistedMode ? "Assisted: cursor plane / normal alignment" : "Approach: " + phase);
            GUI.Label(new Rect(25,470,365,46), AssistedMode && assistanceState != null ? assistanceState.reason :
                motionState != null ? motionState.reason : "Select a flower first.", wrappedStatusStyle);
            if (AssistedMode && assistanceState != null && assistanceState.active)
                GUI.Label(new Rect(25,516,365,25), "Error: " + assistanceState.alignmentDegrees.ToString("F1") + "° | side/inward gain: " + assistanceState.awayGain.ToString("F2") + "/" + assistanceState.approachGain.ToString("F2"));
            GUI.enabled = robotControl != null && robotControl.Connected && robotControl.CurrentMode == "autonomous" && robotControl.PendingMode == "" && !robotControl.AutomaticActive && !robotControl.FlowerModeEnabled;
            if (GUI.Button(new Rect(25,548,365,26), robotControl != null && robotControl.FlowerModeEnabled ? "Stop before retrying an approach" : "Start autonomous approach")) robotControl.StartAutonomous();
            GUI.enabled = robotControl != null && robotControl.Connected && (robotControl.FlowerModeEnabled || robotControl.AutomaticActive || robotControl.ControlEnabled);
            if (GUI.Button(new Rect(25,582,365,26), "Stop [Space]"))
            {
                if (robotControl.FlowerModeEnabled || robotControl.AutomaticActive) robotControl.StopApproach();
                else robotControl.StopControls();
            }
            GUI.enabled = true;
        }
    }

    private static string MotionLabel(string phase)
    {
        switch (phase)
        {
            case "idle": return "Select a flower";
            case "ready": return "Ready to approach";
            case "waiting_interlock": case "pausing_servo": case "waiting_execution_interlock": return "Preparing arm";
            case "planning_positioning": return "Planning connector";
            case "positioning": return "Moving to stand-off";
            case "planning_aligning": return "Checking alignment";
            case "aligning": return "Aligning tool";
            case "planning_approaching": return "Checking final approach";
            case "approaching": return "Approaching flower";
            case "reached": return "Reached flower";
            case "blocked": return "Stopped";
            default: return phase;
        }
    }

    private void OnDestroy()
    {
        receiving = false;
        receiver?.Close();
        if (receiverThread != null && receiverThread.IsAlive) receiverThread.Join(500);
    }
}
