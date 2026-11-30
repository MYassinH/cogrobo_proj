using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Reflection;
using System.Xml.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Run with -batchmode -nographics -executeMethod VisionIntegrationChecks.Run.
// Uses an empty scene and never opens the robot command/pose sockets.
[InitializeOnLoad]
public static class VisionIntegrationChecks
{
    private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.NonPublic;
    private const string Pending = "Strawberry.VisionIntegrationChecks";

    static VisionIntegrationChecks()
    {
        if (SessionState.GetBool(Pending, false)) EditorApplication.playModeStateChanged += OnPlayMode;
    }

    public static void Run()
    {
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        try { CheckPlantGeometry(); GuidanceRenderChecks.Check(); }
        catch (Exception error) { Debug.LogException(error); EditorApplication.Exit(1); return; }
        SessionState.SetBool(Pending, true);
        EditorApplication.playModeStateChanged -= OnPlayMode;
        EditorApplication.playModeStateChanged += OnPlayMode;
        EditorApplication.isPlaying = true;
    }

    public static void BuildAndRun()
    {
        BuildPreviewPlayer.Build();
        Run();
    }

    private static void Require(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }

    private static float[] Numbers(string value)
    {
        return value.Split((char[])null, StringSplitOptions.RemoveEmptyEntries)
                    .Select(x => float.Parse(x, CultureInfo.InvariantCulture)).ToArray();
    }

    // Compare the actual imported/rendered vertices to the original Gazebo DAE,
    // independently of the CSV marker centres and Unity's importer axis choices.
    private static void CheckPlantGeometry()
    {
        XNamespace ns = "http://www.collada.org/2005/11/COLLADASchema";
        string dae = Path.GetFullPath(Path.Combine(Application.dataPath,
            "../../src/strawberry_greenhouse_sim/models/textured_strawberry_trial/meshes/AG06_7.dae"));
        XDocument doc = XDocument.Load(dae);
        XElement node = doc.Descendants(ns + "node").Single(x => (string)x.Attribute("id") == "flower1");
        string geometryId = ((string)node.Element(ns + "instance_geometry").Attribute("url")).TrimStart('#');
        XElement mesh = doc.Descendants(ns + "geometry").Single(x => (string)x.Attribute("id") == geometryId).Element(ns + "mesh");
        string sourceId = ((string)mesh.Element(ns + "vertices").Element(ns + "input").Attribute("source")).TrimStart('#');
        float[] positions = Numbers(mesh.Elements(ns + "source").Single(x => (string)x.Attribute("id") == sourceId).Element(ns + "float_array").Value);
        float[] matrix = Numbers(node.Element(ns + "matrix").Value);
        List<Vector3> source = new List<Vector3>();
        for (int i = 0; i < positions.Length; i += 3)
        {
            float x = positions[i], y = positions[i + 1], z = positions[i + 2];
            source.Add(new Vector3(matrix[0]*x + matrix[1]*y + matrix[2]*z + matrix[3],
                matrix[4]*x + matrix[5]*y + matrix[6]*z + matrix[7],
                matrix[8]*x + matrix[9]*y + matrix[10]*z + matrix[11]));
        }
        GameObject owner = new GameObject("Plant geometry checks");
        owner.SetActive(false);
        GreenhousePreview preview = owner.AddComponent<GreenhousePreview>();
        Type sceneType = typeof(GreenhousePreview).GetNestedType("SceneData", BindingFlags.NonPublic);
        string json = Resources.Load<TextAsset>("greenhouse_scene").text;
        typeof(GreenhousePreview).GetField("scene", Hidden).SetValue(preview, JsonUtility.FromJson(json, sceneType));
        typeof(GreenhousePreview).GetMethod("BuildPlants", Hidden).Invoke(preview, null);
        XDocument world = XDocument.Load(Path.GetFullPath(Path.Combine(Application.dataPath,
            "../../src/strawberry_greenhouse_sim/worlds/strawberry_greenhouse.world")));
        float maxError = 0;
        int count = 0;
        foreach (XElement plant in world.Descendants("include").Where(x => (string)x.Element("uri") == "model://textured_strawberry_trial"))
        {
            string name = (string)plant.Element("name");
            GameObject rendered = GameObject.Find(name);
            Require(rendered != null, "Missing rendered plant: " + name);
            float[] pose = Numbers(plant.Element("pose").Value);
            // World includes currently rotate only about ROS Z.
            Require(Mathf.Abs(pose[3]) + Mathf.Abs(pose[4]) < 1e-6f, "Extend reference rotation for plant roll/pitch");
            float c = Mathf.Cos(pose[5]), s = Mathf.Sin(pose[5]);
            List<Vector3> actual = new List<Vector3>();
            foreach (MeshFilter filter in rendered.GetComponentsInChildren<MeshFilter>())
                if (filter.name == "flower1")
                    actual.AddRange(filter.sharedMesh.vertices.Select(v => filter.transform.TransformPoint(v)));
            Require(actual.Count > 0, "Imported flower mesh has no vertices: " + name);
            foreach (Vector3 v in source)
            {
                float x = c*v.x - s*v.y + pose[0], y = s*v.x + c*v.y + pose[1], z = v.z + pose[2];
                Vector3 expected = new Vector3(-y, z, x);
                float error = Mathf.Sqrt(actual.Min(a => (a - expected).sqrMagnitude));
                maxError = Mathf.Max(maxError, error);
                Require(error < .00002f, "Flower geometry differs from Gazebo by " + error + " m: " + name);
            }
            UnityEngine.Object.DestroyImmediate(rendered);
            count++;
        }
        UnityEngine.Object.DestroyImmediate(owner);
        Require(count == 16, "Did not verify all 16 plant placements");
        Debug.Log("PLANT_GEOMETRY_CHECKS_PASSED: all 16 plants, both blossoms, max vertex error " + maxError + " m");
    }

    private static void OnPlayMode(PlayModeStateChange state)
    {
        if (state != PlayModeStateChange.EnteredPlayMode) return;
        SessionState.SetBool(Pending, false);
        try
        {
            GameObject root = new GameObject("Vision integration checks");
            root.SetActive(false);
            GreenhousePreview preview = root.AddComponent<GreenhousePreview>();
            Type type = typeof(GreenhousePreview);
            Type sceneType = type.GetNestedType("SceneData", BindingFlags.NonPublic);
            Type packetType = type.GetNestedType("StatePacket", BindingFlags.NonPublic);
            type.GetMethod("BuildRobotVisuals", Hidden).Invoke(preview, null);
            preview.showToolMarker = true;
            type.GetField("scene", Hidden).SetValue(preview, JsonUtility.FromJson(
                "{\"flowers\":[{\"name\":\"flower_left_01_1\",\"position\":[1,2,3]}]}", sceneType));
            type.GetMethod("BuildFlowers", Hidden).Invoke(preview, null);
            preview.showFlowerTargets = true;
            string json = "{\"vision\":true,\"flowersFresh\":true,\"selectedFlowerId\":7,\"selectionMode\":\"manual\"," +
                "\"flowers\":[{\"id\":7,\"name\":\"track_7\",\"fresh\":true,\"position\":[1,2,3]," +
                "\"normal\":[0,0,1],\"standoff\":[1,2,3.15]}]}";
            MethodInfo apply = type.GetMethod("ApplyFlowers", Hidden);
            apply.Invoke(preview, new[] { JsonUtility.FromJson(json, packetType) });
            IDictionary markers = (IDictionary)type.GetField("flowerMarkers", Hidden).GetValue(preview);
            Transform track = (Transform)markers["track_7"];
            Require((string)type.GetField("selectedFlower", Hidden).GetValue(preview) == "track_7", "ROS selected ID was not applied");
            Require(track.gameObject.activeSelf, "Live detection marker is hidden");
            Require(Vector3.Distance(track.position, new Vector3(-2, 3, 1)) < .0001f, "ROS-to-Unity coordinates are incorrect");
            Require(!((Transform)markers["flower_left_01_1"]).gameObject.activeSelf, "Ground truth must be hidden by default in vision mode");
            GameObject stand = (GameObject)type.GetField("standoffMarker", Hidden).GetValue(preview);
            Require(stand.activeSelf && Mathf.Abs(Vector3.Distance(stand.transform.position, track.position) - .15f) < .0001f,
                    "Selected stand-off marker does not match the 15 cm waypoint");
            Require(!stand.GetComponent<Collider>().enabled, "Stand-off display must not intercept flower selection");
            json = json.Replace("\"fresh\":true", "\"fresh\":false");
            apply.Invoke(preview, new[] { JsonUtility.FromJson(json, packetType) });
            Require(!stand.activeSelf, "Stale detection still displays an active approach waypoint");
            type.GetField("haveTool", Hidden).SetValue(preview, true);
            string locked = "{\"vision\":true,\"flowersFresh\":false,\"selectedFlowerId\":-1,\"flowers\":[]," +
                "\"motion\":{\"phase\":\"positioning\",\"reason\":\"Test locked target\",\"trajectoryActive\":true," +
                "\"tipPosition\":[0.1,0.2,0.3],\"target\":{\"id\":7,\"locked\":true,\"position\":[1,2,3],\"normal\":[0,0,1],\"standoff\":[1,2,3.15]}}}";
            apply.Invoke(preview, new[] { JsonUtility.FromJson(locked, packetType) });
            Require(stand.activeSelf, "Occlusion hid the locked target guidance");
            LineRenderer connector = (LineRenderer)type.GetField("connectorLine", Hidden).GetValue(preview);
            LineRenderer inward = (LineRenderer)type.GetField("approachLine", Hidden).GetValue(preview);
            Require(Vector3.Distance(connector.GetPosition(0), new Vector3(-.2f,.3f,.1f)) < .0001f,
                    "Connector does not start at the live contact tip");
            GameObject tool = (GameObject)type.GetField("toolMarker", Hidden).GetValue(preview);
            Require(tool.activeSelf && Vector3.Distance(tool.transform.position, connector.GetPosition(0)) < .000001f,
                    "Tool ball and connector start disagree");
            Require(Vector3.Distance(connector.GetPosition(1), stand.transform.position) < .0001f,
                    "Connector does not end at the stand-off");
            Require(Vector3.Distance(inward.GetPosition(0), stand.transform.position) < .0001f &&
                    Vector3.Distance(inward.GetPosition(1), new Vector3(-2,3,1)) < .0001f,
                    "Inward segment must connect stand-off to locked flower centre");
            Require(connector.startWidth > inward.startWidth, "Active connector segment was not highlighted");
            apply.Invoke(preview, new[] { JsonUtility.FromJson(locked.Replace("positioning", "approaching"), packetType) });
            Require(Vector3.Distance(connector.GetPosition(1), new Vector3(-2,3,1)) < .0001f,
                    "Final active guidance must connect the live grasp point to the flower");
            apply.Invoke(preview, new[] { JsonUtility.FromJson(
                "{\"vision\":true,\"flowersFresh\":false,\"selectedFlowerId\":-1,\"flowers\":[]}", packetType) });
            Require(!markers.Contains("track_7"), "Expired track marker was retained");
            Require((string)type.GetField("selectedFlower", Hidden).GetValue(preview) == "none", "Lost selection was not cleared");
            Require(!tool.activeSelf, "Missing contact tip retained a stale tool ball");
            Require(!(bool)type.GetField("haveTool", Hidden).GetValue(preview), "Missing contact tip fell back to the wrist");
            Require(RobotDesktopControl.NextMode("manual")=="assisted" && RobotDesktopControl.NextMode("assisted")=="autonomous" &&
                    RobotDesktopControl.NextMode("autonomous")=="manual", "Mode cycle order is incorrect");
            Vector3 n = new Vector3(.2f,.3f,1f).normalized;
            Vector3 right=Vector3.ProjectOnPlane(Vector3.right,n).normalized;
            Vector3 up=Vector3.Cross(n,right);
            Vector3 current=new Vector3(.1f,.2f,.3f);
            Vector3 point=RobotDesktopControl.CursorPlanePoint(Vector3.zero,current,n,right,up,new Vector2(12,7),.001f);
            Require(Mathf.Abs(Vector3.Dot(point-current,n))<.000001f,"Cursor target left the plane perpendicular to the normal");
            RobotDesktopControl control=root.AddComponent<RobotDesktopControl>();
            type.GetField("robotControl",Hidden).SetValue(preview,control);
            control.ReceiveConnection(true,15044,true,false,false,"assisted","");
            preview.showFlowerTargets=false;
            apply.Invoke(preview,new[]{JsonUtility.FromJson(locked,packetType)});
            Require(stand.activeSelf,"Assisted guides were hidden by the T toggle");
            Require(inward.sharedMaterial.shader.name=="Strawberry/GuidanceOverlay","Guidance uses an occluded/lit shader");
            Require(Vector3.Distance(stand.transform.position,new Vector3(-2,.3f,1))<.00001f,
                    "Assisted marker is not the closest point on the flower normal");
            Require(GreenhousePreview.AssistedConnectorColor(.025f,.025f)==Color.blue &&
                    GreenhousePreview.AssistedConnectorColor(.02501f,.025f)==Color.red &&
                    GreenhousePreview.AssistedConnectorColor(.02499f,.025f)==Color.blue,
                    "Connector must be red outside and blue inside the 25 mm tolerance");
            for(int i=0;i<100;i++)
            {
                Vector3 movingTip=current+new Vector3(.0001f*i,.0007f*i,.0004f*i);
                Vector3 projection=GreenhousePreview.ClosestNormalPoint(movingTip,Vector3.one,n);
                Require(Mathf.Abs(Vector3.Dot(movingTip-projection,n))<.000001f,
                        "Moving connector lost perpendicularity to the normal");
            }
            Require(connector.sharedMaterial.color==Color.red,"Distant assisted connector must render red");
            type.GetField("toolPosition",Hidden).SetValue(preview,new Vector3(-1.99f,.3f,1));
            type.GetMethod("UpdateApproachMarker",Hidden).Invoke(preview,null);
            Require(connector.sharedMaterial.color==Color.blue,"Centred assisted connector must render blue");
            // Move 30 mm from the normal to leave the 25 mm tolerance.
            type.GetField("toolPosition",Hidden).SetValue(preview,new Vector3(-1.97f,.3f,1));
            type.GetMethod("UpdateApproachMarker",Hidden).Invoke(preview,null);
            Require(connector.sharedMaterial.color==Color.red,"Leaving tolerance must restore red immediately");
            string freshTip=locked.Replace("\"vision\":true", "\"vision\":true,\"controlMode\":\"assisted\",\"assistance\":{\"tipPosition\":[0.12,0.22,0.32]}");
            apply.Invoke(preview,new[]{JsonUtility.FromJson(freshTip,packetType)});
            Require(Vector3.Distance(connector.GetPosition(0),new Vector3(-.22f,.32f,.12f))<.000001f,
                    "Assisted connector used the slower autonomous tip instead of fresh control feedback");
            apply.Invoke(preview,new[]{JsonUtility.FromJson(freshTip.Replace("0.12,0.22,0.32","0.13,0.23,0.33"),packetType)});
            Require(Vector3.Distance(connector.GetPosition(0),new Vector3(-.23f,.33f,.13f))<.000001f,
                    "Assisted tip did not update between autonomous motion-state packets");
            apply.Invoke(preview,new[]{JsonUtility.FromJson(locked,packetType)});
            // Exercise the real Unity event serializer on a private ephemeral port;
            // none of these packets reaches the running robot's command bridge.
            using (UdpClient receiver = new UdpClient(new IPEndPoint(IPAddress.Loopback,0)))
            {
                receiver.Client.ReceiveTimeout=2000;
                int port=((IPEndPoint)receiver.Client.LocalEndPoint).Port;
                control.ReceiveConnection(true,port,true,false,false,"assisted","");
                control.SetAssistedTarget(7,10,current,n,true);
                typeof(RobotDesktopControl).GetProperty("ControlEnabled").SetValue(control,true);
                control.ToggleAlignment();
                Require(control.AlignmentEnabled,"B did not enable alignment");
                typeof(RobotDesktopControl).GetMethod("AssistedInput",Hidden).Invoke(control,null);
                typeof(RobotDesktopControl).GetMethod("Send",Hidden).Invoke(control,null);
                IPEndPoint source=null;
                string wire=Encoding.UTF8.GetString(receiver.Receive(ref source));
                Require(wire.Contains("\"alignNormal\":true") && wire.Contains("\"enabled\":true") &&
                        wire.Contains("\"mouseActive\":false"),"B alignment needs a held translation input");
                control.ToggleAlignment();
                Require(!control.AlignmentEnabled,"B did not disable alignment");
                control.ToggleAlignment();control.SetAssistedTarget(8,11,current,n,true);
                Require(!control.AlignmentEnabled,"Changing targets retained alignment");
                control.ToggleAlignment();control.StopControls();
                Require(!control.AlignmentEnabled,"Stop retained the alignment latch");
                while(receiver.Available>0)receiver.Receive(ref source);
                control.CycleMode();
                wire=Encoding.UTF8.GetString(receiver.Receive(ref source));
                Require(wire.Contains("\"requestMode\":\"autonomous\"") && wire.Contains("\"enabled\":false") &&
                    wire.Contains("\"startFlowerApproach\":false"),"Mode selection serializer started motion");
                control.ReceiveConnection(true,port,true,false,false,"autonomous","");
                control.StartAutonomous();
                wire=Encoding.UTF8.GetString(receiver.Receive(ref source));
                Require(wire.Contains("\"startFlowerApproach\":true"),"Start button did not serialize an explicit approach request");
                control.ReceiveConnection(true,port,true,false,true,"autonomous","");
                control.StartAutonomous();
                Require(receiver.Available==0,"Already-enabled approach emitted a replayed Start request");
            }
            Debug.Log("VISION_INTEGRATION_CHECKS_PASSED: geometry, guidance, occlusion, mode cycle, cursor plane, automatic guide visibility and isolated UDP mode/start serialization");
            EditorApplication.Exit(0);
        }
        catch (Exception error)
        {
            Debug.LogException(error);
            EditorApplication.Exit(1);
        }
    }
}
